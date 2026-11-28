package org.firstinspires.ftc.teamcode.v2.localization;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.ErrorDetectionType;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.Register;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.v2.config.RobotConfig;
import org.firstinspires.ftc.teamcode.v2.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.v2.core.Maths;

/**
 * Hybrid absolute localization fusing goBILDA Pinpoint Odometry with Control Hub internal IMU.
 *
 * - Primary authority: Pinpoint XY + heading + velocity.
 * - Hybrid fusion: Continuous Control Hub IMU offset calibration, cross-verification (>= 10 deg turns),
 *   complementary heading/rate fusion, seamless fallback during Pinpoint bad reads/jumps/disconnects,
 *   and automatic Pinpoint heading recovery if Pinpoint resets mid-match.
 * - Also works in Hub-IMU-only heading mode if Pinpoint is completely disconnected so manual headless driving never fails.
 */
public final class HybridLocalizer {
    private static final String TAG = "BioBuzzV2Loc";

    private static final double HEADING_GRACE_SEC = 0.50;
    private static final double POSITION_GRACE_SEC = 0.35;
    private static final double SET_POSE_GRACE_SEC = 0.18;
    private static final double RESET_MIN_WAIT_SEC = 0.35;
    private static final double READ_RETRY_SEC = 0.05;
    private static final double MAX_READ_RETRY_SEC = 0.50;
    private static final double BULK_SCOPE_RETRY_SEC = 2.0;

    private static final double MAX_YAW_RATE = 18.0;
    private static final double HEADING_SLACK_RAD = Math.toRadians(4.5);
    private static final double MAX_POS_RATE_IPS = 5000.0 / RobotConfig.MM_PER_INCH;
    private static final double POS_SLACK_IN = 120.0 / RobotConfig.MM_PER_INCH;

    private static final double HUB_SYNC_PERIOD_SEC = 0.03;
    private static final double HUB_RETRY_SEC = 0.50;
    private static final double HUB_VERIFY_WINDOW_SEC = 1.2;
    private static final double HUB_VERIFY_MIN_TURN_RAD = Math.toRadians(10.0);
    private static final double HUB_VERIFY_ABS_TOL_RAD = Math.toRadians(4.5);
    private static final double HUB_VERIFY_REL_TOL = 0.30;
    private static final int HUB_MISMATCH_LIMIT = 3;

    private final GoBildaPinpointDriver device;
    private final IMU hubImu;
    private final BatteryVoltage battery;

    private boolean started, configured, anchored, positionAnchored, needsAnchor, positionNeedsAnchor, podsValid;
    private boolean waitingReset, calibratingSeen;
    private double resetStartedAt, setPoseGraceUntil = Double.NEGATIVE_INFINITY;

    private double sensorYaw, localXIn, localYIn;
    private double prevLocalXIn, prevLocalYIn;
    private boolean hasPrevLocalSample = false;

    private double previousPosTime = Double.NEGATIVE_INFINITY, previousXIn, previousYIn;
    private double lastHeadingTime = Double.NEGATIVE_INFINITY, lastPinpointHeadingTime = Double.NEGATIVE_INFINITY;
    private double lastHeadingSampleTime;
    private double lastYawRate, observedYaw = Double.NaN, observedYawRate = Double.NaN;
    private boolean headingRejected, positionRejected;
    private double nextRead = Double.NEGATIVE_INFINITY, readRetryDelay = READ_RETRY_SEC;
    private double nextScopeRestore = Double.NEGATIVE_INFINITY;
    private int rawX, rawY;

    // Hub IMU hybrid calibration state
    private LogoFacingDirection configuredLogoDir;
    private UsbFacingDirection configuredUsbDir;
    private boolean hubImuAvailable, hubSynced, hubImuVerified, hubImuMismatch;
    private double hubYawOffset = 0.0, lastHubYaw = Double.NaN, lastHubRate = 0.0;
    private double nextHubSync = Double.NEGATIVE_INFINITY, nextHubRetry = Double.NEGATIVE_INFINITY;
    private double verifyPinpointYaw, verifyHubYaw, verifyTime = Double.NEGATIVE_INFINITY;
    private int hubMismatchStreak, hubReadFailures;
    private String hubImuError = "";

    // Published pose state (field-relative: forward +X, left +Y in inches; heading CCW radians)
    private boolean headingValid, positionValid, usingHubImu, hubOnlyMode;
    private double forwardIn, leftIn, headingRad, yawRateRadPerSec;
    private double forwardVelIps, leftVelIps;
    private double headingDiscrepancyRad = 0.0;

    private String status = "等待 Pinpoint";
    private String lastFault = "";
    private int faults, badReads, recoveredReads, badReadStreak;
    private int hubFallbackEvents, hubFallbackFrames;
    private int headingJumps, positionJumps, firmwareVersion;

    public HybridLocalizer(HardwareMap map, BatteryVoltage battery) {
        this.battery = battery != null ? battery : new BatteryVoltage(map);
        GoBildaPinpointDriver pp = null;
        IMU imu = null;
        if (map != null) {
            try {
                pp = map.tryGet(GoBildaPinpointDriver.class, RobotConfig.PINPOINT);
            } catch (RuntimeException ignored) {
                pp = null;
            }
            try {
                imu = map.tryGet(IMU.class, RobotConfig.HUB_IMU);
            } catch (RuntimeException ignored) {
                imu = null;
            }
        }
        this.device = pp;
        this.hubImu = imu;
        configureHubImu(RobotConfig.HUB_IMU_LOGO_DIR, RobotConfig.HUB_IMU_USB_DIR);
    }

    /** Attaches to an already-running Pinpoint (e.g. Auto -> TeleOp) without resetting position/IMU registers. */
    public boolean attachExisting() {
        resetRuntimeFlags();
        if (device == null) {
            hubOnlyMode = hubImuAvailable;
            status = hubOnlyMode ? "仅 Hub IMU 模式(无 Pinpoint)" : "找不到 " + RobotConfig.PINPOINT;
            return false;
        }
        try {
            configurePinpoint();
            started = true;
            status = "已接续 Pinpoint";
            return true;
        } catch (RuntimeException failure) {
            started = true;
            status = "Pinpoint 恢复连接中";
            return false;
        }
    }

    /** Configures Pinpoint and triggers async resetPosAndIMU() for Calibration / fresh start. */
    public boolean startFreshImu() {
        resetRuntimeFlags();
        if (device == null) {
            hubOnlyMode = hubImuAvailable;
            status = hubOnlyMode ? "仅 Hub IMU 模式(无 Pinpoint)" : "找不到 " + RobotConfig.PINPOINT;
            return false;
        }
        try {
            configurePinpoint();
            device.resetPosAndIMU();
            started = true;
            waitingReset = true;
            calibratingSeen = false;
            resetStartedAt = Maths.time();
            status = "等待 Pinpoint IMU 校零";
            return true;
        } catch (RuntimeException failure) {
            status = "Pinpoint 初始化失败";
            return false;
        }
    }

    private void resetRuntimeFlags() {
        started = configured = headingValid = podsValid = positionValid = usingHubImu = hubOnlyMode = false;
        waitingReset = calibratingSeen = false;
        anchored = positionAnchored = needsAnchor = positionNeedsAnchor = false;
        hasPrevLocalSample = false;
        setPoseGraceUntil = Double.NEGATIVE_INFINITY;
        lastHeadingTime = lastPinpointHeadingTime = previousPosTime = Double.NEGATIVE_INFINITY;
        lastHeadingSampleTime = 0.0;
        lastYawRate = yawRateRadPerSec = 0.0;
        forwardVelIps = leftVelIps = 0.0;
        headingRejected = positionRejected = false;
        hubSynced = false;
        nextHubSync = Double.NEGATIVE_INFINITY;
        resetHubVerify();
        clearReadBackoff();
    }

    private void configurePinpoint() {
        int version = device.getDeviceVersion();
        if (version < 1) {
            throw new IllegalStateException("Pinpoint firmware unavailable");
        }
        firmwareVersion = version;
        device.setErrorDetectionType(version >= 3 ? ErrorDetectionType.CRC : ErrorDetectionType.LOCAL_TEST);
        device.setOffsets(RobotConfig.PINPOINT_X_POD_OFFSET_MM, RobotConfig.PINPOINT_Y_POD_OFFSET_MM, DistanceUnit.MM);
        device.setEncoderDirections(RobotConfig.PINPOINT_X_POD_DIR, RobotConfig.PINPOINT_Y_POD_DIR);
        device.setEncoderResolution(GoBildaOdometryPods.goBILDA_4_BAR_POD);
        if (version >= 3) {
            restoreBulkScope();
        }
        configured = true;
    }

    private void restoreBulkScope() {
        device.setBulkReadScope(
                Register.DEVICE_STATUS, Register.LOOP_TIME,
                Register.X_ENCODER_VALUE, Register.Y_ENCODER_VALUE,
                Register.X_POSITION, Register.Y_POSITION, Register.H_ORIENTATION,
                Register.X_VELOCITY, Register.Y_VELOCITY, Register.H_VELOCITY);
    }

    public void update() {
        boolean wasUsingHub = usingHubImu;
        headingValid = podsValid = positionValid = false;
        usingHubImu = false;
        observedYaw = observedYawRate = Double.NaN;
        yawRateRadPerSec = 0.0;

        double readStart = Maths.time();
        battery.update(readStart);
        ensureHubImuOrientation();
        readHubImuBackground(readStart);

        if (device == null) {
            hubOnlyMode = hubImuAvailable;
            if (!tryHubFallback(readStart, "无 Pinpoint", wasUsingHub)) {
                status = "找不到 " + RobotConfig.PINPOINT;
            }
            return;
        }
        if (!started) {
            tryHubFallback(readStart, "Pinpoint 未启动", wasUsingHub);
            return;
        }
        if (readStart < nextRead) {
            tryHubFallback(readStart, lastFault.isEmpty() ? "Pinpoint 退避等待" : lastFault, wasUsingHub);
            return;
        }

        try {
            if (!configured) {
                configurePinpoint();
            } else if (firmwareVersion == 0) {
                int version = device.getDeviceVersion();
                if (version < 1) {
                    failRead("等待 Pinpoint 固件", readStart);
                    tryHubFallback(readStart, "Pinpoint 固件坏读", wasUsingHub);
                    return;
                }
                firmwareVersion = version;
            }
            if (firmwareVersion >= 3 && badReadStreak >= 4 && readStart >= nextScopeRestore) {
                nextScopeRestore = readStart + BULK_SCOPE_RETRY_SEC;
                restoreBulkScope();
                tryHubFallback(readStart, "Pinpoint 重建布局", wasUsingHub);
                return;
            }

            device.update();
            DeviceStatus state = device.getDeviceStatus();
            double now = Maths.time();
            if (state == DeviceStatus.FAULT_BAD_READ) {
                failRead(state.name(), now);
                tryHubFallback(now, state.name(), wasUsingHub);
                return;
            }
            boolean recoveredFromBadRead = badReadStreak > 0;
            if (recoveredFromBadRead) recoveredReads++;
            clearReadBackoff();

            if (state == DeviceStatus.CALIBRATING || state == DeviceStatus.NOT_READY) {
                if (waitingReset) {
                    calibratingSeen = true;
                    status = "Pinpoint IMU 校零中";
                    return;
                }
                if (anchored) needsAnchor = true;
            }
            if (waitingReset) {
                if (!calibratingSeen && now - resetStartedAt < RESET_MIN_WAIT_SEC) {
                    status = "等待 Pinpoint 进入校零";
                    return;
                }
                waitingReset = false;
                lastHeadingTime = lastPinpointHeadingTime = previousPosTime = Double.NEGATIVE_INFINITY;
            }
            if (state == DeviceStatus.FAULT_IMU_RUNAWAY && anchored) {
                needsAnchor = true;
            }
            boolean ready = state == DeviceStatus.READY;
            if (!ready && state != DeviceStatus.FAULT_X_POD_NOT_DETECTED
                    && state != DeviceStatus.FAULT_Y_POD_NOT_DETECTED
                    && state != DeviceStatus.FAULT_NO_PODS_DETECTED) {
                status = state.name();
                if (anchored || state == DeviceStatus.FAULT_IMU_RUNAWAY) reportFault(status);
                tryHubFallback(now, state.name(), wasUsingHub);
                return;
            }

            if (ready) {
                rawX = device.getEncoderX();
                rawY = device.getEncoderY();
            }
            double sampleTime = readStart + 0.5 * (now - readStart);
            updatePinpointHeading(sampleTime, now, recoveredFromBadRead);
            if (!headingValid) {
                tryHubFallback(now, "Pinpoint 航向跳变", wasUsingHub);
                return;
            }

            if (needsAnchor) {
                // Mid-match Pinpoint IMU glitch: if Hub IMU is verified & synced, auto-recover Pinpoint!
                if (hubImuReady() && hubImuVerified && anchored && Double.isFinite(lastHubYaw)) {
                    double recoveredHeading = Maths.wrap(lastHubYaw + hubYawOffset);
                    if (anchor(forwardIn, -leftIn, recoveredHeading)) {
                        RobotLog.ww(TAG, "Auto-recovered Pinpoint after mid-match reset via Hub IMU (hdg=%.1f deg)",
                                Math.toDegrees(recoveredHeading));
                        return;
                    }
                }
                status = "Pinpoint 需重对齐，回角落按 Y/Start";
                tryHubFallback(now, "Pinpoint 需重对齐", wasUsingHub);
            } else {
                if (wasUsingHub) {
                    RobotLog.ii(TAG, "Pinpoint recovered -> hybrid primary (hdg=%+.1f deg)", Math.toDegrees(headingRad));
                    resetHubVerify();
                }
                status = state.name();
                syncAndFuseHubImu(sampleTime, now, wasUsingHub || !hubSynced);
            }

            if (ready) {
                updatePosition(sampleTime, now);
            } else {
                reportFault(state.name());
            }
        } catch (RuntimeException unavailable) {
            headingValid = podsValid = positionValid = false;
            double now = Maths.time();
            String reason = "Pinpoint 读取异常 " + unavailable.getClass().getSimpleName();
            failRead(reason, now);
            tryHubFallback(now, reason, wasUsingHub);
        }
    }

    private void failRead(String reason, double now) {
        if (badReadStreak == 0) {
            RobotLog.ww(TAG, "%s V_bat=%.2f V", reason, battery.volts());
        }
        badReads++;
        badReadStreak++;
        nextRead = now + readRetryDelay;
        readRetryDelay = Math.min(MAX_READ_RETRY_SEC, 2.0 * readRetryDelay);
        reportFault(reason);
    }

    private void clearReadBackoff() {
        badReadStreak = 0;
        nextRead = nextScopeRestore = Double.NEGATIVE_INFINITY;
        readRetryDelay = READ_RETRY_SEC;
    }

    private void updatePinpointHeading(double sampleTime, double now, boolean skipConsistencyCheck) {
        double nextYaw = device.getHeading(UnnormalizedAngleUnit.RADIANS);
        double rate = device.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
        observedYaw = Maths.wrap(nextYaw);
        observedYawRate = rate;

        double elapsed = sampleTime - lastHeadingSampleTime;
        double delta = Maths.wrap(nextYaw - sensorYaw);
        boolean ratesValid = Maths.finite(nextYaw, rate) && Math.abs(rate) <= MAX_YAW_RATE;
        double expected = 0.5 * (lastYawRate + rate) * elapsed;
        double slack = HEADING_SLACK_RAD + 0.35 * Math.abs(rate - lastYawRate) * elapsed + 0.15 * Math.abs(expected);
        boolean inGrace = now < setPoseGraceUntil;
        boolean inconsistent = !inGrace && !skipConsistencyCheck && !needsAnchor
                && Double.isFinite(lastPinpointHeadingTime)
                && elapsed > 0.0 && elapsed < 0.25 && Math.abs(delta - expected) > slack;

        // Cross-check with Hub IMU if verified: if Pinpoint disagrees wildly with Hub IMU while Hub is continuous, reject jump
        if (!ratesValid || inconsistent) {
            headingJumps++;
            headingRejected = true;
            if (now - lastPinpointHeadingTime >= HEADING_GRACE_SEC && !anchored) {
                lastPinpointHeadingTime = Double.NEGATIVE_INFINITY;
                lastHeadingTime = Double.NEGATIVE_INFINITY;
            }
            reportFault("Pinpoint 航向跳变");
            return;
        }
        headingRejected = false;
        sensorYaw = nextYaw;
        lastHeadingSampleTime = sampleTime;
        lastPinpointHeadingTime = now;
        lastHeadingTime = now;
        lastYawRate = rate;
        headingValid = true;
        if (!needsAnchor) {
            headingRad = observedYaw;
            yawRateRadPerSec = rate;
        }
    }

    private void updatePosition(double sampleTime, double now) {
        localXIn = device.getPosX(DistanceUnit.INCH);
        localYIn = device.getPosY(DistanceUnit.INCH);
        double vx = device.getVelX(DistanceUnit.INCH);
        double vy = device.getVelY(DistanceUnit.INCH);
        podsValid = Maths.finite(localXIn, localYIn);
        if (!hasPositionAnchor()) {
            if (positionNeedsAnchor && !needsAnchor) status = "Pinpoint 需重新对齐";
            else if (!podsValid) reportFault("Pinpoint 位置非有限值");
            return;
        }
        double elapsed = sampleTime - previousPosTime;
        boolean inGrace = now < setPoseGraceUntil || !Double.isFinite(previousPosTime);
        double window = Math.min(Math.max(0.0, elapsed), 0.25);
        double distance = Math.hypot(localXIn - previousXIn, localYIn - previousYIn);
        boolean jumped = !inGrace && podsValid && elapsed > 0.0 && elapsed < 0.25
                && distance > MAX_POS_RATE_IPS * window + POS_SLACK_IN;
        if (!podsValid || jumped) {
            if (jumped) positionJumps++;
            positionRejected = true;
            status = jumped ? "Pinpoint 位置跳变" : "Pinpoint 位置非有限值";
            if (!podsValid) reportFault(status);
            return;
        }

        if (usingHubImu && hasPrevLocalSample) {
            // During Hub IMU heading fallback, dead-reckon XY incrementally from local deltas
            double dLocX = localXIn - prevLocalXIn;
            double dLocY = localYIn - prevLocalYIn;
            double dRot = Maths.wrap(headingRad - observedYaw);
            double c = Math.cos(dRot), s = Math.sin(dRot);
            forwardIn += c * dLocX - s * dLocY;
            leftIn += s * dLocX + c * dLocY;
        } else {
            forwardIn = localXIn;
            leftIn = localYIn;
        }
        prevLocalXIn = localXIn;
        prevLocalYIn = localYIn;
        hasPrevLocalSample = true;

        if (Maths.finite(vx, vy)) {
            forwardVelIps = vx;
            leftVelIps = vy;
        } else {
            forwardVelIps = leftVelIps = 0.0;
        }
        positionRejected = false;
        previousXIn = localXIn;
        previousYIn = localYIn;
        previousPosTime = sampleTime;
        positionValid = true;
    }

    /** Anchors field coordinates (forwardIn, rightIn, fieldHeadingRad) into Pinpoint and Hub IMU. */
    public boolean anchor(double forwardIn, double rightIn, double fieldHeadingRad) {
        if (!Maths.finite(forwardIn, rightIn, fieldHeadingRad)) return false;
        double now = Maths.time();
        double wrapped = Maths.wrap(fieldHeadingRad);

        // Hub-IMU-only fallback anchor if Pinpoint is missing or still starting
        if (device == null || !started || waitingReset) {
            if (hubImuAvailable) {
                readHubImuBackground(now);
                if (Double.isFinite(lastHubYaw)) {
                    this.forwardIn = forwardIn;
                    this.leftIn = -rightIn;
                    this.headingRad = wrapped;
                    this.hubYawOffset = Maths.wrap(wrapped - lastHubYaw);
                    this.hubSynced = true;
                    this.anchored = true;
                    this.headingValid = true;
                    this.lastHeadingTime = now;
                    return true;
                }
            }
            return false;
        }

        try {
            if (!configured || needsAnchor) {
                configurePinpoint();
            }
            device.setPosition(new Pose2D(DistanceUnit.INCH, forwardIn, -rightIn, AngleUnit.RADIANS, wrapped));
            this.forwardIn = localXIn = prevLocalXIn = forwardIn;
            this.leftIn = localYIn = prevLocalYIn = -rightIn;
            this.hasPrevLocalSample = true;
            this.headingRad = sensorYaw = wrapped;
            this.forwardVelIps = leftVelIps = yawRateRadPerSec = lastYawRate = 0.0;
            this.lastHeadingTime = lastPinpointHeadingTime = previousPosTime = now;
            this.lastHeadingSampleTime = now;
            this.setPoseGraceUntil = now + SET_POSE_GRACE_SEC;
            this.anchored = true;
            this.needsAnchor = positionNeedsAnchor = false;
            this.headingRejected = positionRejected = false;
            this.usingHubImu = false;
            this.headingValid = podsValid = positionAnchored = positionValid = true;
            this.previousXIn = localXIn;
            this.previousYIn = localYIn;
            this.status = DeviceStatus.READY.name();
            resetHubVerify();
            syncAndFuseHubImu(now, now, true);
            return true;
        } catch (RuntimeException failure) {
            reportFault("Pinpoint 设置坐标失败");
            return false;
        }
    }

    /** Adopts live Pinpoint hardware registers without writing position (for Auto -> TeleOp handoff). */
    public boolean acceptCurrentHardwarePose() {
        if (!canAnchorPosition() || waitingReset) return false;
        double now = Maths.time();
        forwardIn = prevLocalXIn = localXIn;
        leftIn = prevLocalYIn = localYIn;
        hasPrevLocalSample = true;
        headingRad = Maths.wrap(sensorYaw);
        anchored = positionAnchored = true;
        needsAnchor = positionNeedsAnchor = false;
        headingRejected = positionRejected = false;
        usingHubImu = false;
        lastHeadingTime = lastPinpointHeadingTime = now;
        previousXIn = localXIn;
        previousYIn = localYIn;
        previousPosTime = lastHeadingSampleTime;
        positionValid = true;
        status = DeviceStatus.READY.name();
        resetHubVerify();
        syncAndFuseHubImu(lastHeadingSampleTime, now, true);
        return true;
    }

    public boolean anchorManualCorner() {
        return anchor(RobotConfig.CENTER_FROM_REAR_EDGE_IN, RobotConfig.CENTER_FROM_LEFT_EDGE_IN, 0.0);
    }

    /** Continuous Hub IMU yaw reset (matching Teleop01 gamepad2.y) without breaking field heading. */
    public void rezeroHubImuKeepHeading() {
        if (hubImu == null) return;
        double prevHeading = isHeadingUsable() ? headingRad : 0.0;
        try {
            hubImu.resetYaw();
            double raw = readHubYawDirect();
            if (Double.isFinite(raw)) {
                lastHubYaw = raw;
                hubYawOffset = Maths.wrap(prevHeading - raw);
                hubSynced = true;
            }
            resetHubVerify();
        } catch (RuntimeException ignored) {
            // Keep existing calibration on failure.
        }
    }

    public boolean looksHardwareReset() {
        return canAnchorPosition()
                && Math.hypot(localXIn, localYIn) < 0.75
                && Math.abs(Maths.wrap(sensorYaw)) < Math.toRadians(1.0);
    }

    // ==================== Hub IMU Synchronization & Complementary Fusion ====================

    private void ensureHubImuOrientation() {
        if (hubImu == null) return;
        LogoFacingDirection logo = RobotConfig.HUB_IMU_LOGO_DIR != null
                ? RobotConfig.HUB_IMU_LOGO_DIR : LogoFacingDirection.RIGHT;
        UsbFacingDirection usb = RobotConfig.HUB_IMU_USB_DIR != null
                ? RobotConfig.HUB_IMU_USB_DIR : UsbFacingDirection.UP;
        if (logo != configuredLogoDir || usb != configuredUsbDir) {
            configureHubImu(logo, usb);
        }
    }

    private void configureHubImu(LogoFacingDirection logo, UsbFacingDirection usb) {
        configuredLogoDir = logo != null ? logo : LogoFacingDirection.RIGHT;
        configuredUsbDir = usb != null ? usb : UsbFacingDirection.UP;
        hubSynced = hubImuVerified = hubImuMismatch = false;
        hubMismatchStreak = 0;
        lastHubYaw = Double.NaN;
        lastHubRate = 0.0;
        nextHubSync = nextHubRetry = Double.NEGATIVE_INFINITY;
        resetHubVerify();
        if (hubImu == null) {
            hubImuAvailable = false;
            hubImuError = "未配置 " + RobotConfig.HUB_IMU;
            return;
        }
        try {
            boolean ok = hubImu.initialize(new IMU.Parameters(
                    new RevHubOrientationOnRobot(configuredLogoDir, configuredUsbDir)));
            hubImuAvailable = ok;
            hubImuError = ok ? "" : "init 返回 false";
            if (ok) readHubImuBackground(Maths.time());
        } catch (RuntimeException failure) {
            hubImuAvailable = false;
            hubImuError = failure.getClass().getSimpleName();
            RobotLog.ww(TAG, "Hub IMU init failed: %s", failure.toString());
        }
    }

    private void readHubImuBackground(double now) {
        if (!hubImuAvailable || hubImu == null || now < nextHubRetry) return;
        try {
            double y = readHubYawDirect();
            double r = readHubYawRateDirect();
            if (Double.isFinite(y)) lastHubYaw = y;
            if (Double.isFinite(r) && Math.abs(r) <= MAX_YAW_RATE) lastHubRate = r;
        } catch (RuntimeException failure) {
            nextHubRetry = now + HUB_RETRY_SEC;
            hubImuError = failure.getClass().getSimpleName();
            if (hubReadFailures++ == 0) RobotLog.ww(TAG, "Hub IMU read failed: %s", failure.toString());
        }
    }

    private double readHubYawDirect() {
        YawPitchRollAngles angles = hubImu.getRobotYawPitchRollAngles();
        return angles != null ? angles.getYaw(AngleUnit.RADIANS) : Double.NaN;
    }

    private double readHubYawRateDirect() {
        AngularVelocity vel = hubImu.getRobotAngularVelocity(AngleUnit.RADIANS);
        return vel != null ? vel.zRotationRate : 0.0;
    }

    private void resetHubVerify() {
        verifyTime = Double.NEGATIVE_INFINITY;
        verifyPinpointYaw = verifyHubYaw = 0.0;
    }

    private void syncAndFuseHubImu(double sampleTime, double now, boolean forceSync) {
        if (!RobotConfig.ENABLE_HUB_IMU_FUSION || !hubImuAvailable || now < nextHubRetry) return;
        try {
            double hubStart = Maths.time();
            double hubYaw = readHubYawDirect();
            double hubRate = readHubYawRateDirect();
            double hubEnd = Maths.time();
            if (!Double.isFinite(hubYaw)) return;
            if (!Double.isFinite(hubRate) || Math.abs(hubRate) > MAX_YAW_RATE) hubRate = 0.0;

            lastHubYaw = hubYaw;
            lastHubRate = hubRate;

            double lag = Maths.clip((hubStart + 0.5 * (hubEnd - hubStart)) - sampleTime, 0.0, 0.02);
            double alignedPinpointHeading = Maths.wrap(headingRad + yawRateRadPerSec * lag);

            // Cross-verify Hub IMU orientation against Pinpoint over turns >= 10 deg
            if (!forceSync && now >= setPoseGraceUntil) {
                if (!Double.isFinite(verifyTime) || now - verifyTime > HUB_VERIFY_WINDOW_SEC) {
                    verifyPinpointYaw = alignedPinpointHeading;
                    verifyHubYaw = hubYaw;
                    verifyTime = now;
                } else {
                    double dPin = Maths.wrap(alignedPinpointHeading - verifyPinpointYaw);
                    if (Math.abs(dPin) >= HUB_VERIFY_MIN_TURN_RAD) {
                        double dHub = Maths.wrap(hubYaw - verifyHubYaw);
                        double err = Math.abs(Maths.wrap(dHub - dPin));
                        double tol = Math.max(HUB_VERIFY_ABS_TOL_RAD, HUB_VERIFY_REL_TOL * Math.abs(dPin));
                        if (err <= tol) {
                            hubMismatchStreak = 0;
                            hubImuMismatch = false;
                            hubImuVerified = true;
                        } else {
                            hubMismatchStreak++;
                            if (hubMismatchStreak >= HUB_MISMATCH_LIMIT && !hubImuMismatch) {
                                hubImuMismatch = true;
                                RobotLog.ww(TAG, "Hub IMU orientation mismatch! dPin=%+.1f dHub=%+.1f",
                                        Math.toDegrees(dPin), Math.toDegrees(dHub));
                            }
                        }
                        verifyPinpointYaw = alignedPinpointHeading;
                        verifyHubYaw = hubYaw;
                        verifyTime = now;
                    }
                }
            }

            if (forceSync || !hubSynced) {
                hubYawOffset = Maths.wrap(alignedPinpointHeading - hubYaw);
                hubSynced = true;
                headingDiscrepancyRad = 0.0;
            } else if (!hubImuMismatch) {
                double hubHeading = Maths.wrap(hubYaw + hubYawOffset);
                headingDiscrepancyRad = Maths.wrap(hubHeading - alignedPinpointHeading);
                // Complementary fusion: Hub IMU smooths short-term Pinpoint latency, while offset slowly tracks Hub gyro drift
                double blend = Maths.clip(RobotConfig.HUB_IMU_HEADING_BLEND, 0.0, 0.40);
                if (hubImuVerified && Math.abs(headingDiscrepancyRad) < Math.toRadians(6.0)) {
                    headingRad = Maths.wrap(headingRad + blend * headingDiscrepancyRad);
                    yawRateRadPerSec = (1.0 - blend) * yawRateRadPerSec + blend * hubRate;
                }
                if (now >= nextHubSync) {
                    // Slow offset alignment (0.15 per sync tick) rejects Hub IMU drift to Pinpoint reference
                    hubYawOffset = Maths.wrap(hubYawOffset - 0.15 * headingDiscrepancyRad);
                    nextHubSync = now + HUB_SYNC_PERIOD_SEC;
                }
            }
            hubImuError = "";
        } catch (RuntimeException failure) {
            nextHubRetry = now + HUB_RETRY_SEC;
            hubImuError = failure.getClass().getSimpleName();
        }
    }

    private boolean tryHubFallback(double now, String reason, boolean wasUsingHub) {
        if (!RobotConfig.ENABLE_HUB_IMU_FUSION || waitingReset
                || !hubImuAvailable || hubImuMismatch || now < nextHubRetry) {
            return false;
        }
        // If not synced yet (e.g. Pinpoint completely absent), still allow relative Hub IMU heading for manual headless
        if (!hubSynced && device != null && anchored) return false;
        try {
            double hubYaw = readHubYawDirect();
            double hubRate = readHubYawRateDirect();
            if (!Double.isFinite(hubYaw)) return false;
            if (!Double.isFinite(hubRate) || Math.abs(hubRate) > MAX_YAW_RATE) hubRate = 0.0;
            lastHubYaw = hubYaw;
            lastHubRate = hubRate;
            headingRad = Maths.wrap(hubYaw + hubYawOffset);
            yawRateRadPerSec = hubRate;
            headingValid = true;
            lastHeadingTime = now;
            usingHubImu = true;
            hubImuError = "";
            hubFallbackFrames++;
            if (!wasUsingHub) {
                hubFallbackEvents++;
                RobotLog.ww(TAG, "Hub IMU fallback active (%s): hdg=%+.1f deg", reason, Math.toDegrees(headingRad));
            }
            status = "Hub IMU 混合接管(" + reason + ")";
            return true;
        } catch (RuntimeException failure) {
            nextHubRetry = now + HUB_RETRY_SEC;
            hubImuError = failure.getClass().getSimpleName();
            return false;
        }
    }

    private void reportFault(String reason) {
        status = lastFault = reason;
        faults++;
    }

    // ==================== Public Accessors ====================

    public boolean canAnchorPosition() { return headingValid && podsValid; }
    public boolean isReadyForAnchor() { return (started && !waitingReset && canAnchorPosition()) || (device == null && hubImuAvailable); }
    public boolean isAnchored() { return anchored && !needsAnchor; }
    public boolean hasPositionAnchor() { return positionAnchored && !requiresReanchor(); }
    public boolean requiresReanchor() { return needsAnchor || positionNeedsAnchor; }

    public boolean isHeadingUsable() {
        if (hubOnlyMode && hubImuAvailable) return Double.isFinite(headingRad);
        return (isAnchored() || (usingHubImu && (anchored || hubSynced)))
                && Maths.time() - lastHeadingTime <= HEADING_GRACE_SEC
                && Double.isFinite(headingRad);
    }

    public boolean isPositionUsable() {
        return hasPositionAnchor()
                && !positionRejected
                && Maths.time() - previousPosTime <= POSITION_GRACE_SEC
                && Maths.finite(forwardIn, leftIn);
    }

    public boolean isPoseValidForAim() {
        return isHeadingUsable() && isPositionUsable() && Double.isFinite(yawRateRadPerSec);
    }

    public double getForwardIn() { return Double.isFinite(forwardIn) ? forwardIn : RobotConfig.CENTER_FROM_REAR_EDGE_IN; }
    public double getLeftIn() { return Double.isFinite(leftIn) ? leftIn : -RobotConfig.CENTER_FROM_LEFT_EDGE_IN; }
    public double getRightIn() { return -getLeftIn(); }
    public double getHeadingRad() { return Double.isFinite(headingRad) ? headingRad : 0.0; }
    public double getYawRateRadPerSec() { return Double.isFinite(yawRateRadPerSec) ? yawRateRadPerSec : 0.0; }
    public double getForwardVelIps() { return Double.isFinite(forwardVelIps) ? forwardVelIps : 0.0; }
    public double getLeftVelIps() { return Double.isFinite(leftVelIps) ? leftVelIps : 0.0; }
    public double getRawHubYawRad() { return Double.isFinite(lastHubYaw) ? lastHubYaw : 0.0; }
    public double getPinpointRawHeadingRad() { return Maths.wrap(sensorYaw); }
    public double getHeadingDiscrepancyDeg() { return Math.toDegrees(headingDiscrepancyRad); }

    /** Computes current rotated small-ball launch point [forwardIn, leftIn] in field frame. */
    public double[] getSmallBallLaunchPointIn() {
        return RobotConfig.computeSmallBallLaunchPoint(getForwardIn(), getLeftIn(), getHeadingRad());
    }

    public boolean hubImuReady() {
        return RobotConfig.ENABLE_HUB_IMU_FUSION && hubImuAvailable && hubSynced && !hubImuMismatch;
    }

    public boolean isUsingHubImu() { return usingHubImu; }
    public boolean isHubImuVerified() { return hubImuVerified; }
    public boolean isHubImuMismatch() { return hubImuMismatch; }
    public int getBadReadCount() { return badReads; }
    public int getHubFallbackEvents() { return hubFallbackEvents; }
    public int getFirmwareVersion() { return firmwareVersion; }
    public String getStatus() { return status; }

    public String getFusionSummary() {
        if (device == null) {
            return hubImuAvailable ? "仅HubIMU(无Pinpoint)" : "双传感器不可用";
        }
        if (hubImu == null || !hubImuAvailable) {
            return "仅Pinpoint(" + (hubImuError.isEmpty() ? "无HubIMU" : hubImuError) + ")";
        }
        if (hubImuMismatch) {
            return "Pinpoint主用(Hub朝向不匹配)";
        }
        if (usingHubImu) {
            return String.format("HubIMU接管(累计%d次)", hubFallbackEvents);
        }
        if (!hubSynced) {
            return "Pinpoint(等待Hub同步)";
        }
        return String.format("Pinpoint+HubIMU融合%s(差%+.1f°)",
                hubImuVerified ? "·已校验" : "", getHeadingDiscrepancyDeg());
    }
}
