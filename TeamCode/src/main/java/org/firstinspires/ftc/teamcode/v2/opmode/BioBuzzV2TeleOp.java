package org.firstinspires.ftc.teamcode.v2.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore;
import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore.ChassisPidData;
import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore.FlywheelCalibrationData;
import org.firstinspires.ftc.teamcode.v2.config.RobotConfig;
import org.firstinspires.ftc.teamcode.v2.config.RobotStateStorage;
import org.firstinspires.ftc.teamcode.v2.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.v2.core.ControlLoop;
import org.firstinspires.ftc.teamcode.v2.core.Maths;
import org.firstinspires.ftc.teamcode.v2.handoff.AutoTeleOpHandoff;
import org.firstinspires.ftc.teamcode.v2.localization.HybridLocalizer;
import org.firstinspires.ftc.teamcode.v2.shooting.ChassisAimController;
import org.firstinspires.ftc.teamcode.v2.shooting.ShotModel;
import org.firstinspires.ftc.teamcode.v2.shooting.ShotModel.ShotSolution;
import org.firstinspires.ftc.teamcode.v2.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.v2.subsystems.ShooterMechanism;

import java.util.Locale;

/**
 * 787C V2 Headless TeleOp:
 * - Auto->TeleOp localization &amp; IMU handoff cloned from 000ZJM000/FTC27570-26-27HangZhou1.
 * - Fixed field-wide baseline shot parameters: 3600 RPM, small pitch 0.47, big pitch 0.15.
 * - Target auto-aim module shielded; Gamepad1 matches Teleop01 (no auto-aim, no RPM/pitch/PID trim).
 * - Gamepad2 RB snaps rear shooter due LEFT on left half (&lt; 72 in) or due RIGHT on right half (&gt;= 72 in);
 *   all other Gamepad2 bindings match Teleop01.
 * - Zero-crash robustness: catches runtime errors safely instead of crashing mid-match.
 */
@TeleOp(name = BioBuzzV2TeleOp.OPMODE_NAME, group = "787C V2")
public final class BioBuzzV2TeleOp extends LinearOpMode {
    public static final String OPMODE_NAME = "01 787C 无头手动";
    private static final String TAG = "BioBuzzV2TeleOp";
    private static final double TUNER_RPM_STEP = 5.0;
    private static final double TUNER_PITCH_STEP = 0.005;
    private static final double TUNER_KF_STEP = 0.00001;

    @Override
    public void runOpMode() throws InterruptedException {
        CalibrationStore store = new CalibrationStore(hardwareMap != null ? hardwareMap.appContext : null);
        store.applyOverridesToRobotConfig();

        BatteryVoltage battery = new BatteryVoltage(hardwareMap);
        DriveSubsystem drive = new DriveSubsystem(hardwareMap, battery);
        ShooterMechanism shooter = new ShooterMechanism(hardwareMap, battery);
        HybridLocalizer localizer = new HybridLocalizer(hardwareMap, battery);
        ChassisAimController snapController = new ChassisAimController();
        ShotModel shotModel = new ShotModel(store);

        ChassisPidData loadedAimPid = store.readChassisPid();
        snapController.loadFrom(loadedAimPid);
        FlywheelCalibrationData fwCal = store.readFlywheelCalibration();
        shooter.applyFlywheelConfig(fwCal);

        double baseTargetRpm = RobotConfig.FLYWHEEL_DEFAULT_RPM;
        double baseSmallPitch = RobotConfig.DEFAULT_SMALL_PITCH;
        double baseBigPitch = RobotConfig.DEFAULT_BIG_PITCH;

        shooter.setGatesOpen(false);
        shooter.setPitches(baseSmallPitch, baseBigPitch);

        boolean startedTeleOp = false;
        try (ControlLoop loop = new ControlLoop(hardwareMap)) {
            localizer.attachExisting();
            boolean poseInitialized = false;
            boolean lastInitB = (gamepad1 != null && gamepad1.b) || (gamepad2 != null && gamepad2.b);

            while (opModeInInit()) {
                double now = loop.beginFrame();
                battery.update(now);

                boolean initB = (gamepad1 != null && gamepad1.b) || (gamepad2 != null && gamepad2.b);
                if (initB && !lastInitB && RobotStateStorage.hasAutoPose()) {
                    RobotStateStorage.clearAutoPose();
                    AutoTeleOpHandoff.clear(store);
                    poseInitialized = localizer.anchorManualCorner();
                } else {
                    poseInitialized = AutoTeleOpHandoff.syncTeleOpPose(localizer, poseInitialized);
                }
                lastInitB = initB;

                telemetry.addLine("=== 787C 无头手动 (hangzhou1接续 / 屏蔽自瞄 / 全场3600+0.47+0.15) ===");
                telemetry.addData("电池电压", battery.measured()
                        ? String.format(Locale.US, "%.2f V (补偿×%.2f)", battery.volts(), battery.scaleFactor())
                        : "未测(按12V)");
                telemetry.addData("自动接续", AutoTeleOpHandoff.summary());
                telemetry.addData("定位状态", "%s | %s", localizer.getStatus(), localizer.getFusionSummary());
                telemetry.addData("当前位姿", "右 %.1f / 前 %.1f in | 车头 %+.1f°",
                        localizer.getRightIn(), localizer.getForwardIn(), Math.toDegrees(localizer.getHeadingRad()));
                telemetry.addData("固定参数", "%.0f RPM | 小%.2f 大%.2f | 副手RB半场分界%.0fin",
                        baseTargetRpm, baseSmallPitch, baseBigPitch, RobotConfig.HALF_FIELD_DIVIDER_RIGHT_IN);
                telemetry.addLine("提示：若无自动接续，放左后角车头朝前按 START；INIT中按B放弃接续");
                telemetry.update();
                sleep(25);
            }
            if (isStopRequested()) return;

            startedTeleOp = true;
            loop.beginFrame();
            if (!RobotStateStorage.hasAutoPose() && localizer.canAnchorPosition()) {
                localizer.anchorManualCorner();
                poseInitialized = true;
            } else {
                poseInitialized = AutoTeleOpHandoff.syncTeleOpPose(localizer, poseInitialized);
            }

            boolean useShotModel = false;
            boolean rightBlueGoal = AutoTeleOpHandoff.alliance() == AutoTeleOpHandoff.Alliance.BLUE;
            shooter.setGatesOpen(false);
            shooter.setPitches(baseSmallPitch, baseBigPitch);

            double driverYawZero = 0.0;
            double headingLockTarget = localizer.getHeadingRad();
            boolean headingLockActive = false;
            boolean gp2SnapActive = false;
            double gp2SnapTargetHeadingRad = headingLockTarget;

            FeedShootState feedShoot = new FeedShootState();
            double rpmTrim = 0.0;
            double smallPitchTrim = 0.0;
            double bigPitchTrim = 0.0;
            String saveNotice = "";

            Gamepad prevG1 = new Gamepad(), currG1 = new Gamepad();
            Gamepad prevG2 = new Gamepad(), currG2 = new Gamepad();
            prevG1.copy(gamepad1);
            prevG2.copy(gamepad2);

            double lastTime = Maths.time();
            double nextTelemetry = lastTime;

            while (opModeIsActive()) {
                try {
                    double now = loop.beginFrame();
                    double dt = Maths.clip(now - lastTime, 1e-4, 0.25);
                    lastTime = now;

                    currG1.copy(gamepad1);
                    currG2.copy(gamepad2);

                    battery.update(now);
                    poseInitialized = AutoTeleOpHandoff.syncTeleOpPose(localizer, poseInitialized);

                    double chassisHeading = localizer.getHeadingRad();
                    double yawRate = localizer.getYawRateRadPerSec();
                    double[] launchPt = localizer.getSmallBallLaunchPointIn();
                    double launchFwdIn = launchPt[0];
                    double launchLeftIn = launchPt[1];
                    double launchRightIn = -launchLeftIn;
                    double rightIn = localizer.getRightIn();

                    // Half tracking for optional shotModel toggle (GP2 X)
                    if (!rightBlueGoal) {
                        if (launchRightIn > RobotConfig.GOAL_SWITCH_TO_BLUE_RIGHT_IN) rightBlueGoal = true;
                    } else {
                        if (launchRightIn < RobotConfig.GOAL_SWITCH_TO_RED_RIGHT_IN) rightBlueGoal = false;
                    }

                    // 1. Gamepad1 actions (strictly Teleop01: NO auto-aim, NO RPM/pitch/PID tuning)
                    if (currG1.a && !prevG1.a && !currG1.start) {
                        shooter.toggleShovel();
                    }
                    if (currG1.start && !prevG1.start && !currG1.a && !currG1.b && !currG1.x && !currG1.y) {
                        if (localizer.anchorManualCorner()) {
                            poseInitialized = true;
                        }
                        driverYawZero = 0.0;
                        headingLockActive = false;
                        headingLockTarget = localizer.getHeadingRad();
                        gp2SnapActive = false;
                        snapController.reset();
                    }
                    if (currG1.y && !prevG1.y && !currG1.start) {
                        driverYawZero = chassisHeading;
                        headingLockActive = false;
                        headingLockTarget = chassisHeading;
                    }

                    // 2. Gamepad2 actions (Teleop01 bindings, with RB repurposed to half-field cardinal snap-aim)
                    boolean gp2LTReverse = currG2.left_trigger > RobotConfig.GP2_TRIGGER_THRESHOLD;
                    boolean gp2RTReverse = currG2.right_trigger > RobotConfig.GP2_TRIGGER_THRESHOLD;
                    if (currG2.x && !prevG2.x && !currG2.start) {
                        useShotModel = !useShotModel;
                    }
                    if (currG2.y && !prevG2.y && !currG2.start) {
                        localizer.rezeroHubImuKeepHeading();
                    }
                    if (currG2.back && !prevG2.back && !currG2.start) {
                        rpmTrim = 0.0;
                        smallPitchTrim = 0.0;
                        bigPitchTrim = 0.0;
                    }

                    if (!currG2.start) {
                        if (currG2.dpad_up && !prevG2.dpad_up) {
                            if (useShotModel) rpmTrim += TUNER_RPM_STEP;
                            else baseTargetRpm = Maths.clip(baseTargetRpm + TUNER_RPM_STEP, 0.0, 6000.0);
                        }
                        if (currG2.dpad_down && !prevG2.dpad_down) {
                            if (useShotModel) rpmTrim -= TUNER_RPM_STEP;
                            else baseTargetRpm = Maths.clip(baseTargetRpm - TUNER_RPM_STEP, 0.0, 6000.0);
                        }
                        if (currG2.dpad_left && !prevG2.dpad_left) {
                            if (useShotModel) smallPitchTrim -= TUNER_PITCH_STEP;
                            else baseSmallPitch = Maths.clip(baseSmallPitch - TUNER_PITCH_STEP, 0.0, 1.0);
                        }
                        if (currG2.dpad_right && !prevG2.dpad_right) {
                            if (useShotModel) smallPitchTrim += TUNER_PITCH_STEP;
                            else baseSmallPitch = Maths.clip(baseSmallPitch + TUNER_PITCH_STEP, 0.0, 1.0);
                        }
                        if (currG2.left_bumper && !prevG2.left_bumper) {
                            if (useShotModel) bigPitchTrim -= TUNER_PITCH_STEP;
                            else baseBigPitch = Maths.clip(baseBigPitch - TUNER_PITCH_STEP, 0.0, 1.0);
                        }
                        if (currG2.a && !prevG2.a) {
                            shooter.setPidF(shooter.getKp(), shooter.getKi(), shooter.getKd(), shooter.getKf() + TUNER_KF_STEP);
                        }
                        if (currG2.b && !prevG2.b) {
                            shooter.setPidF(shooter.getKp(), shooter.getKi(), shooter.getKd(), shooter.getKf() - TUNER_KF_STEP);
                        }
                    }

                    if (currG2.start && currG2.x && !(prevG2.start && prevG2.x)) {
                        FlywheelCalibrationData updatedFw = new FlywheelCalibrationData(
                                baseTargetRpm, shooter.getKp(), shooter.getKi(), shooter.getKd(), shooter.getKf(),
                                baseTargetRpm, baseTargetRpm, baseSmallPitch, baseSmallPitch, baseBigPitch, baseBigPitch,
                                fwCal.voltageModelCalibrated, fwCal.refRpm, fwCal.kSVolts, fwCal.kVVolts, fwCal.kQVolts, fwCal.rmsVoltsErr,
                                fwCal.pid12vCalibrated, fwCal.pid12vKp, fwCal.pid12vKi, fwCal.pid12vKd);
                        boolean fwOk = store.saveFlywheelCalibration(updatedFw);
                        if (fwOk) fwCal = updatedFw;
                        saveNotice = fwOk ? "已保存SD校准JSON" : "SD写入失败";
                    }

                    // 3. Field-wide shot parameters (default fixed 3600 RPM / small 0.47 / big 0.15)
                    double targetRpm = baseTargetRpm;
                    double smallPitch = baseSmallPitch;
                    double bigPitch = baseBigPitch;
                    ShotSolution solution = null;
                    if (useShotModel) {
                        FlywheelCalibrationData activeFallback = new FlywheelCalibrationData(
                                baseTargetRpm, shooter.getKp(), shooter.getKi(), shooter.getKd(), shooter.getKf(),
                                baseTargetRpm, baseTargetRpm, baseSmallPitch, baseSmallPitch, baseBigPitch, baseBigPitch,
                                fwCal.voltageModelCalibrated, fwCal.refRpm, fwCal.kSVolts, fwCal.kVVolts, fwCal.kQVolts, fwCal.rmsVoltsErr,
                                fwCal.pid12vCalibrated, fwCal.pid12vKp, fwCal.pid12vKi, fwCal.pid12vKd);
                        solution = shotModel.solveForLaunchPoint(launchFwdIn, launchLeftIn, rightBlueGoal, activeFallback);
                        if (solution.fromModel) {
                            targetRpm = Maths.clip(solution.targetRpm + rpmTrim, 0.0, 6000.0);
                            smallPitch = Maths.clip(solution.smallPitch + smallPitchTrim, RobotConfig.PITCH_MIN, RobotConfig.PITCH_MAX);
                            bigPitch = Maths.clip(solution.bigPitch + bigPitchTrim, RobotConfig.PITCH_MIN, RobotConfig.PITCH_MAX);
                        }
                    }

                    // 4. Headless drive + Deputy RB Left/Right cardinal snap + Heading Lock (auto-aim module shielded)
                    double fwd = Maths.deadzone(-currG1.left_stick_y, RobotConfig.STICK_DEADZONE);
                    double left = Maths.deadzone(-currG1.left_stick_x, RobotConfig.STICK_DEADZONE);
                    double manualTurnCcw = -Maths.deadzone(currG1.right_stick_x, RobotConfig.STICK_DEADZONE);

                    boolean headingUsable = localizer.isHeadingUsable();
                    boolean gp2SnapRequested = currG2.right_bumper && headingUsable && localizer.hasPositionAnchor();
                    double turnCcw = manualTurnCcw;

                    if (gp2SnapRequested) {
                        if (!gp2SnapActive) {
                            gp2SnapTargetHeadingRad = computeHalfFieldSnapChassisHeadingRad(rightIn);
                            snapController.reset();
                        }
                        gp2SnapActive = true;
                        headingLockActive = false;
                        turnCcw = snapController.updateTurn(
                                gp2SnapTargetHeadingRad, chassisHeading, yawRate, dt, battery);
                    } else {
                        if (gp2SnapActive) {
                            gp2SnapActive = false;
                            snapController.reset();
                            headingLockActive = false;
                            headingLockTarget = chassisHeading;
                        }
                        boolean turnInput = Math.abs(manualTurnCcw) > 0.0;
                        boolean moveInput = Math.abs(fwd) > 0.0 || Math.abs(left) > 0.0;
                        boolean spinning = Math.abs(yawRate) > RobotConfig.HEADING_YAW_RATE_THRESHOLD;

                        if (!headingUsable || turnInput || spinning) {
                            headingLockActive = false;
                            headingLockTarget = chassisHeading;
                        } else if (moveInput) {
                            headingLockActive = true;
                            double hErr = Maths.wrap(headingLockTarget - chassisHeading);
                            if (Math.abs(hErr) > Math.toRadians(RobotConfig.HEADING_LOCK_DEADBAND_DEG)) {
                                double nominalLock = Maths.clip(RobotConfig.HEADING_LOCK_KP * hErr,
                                        -RobotConfig.HEADING_LOCK_MAX_TURN, RobotConfig.HEADING_LOCK_MAX_TURN);
                                turnCcw = RobotConfig.ENABLE_CHASSIS_VOLTAGE_COMP
                                        ? battery.dutyFromNominal(nominalLock, RobotConfig.HEADING_LOCK_MAX_TURN)
                                        : nominalLock;
                            } else {
                                turnCcw = 0.0;
                            }
                        } else {
                            headingLockActive = false;
                        }
                    }

                    if (headingUsable) {
                        drive.driveFieldWithPivot(
                                fwd, left, turnCcw,
                                Maths.wrap(chassisHeading - driverYawZero),
                                0.0, 0.0,
                                1.0, RobotConfig.ENABLE_MANUAL_DRIVE_VOLTAGE_COMP && !gp2SnapActive);
                    } else {
                        drive.driveRobotWithPivot(
                                fwd, left, turnCcw,
                                0.0, 0.0,
                                1.0, RobotConfig.ENABLE_MANUAL_DRIVE_VOLTAGE_COMP);
                    }

                    // 5. Flywheel PD + 12 V compensation
                    shooter.updateFlywheel(targetRpm, dt);
                    shooter.setPitches(smallPitch, bigPitch);

                    // 6. Teleop01 Firing State Machine + Gates + Intake/Transfer (no aim gate)
                    double rt = currG1.right_trigger;
                    boolean rbHeld = currG1.right_bumper;
                    boolean lbHeld = currG1.left_bumper;
                    boolean ltTransferReverse = currG1.left_trigger > RobotConfig.TRIGGER_DEADZONE;

                    feedShoot.update(
                            rt, rbHeld, lbHeld, ltTransferReverse,
                            gp2LTReverse, gp2RTReverse,
                            shooter.isRpmReadyLatched(), dt);

                    shooter.setGatesOpen(feedShoot.gatesOpen);
                    shooter.setIntakeTransfer(feedShoot.intakePower, feedShoot.transferPower);

                    // 7. Telemetry
                    if (now >= nextTelemetry) {
                        nextTelemetry = now + 0.12;
                        telemetry.addData("电池", battery.measured()
                                ? String.format(Locale.US, "%.2fV (×%.2f)", battery.volts(), battery.scaleFactor())
                                : "12.0V默认");
                        telemetry.addData("半场/定向", "%s (右%.1f/%.0fin) | %s",
                                rightIn >= RobotConfig.HALF_FIELD_DIVIDER_RIGHT_IN ? "右半区(朝正右)" : "左半区(朝正左)",
                                rightIn, RobotConfig.HALF_FIELD_DIVIDER_RIGHT_IN,
                                gp2SnapActive ? String.format(Locale.US, "★副手RB正交瞄准中(差%+.1f°)★", snapController.getLastErrorDeg())
                                        : (headingLockActive ? "航向锁定中" : "手动驾驶(自瞄已屏蔽)"));
                        telemetry.addData("定位", "右%.1f 前%.1f in | 车头%+.1f° | %s",
                                rightIn, localizer.getForwardIn(), Math.toDegrees(chassisHeading), localizer.getFusionSummary());
                        telemetry.addData("飞轮 RPM", "%.0f / %.0f (%s | FF %.2fV 输出 %.2fV | %s)",
                                shooter.getFilteredRpm(), targetRpm,
                                shooter.isRpmReadyLatched() ? "达速" : "加速中",
                                shooter.getFeedforwardVolts(), shooter.getDeliveredVolts(),
                                shooter.getVoltageModelSummary());
                        telemetry.addData("发射/供弹", "%s | 稳定%.2f/%.2fs | Intake %.2f Transfer %.2f | 铲:%s",
                                feedShoot.firingActive ? (rbHeld ? "★RB强射中★" : "★RT发射中★") : "待命",
                                feedShoot.stableTimer, RobotConfig.ENTER_STABLE_TIME_SEC,
                                feedShoot.intakePower, feedShoot.transferPower, shooter.isShovelHigh() ? "升" : "降");
                        telemetry.addData("俯仰/系数", "小%.3f 大%.3f | kF=%.5f | 模式:%s",
                                smallPitch, bigPitch, shooter.getKf(),
                                (useShotModel && solution != null && solution.fromModel) ? "射表" : "全场固定");
                        if (!saveNotice.isEmpty()) telemetry.addData("SD保存", saveNotice);
                        telemetry.addLine("主手(Teleop01): LB吸 RB强射 LT退中转 RT射击 A铲 Start重锚 Y重置无头");
                        telemetry.addLine("副手: RB左/右正交瞄 上下RPM 左右小俯仰 LB降大俯仰 LT/RT反转 A/B调kF Y重零IMU Start+X存");
                        telemetry.update();
                    }

                    Gamepad s1 = prevG1; prevG1 = currG1; currG1 = s1;
                    Gamepad s2 = prevG2; prevG2 = currG2; currG2 = s2;
                } catch (RuntimeException loopFailure) {
                    RobotLog.ww(TAG, "Recovered from loop exception: %s", loopFailure.toString());
                    drive.stop();
                    shooter.setGatesOpen(false);
                    shooter.setIntakeTransfer(0.0, 0.0);
                    feedShoot.reset();
                }
            }
        } catch (RuntimeException fatalGuard) {
            RobotLog.ee(TAG, "TeleOp outer exception caught safely: %s", fatalGuard.toString());
        } finally {
            if (startedTeleOp) {
                RobotStateStorage.clearAutoPose();
                AutoTeleOpHandoff.clear(store);
            }
            ControlLoop.safeStop("drive", new Runnable() { @Override public void run() { drive.stop(); } });
            ControlLoop.safeStop("shooter", new Runnable() { @Override public void run() { shooter.stopAll(); } });
        }
    }

    /**
     * Facing from our driver toward opposite driver (+forward):
     * Boundary is rightIn == RobotConfig.HALF_FIELD_DIVIDER_RIGHT_IN (72.0 in = 3 tiles).
     * Left half (rightIn &lt; 72.0): aim rear shooter due LEFT (+90 deg) -&gt; chassis heading -90 deg.
     * Right half (rightIn &gt;= 72.0): aim rear shooter due RIGHT (-90 deg) -&gt; chassis heading +90 deg.
     */
    public static double computeHalfFieldSnapChassisHeadingRad(double rightIn) {
        boolean rightHalf = Double.isFinite(rightIn) && rightIn >= RobotConfig.HALF_FIELD_DIVIDER_RIGHT_IN;
        double desiredShotBearingRad = rightHalf ? (-Math.PI / 2.0) : (Math.PI / 2.0);
        return RobotConfig.headingFromShotBearing(desiredShotBearingRad);
    }

    /**
     * Pure-Java TeleOp feeding &amp; shooting state machine matching Teleop01 (no aim gate):
     * - RB + rpmReadyLatched fires immediately (bypassing ENTER_STABLE_TIME_SEC)
     * - RT &gt;= RT_FIRE_THRESHOLD (0.85) &amp;&amp; rpmReadyLatched enters firing after ENTER_STABLE_TIME_SEC (0.10 s)
     * - Holds firing while (RT &gt;= RT_RELEASE_THRESHOLD (0.50) || RB)
     * - Priority when not firing: LT transfer reverse (-0.35) &gt; LB intake+transfer (1.0/1.0) &gt; 0.0/0.0
     * - GP2 LT / RT independently override intake / transfer to -GP2_REVERSE_POWER (-0.80).
     */
    public static final class FeedShootState {
        public boolean firingActive = false;
        public double stableTimer = 0.0;
        public boolean gatesOpen = false;
        public double intakePower = 0.0;
        public double transferPower = 0.0;

        public void reset() {
            firingActive = false;
            stableTimer = 0.0;
            gatesOpen = false;
            intakePower = 0.0;
            transferPower = 0.0;
        }

        public void update(double rt, boolean rb, boolean lb, boolean ltReverse,
                           boolean gp2LtReverse, boolean gp2RtReverse,
                           boolean rpmReadyLatched, double dt) {
            double safeDt = Double.isFinite(dt) && dt > 0.0 ? dt : 0.0;
            boolean rtFireRequest = Double.isFinite(rt) && rt >= RobotConfig.RT_FIRE_THRESHOLD;
            boolean rtHeld = Double.isFinite(rt) && rt >= RobotConfig.RT_RELEASE_THRESHOLD;

            if (!firingActive) {
                boolean enterable = rtFireRequest && rpmReadyLatched;
                boolean rbForceFire = rb && rpmReadyLatched;
                if (enterable || rbForceFire) {
                    stableTimer += safeDt;
                    if (stableTimer >= RobotConfig.ENTER_STABLE_TIME_SEC || rbForceFire) {
                        firingActive = true;
                        stableTimer = 0.0;
                    }
                } else {
                    stableTimer = 0.0;
                }
            } else {
                if (!rtHeld && !rb) {
                    firingActive = false;
                    stableTimer = 0.0;
                }
            }

            gatesOpen = firingActive;

            double ip = 0.0;
            double tp = 0.0;
            if (firingActive) {
                ip = RobotConfig.INTAKE_POWER;
                tp = RobotConfig.TELEOP_TRANSFER_POWER;
            } else if (ltReverse) {
                ip = 0.0;
                tp = RobotConfig.TRANSFER_REVERSE_POWER;
            } else if (lb) {
                ip = RobotConfig.INTAKE_POWER;
                tp = RobotConfig.TELEOP_TRANSFER_POWER;
            }

            if (gp2LtReverse) ip = -RobotConfig.GP2_REVERSE_POWER;
            if (gp2RtReverse) tp = -RobotConfig.GP2_REVERSE_POWER;

            intakePower = ip;
            transferPower = tp;
        }
    }
}
