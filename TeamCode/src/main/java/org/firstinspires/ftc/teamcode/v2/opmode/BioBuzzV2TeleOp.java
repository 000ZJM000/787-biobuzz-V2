package org.firstinspires.ftc.teamcode.v2.opmode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore;
import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore.ChassisPidData;
import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore.FlywheelCalibrationData;
import org.firstinspires.ftc.teamcode.v2.config.RobotConfig;
import org.firstinspires.ftc.teamcode.v2.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.v2.core.ControlLoop;
import org.firstinspires.ftc.teamcode.v2.core.Maths;
import org.firstinspires.ftc.teamcode.v2.handoff.AutoTeleOpHandoff;
import org.firstinspires.ftc.teamcode.v2.handoff.AutoTeleOpHandoff.RestoreStatus;
import org.firstinspires.ftc.teamcode.v2.localization.HybridLocalizer;
import org.firstinspires.ftc.teamcode.v2.shooting.ChassisAimController;
import org.firstinspires.ftc.teamcode.v2.shooting.ShotModel;
import org.firstinspires.ftc.teamcode.v2.shooting.ShotModel.ShotSolution;
import org.firstinspires.ftc.teamcode.v2.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.v2.subsystems.ShooterMechanism;

import java.util.Locale;

/**
 * 787C V2 Headless TeleOp:
 * - Origin & headless frame: back-left corner when one driver faces the opposite driver (+forward).
 * - Hybrid Pinpoint + Control Hub IMU localization, with Auto->TeleOp handoff ready.
 * - Small-ball hit priority: aims from rotated small-ball launch point and pivots around it (ICR).
 * - Wide-angle lock + stability detection firing gate.
 * - 12 V battery voltage compensation for flywheel & chassis auto-aim.
 * - Gamepad1 right_bumper is INTAKE REVERSE (never shoots!).
 * - Zero-crash robustness: catches runtime errors safely instead of crashing mid-match.
 */
@TeleOp(name = "01 787C 无头手动", group = "787C V2")
public final class BioBuzzV2TeleOp extends LinearOpMode {
    private static final String TAG = "BioBuzzV2TeleOp";
    private static final double TUNER_RPM_STEP = 5.0;
    private static final double TUNER_PITCH_STEP = 0.005;
    private static final double TUNER_KF_STEP = 0.00001;
    private static final double AIM_KP_STEP = 0.05;
    private static final double AIM_KD_STEP = 0.005;

    @Override
    public void runOpMode() throws InterruptedException {
        CalibrationStore store = new CalibrationStore(hardwareMap != null ? hardwareMap.appContext : null);
        store.applyOverridesToRobotConfig();

        BatteryVoltage battery = new BatteryVoltage(hardwareMap);
        DriveSubsystem drive = new DriveSubsystem(hardwareMap, battery);
        ShooterMechanism shooter = new ShooterMechanism(hardwareMap, battery);
        HybridLocalizer localizer = new HybridLocalizer(hardwareMap, battery);
        ChassisAimController aimController = new ChassisAimController();
        ShotModel shotModel = new ShotModel(store);

        ChassisPidData loadedAimPid = store.readChassisPid();
        aimController.loadFrom(loadedAimPid);
        FlywheelCalibrationData fwCal = store.readFlywheelCalibration();
        shooter.applyFlywheelConfig(fwCal);

        double calRpmRed = fwCal.calRpmRed;
        double calRpmBlue = fwCal.calRpmBlue;
        double calSmallPitchRed = fwCal.calSmallPitchRed;
        double calSmallPitchBlue = fwCal.calSmallPitchBlue;
        double calBigPitchRed = fwCal.calBigPitchRed;
        double calBigPitchBlue = fwCal.calBigPitchBlue;
        double aimKp = loadedAimPid.kP;
        double aimKd = loadedAimPid.kD;

        boolean startedTeleOp = false;
        try (ControlLoop loop = new ControlLoop(hardwareMap)) {
            localizer.attachExisting();
            RestoreStatus restoreStatus = RestoreStatus.WAITING_SENSOR;
            boolean lastInitB = false;

            while (opModeInInit()) {
                double now = loop.beginFrame();
                battery.update(now);
                localizer.update();

                boolean initB = gamepad1.b || gamepad2.b;
                if (initB && !lastInitB && AutoTeleOpHandoff.hasValidHandoff(store)) {
                    AutoTeleOpHandoff.clear(store);
                    localizer.anchorManualCorner();
                }
                lastInitB = initB;

                if (restoreStatus == RestoreStatus.WAITING_SENSOR || !localizer.isAnchored()) {
                    restoreStatus = AutoTeleOpHandoff.restoreToLocalizer(localizer, store);
                }

                telemetry.addLine("=== 787C 无头手动 (小球优先 / 混合IMU / 压降补偿) ===");
                telemetry.addData("电池电压", battery.measured() ? String.format(Locale.US, "%.2f V (补偿×%.2f)", battery.volts(), battery.scaleFactor()) : "未测(按12V)");
                telemetry.addData("自动接续", "%s | %s", restoreStatus.name(), AutoTeleOpHandoff.summary());
                telemetry.addData("定位状态", "%s | %s", localizer.getStatus(), localizer.getFusionSummary());
                telemetry.addData("当前位姿", "右 %.1f / 前 %.1f in | 车头 %+.1f°",
                        localizer.getRightIn(), localizer.getForwardIn(), Math.toDegrees(localizer.getHeadingRad()));
                telemetry.addData("射表模型", shotModel.summary());
                telemetry.addData("底盘 Aim PID", "P=%.3f I=%.3f D=%.4f kS=%.3f (%s)",
                        aimController.getKp(), aimController.getKi(), aimController.getKd(), aimController.getKs(), loadedAimPid.source);
                telemetry.addData("SD 校准目录", store.directoryPath());
                telemetry.addLine("提示：若无自动接续，请放左后角车头朝前按 START；INIT中按B放弃自动接续");
                telemetry.update();
                sleep(25);
            }
            if (isStopRequested()) return;

            startedTeleOp = true;
            loop.beginFrame();
            localizer.update();
            if (!localizer.isAnchored() && localizer.isReadyForAnchor()) {
                RestoreStatus rs = AutoTeleOpHandoff.restoreToLocalizer(localizer, store);
                if (rs == RestoreStatus.WAITING_SENSOR) localizer.anchorManualCorner();
            }

            boolean autoAimEnabled = true;
            boolean useShotModel = shotModel.hasModel();
            boolean rightBlueGoal = AutoTeleOpHandoff.alliance() == AutoTeleOpHandoff.Alliance.BLUE;
            double driverYawZero = 0.0;
            double headingLockTarget = localizer.getHeadingRad();
            boolean headingLockActive = false;
            boolean firingActive = false;
            double fireStableTimer = 0.0;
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
                    localizer.update();

                    double chassisHeading = localizer.getHeadingRad();
                    double yawRate = localizer.getYawRateRadPerSec();
                    double[] launchPt = localizer.getSmallBallLaunchPointIn();
                    double launchFwdIn = launchPt[0];
                    double launchLeftIn = launchPt[1];
                    double launchRightIn = -launchLeftIn;

                    // 1. Target goal selection with hysteresis
                    if (!rightBlueGoal) {
                        if (launchRightIn > RobotConfig.GOAL_SWITCH_TO_BLUE_RIGHT_IN) rightBlueGoal = true;
                    } else {
                        if (launchRightIn < RobotConfig.GOAL_SWITCH_TO_RED_RIGHT_IN) rightBlueGoal = false;
                    }

                    // 2. Gamepad1 actions & live Aim PID tuning
                    if (currG1.x && !prevG1.x && !currG1.start) {
                        autoAimEnabled = !autoAimEnabled;
                        aimController.reset();
                    }
                    if (currG1.a && !prevG1.a && !currG1.start) {
                        shooter.toggleShovel();
                    }
                    if ((currG1.start && !prevG1.start && !currG1.a && !currG1.b && !currG1.x && !currG1.y)
                            || (currG1.y && !prevG1.y && !currG1.start)) {
                        localizer.anchorManualCorner();
                        driverYawZero = 0.0;
                        headingLockActive = false;
                        headingLockTarget = localizer.getHeadingRad();
                        aimController.reset();
                    }
                    if ((currG1.options && !prevG1.options) || (currG1.back && !prevG1.back && !currG1.start)) {
                        driverYawZero = chassisHeading;
                        headingLockActive = false;
                        headingLockTarget = chassisHeading;
                    }

                    boolean aimPidEdited = false;
                    if (!currG1.start) {
                        if (currG1.dpad_up && !prevG1.dpad_up) { aimKp = Maths.clip(aimKp + AIM_KP_STEP, 0.0, 5.0); aimPidEdited = true; }
                        if (currG1.dpad_down && !prevG1.dpad_down) { aimKp = Maths.clip(aimKp - AIM_KP_STEP, 0.0, 5.0); aimPidEdited = true; }
                        if (currG1.dpad_right && !prevG1.dpad_right) { aimKd = Maths.clip(aimKd + AIM_KD_STEP, 0.0, 1.0); aimPidEdited = true; }
                        if (currG1.dpad_left && !prevG1.dpad_left) { aimKd = Maths.clip(aimKd - AIM_KD_STEP, 0.0, 1.0); aimPidEdited = true; }
                    }
                    if (aimPidEdited) {
                        aimController.setGains(aimKp, loadedAimPid.kI, aimKd, loadedAimPid.kS, loadedAimPid.maxTurn);
                    }

                    // 3. Gamepad2 tuning & SD save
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
                            else if (!rightBlueGoal) calRpmRed = Maths.clip(calRpmRed + TUNER_RPM_STEP, 0.0, 6000.0);
                            else calRpmBlue = Maths.clip(calRpmBlue + TUNER_RPM_STEP, 0.0, 6000.0);
                        }
                        if (currG2.dpad_down && !prevG2.dpad_down) {
                            if (useShotModel) rpmTrim -= TUNER_RPM_STEP;
                            else if (!rightBlueGoal) calRpmRed = Maths.clip(calRpmRed - TUNER_RPM_STEP, 0.0, 6000.0);
                            else calRpmBlue = Maths.clip(calRpmBlue - TUNER_RPM_STEP, 0.0, 6000.0);
                        }
                        if (currG2.dpad_left && !prevG2.dpad_left) {
                            if (useShotModel) smallPitchTrim -= TUNER_PITCH_STEP;
                            else if (!rightBlueGoal) calSmallPitchRed = Maths.clip(calSmallPitchRed - TUNER_PITCH_STEP, 0.0, 1.0);
                            else calSmallPitchBlue = Maths.clip(calSmallPitchBlue - TUNER_PITCH_STEP, 0.0, 1.0);
                        }
                        if (currG2.dpad_right && !prevG2.dpad_right) {
                            if (useShotModel) smallPitchTrim += TUNER_PITCH_STEP;
                            else if (!rightBlueGoal) calSmallPitchRed = Maths.clip(calSmallPitchRed + TUNER_PITCH_STEP, 0.0, 1.0);
                            else calSmallPitchBlue = Maths.clip(calSmallPitchBlue + TUNER_PITCH_STEP, 0.0, 1.0);
                        }
                        if (currG2.left_bumper && !prevG2.left_bumper) {
                            if (useShotModel) bigPitchTrim -= TUNER_PITCH_STEP;
                            else if (!rightBlueGoal) calBigPitchRed = Maths.clip(calBigPitchRed - TUNER_PITCH_STEP, 0.0, 1.0);
                            else calBigPitchBlue = Maths.clip(calBigPitchBlue - TUNER_PITCH_STEP, 0.0, 1.0);
                        }
                        if (currG2.right_bumper && !prevG2.right_bumper) {
                            if (useShotModel) bigPitchTrim += TUNER_PITCH_STEP;
                            else if (!rightBlueGoal) calBigPitchRed = Maths.clip(calBigPitchRed + TUNER_PITCH_STEP, 0.0, 1.0);
                            else calBigPitchBlue = Maths.clip(calBigPitchBlue + TUNER_PITCH_STEP, 0.0, 1.0);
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
                                fwCal.defaultRpm, shooter.getKp(), shooter.getKi(), shooter.getKd(), shooter.getKf(),
                                calRpmRed, calRpmBlue, calSmallPitchRed, calSmallPitchBlue, calBigPitchRed, calBigPitchBlue,
                                fwCal.voltageModelCalibrated, fwCal.refRpm, fwCal.kSVolts, fwCal.kVVolts, fwCal.kQVolts, fwCal.rmsVoltsErr,
                                fwCal.pid12vCalibrated, fwCal.pid12vKp, fwCal.pid12vKi, fwCal.pid12vKd);
                        boolean fwOk = store.saveFlywheelCalibration(updatedFw);
                        if (fwOk) fwCal = updatedFw;
                        boolean pidOk = store.saveChassisPid(new ChassisPidData(
                                aimKp, loadedAimPid.kI, aimKd, loadedAimPid.kS, loadedAimPid.maxTurn,
                                BatteryVoltage.NOMINAL_VOLTS, loadedAimPid.steadyErrorDeg, "teleop_tuned"));
                        saveNotice = (fwOk && pidOk) ? "已保存SD校准JSON" : "SD写入失败";
                    }

                    // 4. Solve shot parameters from ShotModel or Red/Blue calibrated constants
                    FlywheelCalibrationData activeFallback = new FlywheelCalibrationData(
                            fwCal.defaultRpm, shooter.getKp(), shooter.getKi(), shooter.getKd(), shooter.getKf(),
                            calRpmRed, calRpmBlue, calSmallPitchRed, calSmallPitchBlue, calBigPitchRed, calBigPitchBlue,
                            fwCal.voltageModelCalibrated, fwCal.refRpm, fwCal.kSVolts, fwCal.kVVolts, fwCal.kQVolts, fwCal.rmsVoltsErr,
                            fwCal.pid12vCalibrated, fwCal.pid12vKp, fwCal.pid12vKi, fwCal.pid12vKd);

                    ShotSolution solution = shotModel.solveForLaunchPoint(launchFwdIn, launchLeftIn, rightBlueGoal, activeFallback);
                    double targetRpm;
                    double smallPitch;
                    double bigPitch;
                    if (useShotModel && solution.fromModel) {
                        targetRpm = Maths.clip(solution.targetRpm + rpmTrim, 0.0, 6000.0);
                        smallPitch = Maths.clip(solution.smallPitch + smallPitchTrim, RobotConfig.PITCH_MIN, RobotConfig.PITCH_MAX);
                        bigPitch = Maths.clip(solution.bigPitch + bigPitchTrim, RobotConfig.PITCH_MIN, RobotConfig.PITCH_MAX);
                    } else {
                        targetRpm = rightBlueGoal ? calRpmBlue : calRpmRed;
                        smallPitch = rightBlueGoal ? calSmallPitchBlue : calSmallPitchRed;
                        bigPitch = rightBlueGoal ? calBigPitchBlue : calBigPitchRed;
                    }

                    // 5. Headless chassis drive + small-ball-pivot Auto-Aim + Heading Lock
                    double fwd = Maths.deadzone(-currG1.left_stick_y, RobotConfig.STICK_DEADZONE);
                    double left = Maths.deadzone(-currG1.left_stick_x, RobotConfig.STICK_DEADZONE);
                    double manualTurnCcw = -Maths.deadzone(currG1.right_stick_x, RobotConfig.STICK_DEADZONE);

                    boolean rtAiming = currG1.right_trigger > RobotConfig.RT_AIM_THRESHOLD;
                    boolean aimActive = autoAimEnabled && rtAiming && localizer.isPoseValidForAim();
                    boolean headingUsable = localizer.isHeadingUsable();

                    double turnCcw = manualTurnCcw;
                    double pivotFwdIn = 0.0;
                    double pivotLeftIn = 0.0;

                    if (aimActive) {
                        headingLockActive = false;
                        turnCcw = aimController.updateTurn(
                                solution.targetChassisHeadingRad, chassisHeading, yawRate, dt, battery);
                        // Rotate around small-ball launch center for small-ball hit priority
                        pivotFwdIn = RobotConfig.smallBallLaunchForwardIn();
                        pivotLeftIn = RobotConfig.smallBallLaunchLeftIn();
                    } else {
                        aimController.reset();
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
                                pivotFwdIn, pivotLeftIn,
                                1.0, RobotConfig.ENABLE_MANUAL_DRIVE_VOLTAGE_COMP && !aimActive);
                    } else {
                        drive.driveRobotWithPivot(
                                fwd, left, turnCcw, pivotFwdIn, pivotLeftIn,
                                1.0, RobotConfig.ENABLE_MANUAL_DRIVE_VOLTAGE_COMP);
                    }

                    // 6. Flywheel PD + 12 V compensation
                    shooter.updateFlywheel(targetRpm, dt);
                    shooter.setPitches(smallPitch, bigPitch);

                    // 7. Firing State Machine (Wide-Angle Lock + Stability Detection, NO RB shooting!)
                    boolean rbIntakeReverse = currG1.right_bumper;
                    double rt = currG1.right_trigger;
                    boolean rtFireRequest = rt >= RobotConfig.RT_FIRE_THRESHOLD && !rbIntakeReverse;
                    boolean rtHeld = rt >= RobotConfig.RT_RELEASE_THRESHOLD && !rbIntakeReverse;

                    boolean aimGateOk = !aimActive || aimController.isAimReadyToFire();

                    if (!firingActive) {
                        boolean enterable = rtFireRequest && shooter.isRpmReadyLatched() && aimGateOk;
                        if (enterable) {
                            fireStableTimer += dt;
                            if (fireStableTimer >= RobotConfig.ENTER_STABLE_TIME_SEC) {
                                firingActive = true;
                                fireStableTimer = 0.0;
                            }
                        } else {
                            fireStableTimer = 0.0;
                        }
                    } else {
                        if (!rtHeld || (aimActive && aimController.isOutsideAbortAngle())) {
                            firingActive = false;
                            fireStableTimer = 0.0;
                        }
                    }

                    // 8. Gates + Intake/Transfer (RB = Intake Reverse!)
                    shooter.setGatesOpen(firingActive);

                    boolean lbHeld = currG1.left_bumper;
                    boolean ltTransferReverse = currG1.left_trigger > RobotConfig.TRIGGER_DEADZONE;

                    double intakePower = 0.0;
                    double transferPower = 0.0;
                    if (rbIntakeReverse) {
                        intakePower = RobotConfig.INTAKE_REVERSE_POWER;
                        transferPower = 0.0;
                    } else if (firingActive) {
                        intakePower = RobotConfig.INTAKE_POWER;
                        transferPower = RobotConfig.TRANSFER_POWER;
                    } else if (ltTransferReverse) {
                        intakePower = 0.0;
                        transferPower = RobotConfig.TRANSFER_REVERSE_POWER;
                    } else if (lbHeld) {
                        intakePower = RobotConfig.INTAKE_POWER;
                        transferPower = RobotConfig.TRANSFER_POWER;
                    }

                    if (gp2LTReverse) intakePower = -RobotConfig.GP2_REVERSE_POWER;
                    if (gp2RTReverse) transferPower = -RobotConfig.GP2_REVERSE_POWER;

                    shooter.setIntakeTransfer(intakePower, transferPower);

                    // 9. Telemetry
                    if (now >= nextTelemetry) {
                        nextTelemetry = now + 0.12;
                        telemetry.addData("电池", battery.measured()
                                ? String.format(Locale.US, "%.2fV (×%.2f)", battery.volts(), battery.scaleFactor())
                                : "12.0V默认");
                        telemetry.addData("目标篮筐", "%s (%.1fin) | %s",
                                rightBlueGoal ? "蓝右(96in)" : "红左(48in)",
                                solution.distanceIn,
                                useShotModel && solution.fromModel ? solution.description : "固定红蓝参数(GP2 X切换)");
                        telemetry.addData("定位", "麦轮(%.1f,%.1f) 小球发射点(%.1f,%.1f) 车头%+.1f°",
                                localizer.getRightIn(), localizer.getForwardIn(),
                                launchRightIn, launchFwdIn, Math.toDegrees(chassisHeading));
                        telemetry.addData("融合状态", "%s | %s", localizer.getStatus(), localizer.getFusionSummary());
                        telemetry.addData("自瞄/锁止", aimActive
                                ? String.format(Locale.US, "开(绕小球点) %s | 稳%.2fs",
                                        aimController.waitingReason(), aimController.getStillSeconds())
                                : (autoAimEnabled ? (headingLockActive ? "航向锁定中" : "手动驾驶") : "自瞄已关(X开启)"));
                        telemetry.addData("飞轮 RPM", "%.0f / %.0f (%s | FF %.2fV 输出 %.2fV | %s)",
                                shooter.getFilteredRpm(), targetRpm,
                                shooter.isRpmReadyLatched() ? "达速" : "加速中",
                                shooter.getFeedforwardVolts(), shooter.getDeliveredVolts(),
                                shooter.getVoltageModelSummary());
                        telemetry.addData("发射/供弹", "%s | Intake %.2f Transfer %.2f | 铲:%s",
                                rbIntakeReverse ? "RB吸球反转!" : firingActive ? "★发射中★" : "待命",
                                intakePower, transferPower, shooter.isShovelHigh() ? "升" : "降");
                        telemetry.addData("俯仰/系数", "小%.3f 大%.3f | Aim P=%.2f D=%.4f | kF=%.5f",
                                smallPitch, bigPitch, aimKp, aimKd, shooter.getKf());
                        if (!saveNotice.isEmpty()) telemetry.addData("SD保存", saveNotice);
                        telemetry.addLine("G1: LB吸 RB反转吸 LT退中转 RT瞄射 X切自瞄 A铲 Y重锚 Options归前");
                        telemetry.addLine("G2: 上下RPM 左右小俯仰 LB/RB大俯仰 A/B调kF X切模型 Y重零IMU Start+X存SD");
                        telemetry.update();
                    }

                    Gamepad s1 = prevG1; prevG1 = currG1; currG1 = s1;
                    Gamepad s2 = prevG2; prevG2 = currG2; currG2 = s2;
                } catch (RuntimeException loopFailure) {
                    RobotLog.ww(TAG, "Recovered from loop exception: %s", loopFailure.toString());
                    drive.stop();
                    shooter.setGatesOpen(false);
                    shooter.setIntakeTransfer(0.0, 0.0);
                    firingActive = false;
                }
            }
        } catch (RuntimeException fatalGuard) {
            RobotLog.ee(TAG, "TeleOp outer exception caught safely: %s", fatalGuard.toString());
        } finally {
            if (startedTeleOp) {
                AutoTeleOpHandoff.clear(store);
            }
            ControlLoop.safeStop("drive", new Runnable() { @Override public void run() { drive.stop(); } });
            ControlLoop.safeStop("shooter", new Runnable() { @Override public void run() { shooter.stopAll(); } });
        }
    }
}
