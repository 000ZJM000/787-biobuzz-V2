package org.firstinspires.ftc.teamcode.v2.opmode;

import android.content.SharedPreferences;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore;
import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore.FlywheelCalibrationData;
import org.firstinspires.ftc.teamcode.v2.config.RobotConfig;
import org.firstinspires.ftc.teamcode.v2.config.RobotStateStorage;
import org.firstinspires.ftc.teamcode.v2.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.v2.core.ControlLoop;
import org.firstinspires.ftc.teamcode.v2.handoff.AutoTeleOpHandoff;
import org.firstinspires.ftc.teamcode.v2.handoff.AutoTeleOpHandoff.Alliance;
import org.firstinspires.ftc.teamcode.v2.localization.HybridLocalizer;
import org.firstinspires.ftc.teamcode.v2.shooting.ChassisAimController;
import org.firstinspires.ftc.teamcode.v2.shooting.ShotModel;
import org.firstinspires.ftc.teamcode.v2.shooting.ShotModel.ShotSolution;
import org.firstinspires.ftc.teamcode.v2.shooting.Teleop01ShooterLogic;
import org.firstinspires.ftc.teamcode.v2.subsystems.DriveSubsystem;

import java.util.Locale;

/**
 * Standalone TeleOp preserved from Teleop01 ("Aim + Driver + Tuner") and adapted for V2's
 * HybridLocalizer (Pinpoint + Control Hub IMU fusion/fallback), Auto->TeleOp IMU handoff,
 * right-handed V2 field coordinates, and zero-crash tryGet hardware safety.
 */
@TeleOp(name = "Aim + Driver + Tuner", group = "Competition")
public class Teleop01 extends OpMode {
    private static final String TAG = "BioBuzzV2Teleop01";

    /* ==================== 硬件 ==================== */
    private DcMotorEx frontLeft, backLeft, frontRight, backRight;
    private DcMotorEx shooter0, shooter1;
    private DcMotorEx intakeMotor, transferMotor;
    private Servo smallGateServo, bigGateServo;
    private Servo smallPitchServo1, smallPitchServo2, bigPitchServo;
    private Servo shovelRight, shovelLeft;

    /* ==================== 通用参数 ==================== */
    private static final double STICK_DEADZONE   = 0.05;
    private static final double TRIGGER_DEADZONE = 0.01;
    private static final double TICKS_PER_REV = 28.0;

    private double kP = 0.00199, kD = 0.00024, kF = 0.00020;
    private static final double MIN_POWER = -0.1, MAX_POWER = 1.0;

    /* ==================== 闸门 / 俯仰 ==================== */
    private static final double GATE_SMALL_CLOSED = 0.00;
    private static final double GATE_SMALL_OPEN   = 0.19;
    private static final double GATE_BIG_CLOSED   = 0.09;
    private static final double GATE_BIG_OPEN     = 0.00;
    private static final double PITCH_MIN = 0.0, PITCH_MAX = 1.0;
    private static final boolean PITCH_MIRROR = true;

    /* ==================== 航向锁定 ==================== */
    private static final double HEADING_LOCK_KP            = 1.5;
    private static final double HEADING_LOCK_MAX_TURN      = 0.35;
    private static final double HEADING_LOCK_DEADBAND      = Math.toRadians(1.0);
    private static final double HEADING_YAW_RATE_THRESHOLD = 0.30;
    private double  headingLockTarget = 0.0;
    private boolean headingLockActive = false;

    /* ==================== 扳机阈值（RT 两段式） ==================== */
    private static final double RT_AIM_THRESHOLD     = 0.50;
    private static final double RT_RELEASE_THRESHOLD = 0.50;
    private static final double RT_FIRE_THRESHOLD    = 0.85;

    /* ==================== 瞄准点 (forwardIn, rightIn) ==================== */
    private static final double[][] AIM_POINTS = {
            {RobotConfig.RED_GOAL_FORWARD_IN, RobotConfig.RED_GOAL_RIGHT_IN},
            {RobotConfig.BLUE_GOAL_FORWARD_IN, RobotConfig.BLUE_GOAL_RIGHT_IN}
    };

    /* ==================== 自瞄 PID ==================== */
    private double AIM_KP = 1.56;
    private double AIM_KD = 0.0965;

    private static final double AIM_KI = 0.0;
    private static final double AIM_MAX_TURN      = 0.8;
    private static final double AIM_TOLERANCE_RAD = Math.toRadians(2.0);
    private static final double AIM_I_MAX   = 1.0;
    private static final double AIM_I_ZONE  = Math.toRadians(30.0);
    private static final double AIM_D_FILTER = 0.7;

    /* ==================== 发射参数 ==================== */
    private static final double RPM_ENTER_ERR      = 150.0;
    private static final double RPM_EXIT_ERR       = 200.0;
    private static final double ENTER_STABLE_TIME  = 0.10;

    private static final double TRANSFER_REVERSE_POWER = -0.35;

    /* ==================== gamepad2 扳机反转 ==================== */
    private static final double GP2_REVERSE_POWER     = 0.8;
    private static final double GP2_TRIGGER_THRESHOLD = 0.5;

    /* ==================== V2 混合定位 & 自动接续 ==================== */
    private CalibrationStore store;
    private BatteryVoltage battery;
    private HybridLocalizer localizer;
    private ControlLoop controlLoop;
    private boolean poseInitialized = false;
    private boolean startedTeleOp = false;
    private boolean prevInitB = false;
    private double  driverHeadingOffset = 0.0;

    // gamepad1
    private boolean prevStart, prevY1, prevA1;
    private boolean prevUp1, prevDown1, prevLeft1, prevRight1;

    // gamepad2
    private boolean prevA2, prevB2, prevY2;
    private boolean prevUp2, prevDown2, prevLeft2, prevRight2;
    private boolean prevLB2, prevRB2;

    private boolean gp2LTReverseActive = false;
    private boolean gp2RTReverseActive = false;

    private static final double TUNER_RPM_STEP         = 5.0;
    private static final double TUNER_SMALL_PITCH_STEP = 0.005;
    private static final double TUNER_BIG_PITCH_STEP   = 0.005;

    private static final double TUNER_SHOOTER_PD_STEP = 0.00001;
    private static final double SHOOTER_KP_MIN = 0.0, SHOOTER_KP_MAX = 0.005;
    private static final double SHOOTER_KD_MIN = 0.0, SHOOTER_KD_MAX = 0.005;
    private static final double SHOOTER_KF_MIN = 0.0, SHOOTER_KF_MAX = 0.005;

    /* ==================== 校准数据 ==================== */
    private double calRpmRed        = 3600.0, calRpmBlue        = 3600.0;
    private double calSmallPitchRed = 0.47,   calSmallPitchBlue = 0.47;
    private double calBigPitchRed   = 0.15,   calBigPitchBlue   = 0.15;

    private static final String PREFS_NAME = "BiobuzzeHiveCalibration";
    private static final String K_RPM_RED   = "rpm_red";
    private static final String K_RPM_BLUE  = "rpm_blue";
    private static final String K_PS_RED    = "small_pitch_red";
    private static final String K_PS_BLUE   = "small_pitch_blue";
    private static final String K_PB_RED    = "big_pitch_red";
    private static final String K_PB_BLUE   = "big_pitch_blue";

    /* ==================== 状态 ==================== */
    private double targetRPM = 3600.0, filteredRPM = 0.0;
    private double lastShooterError = 0.0, lastTime = 0.0;
    private double smallPitchPos = 0.47, bigPitchPos = 0.15;

    private double aimIntegral = 0.0, aimPrevError = 0.0, aimDFiltered = 0.0;
    private boolean aimPrevValid = false;
    private double lastAimErrorRad = 0.0;

    private boolean rpmReadyLatched = false;
    private boolean firingActive    = false;
    private double  stableTimer     = 0.0;
    private boolean shovelHigh      = true;

    private double currentTargetX = 0.0, currentTargetY = 0.0;
    private int currentTargetIdx = 0;

    /* ==================== V2 独立自瞄模块 (LT 自瞄，与 RT 射击完全解耦) ==================== */
    private static final double LT_AIM_THRESHOLD = Teleop01ShooterLogic.LT_AIM_THRESHOLD;
    private ChassisAimController v2AimController;
    private ShotModel shotModel;
    private boolean v2RightBlueGoal = false;
    private ShotSolution lastV2Solution = null;

    /* ==================== 静态几何辅助 (便于离线单元测试) ==================== */

    /** Computes CCW world aim bearing in radians from V2 (forwardIn, rightIn) to target (forwardIn, rightIn). */
    public static double computeAimBearingRad(double robotFwdIn, double robotRightIn,
                                              double targetFwdIn, double targetRightIn) {
        double dxFwd = targetFwdIn - robotFwdIn;
        double dyLeft = robotRightIn - targetRightIn;
        if (Math.abs(dxFwd) < 1e-6 && Math.abs(dyLeft) < 1e-6) return 0.0;
        return Math.atan2(dyLeft, dxFwd);
    }

    /** Transforms field-centric (drive=+fwd, strafe=+right) command by CCW driveHeadingRad into [driveRobot, strafeRobot]. */
    public static double[] computeFieldCentricRobotDrive(double drive, double strafe, double driveHeadingRad) {
        double cos = Math.cos(driveHeadingRad);
        double sin = Math.sin(driveHeadingRad);
        double strafeRobot = strafe * cos + drive * sin;
        double driveRobot = -strafe * sin + drive * cos;
        return new double[]{driveRobot, strafeRobot};
    }

    /* ==================== init ==================== */
    @Override
    public void init() {
        store = new CalibrationStore(hardwareMap != null ? hardwareMap.appContext : null);
        store.applyOverridesToRobotConfig();

        frontLeft  = initMotor(RobotConfig.DRIVE_FL, RobotConfig.DRIVE_DIRECTIONS[0], DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft   = initMotor(RobotConfig.DRIVE_BL, RobotConfig.DRIVE_DIRECTIONS[1], DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight = initMotor(RobotConfig.DRIVE_FR, RobotConfig.DRIVE_DIRECTIONS[2], DcMotor.ZeroPowerBehavior.BRAKE);
        backRight  = initMotor(RobotConfig.DRIVE_BR, RobotConfig.DRIVE_DIRECTIONS[3], DcMotor.ZeroPowerBehavior.BRAKE);

        shooter0 = initMotor(RobotConfig.SHOOTER_ENCODER, RobotConfig.SHOOTER_ENCODER_DIR, DcMotor.ZeroPowerBehavior.FLOAT);
        shooter1 = initMotor(RobotConfig.SHOOTER_FOLLOWER, RobotConfig.SHOOTER_FOLLOWER_DIR, DcMotor.ZeroPowerBehavior.FLOAT);

        intakeMotor   = initMotor(RobotConfig.INTAKE_MOTOR, RobotConfig.INTAKE_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        transferMotor = initMotor(RobotConfig.TRANSFER_MOTOR, RobotConfig.TRANSFER_DIR, DcMotor.ZeroPowerBehavior.BRAKE);

        smallGateServo = tryGetServo(RobotConfig.SMALL_GATE_SERVO);
        bigGateServo   = tryGetServo(RobotConfig.BIG_GATE_SERVO);
        setServoPos(smallGateServo, GATE_SMALL_CLOSED);
        setServoPos(bigGateServo, GATE_BIG_CLOSED);

        smallPitchServo1 = tryGetServo(RobotConfig.SMALL_PITCH_SERVO_1);
        smallPitchServo2 = tryGetServo(RobotConfig.SMALL_PITCH_SERVO_2);
        bigPitchServo    = tryGetServo(RobotConfig.BIG_PITCH_SERVO);
        shovelRight      = tryGetServo(RobotConfig.SHOVEL_RIGHT_SERVO);
        shovelLeft       = tryGetServo(RobotConfig.SHOVEL_LEFT_SERVO);

        battery = new BatteryVoltage(hardwareMap);
        localizer = new HybridLocalizer(hardwareMap, battery);
        controlLoop = new ControlLoop(hardwareMap);
        localizer.attachExisting();

        v2AimController = new ChassisAimController();
        v2AimController.loadFrom(store.readChassisPid());
        shotModel = new ShotModel(store);

        poseInitialized = false;
        startedTeleOp = false;
        driverHeadingOffset = 0.0;
        prevInitB = (gamepad1 != null && gamepad1.b) || (gamepad2 != null && gamepad2.b);

        loadCalibration();
        applyPitch(smallPitchPos, bigPitchPos);
        applyShovel(shovelHigh);

        telemetry.addLine("等待 Auto->TeleOp 接续 / Pinpoint 就绪后按 START");
        telemetry.update();
    }

    private void loadCalibration() {
        if (hardwareMap == null || hardwareMap.appContext == null) return;
        SharedPreferences p = hardwareMap.appContext.getSharedPreferences(PREFS_NAME, 0);
        calRpmRed        = p.getFloat(K_RPM_RED,  (float) calRpmRed);
        calRpmBlue       = p.getFloat(K_RPM_BLUE, (float) calRpmBlue);
        calSmallPitchRed = p.getFloat(K_PS_RED,   (float) calSmallPitchRed);
        calSmallPitchBlue= p.getFloat(K_PS_BLUE,  (float) calSmallPitchBlue);
        calBigPitchRed   = p.getFloat(K_PB_RED,   (float) calBigPitchRed);
        calBigPitchBlue  = p.getFloat(K_PB_BLUE,  (float) calBigPitchBlue);
    }

    @Override
    public void init_loop() {
        double now = controlLoop != null ? controlLoop.beginFrame() : 0.0;
        if (battery != null) battery.update(now);

        boolean initB = (gamepad1 != null && gamepad1.b) || (gamepad2 != null && gamepad2.b);
        if (initB && !prevInitB && RobotStateStorage.hasAutoPose()) {
            RobotStateStorage.clearAutoPose();
            AutoTeleOpHandoff.clear(store);
            poseInitialized = localizer.anchorManualCorner();
        } else {
            poseInitialized = AutoTeleOpHandoff.syncTeleOpPose(localizer, poseInitialized);
        }
        prevInitB = initB;

        telemetry.addLine("=== Teleop01: Aim + Driver + Tuner (V2 IMU融合/接续) ===");
        telemetry.addData("Auto->TeleOp接续", AutoTeleOpHandoff.summary());
        telemetry.addData("Pinpoint / IMU", "%s | %s",
                localizer.getStatus(), localizer.getFusionSummary());
        telemetry.addData("当前位姿", "前 %.1f / 右 %.1f in | 车头 %+.1f°",
                localizer.getForwardIn(), localizer.getRightIn(),
                Math.toDegrees(localizer.getHeadingRad()));
        telemetry.addData("电池电压", battery != null && battery.measured()
                ? String.format(Locale.US, "%.2f V", battery.volts()) : "未测");
        telemetry.addData("V2射表模型", shotModel != null ? shotModel.summary() : "未加载");
        telemetry.addLine("提示：若无自动接续，放左后角车头朝前按 START；INIT中按B放弃接续");
        telemetry.update();
    }

    @Override
    public void start() {
        if (controlLoop != null) controlLoop.beginFrame();
        startedTeleOp = true;

        if (!RobotStateStorage.hasAutoPose() && localizer.canAnchorPosition()) {
            localizer.anchorManualCorner();
            poseInitialized = true;
        } else {
            poseInitialized = AutoTeleOpHandoff.syncTeleOpPose(localizer, poseInitialized);
        }
        driverHeadingOffset = 0.0;
        currentTargetIdx = (AutoTeleOpHandoff.alliance() == Alliance.BLUE || localizer.getForwardIn() > 75.0) ? 1 : 0;

        lastTime = getRuntime();
        loadCalibration();
        if (store != null) {
            store.reloadFromDisk();
            store.applyOverridesToRobotConfig();
            if (v2AimController != null) v2AimController.loadFrom(store.readChassisPid());
            shotModel = new ShotModel(store);
        }
        v2RightBlueGoal = (AutoTeleOpHandoff.alliance() == Alliance.BLUE
                || localizer.getRightIn() >= RobotConfig.HALF_FIELD_DIVIDER_RIGHT_IN);
        lastV2Solution = null;
        if (v2AimController != null) v2AimController.reset();

        applyPitch(smallPitchPos, bigPitchPos);
        applyShovel(shovelHigh);
        headingLockActive = false;
        headingLockTarget = localizer.getHeadingRad();
        resetAimPID();
        resetFireStateMachine();

        syncPrevGamepadEdges();
    }

    private void syncPrevGamepadEdges() {
        if (gamepad1 != null) {
            prevStart = gamepad1.start;
            prevY1 = gamepad1.y;
            prevA1 = gamepad1.a;
            prevUp1 = gamepad1.dpad_up;
            prevDown1 = gamepad1.dpad_down;
            prevLeft1 = gamepad1.dpad_left;
            prevRight1 = gamepad1.dpad_right;
        }
        if (gamepad2 != null) {
            prevUp2 = gamepad2.dpad_up;
            prevDown2 = gamepad2.dpad_down;
            prevLeft2 = gamepad2.dpad_left;
            prevRight2 = gamepad2.dpad_right;
            prevLB2 = gamepad2.left_bumper;
            prevRB2 = gamepad2.right_bumper;
            prevA2 = gamepad2.a;
            prevB2 = gamepad2.b;
            prevY2 = gamepad2.y;
        }
    }

    private void resetAimPID() {
        aimIntegral = 0.0;
        aimPrevError = 0.0;
        aimPrevValid = false;
        aimDFiltered = 0.0;
        lastAimErrorRad = 0.0;
    }

    private void resetFireStateMachine() {
        rpmReadyLatched = false;
        firingActive = false;
        stableTimer = 0.0;
    }

    /* ==================== loop ==================== */
    @Override
    public void loop() {
        try {
            double frameNow = controlLoop != null ? controlLoop.beginFrame() : getRuntime();
            if (battery != null) battery.update(frameNow);

            double now = getRuntime();
            double dt = Math.max(now - lastTime, 1e-4);
            lastTime = now;

            poseInitialized = AutoTeleOpHandoff.syncTeleOpPose(localizer, poseInitialized);

            double fieldHeading = localizer.getHeadingRad();
            double driveHeading = normalizeAngle(fieldHeading - driverHeadingOffset);
            double yawRate = localizer.getYawRateRadPerSec();

            /* ============ 1. 按 forwardIn 分界选瞄准点（带滞回） ============ */
            double px = localizer.getForwardIn();
            double py = localizer.getRightIn();

            if (currentTargetIdx == 0) {
                if (px > RobotConfig.GOAL_SWITCH_TO_BLUE_FORWARD_IN) currentTargetIdx = 1;
            } else {
                if (px < RobotConfig.GOAL_SWITCH_TO_RED_FORWARD_IN) currentTargetIdx = 0;
            }
            currentTargetX = AIM_POINTS[currentTargetIdx][0];
            currentTargetY = AIM_POINTS[currentTargetIdx][1];
            double bestDist = Math.hypot(px - currentTargetX, py - currentTargetY);

            updateTunerFromGamepad2();
            updateShooterPdFromGamepad1();

            double lt = gamepad1 != null ? gamepad1.left_trigger : 0.0;
            double rt = gamepad1 != null ? gamepad1.right_trigger : 0.0;
            boolean ltAiming = lt > LT_AIM_THRESHOLD;

            double[] launchPt = localizer.getSmallBallLaunchPointIn();
            double launchFwdIn = launchPt[0];
            double launchLeftIn = launchPt[1];
            double launchRightIn = -launchLeftIn;
            if (!v2RightBlueGoal) {
                if (launchRightIn > RobotConfig.GOAL_SWITCH_TO_BLUE_RIGHT_IN) v2RightBlueGoal = true;
            } else {
                if (launchRightIn < RobotConfig.GOAL_SWITCH_TO_RED_RIGHT_IN) v2RightBlueGoal = false;
            }

            /* ============ 2. 参数来源 ============ */
            if (currentTargetIdx == 0) {
                targetRPM = calRpmRed;
                smallPitchPos = calSmallPitchRed;
                bigPitchPos = calBigPitchRed;
            } else {
                targetRPM = calRpmBlue;
                smallPitchPos = calSmallPitchBlue;
                bigPitchPos = calBigPitchBlue;
            }

            FlywheelCalibrationData v2Fallback = new FlywheelCalibrationData(
                    targetRPM, kP, 0.0, kD, kF,
                    calRpmRed, calRpmBlue,
                    calSmallPitchRed, calSmallPitchBlue,
                    calBigPitchRed, calBigPitchBlue);
            lastV2Solution = shotModel != null
                    ? shotModel.solveForLaunchPoint(launchFwdIn, launchLeftIn, v2RightBlueGoal, v2Fallback)
                    : null;
            if (ltAiming && lastV2Solution != null && lastV2Solution.fromModel) {
                targetRPM = clamp(lastV2Solution.targetRpm, 0.0, 6000.0);
                smallPitchPos = clamp(lastV2Solution.smallPitch, PITCH_MIN, PITCH_MAX);
                bigPitchPos = clamp(lastV2Solution.bigPitch, PITCH_MIN, PITCH_MAX);
            }

            /* ============ 3. 底盘 + LT独立自瞄 / 航向锁定 ============ */
            double drive  = gamepad1 != null ? deadzone(-gamepad1.left_stick_y) : 0.0;
            double strafe = gamepad1 != null ? deadzone( gamepad1.left_stick_x) : 0.0;
            double turn   = gamepad1 != null ? deadzone( gamepad1.right_stick_x) : 0.0;

            boolean v2AimActive = ltAiming && localizer.isPoseValidForAim()
                    && lastV2Solution != null && v2AimController != null;

            double fl, fr, bl, br;
            if (v2AimActive) {
                resetAimPID();
                headingLockActive = false;
                double v2TurnCcw = v2AimController.updateTurn(
                        lastV2Solution.targetChassisHeadingRad, fieldHeading, yawRate, dt, battery);
                double[] robotCmd = computeFieldCentricRobotDrive(drive, strafe, driveHeading);
                double driveRobot = robotCmd[0];
                double strafeRobot = robotCmd[1];
                double[] wheels = DriveSubsystem.computeWheelPowers(
                        driveRobot, -strafeRobot, v2TurnCcw,
                        RobotConfig.smallBallLaunchForwardIn(), RobotConfig.smallBallLaunchLeftIn(),
                        1.0, 1.0);
                fl = wheels[0];
                bl = wheels[1];
                fr = wheels[2];
                br = wheels[3];
            } else {
                if (v2AimController != null) v2AimController.reset();
                resetAimPID();

                boolean turnInput = Math.abs(turn) > 0.0;
                boolean moveInput = Math.abs(drive) > 0.0 || Math.abs(strafe) > 0.0;
                boolean headingSpinning = Math.abs(yawRate) > HEADING_YAW_RATE_THRESHOLD;

                if (turnInput || headingSpinning) {
                    headingLockActive = false;
                    headingLockTarget = fieldHeading;
                } else if (moveInput && localizer.isHeadingUsable()) {
                    headingLockActive = true;
                    double hErr = normalizeAngle(headingLockTarget - fieldHeading);
                    if (Math.abs(hErr) > HEADING_LOCK_DEADBAND) {
                        turn = -clamp(HEADING_LOCK_KP * hErr,
                                -HEADING_LOCK_MAX_TURN, HEADING_LOCK_MAX_TURN);
                    } else {
                        turn = 0.0;
                    }
                } else {
                    headingLockActive = false;
                }

                double[] robotCmd = computeFieldCentricRobotDrive(drive, strafe, driveHeading);
                double driveRobot = robotCmd[0];
                double strafeRobot = robotCmd[1];

                fl = driveRobot + strafeRobot + turn;
                fr = driveRobot - strafeRobot - turn;
                bl = driveRobot - strafeRobot + turn;
                br = driveRobot + strafeRobot - turn;
                double max = Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                        Math.max(Math.abs(bl), Math.abs(br)));
                if (max > 1.0) {
                    fl /= max;
                    fr /= max;
                    bl /= max;
                    br /= max;
                }
            }

            setMotorPower(frontLeft, fl);
            setMotorPower(backLeft, bl);
            setMotorPower(frontRight, fr);
            setMotorPower(backRight, br);

            /* ============ 4. Shooter PD ============ */
            double rawRPM = shooter0 != null ? Math.abs(shooter0.getVelocity()) * 60.0 / TICKS_PER_REV : 0.0;
            filteredRPM += 0.4 * (rawRPM - filteredRPM);
            double sErr = targetRPM - filteredRPM;
            double sDErr = (sErr - lastShooterError) / dt;
            lastShooterError = sErr;
            double sPower = clamp(kF * targetRPM + kP * sErr + kD * sDErr, MIN_POWER, MAX_POWER);

            setMotorPower(shooter0, sPower);
            setMotorPower(shooter1, sPower);

            /* ============ 6. 发射锁存状态机（RT独立射击，无任何自瞄互锁） ============ */
            double rpmAbsErr = Math.abs(sErr);

            if (rpmReadyLatched) {
                if (rpmAbsErr > RPM_EXIT_ERR) rpmReadyLatched = false;
            } else {
                if (rpmAbsErr < RPM_ENTER_ERR) rpmReadyLatched = true;
            }

            boolean rbFire = gamepad1 != null && gamepad1.right_bumper;
            boolean rtFireRequest = rt >= RT_FIRE_THRESHOLD;
            boolean rtHeld        = rt >= RT_RELEASE_THRESHOLD;

            if (!firingActive) {
                boolean enterable = rtFireRequest && rpmReadyLatched;
                if (enterable || (rbFire && rpmReadyLatched)) {
                    stableTimer += dt;
                    if (stableTimer >= ENTER_STABLE_TIME || (rbFire && rpmReadyLatched)) {
                        firingActive = true;
                        stableTimer = 0.0;
                    }
                } else {
                    stableTimer = 0.0;
                }
            } else {
                if (!rtHeld && !rbFire) {
                    firingActive = false;
                }
            }

            /* ---------- 7. 闸门 + 供球 ---------- */
            setServoPos(smallGateServo, firingActive ? GATE_SMALL_OPEN : GATE_SMALL_CLOSED);
            setServoPos(bigGateServo, firingActive ? GATE_BIG_OPEN : GATE_BIG_CLOSED);

            boolean lbHeld = gamepad1 != null && gamepad1.left_bumper;

            double intakePower = 0.0, transferPower = 0.0;
            if (firingActive) {
                intakePower = RobotConfig.INTAKE_POWER;
                transferPower = RobotConfig.TELEOP_TRANSFER_POWER;
            } else if (lbHeld) {
                intakePower = RobotConfig.INTAKE_POWER;
                transferPower = RobotConfig.TELEOP_TRANSFER_POWER;
            }

            if (gp2LTReverseActive) intakePower = -GP2_REVERSE_POWER;
            if (gp2RTReverseActive) transferPower = -GP2_REVERSE_POWER;

            setMotorPower(intakeMotor, intakePower);
            setMotorPower(transferMotor, transferPower);

            applyPitch(smallPitchPos, bigPitchPos);

            /* ============ 8. start：完整重锚定到起点 ============ */
            if (gamepad1 != null) {
                if (gamepad1.start && !prevStart && !gamepad1.a && !gamepad1.b && !gamepad1.x && !gamepad1.y) {
                    if (localizer.anchorManualCorner()) {
                        poseInitialized = true;
                    }
                    driverHeadingOffset = 0.0;
                    headingLockActive = false;
                    headingLockTarget = localizer.getHeadingRad();
                    if (v2AimController != null) v2AimController.reset();
                }
                prevStart = gamepad1.start;

                /* ============ 9. 主手 Y：把当前车头方向设为手操无头前方，不破坏Pinpoint场地航向 ============ */
                if (gamepad1.y && !prevY1 && !gamepad1.start) {
                    driverHeadingOffset = localizer.getHeadingRad();
                    headingLockActive = false;
                    headingLockTarget = localizer.getHeadingRad();
                }
                prevY1 = gamepad1.y;

                if (gamepad1.a && !prevA1) shovelHigh = !shovelHigh;
                prevA1 = gamepad1.a;
            }
            applyShovel(shovelHigh);

            /* ============ 遥测 ============ */
            telemetry.addData("瞄准点 #", "%d (%.1f, %.1f) | 接续:%s",
                    currentTargetIdx, currentTargetX, currentTargetY, AutoTeleOpHandoff.summary());
            telemetry.addData("位置 / 融合", "前 %.1f, 右 %.1f | 车头 %+.1f° | %s",
                    px, py, Math.toDegrees(fieldHeading), localizer.getFusionSummary());
            telemetry.addData("到目标距离", "%.1f in", bestDist);

            telemetry.addData("LT / RT", "%.2f / %.2f (LT自瞄 | RT独立射击，无互锁)", lt, rt);
            telemetry.addData("LT 自瞄", ltAiming
                    ? (v2AimActive
                            ? String.format(Locale.US, "★开(%s)★ %s | %s",
                                    v2RightBlueGoal ? "蓝右" : "红左",
                                    v2AimController.waitingReason(),
                                    lastV2Solution != null ? lastV2Solution.description : "")
                            : "★等待有效定位★")
                    : String.format(Locale.US, "关(纯手动底盘) | 射表:%s", shotModel != null ? shotModel.summary() : "无"));
            telemetry.addData("航向锁定", headingLockActive ? "🔒 锁定" : "未激活");
            telemetry.addData("转速就绪锁存", rpmReadyLatched ? "✅" : "❌");
            telemetry.addData("发射中", firingActive ? "★ 是 ★" : "否");
            telemetry.addData("稳定计时", "%.2f / %.2f", stableTimer, ENTER_STABLE_TIME);

            telemetry.addData("RPM", "%.0f / %.0f", targetRPM, filteredRPM);
            telemetry.addData("小球俯仰", "%.3f", smallPitchPos);
            telemetry.addData("大球俯仰", "%.3f", bigPitchPos);
            telemetry.addData("Intake / Transfer", "%.2f / %.2f", intakePower, transferPower);
            telemetry.addData("闸门", firingActive ? "开/开" : "关/关");
            telemetry.addData("GP2 反转", "LT:%s RT:%s",
                    gp2LTReverseActive ? "是" : "否",
                    gp2RTReverseActive ? "是" : "否");
            telemetry.addData("Aim PID", "KP=%.6f  KD=%.6f", AIM_KP, AIM_KD);
            telemetry.addData("Shooter PD", "kP=%.5f  kD=%.5f  kF=%.5f", kP, kD, kF);
            telemetry.addLine("主手Y重置无头前方 | Start回左后角重锚 | 副手Y重零HubIMU");

            telemetry.update();
        } catch (RuntimeException loopEx) {
            RobotLog.ee(TAG, "Teleop01 loop caught exception safely: %s", loopEx.toString());
            telemetry.addData("运行保护", loopEx.getClass().getSimpleName() + ": " + loopEx.getMessage());
            telemetry.update();
        }
    }

    @Override
    public void stop() {
        ControlLoop.safeStop("driveFL", new Runnable() { @Override public void run() { setMotorPower(frontLeft, 0.0); } });
        ControlLoop.safeStop("driveBL", new Runnable() { @Override public void run() { setMotorPower(backLeft, 0.0); } });
        ControlLoop.safeStop("driveFR", new Runnable() { @Override public void run() { setMotorPower(frontRight, 0.0); } });
        ControlLoop.safeStop("driveBR", new Runnable() { @Override public void run() { setMotorPower(backRight, 0.0); } });
        ControlLoop.safeStop("shooter0", new Runnable() { @Override public void run() { setMotorPower(shooter0, 0.0); } });
        ControlLoop.safeStop("shooter1", new Runnable() { @Override public void run() { setMotorPower(shooter1, 0.0); } });
        ControlLoop.safeStop("intake", new Runnable() { @Override public void run() { setMotorPower(intakeMotor, 0.0); } });
        ControlLoop.safeStop("transfer", new Runnable() { @Override public void run() { setMotorPower(transferMotor, 0.0); } });
        ControlLoop.safeStop("gates", new Runnable() {
            @Override public void run() {
                setServoPos(smallGateServo, GATE_SMALL_CLOSED);
                setServoPos(bigGateServo, GATE_BIG_CLOSED);
            }
        });
        if (startedTeleOp) {
            RobotStateStorage.clearAutoPose();
            AutoTeleOpHandoff.clear(store);
        }
        if (controlLoop != null) {
            controlLoop.close();
            controlLoop = null;
        }
    }

    /* ==================== gamepad2 微调 ==================== */
    private void updateTunerFromGamepad2() {
        if (gamepad2 == null) return;
        Gamepad gp2 = gamepad2;
        gp2LTReverseActive = gp2.left_trigger  > GP2_TRIGGER_THRESHOLD;
        gp2RTReverseActive = gp2.right_trigger > GP2_TRIGGER_THRESHOLD;

        if (gp2.dpad_up && !prevUp2) {
            if (currentTargetIdx == 0) calRpmRed = clamp(calRpmRed + TUNER_RPM_STEP, 0.0, 6000.0);
            else calRpmBlue = clamp(calRpmBlue + TUNER_RPM_STEP, 0.0, 6000.0);
        }
        if (gp2.dpad_down && !prevDown2) {
            if (currentTargetIdx == 0) calRpmRed = clamp(calRpmRed - TUNER_RPM_STEP, 0.0, 6000.0);
            else calRpmBlue = clamp(calRpmBlue - TUNER_RPM_STEP, 0.0, 6000.0);
        }
        if (gp2.dpad_left && !prevLeft2) {
            if (currentTargetIdx == 0) calSmallPitchRed = clamp(calSmallPitchRed - TUNER_SMALL_PITCH_STEP, PITCH_MIN, PITCH_MAX);
            else calSmallPitchBlue = clamp(calSmallPitchBlue - TUNER_SMALL_PITCH_STEP, PITCH_MIN, PITCH_MAX);
        }
        if (gp2.dpad_right && !prevRight2) {
            if (currentTargetIdx == 0) calSmallPitchRed = clamp(calSmallPitchRed + TUNER_SMALL_PITCH_STEP, PITCH_MIN, PITCH_MAX);
            else calSmallPitchBlue = clamp(calSmallPitchBlue + TUNER_SMALL_PITCH_STEP, PITCH_MIN, PITCH_MAX);
        }
        if (gp2.left_bumper && !prevLB2) {
            if (currentTargetIdx == 0) calBigPitchRed = clamp(calBigPitchRed - TUNER_BIG_PITCH_STEP, PITCH_MIN, PITCH_MAX);
            else calBigPitchBlue = clamp(calBigPitchBlue - TUNER_BIG_PITCH_STEP, PITCH_MIN, PITCH_MAX);
        }
        if (gp2.right_bumper && !prevRB2) {
            if (currentTargetIdx == 0) calBigPitchRed = clamp(calBigPitchRed + TUNER_BIG_PITCH_STEP, PITCH_MIN, PITCH_MAX);
            else calBigPitchBlue = clamp(calBigPitchBlue + TUNER_BIG_PITCH_STEP, PITCH_MIN, PITCH_MAX);
        }

        // 边沿触发重建 Control Hub IMU 零点偏置，同时保持 Pinpoint/场地航向连续
        if (gp2.y && !prevY2) {
            localizer.rezeroHubImuKeepHeading();
        }

        if (gp2.a && !prevA2) {
            kF = clamp(kF + TUNER_SHOOTER_PD_STEP, SHOOTER_KF_MIN, SHOOTER_KF_MAX);
        }
        if (gp2.b && !prevB2) {
            kF = clamp(kF - TUNER_SHOOTER_PD_STEP, SHOOTER_KF_MIN, SHOOTER_KF_MAX);
        }

        prevUp2    = gp2.dpad_up;
        prevDown2  = gp2.dpad_down;
        prevLeft2  = gp2.dpad_left;
        prevRight2 = gp2.dpad_right;
        prevLB2    = gp2.left_bumper;
        prevRB2    = gp2.right_bumper;
        prevA2     = gp2.a;
        prevB2     = gp2.b;
        prevY2     = gp2.y;
    }

    /* ==================== gamepad1 dpad 调 Aim PID ==================== */
    private void updateShooterPdFromGamepad1() {
        if (gamepad1 == null) return;
        Gamepad gp1 = gamepad1;
        if (gp1.dpad_up    && !prevUp1)    AIM_KP = clamp(AIM_KP + 0.05, SHOOTER_KP_MIN, 3.0);
        if (gp1.dpad_down  && !prevDown1)  AIM_KP = clamp(AIM_KP - 0.05, SHOOTER_KP_MIN, 3.0);
        if (gp1.dpad_right && !prevRight1) AIM_KD = clamp(AIM_KD + 0.005, SHOOTER_KD_MIN, 1.0);
        if (gp1.dpad_left  && !prevLeft1)  AIM_KD = clamp(AIM_KD - 0.005, SHOOTER_KD_MIN, 1.0);

        prevUp1    = gp1.dpad_up;
        prevDown1  = gp1.dpad_down;
        prevLeft1  = gp1.dpad_left;
        prevRight1 = gp1.dpad_right;
    }

    /* ==================== 硬件与控制工具 ==================== */
    private DcMotorEx initMotor(String name, DcMotor.Direction dir, DcMotor.ZeroPowerBehavior zero) {
        if (hardwareMap == null || name == null) return null;
        try {
            DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, name);
            if (motor == null) return null;
            motor.setPower(0.0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(zero);
            motor.setDirection(dir);
            return motor;
        } catch (RuntimeException failure) {
            RobotLog.ww(TAG, "Motor %s unavailable: %s", name, failure.toString());
            return null;
        }
    }

    private Servo tryGetServo(String name) {
        if (hardwareMap == null || name == null) return null;
        try {
            return hardwareMap.tryGet(Servo.class, name);
        } catch (RuntimeException failure) {
            RobotLog.ww(TAG, "Servo %s unavailable: %s", name, failure.toString());
            return null;
        }
    }

    private static void setMotorPower(DcMotorEx motor, double power) {
        if (motor != null && Double.isFinite(power)) {
            motor.setPower(power);
        }
    }

    private static void setServoPos(Servo servo, double pos) {
        if (servo != null && Double.isFinite(pos)) {
            servo.setPosition(pos);
        }
    }

    private void applyPitch(double small, double big) {
        setServoPos(smallPitchServo1, small);
        setServoPos(smallPitchServo2, PITCH_MIRROR ? 1.0 - small : small);
        setServoPos(bigPitchServo, big);
    }

    private void applyShovel(boolean high) {
        setServoPos(shovelRight, high ? RobotConfig.SHOVEL_RIGHT_UP : RobotConfig.SHOVEL_RIGHT_DOWN);
        setServoPos(shovelLeft, high ? RobotConfig.SHOVEL_LEFT_UP : RobotConfig.SHOVEL_LEFT_DOWN);
    }

    private double computeAimTurn(double robotFwdIn, double robotRightIn,
                                  double tx, double ty, double heading, double dt) {
        if (localizer == null || !localizer.isPoseValidForAim()) {
            lastAimErrorRad = 0.0;
            return 0.0;
        }
        double targetAngle = computeAimBearingRad(robotFwdIn, robotRightIn, tx, ty);
        double error = normalizeAngle(targetAngle - heading);
        lastAimErrorRad = error;

        if (Math.abs(error) < AIM_TOLERANCE_RAD) {
            aimIntegral = 0.0;
            aimPrevError = error;
            aimPrevValid = true;
            aimDFiltered = 0.0;
            return 0.0;
        }
        if (Math.abs(error) < AIM_I_ZONE) {
            aimIntegral += error * dt;
            aimIntegral = clamp(aimIntegral, -AIM_I_MAX, AIM_I_MAX);
        } else {
            aimIntegral = 0.0;
        }

        double dErr = 0.0;
        if (aimPrevValid && dt > 1e-4) {
            dErr = normalizeAngle(error - aimPrevError) / dt;
        }
        aimPrevError = error;
        aimPrevValid = true;
        aimDFiltered = AIM_D_FILTER * aimDFiltered + (1.0 - AIM_D_FILTER) * dErr;

        double out = AIM_KP * error + AIM_KI * aimIntegral + AIM_KD * aimDFiltered;
        return -clamp(out, -AIM_MAX_TURN, AIM_MAX_TURN);
    }

    private static double normalizeAngle(double a) {
        while (a >  Math.PI) a -= 2.0 * Math.PI;
        while (a < -Math.PI) a += 2.0 * Math.PI;
        return a;
    }

    private static double deadzone(double v) {
        return Math.abs(v) < STICK_DEADZONE ? 0.0 : v;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
