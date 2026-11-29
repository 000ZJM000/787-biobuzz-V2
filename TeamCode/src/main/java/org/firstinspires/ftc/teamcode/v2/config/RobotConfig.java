package org.firstinspires.ftc.teamcode.v2.config;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import org.firstinspires.ftc.teamcode.v2.core.Maths;

/**
 * Hardware map names, CAD geometry, voltage-compensation toggles, and FTC Dashboard parameters.
 * Baseline values match config.json and Teleop01.java.
 */
@Config
public final class RobotConfig {
    public static final double MM_PER_INCH = 25.4;

    // ==================== Hardware Map Names ====================
    public static final String DRIVE_FL = "0";
    public static final String DRIVE_BL = "1";
    public static final String DRIVE_FR = "2";
    public static final String DRIVE_BR = "3";
    public static final String[] DRIVE_NAMES = {DRIVE_FL, DRIVE_BL, DRIVE_FR, DRIVE_BR};
    public static final Direction[] DRIVE_DIRECTIONS = {
            Direction.REVERSE, Direction.FORWARD, Direction.FORWARD, Direction.REVERSE
    };

    public static final String SHOOTER_ENCODER = "00";
    public static final String SHOOTER_FOLLOWER = "01";
    public static final Direction SHOOTER_ENCODER_DIR = Direction.REVERSE;
    public static final Direction SHOOTER_FOLLOWER_DIR = Direction.FORWARD;
    public static final double SHOOTER_TICKS_PER_REV = 28.0;

    public static final String INTAKE_MOTOR = "02";
    public static final Direction INTAKE_DIR = Direction.FORWARD;
    public static final String TRANSFER_MOTOR = "03";
    public static final Direction TRANSFER_DIR = Direction.REVERSE;

    public static final String SMALL_GATE_SERVO = "s01";
    public static final String BIG_GATE_SERVO = "s1";
    public static final String SMALL_PITCH_SERVO_1 = "s2";
    public static final String SMALL_PITCH_SERVO_2 = "s3";
    public static final String BIG_PITCH_SERVO = "s0";
    public static final String SHOVEL_RIGHT_SERVO = "s00";
    public static final String SHOVEL_LEFT_SERVO = "s02";

    public static final String PINPOINT = "pinpoint";
    public static final String HUB_IMU = "imu";

    // ==================== Sensors ====================
    public static LogoFacingDirection HUB_IMU_LOGO_DIR = LogoFacingDirection.RIGHT;
    public static UsbFacingDirection HUB_IMU_USB_DIR = UsbFacingDirection.UP;
    public static EncoderDirection PINPOINT_X_POD_DIR = EncoderDirection.REVERSED;
    public static EncoderDirection PINPOINT_Y_POD_DIR = EncoderDirection.REVERSED;
    public static double PINPOINT_X_POD_OFFSET_MM = -84.0;
    public static double PINPOINT_Y_POD_OFFSET_MM = -160.875;

    public static boolean ENABLE_HUB_IMU_FUSION = true;
    public static double HUB_IMU_HEADING_BLEND = 0.0;

    // ==================== CAD Geometry & Field Frame ====================
    public static double TILE_IN = 24.0;
    public static double FIELD_IN = 144.0;
    public static double CENTER_FROM_REAR_EDGE_IN = 7.461;
    public static double CENTER_FROM_LEFT_EDGE_IN = 7.76;

    // Shooter fires out the rear of the chassis (180 deg from chassis front).
    public static double SHOOTER_BORE_OFFSET_DEG = 180.0;
    // Small-ball priority: pitch/launch center relative to mecanum center in robot frame (mm).
    public static double SMALL_BALL_LAUNCH_FORWARD_MM = -148.36;
    public static double SMALL_BALL_LAUNCH_LEFT_MM = 0.0;
    public static double BIG_BALL_LAUNCH_FORWARD_MM = -17.99;
    public static double BIG_BALL_LAUNCH_LEFT_MM = 0.0;

    // Effective rotation radius & strafe scale for ICR pivoting around the launch point.
    public static double MECANUM_EFFECTIVE_RADIUS_IN = 12.5;
    public static double MECANUM_STRAFE_SCALE = 76.350186 / 65.095790;

    // ==================== Goals & Hysteresis ====================
    public static double RED_GOAL_FORWARD_IN = 48.0;
    public static double RED_GOAL_RIGHT_IN = 73.2;
    public static double BLUE_GOAL_FORWARD_IN = 96.0;
    public static double BLUE_GOAL_RIGHT_IN = 73.2;
    public static double GOAL_SWITCH_TO_BLUE_FORWARD_IN = 75.0;
    public static double GOAL_SWITCH_TO_RED_FORWARD_IN = 69.0;
    public static double GOAL_SWITCH_TO_BLUE_RIGHT_IN = 75.0;
    public static double GOAL_SWITCH_TO_RED_RIGHT_IN = 69.0;
    public static double HALF_FIELD_DIVIDER_RIGHT_IN = 72.0;

    // ==================== Battery Voltage Compensation ====================
    public static boolean ENABLE_FLYWHEEL_VOLTAGE_COMP = true;
    public static boolean ENABLE_CHASSIS_VOLTAGE_COMP = true;
    public static boolean ENABLE_MANUAL_DRIVE_VOLTAGE_COMP = false;

    // ==================== Servos & Mechanisms ====================
    public static double GATE_SMALL_CLOSED = 0.00;
    public static double GATE_SMALL_OPEN = 0.19;
    public static double GATE_BIG_CLOSED = 0.09;
    public static double GATE_BIG_OPEN = 0.00;

    public static double PITCH_MIN = 0.0;
    public static double PITCH_MAX = 1.0;
    public static boolean SMALL_PITCH_MIRROR = true;
    public static double DEFAULT_SMALL_PITCH = 0.47;
    public static double DEFAULT_BIG_PITCH = 0.15;

    public static double SHOVEL_RIGHT_UP = 0.00;
    public static double SHOVEL_RIGHT_DOWN = 0.48;
    public static double SHOVEL_LEFT_UP = 1.00;
    public static double SHOVEL_LEFT_DOWN = 0.52;

    // ==================== TeleOp & Shooting Interlocks ====================
    public static double STICK_DEADZONE = 0.05;
    public static double TRIGGER_DEADZONE = 0.01;

    public static double RT_RELEASE_THRESHOLD = 0.50;
    public static double RT_FIRE_THRESHOLD = 0.85;
    public static double GP2_TRIGGER_THRESHOLD = 0.50;

    public static double HEADING_LOCK_KP = 1.50;
    public static double HEADING_LOCK_MAX_TURN = 0.35;
    public static double HEADING_LOCK_DEADBAND_DEG = 1.0;
    public static double HEADING_YAW_RATE_THRESHOLD = 0.30;

    // Wide-angle lock + stability detection parameters
    public static double TIGHT_AIM_TOL_DEG = 2.5;
    public static double WIDE_AIM_TOL_DEG = 7.5;
    public static double WIDE_AIM_ABORT_DEG = 12.0;
    public static double CHASSIS_STILL_RATE_RAD_S = 0.18;
    public static double CHASSIS_STILL_HOLD_SEC = 0.10;
    public static double FIRE_MAX_YAW_RATE_RAD_S = 1.20;
    public static double ENTER_STABLE_TIME_SEC = 0.10;

    // Flywheel defaults matching Teleop01
    public static double FLYWHEEL_DEFAULT_RPM = 3600.0;
    public static double FLYWHEEL_KP = 0.00199;
    public static double FLYWHEEL_KI = 0.0;
    public static double FLYWHEEL_KD = 0.00024;
    public static double FLYWHEEL_KF = 0.00020;
    public static double FLYWHEEL_MIN_POWER = -0.10;
    public static double FLYWHEEL_MAX_POWER = 1.00;
    public static double FLYWHEEL_LOWPASS_ALPHA = 0.40;
    public static double RPM_ENTER_ERR = 150.0;
    public static double RPM_EXIT_ERR = 200.0;

    // Intake & transfer powers
    public static double INTAKE_POWER = 1.0;
    public static double TRANSFER_POWER = 1.0;
    public static double TELEOP_TRANSFER_POWER = 0.9;
    public static double TRANSFER_REVERSE_POWER = -0.35;
    public static double INTAKE_REVERSE_POWER = -1.0;
    public static double GP2_REVERSE_POWER = 0.80;

    // ==================== PedroPathing & Autonomous ====================
    public static boolean ENABLE_PEDRO_VOLTAGE_COMP = true;
    public static boolean ENABLE_OPEN_LOOP_DASH_VOLTAGE_COMP = true;
    public static double PEDRO_MAX_POWER = 1.0;
    public static boolean PEDRO_DOWNSCALE_ABOVE_12V = false;

    public static double PEDRO_MAX_PATH_SPEED = 1.0;
    public static double PEDRO_MAX_ACCEL = 0.0; // <= 0 uses ForesightConfig.Constraint.NONE
    public static double PEDRO_MAX_VEL = 0.0;   // <= 0 uses ForesightConfig.Constraint.NONE
    public static double PEDRO_MAX_DECEL = 0.0; // <= 0 uses ForesightConfig.Constraint.NONE
    public static double PEDRO_MAX_BRAKE_POWER = 0.85;
    public static double PEDRO_BRAKE_AGGRESSION = 1.30;
    public static double PEDRO_COAST_KV = 0.01335087059504063;
    public static double PEDRO_BRAKE_KV = 0.015;
    public static double PEDRO_HEADING_P = 3.6;
    public static double PEDRO_HEADING_DRIVE_RATIO = 0.28;
    public static double PEDRO_HEADING_DEV_TOL_DEG = 28.0;
    public static double PEDRO_TRANS_DEV_TOL_IN = 6.0;
    public static double PEDRO_HOLD_TRANS_SCALE = 0.85;
    public static double PEDRO_HOLD_HEADING_SCALE = 0.75;
    public static double PEDRO_LINEAR_BRAKE_FWD = 0.085;
    public static double PEDRO_LINEAR_BRAKE_STRAFE = 0.048;
    public static double PEDRO_QUAD_BRAKE_FWD = 0.00060;
    public static double PEDRO_QUAD_BRAKE_STRAFE = 0.00140;
    public static double PEDRO_MAX_FWD_VEL = 76.35018619681838;
    public static double PEDRO_MAX_STRAFE_VEL = 65.0957899199647;
    public static double PEDRO_NAT_FWD_DECEL = 65.0;
    public static double PEDRO_NAT_STRAFE_DECEL = 141.62627008191924;
    public static boolean PEDRO_COSINE_SCALE = false;

    public static double AUTO_TIME_LIMIT_SEC = 29.5;
    public static double AUTO_POS_TOL_IN = 2.0;
    public static double AUTO_HEADING_TOL_DEG = 8.0;
    public static double AUTO_DONE_SPEED_IPS = 4.5;
    public static double AUTO_DONE_YAW_DEG_S = 22.0;
    public static double AUTO_STALL_SECONDS = 1.2;
    public static double AUTO_STALL_SPEED_IPS = 1.5;
    public static double AUTO_STALL_YAW_DEG_S = 10.0;

    // Active feeding duration after flywheel reaches speed and aim locks prior to Path 1, plus max spinup cap.
    public static double AUTO_PRE_PATH1_SHOOT_SEC = 1.5;
    public static double AUTO_PRE_PATH1_SPINUP_MAX_SEC = 4.0;
    public static double AUTO_FIRST_SHOT_INTAKE_POWER = 0.8;
    public static double AUTO_FIRST_SHOT_TRANSFER_POWER = 0.8;
    public static double AUTO_PATH1_DASH_SEC = 0.6;
    public static double AUTO_PATH1_DASH_POWER = 0.6;
    public static double AUTO_FLOWER_DASH_SEC = 0.6;
    public static double AUTO_FLOWER_DASH_POWER = 0.8;
    public static double AUTO_FLOWER_INTAKE_TAIL_SEC = 0.5;
    public static double AUTO_DEFAULT_SHOOT_WAIT_SEC = 1.0;
    public static double AUTO_PATH4_SHOVEL_FRACTION = 0.25;
    public static double AUTO_PATH5_SHOVEL_FRACTION = 0.25;
    public static double AUTO_PATH6_SHOVEL_FRACTION = 0.50;
    public static double AUTO_FIXED_RPM = 3600.0;
    public static double AUTO_FIXED_SMALL_PITCH = 0.47;
    public static double AUTO_FIXED_BIG_PITCH = 0.15;
    public static double AUTO_PRE_OPEN_REVERSE_SEC = 0.10;
    public static double AUTO_PRE_OPEN_REVERSE_POWER = -1.0;

    private RobotConfig() {}

    public static double smallBallLaunchForwardIn() {
        return SMALL_BALL_LAUNCH_FORWARD_MM / MM_PER_INCH;
    }

    public static double smallBallLaunchLeftIn() {
        return SMALL_BALL_LAUNCH_LEFT_MM / MM_PER_INCH;
    }

    public static double bigBallLaunchForwardIn() {
        return BIG_BALL_LAUNCH_FORWARD_MM / MM_PER_INCH;
    }

    public static double bigBallLaunchLeftIn() {
        return BIG_BALL_LAUNCH_LEFT_MM / MM_PER_INCH;
    }

    public static double shooterBoreOffsetRad() {
        return Math.toRadians(SHOOTER_BORE_OFFSET_DEG);
    }

    /** World shot bearing (radians) corresponding to a chassis heading (radians). */
    public static double shotBearingFromHeading(double chassisHeadingRad) {
        return Maths.wrap(chassisHeadingRad + shooterBoreOffsetRad());
    }

    /** Chassis heading (radians) required to achieve a desired world shot bearing (radians). */
    public static double headingFromShotBearing(double shotBearingRad) {
        return Maths.wrap(shotBearingRad - shooterBoreOffsetRad());
    }

    /**
     * Computes rotated field coordinates [launchForwardIn, launchLeftIn] of a robot-frame offset
     * (offsetForwardIn, offsetLeftIn) from the mecanum rotation center (mecForwardIn, mecLeftIn).
     */
    public static double[] computeLaunchPointFromMecanum(
            double mecForwardIn, double mecLeftIn, double chassisHeadingRad,
            double offsetForwardIn, double offsetLeftIn) {
        if (!Maths.finite(mecForwardIn, mecLeftIn, chassisHeadingRad, offsetForwardIn, offsetLeftIn)) {
            return new double[]{0.0, 0.0};
        }
        double cos = Math.cos(chassisHeadingRad);
        double sin = Math.sin(chassisHeadingRad);
        double launchFwd = mecForwardIn + offsetForwardIn * cos - offsetLeftIn * sin;
        double launchLeft = mecLeftIn + offsetForwardIn * sin + offsetLeftIn * cos;
        return new double[]{launchFwd, launchLeft};
    }

    /** Convenience helper computing the small-ball launch point [forwardIn, leftIn] in field frame. */
    public static double[] computeSmallBallLaunchPoint(double mecForwardIn, double mecLeftIn, double chassisHeadingRad) {
        return computeLaunchPointFromMecanum(
                mecForwardIn, mecLeftIn, chassisHeadingRad,
                smallBallLaunchForwardIn(), smallBallLaunchLeftIn());
    }
}
