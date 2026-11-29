package org.firstinspires.ftc.teamcode.v2.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.v2.config.RobotConfig;
import org.firstinspires.ftc.teamcode.v2.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.v2.core.ControlLoop;
import org.firstinspires.ftc.teamcode.v2.core.Maths;

/**
 * Mecanum drivetrain supporting field-centric driving, ICR launch-point pivoting,
 * and 12 V battery voltage compensation. Never throws if motors are missing or disconnected.
 */
public final class DriveSubsystem {
    private static final String TAG = "BioBuzzV2Drive";
    private static final double WRITE_CACHE_THRESHOLD = 0.008;
    private final DcMotorEx[] motors = new DcMotorEx[4];
    private final BatteryVoltage battery;
    private final double[] lastWheelPowers = new double[4];
    private final double[] lastWrittenPowers = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};
    private DcMotor.ZeroPowerBehavior zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE;
    private int configuredCount = 0;

    public DriveSubsystem(HardwareMap map, BatteryVoltage battery) {
        this.battery = battery != null ? battery : new BatteryVoltage(map);
        if (map == null) return;
        for (int i = 0; i < 4; i++) {
            try {
                DcMotorEx motor = map.tryGet(DcMotorEx.class, RobotConfig.DRIVE_NAMES[i]);
                if (motor != null) {
                    motor.setPower(0.0);
                    motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                    motor.setDirection(RobotConfig.DRIVE_DIRECTIONS[i]);
                    motors[i] = motor;
                    configuredCount++;
                }
            } catch (RuntimeException failure) {
                RobotLog.ww(TAG, "Drive motor %s unavailable: %s", RobotConfig.DRIVE_NAMES[i], failure.toString());
            }
        }
    }

    public boolean isHealthy() {
        return configuredCount == 4;
    }

    public int configuredCount() {
        return configuredCount;
    }

    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        if (behavior == null || behavior == zeroPowerBehavior) return;
        zeroPowerBehavior = behavior;
        for (int i = 0; i < 4; i++) {
            DcMotorEx motor = motors[i];
            if (motor != null) {
                try {
                    motor.setZeroPowerBehavior(behavior);
                } catch (RuntimeException failure) {
                    RobotLog.ww(TAG, "setZeroPowerBehavior(%s) failed: %s", RobotConfig.DRIVE_NAMES[i], failure.toString());
                }
            }
        }
    }

    public double[] getLastWheelPowers() {
        return lastWheelPowers.clone();
    }

    public double getLastPeakWheelPower() {
        return Math.max(
                Math.max(Math.abs(lastWheelPowers[0]), Math.abs(lastWheelPowers[1])),
                Math.max(Math.abs(lastWheelPowers[2]), Math.abs(lastWheelPowers[3])));
    }

    public void driveField(double fwd, double left, double turnCcw, double headingRad,
                           double maxPower, boolean voltageComp) {
        driveFieldWithPivot(fwd, left, turnCcw, headingRad, 0.0, 0.0, maxPower, voltageComp);
    }

    /**
     * Drives in field frame while rotating around robot-frame pivot (pivotFwdIn, pivotLeftIn)
     * so the small-ball launch point stays stationary on target during auto-aim.
     */
    public void driveFieldWithPivot(double fwd, double left, double turnCcw, double headingRad,
                                    double pivotFwdIn, double pivotLeftIn,
                                    double maxPower, boolean voltageComp) {
        if (!Maths.finite(fwd, left, turnCcw, headingRad)) {
            stop();
            return;
        }
        double c = Math.cos(headingRad);
        double s = Math.sin(headingRad);
        double fwdRobot = fwd * c + left * s;
        double leftRobot = -fwd * s + left * c;
        driveRobotWithPivot(fwdRobot, leftRobot, turnCcw, pivotFwdIn, pivotLeftIn, maxPower, voltageComp);
    }

    public void driveRobot(double fwd, double left, double turnCcw, double maxPower, boolean voltageComp) {
        driveRobot(fwd, left, turnCcw, maxPower, voltageComp, true);
    }

    public void driveRobot(double fwd, double left, double turnCcw,
                           double maxPower, boolean voltageComp, boolean allowDownscaleAbove12V) {
        driveRobotWithPivot(fwd, left, turnCcw, 0.0, 0.0, maxPower, voltageComp, allowDownscaleAbove12V);
    }

    public void driveRobotWithPivot(double fwd, double left, double turnCcw,
                                    double pivotFwdIn, double pivotLeftIn,
                                    double maxPower, boolean voltageComp) {
        driveRobotWithPivot(fwd, left, turnCcw, pivotFwdIn, pivotLeftIn, maxPower, voltageComp, true);
    }

    public void driveRobotWithPivot(double fwd, double left, double turnCcw,
                                    double pivotFwdIn, double pivotLeftIn,
                                    double maxPower, boolean voltageComp, boolean allowDownscaleAbove12V) {
        double voltScale = !voltageComp
                ? 1.0
                : (allowDownscaleAbove12V ? battery.scaleFactor() : battery.boostOnlyScaleFactor());
        double[] wheels = computeWheelPowers(
                fwd, left, turnCcw, pivotFwdIn, pivotLeftIn, maxPower, voltScale);
        for (int i = 0; i < 4; i++) {
            double desired = wheels[i];
            lastWheelPowers[i] = desired;
            DcMotorEx motor = motors[i];
            if (motor != null) {
                double prev = lastWrittenPowers[i];
                boolean changed = !Double.isFinite(prev)
                        || Math.abs(desired - prev) >= WRITE_CACHE_THRESHOLD
                        || Math.signum(desired) != Math.signum(prev)
                        || desired == 0.0;
                if (changed) {
                    try {
                        motor.setPower(desired);
                        lastWrittenPowers[i] = desired;
                    } catch (RuntimeException failure) {
                        RobotLog.ww(TAG, "setPower(%s) failed: %s", RobotConfig.DRIVE_NAMES[i], failure.toString());
                    }
                }
            }
        }
    }

    /** Pure-math wheel mixer exposed for deterministic unit verification. */
    public static double[] computeWheelPowers(double fwd, double left, double turnCcw,
                                              double pivotFwdIn, double pivotLeftIn,
                                              double maxPower, double voltScale) {
        if (!Maths.finite(fwd, left, turnCcw, pivotFwdIn, pivotLeftIn, maxPower, voltScale)) {
            return new double[]{0.0, 0.0, 0.0, 0.0};
        }
        double safeMax = Maths.clip(Math.abs(maxPower), 0.0, 1.0);
        if (safeMax <= 0.0) return new double[]{0.0, 0.0, 0.0, 0.0};

        double radius = Math.max(4.0, RobotConfig.MECANUM_EFFECTIVE_RADIUS_IN);
        double strafeScale = Maths.clip(RobotConfig.MECANUM_STRAFE_SCALE, 0.5, 2.0);
        double pivotFwdCmd = (pivotLeftIn / radius) * turnCcw;
        double pivotLeftCmd = (-pivotFwdIn / radius) * strafeScale * turnCcw;

        double totalFwd = fwd + pivotFwdCmd;
        double totalLeft = left + pivotLeftCmd;
        double right = -totalLeft;
        double cw = -turnCcw;

        double fl = totalFwd + right + cw;
        double bl = totalFwd - right + cw;
        double fr = totalFwd - right - cw;
        double br = totalFwd + right - cw;

        double safeScale = Maths.clip(voltScale, 0.5, 1.5);
        fl *= safeScale;
        bl *= safeScale;
        fr *= safeScale;
        br *= safeScale;

        double peak = Math.max(Math.max(Math.abs(fl), Math.abs(bl)), Math.max(Math.abs(fr), Math.abs(br)));
        if (peak > safeMax) {
            double norm = safeMax / peak;
            fl *= norm;
            bl *= norm;
            fr *= norm;
            br *= norm;
        }
        return new double[]{fl, bl, fr, br};
    }

    public void stop() {
        for (int i = 0; i < 4; i++) {
            lastWheelPowers[i] = 0.0;
            lastWrittenPowers[i] = 0.0;
            final DcMotorEx motor = motors[i];
            if (motor != null) {
                ControlLoop.safeStop(RobotConfig.DRIVE_NAMES[i], new Runnable() {
                    @Override
                    public void run() {
                        motor.setPower(0.0);
                    }
                });
            }
        }
    }
}
