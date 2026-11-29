package org.firstinspires.ftc.teamcode.v2.auto;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.v2.config.RobotConfig;
import org.firstinspires.ftc.teamcode.v2.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.v2.core.Maths;
import org.firstinspires.ftc.teamcode.v2.subsystems.DriveSubsystem;

import java.util.HashMap;
import java.util.Map;

/**
 * PedroPathing Drivetrain adapter backed by V2 DriveSubsystem with 12 V battery voltage compensation.
 * Uses exact same Mecanum wheel mixing signs as PedroPathing's Mecanum implementation.
 */
public final class PedroDriveAdapter implements Drivetrain {
    private final DriveSubsystem drive;
    private final BatteryVoltage battery;
    private DrivePowers lastPowers = DrivePowers.zero();

    public PedroDriveAdapter(DriveSubsystem drive, BatteryVoltage battery) {
        this.drive = drive;
        this.battery = battery;
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        if (drive == null) return;
        drive.setZeroPowerBehavior(manual ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        if (powers == null || !Maths.finite(powers.forward(), powers.strafe(), powers.turn())) {
            lastPowers = DrivePowers.zero();
            drive.stop();
            return;
        }
        lastPowers = powers;
        drive.driveRobot(
                powers.forward(),
                powers.strafe(),
                powers.turn(),
                Maths.clip(RobotConfig.PEDRO_MAX_POWER, 0.1, 1.0),
                RobotConfig.ENABLE_PEDRO_VOLTAGE_COMP,
                RobotConfig.PEDRO_DOWNSCALE_ABOVE_12V);
    }

    @Override
    public double maxScaling(DrivePowers current, DrivePowers delta) {
        return computeMaxScaling(current, delta);
    }

    /** Pure-math Mecanum saturation scaling helper exposed for unit tests. */
    public static double computeMaxScaling(DrivePowers current, DrivePowers delta) {
        if (current == null || delta == null) return 1.0;
        double[] a = unnormalizedWheels(current);
        double[] b = unnormalizedWheels(delta);
        double lambda = 1.0;
        for (int i = 0; i < 4; i++) {
            if (!Maths.finite(a[i], b[i]) || Math.abs(b[i]) < 1e-9) continue;
            double t1 = (1.0 - a[i]) / b[i];
            double t2 = (-1.0 - a[i]) / b[i];
            if (t1 >= 0.0 && t1 < lambda) lambda = t1;
            if (t2 >= 0.0 && t2 < lambda) lambda = t2;
        }
        return Maths.clip(lambda, 0.0, 1.0);
    }

    private static double[] unnormalizedWheels(DrivePowers powers) {
        double fwd = powers.forward();
        double strafe = powers.strafe();
        double turn = powers.turn();
        return new double[]{
                fwd - strafe - turn, // FL
                fwd + strafe + turn, // FR
                fwd + strafe - turn, // BL
                fwd - strafe + turn  // BR
        };
    }

    @Override
    public double interpolateVelocity(double xRadius, double yRadius, double theta) {
        double safeX = Math.max(1e-6, Math.abs(xRadius));
        double safeY = Math.max(1e-6, Math.abs(yRadius));
        double denom = Math.abs(Math.cos(theta)) / safeX + Math.abs(Math.sin(theta)) / safeY;
        return denom > 1e-9 ? (1.0 / denom) : 0.0;
    }

    @Override
    public void stop() {
        stop(true);
    }

    @Override
    public void stop(boolean brake) {
        lastPowers = DrivePowers.zero();
        if (drive == null) return;
        drive.setZeroPowerBehavior(brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
        drive.stop();
    }

    @Override
    public Map<String, Object> debug() {
        Map<String, Object> map = new HashMap<>();
        map.put("forward", lastPowers.forward());
        map.put("strafe", lastPowers.strafe());
        map.put("turn", lastPowers.turn());
        map.put("batteryVolts", battery != null ? battery.volts() : BatteryVoltage.NOMINAL_VOLTS);
        if (drive != null) {
            double[] w = drive.getLastWheelPowers();
            map.put("fl", w[0]);
            map.put("bl", w[1]);
            map.put("fr", w[2]);
            map.put("br", w[3]);
        }
        return map;
    }
}
