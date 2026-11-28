package org.firstinspires.ftc.teamcode.v2.shooting;

import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore.ChassisPidData;
import org.firstinspires.ftc.teamcode.v2.config.RobotConfig;
import org.firstinspires.ftc.teamcode.v2.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.v2.core.Maths;

/**
 * 12 V battery-compensated Chassis Aim PID controller + Anti-Oscillation Hysteresis Hold
 * + Wide-Angle Lock & Stability Detection firing interlock.
 */
public final class ChassisAimController {
    private static final double HOLD_ENTER_RAD = Math.toRadians(1.2);
    private static final double HOLD_EXIT_RAD = Math.toRadians(2.0);
    private static final double HOLD_ENTER_RATE = 0.14;
    private static final double HOLD_EXIT_RATE = 0.28;
    private static final double I_ZONE_RAD = Math.toRadians(10.0);
    private static final double MAX_I_CONTRIB = 0.18;
    private static final double KS_RAMP_START_RAD = Math.toRadians(1.2);
    private static final double KS_RAMP_FULL_RAD = Math.toRadians(4.5);
    private static final double KS_MAX_FEEDFORWARD = 0.16;

    private double kP = 1.56;
    private double kI = 0.0;
    private double kD = 0.0965;
    private double kS = 0.0;
    private double maxTurn = 0.80;

    private double integral = 0.0;
    private double prevErrorSign = 0.0;
    private double lastErrorRad = 0.0;
    private double lastYawRateRadPerSec = 0.0;
    private double lastNominalTurn = 0.0;
    private double lastAppliedTurn = 0.0;
    private double stillSeconds = 0.0;
    private boolean holding = false;
    private boolean hasSample = false;

    public void loadFrom(ChassisPidData data) {
        if (data == null) return;
        setGains(data.kP, data.kI, data.kD, data.kS, data.maxTurn);
    }

    public void setGains(double kP, double kI, double kD, double kS, double maxTurn) {
        this.kP = Maths.clip(kP, 0.0, 10.0);
        this.kI = Maths.clip(kI, 0.0, 5.0);
        this.kD = Maths.clip(kD, 0.0, 3.0);
        this.kS = Maths.clip(kS, 0.0, 0.35);
        this.maxTurn = Maths.clip(maxTurn, 0.1, 1.0);
        reset();
    }

    public void reset() {
        integral = 0.0;
        prevErrorSign = 0.0;
        lastErrorRad = 0.0;
        lastYawRateRadPerSec = 0.0;
        lastNominalTurn = 0.0;
        lastAppliedTurn = 0.0;
        stillSeconds = 0.0;
        holding = false;
        hasSample = false;
    }

    /**
     * Computes CCW turn command [-maxTurn, maxTurn] toward targetHeadingRad.
     * Uses hysteresis holding, zero-crossing integral reset, and braking-aware kS gating
     * to prevent chattering and limit-cycle oscillations around the target.
     */
    public double updateTurn(double targetHeadingRad, double currentHeadingRad,
                             double yawRateRadPerSec, double dt, BatteryVoltage battery) {
        if (!Maths.finite(targetHeadingRad, currentHeadingRad, yawRateRadPerSec, dt)) {
            reset();
            return 0.0;
        }
        double safeDt = Maths.clip(dt, 1e-4, 0.25);
        double error = Maths.wrap(targetHeadingRad - currentHeadingRad);
        lastErrorRad = error;
        lastYawRateRadPerSec = yawRateRadPerSec;
        hasSample = true;

        // Stability detection timer
        if (Math.abs(yawRateRadPerSec) <= RobotConfig.CHASSIS_STILL_RATE_RAD_S) {
            stillSeconds += safeDt;
        } else {
            stillSeconds = 0.0;
        }

        // Hysteresis holding band eliminates micro-oscillations near target
        double absErr = Math.abs(error);
        double absRate = Math.abs(yawRateRadPerSec);
        if (holding) {
            if (absErr > HOLD_EXIT_RAD || absRate > HOLD_EXIT_RATE) {
                holding = false;
            }
        } else {
            if (absErr <= HOLD_ENTER_RAD && absRate <= HOLD_ENTER_RATE) {
                holding = true;
            }
        }

        if (holding) {
            integral = 0.0;
            prevErrorSign = 0.0;
            lastNominalTurn = 0.0;
            lastAppliedTurn = 0.0;
            return 0.0;
        }

        // Reset integral immediately on zero-crossing to eliminate overshoot windup
        double errSign = absErr > HOLD_ENTER_RAD ? Math.signum(error) : 0.0;
        if (errSign != 0.0 && prevErrorSign != 0.0 && errSign != prevErrorSign) {
            integral = 0.0;
        }
        if (errSign != 0.0) prevErrorSign = errSign;

        double maxI = kI > 1e-6 ? (MAX_I_CONTRIB / kI) : 0.0;
        if (kI > 1e-6 && absErr <= I_ZONE_RAD) {
            double candidate = Maths.clip(integral + error * safeDt, -maxI, maxI);
            double preview = kP * error + kI * candidate - kD * yawRateRadPerSec;
            boolean saturating = (preview > maxTurn && error > 0.0) || (preview < -maxTurn && error < 0.0);
            if (!saturating) integral = candidate;
        } else {
            integral = 0.0;
        }

        double pdTurn = kP * error + kI * integral - kD * yawRateRadPerSec;

        // Anti-oscillation kS gating:
        // Only apply static friction boost when outside hold band, NOT rapidly closing in,
        // and NOT opposing a PD braking command.
        double ffTurn = 0.0;
        if (kS > 0.0 && absErr > KS_RAMP_START_RAD) {
            double closingRate = Math.signum(error) * yawRateRadPerSec;
            boolean closingFast = closingRate > 0.35;
            boolean pdOpposesError = (pdTurn * error) < 0.0;
            if (!closingFast && !pdOpposesError) {
                double ksScale = Maths.clip((absErr - KS_RAMP_START_RAD) / (KS_RAMP_FULL_RAD - KS_RAMP_START_RAD), 0.0, 1.0);
                ffTurn = Math.copySign(Math.min(kS, KS_MAX_FEEDFORWARD) * ksScale, error);
            }
        }

        double nominal = Maths.clip(pdTurn + ffTurn, -maxTurn, maxTurn);
        lastNominalTurn = nominal;

        double applied = (RobotConfig.ENABLE_CHASSIS_VOLTAGE_COMP && battery != null)
                ? battery.dutyFromNominal(nominal, maxTurn)
                : nominal;
        lastAppliedTurn = Maths.clip(applied, -maxTurn, maxTurn);
        return lastAppliedTurn;
    }

    public boolean isHolding() {
        return holding;
    }

    public boolean isTightAimReady() {
        return hasSample
                && Math.abs(lastErrorRad) <= Math.toRadians(RobotConfig.TIGHT_AIM_TOL_DEG)
                && Math.abs(lastYawRateRadPerSec) <= RobotConfig.FIRE_MAX_YAW_RATE_RAD_S;
    }

    public boolean isWideAngleLocked() {
        return hasSample && Math.abs(lastErrorRad) <= Math.toRadians(RobotConfig.WIDE_AIM_TOL_DEG);
    }

    public boolean isChassisStable() {
        return hasSample && stillSeconds >= RobotConfig.CHASSIS_STILL_HOLD_SEC;
    }

    /** Wide-angle lock + stability detection firing interlock. */
    public boolean isAimReadyToFire() {
        return isTightAimReady() || (isWideAngleLocked() && isChassisStable());
    }

    public boolean isOutsideAbortAngle() {
        return hasSample && Math.abs(lastErrorRad) > Math.toRadians(RobotConfig.WIDE_AIM_ABORT_DEG);
    }

    public String waitingReason() {
        if (!hasSample) return "等待自瞄读数";
        if (isAimReadyToFire()) return holding ? "自瞄已锁稳" : "自瞄已锁定";
        if (!isWideAngleLocked()) {
            return String.format("对准中(差%+.1f°)", Math.toDegrees(lastErrorRad));
        }
        return String.format("宽角已入锁(差%+.1f°),等车停稳(%.0f°/s)",
                Math.toDegrees(lastErrorRad), Math.toDegrees(lastYawRateRadPerSec));
    }

    public double getKp() { return kP; }
    public double getKi() { return kI; }
    public double getKd() { return kD; }
    public double getKs() { return kS; }
    public double getMaxTurn() { return maxTurn; }
    public double getLastErrorRad() { return lastErrorRad; }
    public double getLastErrorDeg() { return Math.toDegrees(lastErrorRad); }
    public double getStillSeconds() { return stillSeconds; }
    public double getLastNominalTurn() { return lastNominalTurn; }
    public double getLastAppliedTurn() { return lastAppliedTurn; }
}
