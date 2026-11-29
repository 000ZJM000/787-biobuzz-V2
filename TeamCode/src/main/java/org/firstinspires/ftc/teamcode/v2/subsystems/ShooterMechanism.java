package org.firstinspires.ftc.teamcode.v2.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore.FlywheelCalibrationData;
import org.firstinspires.ftc.teamcode.v2.config.RobotConfig;
import org.firstinspires.ftc.teamcode.v2.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.v2.core.ControlLoop;
import org.firstinspires.ftc.teamcode.v2.core.Maths;

import java.util.Locale;

/**
 * Unified shooter flywheel, dual pitch, dual gate, intake, transfer, and shovel controller.
 *
 * Flywheel control modes:
 * - Path A (when calibrated by OpMode 04): 12 V quadratic voltage-feedforward curve V(r) = kS + kV*r + kQ*r^2
 *   + normalized 12 V PID + overspeed coast + exact duty = V_cmd / V_bat compensation.
 * - Path B (pre-calibration fallback): Teleop01 PD + kF with 12 V ratio scaling.
 */
public final class ShooterMechanism {
    private static final String TAG = "BioBuzzV2Shooter";
    private static final double OVERSPEED_COAST_RPM = 90.0;
    private static final double INTEGRAL_12V_ZONE_RPM = 220.0;
    private static final double INTEGRAL_12V_LIMIT = 0.12;
    private static final double RECOVERY_DEADBAND_RPM = 70.0;
    private static final double RECOVERY_FULL_RPM = 180.0;
    private static final double OPEN_LOOP_DUTY_RAMP_PER_SEC = 2.5;

    private final DcMotorEx shooter0, shooter1;
    private final DcMotorEx intakeMotor, transferMotor;
    private final Servo smallGateServo, bigGateServo;
    private final Servo smallPitchServo1, smallPitchServo2, bigPitchServo;
    private final Servo shovelRightServo, shovelLeftServo;
    private final BatteryVoltage battery;

    // Fallback Teleop01 gains
    private double kP = RobotConfig.FLYWHEEL_KP;
    private double kI = RobotConfig.FLYWHEEL_KI;
    private double kD = RobotConfig.FLYWHEEL_KD;
    private double kF = RobotConfig.FLYWHEEL_KF;

    // Calibrated 12V quadratic voltage feedforward model + normalized 12V PID
    private boolean voltageModelCalibrated = false;
    private double refRpm = 5200.0;
    private double kSVolts = 0.45;
    private double kVVolts = 10.5;
    private double kQVolts = 0.0;

    private boolean pid12vCalibrated = false;
    private double pid12vKp = 2.0;
    private double pid12vKi = 1.2;
    private double pid12vKd = 0.01;
    private boolean recoveryBoostEnabled = true;

    private double filteredRpm = 0.0;
    private double accelRpmPerSec = 0.0;
    private double lastError = 0.0;
    private double integralError = 0.0;
    private double integral12v = 0.0;
    private double lastFeedforwardVolts = 0.0;
    private double lastDeliveredVolts = 0.0;
    private double lastNominalPower = 0.0;
    private double lastAppliedPower = 0.0;
    private boolean rpmReadyLatched = false;
    private boolean gatesOpen = false;
    private double currentSmallPitch = RobotConfig.DEFAULT_SMALL_PITCH;
    private double currentBigPitch = RobotConfig.DEFAULT_BIG_PITCH;
    private boolean shovelHigh = true;

    public ShooterMechanism(HardwareMap map, BatteryVoltage battery) {
        this.battery = battery != null ? battery : new BatteryVoltage(map);

        shooter0 = initMotor(map, RobotConfig.SHOOTER_ENCODER, RobotConfig.SHOOTER_ENCODER_DIR, DcMotor.ZeroPowerBehavior.FLOAT);
        shooter1 = initMotor(map, RobotConfig.SHOOTER_FOLLOWER, RobotConfig.SHOOTER_FOLLOWER_DIR, DcMotor.ZeroPowerBehavior.FLOAT);
        intakeMotor = initMotor(map, RobotConfig.INTAKE_MOTOR, RobotConfig.INTAKE_DIR, DcMotor.ZeroPowerBehavior.BRAKE);
        transferMotor = initMotor(map, RobotConfig.TRANSFER_MOTOR, RobotConfig.TRANSFER_DIR, DcMotor.ZeroPowerBehavior.BRAKE);

        smallGateServo = tryServo(map, RobotConfig.SMALL_GATE_SERVO);
        bigGateServo = tryServo(map, RobotConfig.BIG_GATE_SERVO);
        smallPitchServo1 = tryServo(map, RobotConfig.SMALL_PITCH_SERVO_1);
        smallPitchServo2 = tryServo(map, RobotConfig.SMALL_PITCH_SERVO_2);
        bigPitchServo = tryServo(map, RobotConfig.BIG_PITCH_SERVO);
        shovelRightServo = tryServo(map, RobotConfig.SHOVEL_RIGHT_SERVO);
        shovelLeftServo = tryServo(map, RobotConfig.SHOVEL_LEFT_SERVO);

        setGatesOpen(false);
        setPitches(currentSmallPitch, currentBigPitch);
        setShovelHigh(true);
    }

    private static DcMotorEx initMotor(HardwareMap map, String name,
                                       com.qualcomm.robotcore.hardware.DcMotorSimple.Direction dir,
                                       DcMotor.ZeroPowerBehavior zero) {
        if (map == null || name == null) return null;
        try {
            DcMotorEx motor = map.tryGet(DcMotorEx.class, name);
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

    private static Servo tryServo(HardwareMap map, String name) {
        if (map == null || name == null) return null;
        try {
            return map.tryGet(Servo.class, name);
        } catch (RuntimeException failure) {
            RobotLog.ww(TAG, "Servo %s unavailable: %s", name, failure.toString());
            return null;
        }
    }

    public void applyFlywheelConfig(FlywheelCalibrationData fw) {
        if (fw == null) return;
        setPidF(fw.kP, fw.kI, fw.kD, fw.kF);
        if (fw.voltageModelCalibrated && isValidVoltageModel(fw.refRpm, fw.kSVolts, fw.kVVolts, fw.kQVolts)) {
            setVoltageModel(fw.refRpm, fw.kSVolts, fw.kVVolts, fw.kQVolts);
        } else {
            voltageModelCalibrated = false;
        }
        pid12vCalibrated = fw.pid12vCalibrated;
        setPid12v(fw.pid12vKp, fw.pid12vKi, fw.pid12vKd);
    }

    public void setPidF(double kP, double kI, double kD, double kF) {
        this.kP = Maths.clip(kP, 0.0, 0.05);
        this.kI = Maths.clip(kI, 0.0, 0.05);
        this.kD = Maths.clip(kD, 0.0, 0.05);
        this.kF = Maths.clip(kF, 0.0, 0.01);
    }

    public static boolean isValidVoltageModel(double refRpm, double kS, double kV, double kQ) {
        return Maths.finite(refRpm, kS, kV, kQ)
                && refRpm >= 1000.0 && refRpm <= 8000.0
                && kS >= 0.0 && kS <= 5.0
                && kV > 0.5
                && kQ >= 0.0
                && (kS + kV + kQ) <= 16.5;
    }

    public void setVoltageModel(double refRpm, double kS, double kV, double kQ) {
        if (!isValidVoltageModel(refRpm, kS, kV, kQ)) return;
        this.refRpm = refRpm;
        this.kSVolts = kS;
        this.kVVolts = kV;
        this.kQVolts = kQ;
        this.voltageModelCalibrated = true;
    }

    public void setPid12v(double kP, double kI, double kD) {
        this.pid12vKp = Maths.clip(kP, 0.0, 8.0);
        this.pid12vKi = Maths.clip(kI, 0.0, 8.0);
        this.pid12vKd = Maths.clip(kD, 0.0, 0.5);
    }

    public void setRecoveryBoostEnabled(boolean enabled) {
        this.recoveryBoostEnabled = enabled;
    }

    /** Pure math helper: computes calibrated 12 V feedforward voltage for target RPM. */
    public double voltsForRpm(double rpm) {
        if (!Double.isFinite(rpm) || rpm <= 0.0) return 0.0;
        if (voltageModelCalibrated) {
            double r = rpm / Math.max(1000.0, refRpm);
            return Math.max(0.0, kSVolts + r * (kVVolts + r * kQVolts));
        }
        return BatteryVoltage.NOMINAL_VOLTS * Maths.clip(kF * rpm, 0.0, 1.0);
    }

    /** Updates filtered RPM and acceleration without altering motor output (used in open-loop calibration). */
    public void sampleFlywheel(double dt) {
        sampleFlywheelWithSimulatedRpm(readRawRpm(), dt);
    }

    /** Pure-logic sampler exposed for unit testing with synthetic RPM readings. */
    public void sampleFlywheelWithSimulatedRpm(double rawRpm, double dt) {
        double safeDt = Maths.clip(dt, 1e-4, 0.25);
        if (!Double.isFinite(rawRpm)) return;
        double priorRpm = filteredRpm;
        double alpha = safeDt / (0.015 + safeDt);
        filteredRpm += alpha * (rawRpm - filteredRpm);
        double rawAccel = (filteredRpm - priorRpm) / safeDt;
        double accelAlpha = safeDt / (0.045 + safeDt);
        accelRpmPerSec += accelAlpha * (rawAccel - accelRpmPerSec);
    }

    /** Commands ramp-limited open-loop voltage [0, V_bat] for 12 V curve identification. */
    public void commandOpenLoopVolts(double targetVolts, double dt) {
        double safeDt = Maths.clip(dt, 1e-4, 0.25);
        double vBat = Math.max(BatteryVoltage.MIN_SAFE_VOLTS, battery.volts());
        double desiredDuty = Maths.clip(targetVolts / vBat, 0.0, RobotConfig.FLYWHEEL_MAX_POWER);
        double maxStep = OPEN_LOOP_DUTY_RAMP_PER_SEC * safeDt;
        double duty = Maths.clip(lastAppliedPower + Maths.clip(desiredDuty - lastAppliedPower, -maxStep, maxStep),
                0.0, RobotConfig.FLYWHEEL_MAX_POWER);
        lastFeedforwardVolts = duty * vBat;
        lastNominalPower = vBat * duty / BatteryVoltage.NOMINAL_VOLTS;
        lastDeliveredVolts = duty * vBat;
        lastAppliedPower = duty;
        writeFlywheelPower(duty);
    }

    /** Cuts flywheel power to zero to coast-drop RPM during ball-recovery PID calibration. */
    public void pulseCoast() {
        lastAppliedPower = 0.0;
        lastDeliveredVolts = 0.0;
        lastNominalPower = 0.0;
        writeFlywheelPower(0.0);
    }

    /**
     * Closed-loop flywheel control with real 12 V voltage-curve feedforward + battery compensation.
     * Passing targetRpm <= 0 stops the flywheel safely and clears ready latch.
     */
    public void updateFlywheel(double targetRpm, double dt) {
        double safeDt = Maths.clip(dt, 1e-4, 0.25);
        sampleFlywheel(safeDt);
        applyFlywheelClosedLoop(targetRpm, safeDt);
    }

    /** Applies closed-loop flywheel control from current filteredRpm (also callable in pure-JVM tests). */
    public void applyFlywheelClosedLoop(double targetRpm, double dt) {
        double safeDt = Maths.clip(dt, 1e-4, 0.25);
        if (!Double.isFinite(targetRpm) || targetRpm <= 0.0) {
            lastError = 0.0;
            integralError = 0.0;
            integral12v = 0.0;
            lastFeedforwardVolts = 0.0;
            lastDeliveredVolts = 0.0;
            lastNominalPower = 0.0;
            lastAppliedPower = 0.0;
            rpmReadyLatched = false;
            writeFlywheelPower(0.0);
            return;
        }

        double safeTarget = Maths.clip(targetRpm, 0.0, 6000.0);
        double err = safeTarget - filteredRpm;
        double vBat = Math.max(BatteryVoltage.MIN_SAFE_VOLTS, battery.volts());

        if (voltageModelCalibrated) {
            double ffVolts = voltsForRpm(safeTarget);
            lastFeedforwardVolts = ffVolts;

            // Overspeed coasting prevents banging against inertia
            if (err < -OVERSPEED_COAST_RPM) {
                integral12v = Math.min(integral12v, 0.0);
                lastNominalPower = 0.0;
                lastDeliveredVolts = 0.0;
                lastAppliedPower = 0.0;
                writeFlywheelPower(0.0);
            } else {
                double eNorm = err / Math.max(1000.0, refRpm);
                double aNorm = Maths.clip(accelRpmPerSec / Math.max(1000.0, refRpm), -2.5, 2.5);
                double baseDuty = ffVolts / BatteryVoltage.NOMINAL_VOLTS + pid12vKp * eNorm - pid12vKd * aNorm;
                boolean inIZone = Math.abs(err) <= INTEGRAL_12V_ZONE_RPM;
                double maxDuty12v = vBat / BatteryVoltage.NOMINAL_VOLTS;

                if (inIZone) {
                    double candI = Maths.clip(integral12v + pid12vKi * eNorm * safeDt,
                            -INTEGRAL_12V_LIMIT, INTEGRAL_12V_LIMIT);
                    double req = baseDuty + candI;
                    if ((req <= maxDuty12v || candI <= integral12v) && (req >= 0.0 || candI >= integral12v)) {
                        integral12v = candI;
                    }
                } else {
                    integral12v = Maths.clip(integral12v, -INTEGRAL_12V_LIMIT, INTEGRAL_12V_LIMIT);
                }

                double cmdDuty12v = baseDuty + integral12v;
                double vCmd = BatteryVoltage.NOMINAL_VOLTS * cmdDuty12v;
                if (recoveryBoostEnabled && err > RECOVERY_DEADBAND_RPM && vCmd < vBat) {
                    double frac = Maths.clip((err - RECOVERY_DEADBAND_RPM)
                            / (RECOVERY_FULL_RPM - RECOVERY_DEADBAND_RPM), 0.0, 1.0);
                    vCmd += frac * (vBat - vCmd);
                }
                vCmd = Maths.clip(vCmd, 0.0, vBat);
                double duty = Maths.clip(vCmd / vBat, 0.0, RobotConfig.FLYWHEEL_MAX_POWER);
                lastNominalPower = vCmd / BatteryVoltage.NOMINAL_VOLTS;
                lastDeliveredVolts = duty * vBat;
                lastAppliedPower = duty;
                writeFlywheelPower(duty);
            }
        } else {
            double dErr = (err - lastError) / safeDt;
            lastError = err;
            if (kI > 0.0 && Math.abs(err) < 600.0) {
                integralError = Maths.clip(integralError + err * safeDt, -5000.0, 5000.0);
            } else {
                integralError = 0.0;
            }
            double nominal = kF * safeTarget + kP * err + kI * integralError + kD * dErr;
            nominal = Maths.clip(nominal, RobotConfig.FLYWHEEL_MIN_POWER, RobotConfig.FLYWHEEL_MAX_POWER);
            lastFeedforwardVolts = BatteryVoltage.NOMINAL_VOLTS * Maths.clip(kF * safeTarget, 0.0, 1.0);
            lastNominalPower = nominal;

            double output = RobotConfig.ENABLE_FLYWHEEL_VOLTAGE_COMP
                    ? battery.dutyFromNominal(nominal, RobotConfig.FLYWHEEL_MAX_POWER)
                    : nominal;
            output = Maths.clip(output, RobotConfig.FLYWHEEL_MIN_POWER, RobotConfig.FLYWHEEL_MAX_POWER);
            lastDeliveredVolts = output * vBat;
            lastAppliedPower = output;
            writeFlywheelPower(output);
        }

        double absErr = Math.abs(err);
        if (rpmReadyLatched) {
            if (absErr > RobotConfig.RPM_EXIT_ERR) rpmReadyLatched = false;
        } else {
            if (absErr < RobotConfig.RPM_ENTER_ERR) rpmReadyLatched = true;
        }
    }

    /** Reads unsigned flywheel RPM directly from shooter0 encoder without applying closed-loop control. */
    public double readRawRpm() {
        if (shooter0 == null) return 0.0;
        try {
            double vel = shooter0.getVelocity();
            if (!Double.isFinite(vel)) return filteredRpm;
            return Math.abs(vel) * 60.0 / RobotConfig.SHOOTER_TICKS_PER_REV;
        } catch (RuntimeException failure) {
            return filteredRpm;
        }
    }

    /** Writes raw motor power directly to both flywheel motors (no 12 V battery scaling). */
    public void setFlywheelRawPower(double power) {
        double p = Maths.clip(power, -1.0, 1.0);
        double vBat = Math.max(BatteryVoltage.MIN_SAFE_VOLTS, battery.volts());
        lastNominalPower = p;
        lastDeliveredVolts = p * vBat;
        lastAppliedPower = p;
        writeFlywheelPower(p);
    }

    private void writeFlywheelPower(double power) {
        double p = Maths.clip(power, -1.0, 1.0);
        if (shooter0 != null) {
            try { shooter0.setPower(p); } catch (RuntimeException ignored) {}
        }
        if (shooter1 != null) {
            try { shooter1.setPower(p); } catch (RuntimeException ignored) {}
        }
    }

    public double maxAchievableRpmAtBattery() {
        if (voltageModelCalibrated) {
            double targetVolts = 0.96 * Math.max(BatteryVoltage.MIN_SAFE_VOLTS, battery.volts());
            double v = Math.max(0.0, targetVolts - kSVolts);
            double denom = kVVolts + Math.sqrt(kVVolts * kVVolts + 4.0 * kQVolts * v);
            double r = denom > 1e-6 ? (2.0 * v / denom) : 0.0;
            return Maths.clip(refRpm * r, 1500.0, 6000.0);
        }
        double kf = Math.max(1e-5, kF);
        double maxNominal = battery.nominalFromDuty(RobotConfig.FLYWHEEL_MAX_POWER);
        return Maths.clip(maxNominal / kf, 2500.0, 6000.0);
    }

    public void setGatesOpen(boolean open) {
        gatesOpen = open;
        setServoPos(smallGateServo, open ? RobotConfig.GATE_SMALL_OPEN : RobotConfig.GATE_SMALL_CLOSED);
        setServoPos(bigGateServo, open ? RobotConfig.GATE_BIG_OPEN : RobotConfig.GATE_BIG_CLOSED);
    }

    public void setPitches(double smallPitch, double bigPitch) {
        double s = Maths.clip(smallPitch, RobotConfig.PITCH_MIN, RobotConfig.PITCH_MAX);
        double b = Maths.clip(bigPitch, RobotConfig.PITCH_MIN, RobotConfig.PITCH_MAX);
        currentSmallPitch = s;
        currentBigPitch = b;
        setServoPos(smallPitchServo1, s);
        setServoPos(smallPitchServo2, RobotConfig.SMALL_PITCH_MIRROR ? (1.0 - s) : s);
        setServoPos(bigPitchServo, b);
    }

    public void setIntakeTransfer(double intakePower, double transferPower) {
        double ip = Maths.clip(intakePower, -1.0, 1.0);
        double tp = Maths.clip(transferPower, -1.0, 1.0);
        if (intakeMotor != null) {
            try { intakeMotor.setPower(ip); } catch (RuntimeException ignored) {}
        }
        if (transferMotor != null) {
            try { transferMotor.setPower(tp); } catch (RuntimeException ignored) {}
        }
    }

    public void setShovelHigh(boolean high) {
        shovelHigh = high;
        setServoPos(shovelRightServo, high ? RobotConfig.SHOVEL_RIGHT_UP : RobotConfig.SHOVEL_RIGHT_DOWN);
        setServoPos(shovelLeftServo, high ? RobotConfig.SHOVEL_LEFT_UP : RobotConfig.SHOVEL_LEFT_DOWN);
    }

    public void toggleShovel() {
        setShovelHigh(!shovelHigh);
    }

    private static void setServoPos(Servo servo, double pos) {
        if (servo == null || !Double.isFinite(pos)) return;
        try {
            servo.setPosition(Maths.clip(pos, 0.0, 1.0));
        } catch (RuntimeException ignored) {
            // Do not crash match if servo bus briefly glitches.
        }
    }

    public void stopAll() {
        ControlLoop.safeStop("flywheel", new Runnable() {
            @Override public void run() { updateFlywheel(0.0, 0.02); }
        });
        ControlLoop.safeStop("intake_transfer", new Runnable() {
            @Override public void run() { setIntakeTransfer(0.0, 0.0); }
        });
        ControlLoop.safeStop("gates", new Runnable() {
            @Override public void run() { setGatesOpen(false); }
        });
    }

    public void resetFilteredRpm() {
        filteredRpm = 0.0;
        accelRpmPerSec = 0.0;
        integral12v = 0.0;
        integralError = 0.0;
    }

    public double getKp() { return kP; }
    public double getKi() { return kI; }
    public double getKd() { return kD; }
    public double getKf() { return kF; }
    public boolean isVoltageModelCalibrated() { return voltageModelCalibrated; }
    public boolean isPid12vCalibrated() { return pid12vCalibrated; }
    public double[] getPid12vGains() { return new double[]{pid12vKp, pid12vKi, pid12vKd}; }
    public double getFeedforwardVolts() { return lastFeedforwardVolts; }
    public double getDeliveredVolts() { return lastDeliveredVolts; }
    public double getFilteredRpm() { return filteredRpm; }
    public double getAccelRpmPerSec() { return accelRpmPerSec; }
    public double getLastNominalPower() { return lastNominalPower; }
    public double getLastAppliedPower() { return lastAppliedPower; }
    public boolean isRpmReadyLatched() { return rpmReadyLatched; }
    public boolean isGatesOpen() { return gatesOpen; }
    public double getCurrentSmallPitch() { return currentSmallPitch; }
    public double getCurrentBigPitch() { return currentBigPitch; }
    public boolean isShovelHigh() { return shovelHigh; }
    public boolean hasFlywheelEncoder() { return shooter0 != null; }
    public boolean hasSmallPitch1() { return smallPitchServo1 != null; }
    public boolean hasSmallPitch2() { return smallPitchServo2 != null; }
    public boolean hasBigPitch() { return bigPitchServo != null; }

    public String getVoltageModelSummary() {
        if (!voltageModelCalibrated) return "未标定(用kF估算,建议先跑04)";
        return String.format(Locale.US, "已标定12V曲线(kS=%.2f kV=%.2f kQ=%.2f)", kSVolts, kVVolts, kQVolts);
    }

    public String pitchServoStatus() {
        return String.format(Locale.US, "s2:%s s3:%s | s0:%s",
                smallPitchServo1 != null ? "OK" : "缺",
                smallPitchServo2 != null ? "OK" : "缺",
                bigPitchServo != null ? "OK" : "缺");
    }
}
