package org.firstinspires.ftc.teamcode.v2.shooting;

import org.firstinspires.ftc.teamcode.v2.config.RobotConfig;
import org.firstinspires.ftc.teamcode.v2.core.Maths;

/**
 * Shared Teleop01 shooter flywheel PD+kF loop, firing interlock state machine,
 * gate/pitch constants, and intake/transfer feed powers so Teleop01 and
 * GridShotCalibrationOpMode share identical shooting behavior.
 */
public final class Teleop01ShooterLogic {
    public static final double TICKS_PER_REV = RobotConfig.SHOOTER_TICKS_PER_REV;

    public static final double DEFAULT_KP = 0.00199;
    public static final double DEFAULT_KD = 0.00024;
    public static final double DEFAULT_KF = 0.00020;
    public static final double MIN_POWER = -0.1;
    public static final double MAX_POWER = 1.0;

    public static final double RPM_LOWPASS_ALPHA = 0.4;
    public static final double RPM_ENTER_ERR = 150.0;
    public static final double RPM_EXIT_ERR = 200.0;
    public static final double ENTER_STABLE_TIME = 0.10;

    public static final double RT_AIM_THRESHOLD = 0.50;
    public static final double RT_RELEASE_THRESHOLD = 0.50;
    public static final double RT_FIRE_THRESHOLD = 0.85;
    public static final double LT_AIM_THRESHOLD = 0.50;
    public static final double COMBO_TRIGGER_THRESHOLD = LT_AIM_THRESHOLD;
    public static final double ORIGINAL_AIM_FIRE_TOL_RAD = 0.07;

    public static final double GATE_SMALL_CLOSED = 0.00;
    public static final double GATE_SMALL_OPEN = 0.19;
    public static final double GATE_BIG_CLOSED = 0.09;
    public static final double GATE_BIG_OPEN = 0.00;
    public static final double PITCH_MIN = 0.0;
    public static final double PITCH_MAX = 1.0;
    public static final boolean PITCH_MIRROR = true;

    public static final double INTAKE_FEED_POWER = RobotConfig.INTAKE_POWER;
    public static final double TRANSFER_FEED_POWER = RobotConfig.TELEOP_TRANSFER_POWER;

    private Teleop01ShooterLogic() {}

    /** Converts encoder ticks/sec from shooter0 into unsigned RPM. */
    public static double rawRpmFromVelocity(double ticksPerSec) {
        return Double.isFinite(ticksPerSec) ? Math.abs(ticksPerSec) * 60.0 / TICKS_PER_REV : 0.0;
    }

    /** Exact Teleop01 raw flywheel PD + kF loop (no 12 V voltage scaling or coast override). */
    public static final class FlywheelLoop {
        private double kP = DEFAULT_KP;
        private double kD = DEFAULT_KD;
        private double kF = DEFAULT_KF;

        private double filteredRpm = 0.0;
        private double lastError = 0.0;
        private boolean rpmReadyLatched = false;
        private double lastPower = 0.0;
        private double lastRawRpm = 0.0;
        private double lastTargetRpm = 0.0;

        /** Steps the Teleop01 flywheel controller for one frame and returns clipped motor power. */
        public double step(double targetRpm, double rawRpm, double dt) {
            double safeDt = Math.max(Double.isFinite(dt) ? dt : 1e-4, 1e-4);
            lastRawRpm = Double.isFinite(rawRpm) ? rawRpm : 0.0;
            filteredRpm += RPM_LOWPASS_ALPHA * (lastRawRpm - filteredRpm);

            if (!Double.isFinite(targetRpm) || targetRpm <= 0.0) {
                lastTargetRpm = 0.0;
                lastError = 0.0;
                rpmReadyLatched = false;
                lastPower = 0.0;
                return 0.0;
            }

            lastTargetRpm = targetRpm;
            double sErr = targetRpm - filteredRpm;
            double sDErr = (sErr - lastError) / safeDt;
            lastError = sErr;

            double sPower = Maths.clip(kF * targetRpm + kP * sErr + kD * sDErr, MIN_POWER, MAX_POWER);
            lastPower = sPower;

            double rpmAbsErr = Math.abs(sErr);
            if (rpmReadyLatched) {
                if (rpmAbsErr > RPM_EXIT_ERR) rpmReadyLatched = false;
            } else {
                if (rpmAbsErr < RPM_ENTER_ERR) rpmReadyLatched = true;
            }
            return sPower;
        }

        /** Clears ready latch when switching to a target outside the RPM enter band. */
        public void resetLatchIfOutsideEnterBand(double targetRpm) {
            if (!Double.isFinite(targetRpm) || Math.abs(targetRpm - filteredRpm) >= RPM_ENTER_ERR) {
                rpmReadyLatched = false;
            }
        }

        /** Resets controller error/latch/output while preserving filtered RPM estimate. */
        public void reset() {
            lastError = 0.0;
            rpmReadyLatched = false;
            lastPower = 0.0;
            lastTargetRpm = 0.0;
        }

        /** Resets all state including filtered RPM. */
        public void resetAll() {
            filteredRpm = 0.0;
            lastRawRpm = 0.0;
            reset();
        }

        public void setGains(double kP, double kD, double kF) {
            if (Double.isFinite(kP)) this.kP = kP;
            if (Double.isFinite(kD)) this.kD = kD;
            if (Double.isFinite(kF)) this.kF = kF;
        }

        public double getKp() { return kP; }
        public double getKd() { return kD; }
        public double getKf() { return kF; }
        public double getFilteredRpm() { return filteredRpm; }
        public double getLastPower() { return lastPower; }
        public double getLastRawRpm() { return lastRawRpm; }
        public double getLastTargetRpm() { return lastTargetRpm; }
        public boolean isRpmReadyLatched() { return rpmReadyLatched; }
    }

    /** Output snapshot for decoupled Teleop01 LT-aim and RT-shoot control. */
    public static final class FireControlResult {
        public final boolean ltAiming;
        public final boolean firingActive;
        public final double stableTimer;
        public final double intakePower;
        public final double transferPower;

        FireControlResult(boolean ltAiming, boolean firingActive, double stableTimer,
                          double intakePower, double transferPower) {
            this.ltAiming = ltAiming;
            this.firingActive = firingActive;
            this.stableTimer = stableTimer;
            this.intakePower = intakePower;
            this.transferPower = transferPower;
        }
    }

    /**
     * Pure-Java decoupled firing and feed-channel state machine:
     * - LT (> 0.50) only controls chassis auto-aim (never triggers firing or transfer reverse)
     * - RT (>= 0.85 enter / >= 0.50 hold) and RB fire solely on flywheel RPM ready latch,
     *   with zero aim lock and zero coupling to LT.
     */
    public static final class FireStateMachine {
        public boolean firingActive = false;
        public double stableTimer = 0.0;

        public void reset() {
            firingActive = false;
            stableTimer = 0.0;
        }

        public FireControlResult step(double lt, double rt, boolean rbFire, boolean lbHeld,
                                      boolean gp2LtReverse, boolean gp2RtReverse,
                                      boolean rpmReadyLatched, double dt) {
            double safeDt = Math.max(Double.isFinite(dt) ? dt : 0.0, 0.0);
            double safeLt = Double.isFinite(lt) ? lt : 0.0;
            double safeRt = Double.isFinite(rt) ? rt : 0.0;

            boolean ltAiming = safeLt > LT_AIM_THRESHOLD;
            boolean rtFireRequest = safeRt >= RT_FIRE_THRESHOLD;
            boolean rtHeld = safeRt >= RT_RELEASE_THRESHOLD;

            if (!firingActive) {
                boolean enterable = rtFireRequest && rpmReadyLatched;
                if (enterable || (rbFire && rpmReadyLatched)) {
                    stableTimer += safeDt;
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

            double intakePower = 0.0;
            double transferPower = 0.0;
            if (firingActive || lbHeld) {
                intakePower = INTAKE_FEED_POWER;
                transferPower = TRANSFER_FEED_POWER;
            }
            if (gp2LtReverse) intakePower = -RobotConfig.GP2_REVERSE_POWER;
            if (gp2RtReverse) transferPower = -RobotConfig.GP2_REVERSE_POWER;

            return new FireControlResult(ltAiming, firingActive, stableTimer, intakePower, transferPower);
        }
    }
}
