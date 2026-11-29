package org.firstinspires.ftc.teamcode.v2.shooting;

import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore.FlywheelCalibrationData;
import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore.GridPointRecord;
import org.firstinspires.ftc.teamcode.v2.config.RobotConfig;
import org.firstinspires.ftc.teamcode.v2.core.Maths;
import org.firstinspires.ftc.teamcode.v2.localization.HybridLocalizer;
import org.firstinspires.ftc.teamcode.v2.shooting.ShotModel.ShotSolution;
import org.firstinspires.ftc.teamcode.v2.subsystems.ShooterMechanism;

import java.util.List;

/**
 * Pure Autonomous shooter &amp; feeder controller WITHOUT chassis auto-aim rotation.
 * Strictly shoots along the chassis heading aimed by PedroPathing while locking fixed
 * field-wide shot settings (3600 RPM, small pitch 0.47, big pitch 0.15), reversing transfer
 * for AUTO_PRE_OPEN_REVERSE_SEC (0.10 s) before opening gates, and enforcing 12 V compensated
 * flywheel speed readiness.
 */
public final class AutoShooter {
    private final ShooterMechanism shooter;
    private final HybridLocalizer localizer;
    private final ShotModel shotModel;
    private FlywheelCalibrationData fwCal;
    private boolean rightBlueGoal;

    private boolean preOpenReversing = false;
    private double preOpenReverseTimer = 0.0;
    private boolean firingActive = false;
    private double fireStableTimer = 0.0;
    private double fedSeconds = 0.0;
    private double lastFeedIntakePower = 0.0;
    private double lastFeedTransferPower = 0.0;
    private ShotSolution lastSolution = null;
    private String statusText = "待命";

    public AutoShooter(ShooterMechanism shooter, HybridLocalizer localizer,
                       ShotModel shotModel, FlywheelCalibrationData fwCal, boolean rightBlueGoal) {
        this.shooter = shooter;
        this.localizer = localizer;
        this.shotModel = shotModel != null ? shotModel : new ShotModel((List<GridPointRecord>) null);
        this.fwCal = fwCal;
        this.rightBlueGoal = rightBlueGoal;
    }

    public void setAllianceBlue(boolean rightBlueGoal) {
        this.rightBlueGoal = rightBlueGoal;
    }

    public void setFlywheelCalibration(FlywheelCalibrationData fwCal) {
        this.fwCal = fwCal;
    }

    public void resetSession() {
        preOpenReversing = false;
        preOpenReverseTimer = 0.0;
        firingActive = false;
        fireStableTimer = 0.0;
        fedSeconds = 0.0;
        lastFeedIntakePower = 0.0;
        lastFeedTransferPower = 0.0;
        statusText = "等待飞轮达速";
    }

    /**
     * Pre-spins the 12 V compensated flywheel at RobotConfig.AUTO_FIXED_RPM (3600) and locks
     * fixed pitches (small 0.47, big 0.15) with gates closed.
     */
    public ShotSolution preSpinForMecanumCenter(double mecFwdIn, double mecLeftIn, double dt) {
        if (shotModel == null || shooter == null) return null;
        double safeDt = Maths.clip(dt, 1e-4, 0.25);
        ShotSolution sol = shotModel.solvePreAimForMecanumCenter(mecFwdIn, mecLeftIn, rightBlueGoal, fwCal);
        lastSolution = sol;
        shooter.setGatesOpen(false);
        shooter.setPitches(RobotConfig.AUTO_FIXED_SMALL_PITCH, RobotConfig.AUTO_FIXED_BIG_PITCH);
        updateFlywheelMotor(RobotConfig.AUTO_FIXED_RPM, safeDt);
        statusText = shooter.isRpmReadyLatched() ? "预旋转达速" : "预旋转加速中";
        return sol;
    }

    /** Runs one frame of PP-angled shooting (no chassis auto-aim rotation) against HybridLocalizer. */
    public boolean updateHoldShoot(double dt, boolean holdShoot) {
        return updateHoldShoot(dt, holdShoot, RobotConfig.INTAKE_POWER, RobotConfig.TRANSFER_POWER);
    }

    /** Runs one frame of PP-angled shooting with explicit feed intake/transfer powers. */
    public boolean updateHoldShoot(double dt, boolean holdShoot,
                                   double feedIntakePower, double feedTransferPower) {
        if (localizer == null) return false;
        return stepHoldShoot(
                localizer.getForwardIn(),
                localizer.getLeftIn(),
                localizer.getHeadingRad(),
                dt,
                holdShoot,
                feedIntakePower,
                feedTransferPower);
    }

    /**
     * Deterministic pure-shooting step exposed for both live Auto loops and pure-JVM verification.
     * Never commands any chassis drive/rotation output; trusts PedroPathing's stopped chassis heading.
     */
    public boolean stepHoldShoot(double mecFwdIn, double mecLeftIn, double chassisHeadingRad,
                                 double dt, boolean holdShoot) {
        return stepHoldShoot(mecFwdIn, mecLeftIn, chassisHeadingRad, dt, holdShoot,
                RobotConfig.INTAKE_POWER, RobotConfig.TRANSFER_POWER);
    }

    /**
     * Deterministic pure-shooting step with explicit intake/transfer feed powers while gates are open.
     */
    public boolean stepHoldShoot(double mecFwdIn, double mecLeftIn, double chassisHeadingRad,
                                 double dt, boolean holdShoot,
                                 double feedIntakePower, double feedTransferPower) {
        double safeDt = Maths.clip(dt, 1e-4, 0.25);
        double safeIntake = Maths.clip(feedIntakePower, -1.0, 1.0);
        double safeTransfer = Maths.clip(feedTransferPower, -1.0, 1.0);
        double[] launchPt = RobotConfig.computeSmallBallLaunchPoint(mecFwdIn, mecLeftIn, chassisHeadingRad);
        lastSolution = shotModel.solveForLaunchPoint(launchPt[0], launchPt[1], rightBlueGoal, fwCal);

        double targetRpm = RobotConfig.AUTO_FIXED_RPM;
        double smallPitch = RobotConfig.AUTO_FIXED_SMALL_PITCH;
        double bigPitch = RobotConfig.AUTO_FIXED_BIG_PITCH;

        if (shooter != null) {
            shooter.setPitches(smallPitch, bigPitch);
            updateFlywheelMotor(targetRpm, safeDt);
        }

        boolean rpmReady = shooter == null || shooter.isRpmReadyLatched();
        double preReverseSec = Math.max(0.0, RobotConfig.AUTO_PRE_OPEN_REVERSE_SEC);

        if (!firingActive && !preOpenReversing) {
            if (holdShoot && rpmReady) {
                if (preReverseSec > 0.0) {
                    preOpenReversing = true;
                    preOpenReverseTimer = 0.0;
                } else {
                    firingActive = true;
                }
            }
        } else if (preOpenReversing) {
            if (!holdShoot) {
                preOpenReversing = false;
                preOpenReverseTimer = 0.0;
            } else {
                preOpenReverseTimer += safeDt;
                if (preOpenReverseTimer >= preReverseSec) {
                    preOpenReversing = false;
                    preOpenReverseTimer = 0.0;
                    firingActive = true;
                }
            }
        } else {
            if (!holdShoot) {
                firingActive = false;
            }
        }

        if (firingActive) {
            fedSeconds += safeDt;
            lastFeedIntakePower = safeIntake;
            lastFeedTransferPower = safeTransfer;
            statusText = "★按PP航向发射中★";
            if (shooter != null) {
                shooter.setGatesOpen(true);
                shooter.setIntakeTransfer(safeIntake, safeTransfer);
            }
        } else if (preOpenReversing) {
            lastFeedIntakePower = 0.0;
            lastFeedTransferPower = RobotConfig.AUTO_PRE_OPEN_REVERSE_POWER;
            statusText = "开闸前通道反转(0.1s)";
            if (shooter != null) {
                shooter.setGatesOpen(false);
                shooter.setIntakeTransfer(0.0, RobotConfig.AUTO_PRE_OPEN_REVERSE_POWER);
            }
        } else {
            lastFeedIntakePower = 0.0;
            lastFeedTransferPower = 0.0;
            statusText = !holdShoot ? "未请求发射" : "等飞轮达速";
            if (shooter != null) {
                shooter.setGatesOpen(false);
                shooter.setIntakeTransfer(0.0, 0.0);
            }
        }
        return firingActive;
    }

    /** Closes gates, stops intake/transfer, and optionally stops the flywheel. */
    public void releaseShoot(boolean stopFlywheel) {
        preOpenReversing = false;
        preOpenReverseTimer = 0.0;
        firingActive = false;
        fireStableTimer = 0.0;
        lastFeedIntakePower = 0.0;
        lastFeedTransferPower = 0.0;
        if (shooter != null) {
            shooter.setGatesOpen(false);
            shooter.setIntakeTransfer(0.0, 0.0);
            if (stopFlywheel) {
                updateFlywheelMotor(0.0, 0.02);
            }
        }
        statusText = "已收枪";
    }

    private void updateFlywheelMotor(double targetRpm, double dt) {
        if (shooter == null) return;
        if (shooter.hasFlywheelEncoder()) {
            shooter.updateFlywheel(targetRpm, dt);
        } else {
            shooter.applyFlywheelClosedLoop(targetRpm, dt);
        }
    }

    public boolean isPreOpenReversing() {
        return preOpenReversing;
    }

    public double getPreOpenReverseTimer() {
        return preOpenReverseTimer;
    }

    public boolean isFiringActive() {
        return firingActive;
    }

    public double getFedSeconds() {
        return fedSeconds;
    }

    public double getLastFeedIntakePower() {
        return lastFeedIntakePower;
    }

    public double getLastFeedTransferPower() {
        return lastFeedTransferPower;
    }

    public ShotSolution getLastSolution() {
        return lastSolution;
    }

    public String getStatusText() {
        return statusText;
    }
}
