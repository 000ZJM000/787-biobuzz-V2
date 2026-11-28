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
 * Pure Autonomous shooter & feeder controller WITHOUT chassis auto-aim rotation.
 * Strictly shoots along the chassis heading aimed by PedroPathing while still computing
 * small-ball-priority ShotModel RPM & dual-pitch settings and enforcing 12 V compensated
 * flywheel speed readiness before opening dual gates and feeding balls.
 */
public final class AutoShooter {
    private final ShooterMechanism shooter;
    private final HybridLocalizer localizer;
    private final ShotModel shotModel;
    private FlywheelCalibrationData fwCal;
    private boolean rightBlueGoal;

    private boolean firingActive = false;
    private double fireStableTimer = 0.0;
    private double fedSeconds = 0.0;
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
        firingActive = false;
        fireStableTimer = 0.0;
        fedSeconds = 0.0;
        statusText = "等待飞轮达速";
    }

    /**
     * Pre-spins the 12 V compensated flywheel and sets hood pitches for an upcoming PP shot pose
     * while keeping gates closed so shots fire promptly upon path arrival.
     */
    public ShotSolution preSpinForMecanumCenter(double mecFwdIn, double mecLeftIn, double dt) {
        if (shotModel == null || shooter == null) return null;
        double safeDt = Maths.clip(dt, 1e-4, 0.25);
        ShotSolution sol = shotModel.solvePreAimForMecanumCenter(mecFwdIn, mecLeftIn, rightBlueGoal, fwCal);
        lastSolution = sol;
        shooter.setGatesOpen(false);
        if (sol != null) {
            shooter.setPitches(sol.smallPitch, sol.bigPitch);
            updateFlywheelMotor(sol.targetRpm, safeDt);
            statusText = shooter.isRpmReadyLatched() ? "预旋转达速" : "预旋转加速中";
        }
        return sol;
    }

    /** Runs one frame of PP-angled shooting (no chassis auto-aim rotation) against HybridLocalizer. */
    public boolean updateHoldShoot(double dt, boolean holdShoot) {
        if (localizer == null) return false;
        return stepHoldShoot(
                localizer.getForwardIn(),
                localizer.getLeftIn(),
                localizer.getHeadingRad(),
                dt,
                holdShoot);
    }

    /**
     * Deterministic pure-shooting step exposed for both live Auto loops and pure-JVM verification.
     * Never commands any chassis drive/rotation output; trusts PedroPathing's stopped chassis heading.
     */
    public boolean stepHoldShoot(double mecFwdIn, double mecLeftIn, double chassisHeadingRad,
                                 double dt, boolean holdShoot) {
        double safeDt = Maths.clip(dt, 1e-4, 0.25);
        double[] launchPt = RobotConfig.computeSmallBallLaunchPoint(mecFwdIn, mecLeftIn, chassisHeadingRad);
        lastSolution = shotModel.solveForLaunchPoint(launchPt[0], launchPt[1], rightBlueGoal, fwCal);

        double targetRpm = lastSolution != null ? lastSolution.targetRpm : RobotConfig.FLYWHEEL_DEFAULT_RPM;
        double smallPitch = lastSolution != null ? lastSolution.smallPitch : RobotConfig.DEFAULT_SMALL_PITCH;
        double bigPitch = lastSolution != null ? lastSolution.bigPitch : RobotConfig.DEFAULT_BIG_PITCH;

        if (shooter != null) {
            shooter.setPitches(smallPitch, bigPitch);
            updateFlywheelMotor(targetRpm, safeDt);
        }

        boolean rpmReady = shooter == null || shooter.isRpmReadyLatched();

        if (!firingActive) {
            if (holdShoot && rpmReady) {
                fireStableTimer += safeDt;
                if (fireStableTimer >= RobotConfig.ENTER_STABLE_TIME_SEC) {
                    firingActive = true;
                    fireStableTimer = 0.0;
                }
            } else {
                fireStableTimer = 0.0;
            }
        } else {
            if (!holdShoot) {
                firingActive = false;
                fireStableTimer = 0.0;
            }
        }

        if (firingActive) {
            fedSeconds += safeDt;
            statusText = "★按PP航向发射中★";
            if (shooter != null) {
                shooter.setGatesOpen(true);
                shooter.setIntakeTransfer(RobotConfig.INTAKE_POWER, RobotConfig.TRANSFER_POWER);
            }
        } else {
            if (!holdShoot) {
                statusText = "未请求发射";
            } else if (!rpmReady) {
                statusText = "等飞轮达速";
            } else {
                statusText = "飞轮稳态确认中";
            }
            if (shooter != null) {
                shooter.setGatesOpen(false);
                shooter.setIntakeTransfer(0.0, 0.0);
            }
        }
        return firingActive;
    }

    /** Closes gates, stops intake/transfer, and optionally stops the flywheel. */
    public void releaseShoot(boolean stopFlywheel) {
        firingActive = false;
        fireStableTimer = 0.0;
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

    public boolean isFiringActive() {
        return firingActive;
    }

    public double getFedSeconds() {
        return fedSeconds;
    }

    public ShotSolution getLastSolution() {
        return lastSolution;
    }

    public String getStatusText() {
        return statusText;
    }
}
