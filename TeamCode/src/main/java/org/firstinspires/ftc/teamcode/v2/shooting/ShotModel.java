package org.firstinspires.ftc.teamcode.v2.shooting;

import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore;
import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore.FlywheelCalibrationData;
import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore.GridPointRecord;
import org.firstinspires.ftc.teamcode.v2.config.RobotConfig;
import org.firstinspires.ftc.teamcode.v2.core.Maths;

import java.util.ArrayList;
import java.util.List;

/**
 * 2D Gaussian-kernel shot map indexed by the rotated small-ball launch point.
 * Automatically mirrors single-half calibration data across field midline (right = 72 in)
 * so calibrating one half covers the entire field, while seamlessly preferring independent
 * half data when both halves have >= 4 calibrated cells.
 */
public final class ShotModel {
    private static final double SIGMA_2D_IN = 16.0;
    private static final double MAX_RADIUS_2D_IN = 38.0;
    private static final double SIGMA_1D_DIST_IN = 18.0;
    private static final double SIGMA_BEARING_IN = 18.0;
    private static final double MAX_RESIDUAL_BEARING_RAD = Math.toRadians(20.0);

    public static final class SamplePoint {
        public final boolean rightHalf;
        public final double launchForwardIn, launchRightIn;
        public final double shotBearingRad, residualBearingRad;
        public final double goalDistIn;
        public final double targetRpm, smallPitch, bigPitch;

        SamplePoint(boolean rightHalf, double launchForwardIn, double launchRightIn,
                    double shotBearingRad, double residualBearingRad, double goalDistIn,
                    double targetRpm, double smallPitch, double bigPitch) {
            this.rightHalf = rightHalf;
            this.launchForwardIn = launchForwardIn;
            this.launchRightIn = launchRightIn;
            this.shotBearingRad = shotBearingRad;
            this.residualBearingRad = residualBearingRad;
            this.goalDistIn = goalDistIn;
            this.targetRpm = targetRpm;
            this.smallPitch = smallPitch;
            this.bigPitch = bigPitch;
        }
    }

    public static final class ShotSolution {
        public final double bearingRad, targetChassisHeadingRad;
        public final double targetRpm, smallPitch, bigPitch;
        public final double distanceIn, nearestCalDistIn;
        public final double solvedLaunchForwardIn, solvedLaunchLeftIn;
        public final int pointCountUsed;
        public final boolean fromModel;
        public final String description;

        ShotSolution(double bearingRad, double targetChassisHeadingRad,
                     double targetRpm, double smallPitch, double bigPitch,
                     double distanceIn, double nearestCalDistIn,
                     double solvedLaunchForwardIn, double solvedLaunchLeftIn,
                     int pointCountUsed, boolean fromModel, String description) {
            this.bearingRad = bearingRad;
            this.targetChassisHeadingRad = targetChassisHeadingRad;
            this.targetRpm = targetRpm;
            this.smallPitch = smallPitch;
            this.bigPitch = bigPitch;
            this.distanceIn = distanceIn;
            this.nearestCalDistIn = nearestCalDistIn;
            this.solvedLaunchForwardIn = solvedLaunchForwardIn;
            this.solvedLaunchLeftIn = solvedLaunchLeftIn;
            this.pointCountUsed = pointCountUsed;
            this.fromModel = fromModel;
            this.description = description;
        }
    }

    private final List<SamplePoint> leftPoints = new ArrayList<>();
    private final List<SamplePoint> rightPoints = new ArrayList<>();
    private final List<SamplePoint> mirroredLeftForRight = new ArrayList<>();
    private final List<SamplePoint> mirroredRightForLeft = new ArrayList<>();
    private final boolean independentHalves;
    private final int totalRawPoints;

    public ShotModel(CalibrationStore store) {
        this(store != null ? store.readAllGridPoints() : new ArrayList<GridPointRecord>());
    }

    public ShotModel(List<GridPointRecord> records) {
        if (records != null) {
            for (GridPointRecord rec : records) {
                if (rec == null || rec.unreachable || rec.targetRpm <= 0.0) continue;
                SamplePoint sp = buildSamplePoint(rec);
                if (sp == null) continue;
                if (rec.rightHalf) {
                    rightPoints.add(sp);
                    mirroredRightForLeft.add(mirrorSample(sp, false));
                } else {
                    leftPoints.add(sp);
                    mirroredLeftForRight.add(mirrorSample(sp, true));
                }
            }
        }
        totalRawPoints = leftPoints.size() + rightPoints.size();
        independentHalves = leftPoints.size() >= 4 && rightPoints.size() >= 4;
    }

    private static SamplePoint buildSamplePoint(GridPointRecord rec) {
        // Recompute rotated small-ball launch point from stored mecanum center & heading so geometry edits take effect
        double headingRad = Math.toRadians(rec.chassisHeadingDeg);
        double[] launch = RobotConfig.computeSmallBallLaunchPoint(
                rec.mecanumForwardIn, -rec.mecanumRightIn, headingRad);
        double launchFwdIn = launch[0];
        double launchRightIn = -launch[1];
        double shotBearingRad = RobotConfig.shotBearingFromHeading(headingRad);

        double goalFwd = rec.rightHalf ? RobotConfig.BLUE_GOAL_FORWARD_IN : RobotConfig.RED_GOAL_FORWARD_IN;
        double goalRight = rec.rightHalf ? RobotConfig.BLUE_GOAL_RIGHT_IN : RobotConfig.RED_GOAL_RIGHT_IN;
        double geoBearing = geometricShotBearing(launchFwdIn, launchRightIn, goalFwd, goalRight);
        double residual = Maths.clip(Maths.wrap(shotBearingRad - geoBearing),
                -MAX_RESIDUAL_BEARING_RAD, MAX_RESIDUAL_BEARING_RAD);
        double dist = Math.hypot(goalFwd - launchFwdIn, goalRight - launchRightIn);
        if (!Maths.finite(launchFwdIn, launchRightIn, shotBearingRad, residual, dist,
                rec.targetRpm, rec.smallPitch, rec.bigPitch)) {
            return null;
        }
        return new SamplePoint(rec.rightHalf, launchFwdIn, launchRightIn, shotBearingRad,
                residual, dist, rec.targetRpm, rec.smallPitch, rec.bigPitch);
    }

    private static SamplePoint mirrorSample(SamplePoint src, boolean targetRightHalf) {
        double fieldIn = RobotConfig.FIELD_IN;
        double mirroredRight = fieldIn - src.launchRightIn;
        double mirroredBearing = Maths.wrap(-src.shotBearingRad);
        double mirroredResidual = Maths.wrap(-src.residualBearingRad);
        return new SamplePoint(targetRightHalf, src.launchForwardIn, mirroredRight,
                mirroredBearing, mirroredResidual, src.goalDistIn,
                src.targetRpm, src.smallPitch, src.bigPitch);
    }

    public int totalPoints() {
        return totalRawPoints;
    }

    public boolean hasModel() {
        return totalRawPoints > 0;
    }

    public boolean usesIndependentHalves() {
        return independentHalves;
    }

    public String summary() {
        if (totalRawPoints == 0) return "未打点(纯几何+默认参数)";
        if (independentHalves) return String.format("双半场独立模型(左%d/右%d)", leftPoints.size(), rightPoints.size());
        return String.format("镜像全半场模型(左%d/右%d)", leftPoints.size(), rightPoints.size());
    }

    /**
     * Computes geometric world shot bearing (radians, CCW from +forwardIn) from a launch point
     * (launchFwdIn, launchRightIn) toward (goalFwdIn, goalRightIn).
     * Note: leftIn = -rightIn, so deltaLeft = (-goalRight) - (-launchRight) = launchRight - goalRight.
     */
    public static double geometricShotBearing(double launchFwdIn, double launchRightIn,
                                              double goalFwdIn, double goalRightIn) {
        double dxFwd = goalFwdIn - launchFwdIn;
        double dyLeft = launchRightIn - goalRightIn;
        if (Math.abs(dxFwd) < 1e-6 && Math.abs(dyLeft) < 1e-6) return 0.0;
        return Math.atan2(dyLeft, dxFwd);
    }

    /** Solves shot parameters at the given real-time small-ball launch point (launchFwdIn, launchLeftIn). */
    public ShotSolution solveForLaunchPoint(double launchFwdIn, double launchLeftIn,
                                            boolean rightBlueGoal, FlywheelCalibrationData fallback) {
        double launchRightIn = -launchLeftIn;
        double goalFwd = rightBlueGoal ? RobotConfig.BLUE_GOAL_FORWARD_IN : RobotConfig.RED_GOAL_FORWARD_IN;
        double goalRight = rightBlueGoal ? RobotConfig.BLUE_GOAL_RIGHT_IN : RobotConfig.RED_GOAL_RIGHT_IN;
        double geoBearing = geometricShotBearing(launchFwdIn, launchRightIn, goalFwd, goalRight);
        double distIn = Math.hypot(goalFwd - launchFwdIn, goalRight - launchRightIn);

        double defRpm = fallback != null
                ? (rightBlueGoal ? fallback.calRpmBlue : fallback.calRpmRed)
                : RobotConfig.FLYWHEEL_DEFAULT_RPM;
        double defSmall = fallback != null
                ? (rightBlueGoal ? fallback.calSmallPitchBlue : fallback.calSmallPitchRed)
                : RobotConfig.DEFAULT_SMALL_PITCH;
        double defBig = fallback != null
                ? (rightBlueGoal ? fallback.calBigPitchBlue : fallback.calBigPitchRed)
                : RobotConfig.DEFAULT_BIG_PITCH;

        List<SamplePoint> active = selectDataset(rightBlueGoal);
        if (active.isEmpty()) {
            double hdg = RobotConfig.headingFromShotBearing(geoBearing);
            return new ShotSolution(geoBearing, hdg, defRpm, defSmall, defBig,
                    distIn, Double.POSITIVE_INFINITY, launchFwdIn, launchLeftIn, 0, false, "几何保底");
        }

        // 1. Check 2D neighborhood around launch point
        double dmin = Double.POSITIVE_INFINITY;
        int inCircle = 0;
        double[] d = new double[active.size()];
        for (int i = 0; i < active.size(); i++) {
            SamplePoint sp = active.get(i);
            d[i] = Math.hypot(launchFwdIn - sp.launchForwardIn, launchRightIn - sp.launchRightIn);
            if (d[i] <= MAX_RADIUS_2D_IN) {
                inCircle++;
                if (d[i] < dmin) dmin = d[i];
            }
        }

        double nearestAny = Double.POSITIVE_INFINITY;
        for (double distVal : d) {
            if (distVal < nearestAny) nearestAny = distVal;
        }

        double sumW = 0.0;
        double rpmSum = 0.0, psSum = 0.0, pbSum = 0.0;
        double sinRes = 0.0, cosRes = 0.0;
        String desc;

        if (inCircle > 0) {
            double twoSigmaSq = 2.0 * SIGMA_2D_IN * SIGMA_2D_IN;
            double twoBearSq = 2.0 * SIGMA_BEARING_IN * SIGMA_BEARING_IN;
            double sumBearW = 0.0;
            for (int i = 0; i < active.size(); i++) {
                if (d[i] > MAX_RADIUS_2D_IN) continue;
                SamplePoint sp = active.get(i);
                double dd = d[i] - dmin;
                double w = Math.exp(-(dd * dd) / twoSigmaSq);
                sumW += w;
                rpmSum += w * sp.targetRpm;
                psSum += w * sp.smallPitch;
                pbSum += w * sp.bigPitch;

                double wb = Math.exp(-(d[i] * d[i]) / twoBearSq);
                sumBearW += wb;
                sinRes += wb * Math.sin(sp.residualBearingRad);
                cosRes += wb * Math.cos(sp.residualBearingRad);
            }
            double blend = Maths.clip(sumBearW / (sumBearW + 0.35), 0.0, 1.0);
            double residual = blend * Math.atan2(sinRes, cosRes);
            double finalBearing = Maths.wrap(geoBearing + Maths.clip(residual, -MAX_RESIDUAL_BEARING_RAD, MAX_RESIDUAL_BEARING_RAD));
            desc = String.format("2D高斯模型(%d点,最近%.1fin)", inCircle, dmin);
            return new ShotSolution(
                    finalBearing, RobotConfig.headingFromShotBearing(finalBearing),
                    Maths.clip(rpmSum / sumW, 0.0, 6000.0),
                    Maths.clip(psSum / sumW, RobotConfig.PITCH_MIN, RobotConfig.PITCH_MAX),
                    Maths.clip(pbSum / sumW, RobotConfig.PITCH_MIN, RobotConfig.PITCH_MAX),
                    distIn, nearestAny, launchFwdIn, launchLeftIn, inCircle, true, desc);
        }

        // 2. Outside 2D radius: smooth 1D radial-distance Gaussian fallback over calibrated points
        double dDistMin = Double.POSITIVE_INFINITY;
        double[] distErr = new double[active.size()];
        for (int i = 0; i < active.size(); i++) {
            distErr[i] = Math.abs(distIn - active.get(i).goalDistIn);
            if (distErr[i] < dDistMin) dDistMin = distErr[i];
        }
        double twoDistSq = 2.0 * SIGMA_1D_DIST_IN * SIGMA_1D_DIST_IN;
        for (int i = 0; i < active.size(); i++) {
            SamplePoint sp = active.get(i);
            double dd = distErr[i] - dDistMin;
            double w = Math.exp(-(dd * dd) / twoDistSq);
            sumW += w;
            rpmSum += w * sp.targetRpm;
            psSum += w * sp.smallPitch;
            pbSum += w * sp.bigPitch;
            sinRes += w * Math.sin(sp.residualBearingRad);
            cosRes += w * Math.cos(sp.residualBearingRad);
        }
        double residual = 0.5 * Math.atan2(sinRes, cosRes);
        double finalBearing = Maths.wrap(geoBearing + Maths.clip(residual, -MAX_RESIDUAL_BEARING_RAD, MAX_RESIDUAL_BEARING_RAD));
        desc = String.format("1D射距外推(%.1fin)", distIn);
        return new ShotSolution(
                finalBearing, RobotConfig.headingFromShotBearing(finalBearing),
                Maths.clip(rpmSum / sumW, 0.0, 6000.0),
                Maths.clip(psSum / sumW, RobotConfig.PITCH_MIN, RobotConfig.PITCH_MAX),
                Maths.clip(pbSum / sumW, RobotConfig.PITCH_MIN, RobotConfig.PITCH_MAX),
                distIn, nearestAny, launchFwdIn, launchLeftIn, active.size(), true, desc);
    }

    /**
     * Fixed-point solver for pre-aiming when the mecanum wheel center is placed at (mecFwdIn, mecLeftIn)
     * (e.g. during Grid Shot Calibration at a tile center). Iteratively rotates the small-ball launch point
     * around the mecanum center until the target chassis heading converges.
     */
    public ShotSolution solvePreAimForMecanumCenter(double mecFwdIn, double mecLeftIn,
                                                    boolean rightBlueGoal, FlywheelCalibrationData fallback) {
        double goalFwd = rightBlueGoal ? RobotConfig.BLUE_GOAL_FORWARD_IN : RobotConfig.RED_GOAL_FORWARD_IN;
        double goalRight = rightBlueGoal ? RobotConfig.BLUE_GOAL_RIGHT_IN : RobotConfig.RED_GOAL_RIGHT_IN;
        double initBearing = geometricShotBearing(mecFwdIn, -mecLeftIn, goalFwd, goalRight);
        double heading = RobotConfig.headingFromShotBearing(initBearing);

        ShotSolution sol = null;
        for (int iter = 0; iter < 4; iter++) {
            double[] launch = RobotConfig.computeSmallBallLaunchPoint(mecFwdIn, mecLeftIn, heading);
            sol = solveForLaunchPoint(launch[0], launch[1], rightBlueGoal, fallback);
            heading = sol.targetChassisHeadingRad;
        }
        return sol;
    }

    private List<SamplePoint> selectDataset(boolean rightBlueGoal) {
        if (independentHalves) {
            return rightBlueGoal ? rightPoints : leftPoints;
        }
        List<SamplePoint> combined = new ArrayList<>(totalRawPoints);
        if (rightBlueGoal) {
            combined.addAll(rightPoints);
            combined.addAll(mirroredLeftForRight);
        } else {
            combined.addAll(leftPoints);
            combined.addAll(mirroredRightForLeft);
        }
        return combined;
    }
}
