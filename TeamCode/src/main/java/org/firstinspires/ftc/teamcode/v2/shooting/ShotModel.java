package org.firstinspires.ftc.teamcode.v2.shooting;

import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore;
import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore.FlywheelCalibrationData;
import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore.GridPointRecord;
import org.firstinspires.ftc.teamcode.v2.config.RobotConfig;
import org.firstinspires.ftc.teamcode.v2.core.Maths;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * 2D Gaussian-IDW shot map indexed by the rotated small-ball launch point.
 * Automatically fits a left/right-symmetric virtual goal from calibrated firing rays and
 * mirrors single-half calibration data across field midline (right = FIELD_IN / 2 = 72 in)
 * so calibrating one half covers the entire field accurately, while seamlessly preferring
 * independent half data when both halves have >= 4 calibrated cells.
 */
public final class ShotModel {
    private static final double SIGMA_2D_IN = 12.0;
    private static final double IDW_EPS_IN = 1.5;
    private static final double MAX_RADIUS_2D_IN = 38.0;
    private static final double SIGMA_1D_DIST_IN = 16.0;
    private static final double IDW_EPS_1D_IN = 1.5;
    private static final double MAX_RESIDUAL_BEARING_RAD = Math.toRadians(75.0);
    private static final double DEFAULT_SYMMETRIC_GOAL_FWD_IN = 55.0;
    private static final double DEFAULT_SYMMETRIC_GOAL_LEFT_RIGHT_IN = 55.0;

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

    private static final class RawSample {
        final boolean rightHalf;
        final double launchFwdIn, launchRightIn, shotBearingRad;
        final double targetRpm, smallPitch, bigPitch;

        RawSample(boolean rightHalf, double launchFwdIn, double launchRightIn, double shotBearingRad,
                  double targetRpm, double smallPitch, double bigPitch) {
            this.rightHalf = rightHalf;
            this.launchFwdIn = launchFwdIn;
            this.launchRightIn = launchRightIn;
            this.shotBearingRad = shotBearingRad;
            this.targetRpm = targetRpm;
            this.smallPitch = smallPitch;
            this.bigPitch = bigPitch;
        }
    }

    private final List<SamplePoint> leftPoints = new ArrayList<>();
    private final List<SamplePoint> rightPoints = new ArrayList<>();
    private final List<SamplePoint> mirroredLeftForRight = new ArrayList<>();
    private final List<SamplePoint> mirroredRightForLeft = new ArrayList<>();
    private final boolean independentHalves;
    private final int totalRawPoints;
    private final double leftGoalFwdIn, leftGoalRightIn;
    private final double rightGoalFwdIn, rightGoalRightIn;
    private final boolean fittedFromRays;

    public ShotModel(CalibrationStore store) {
        this(store != null ? store.readAllGridPoints() : new ArrayList<GridPointRecord>());
    }

    public ShotModel(List<GridPointRecord> records) {
        List<RawSample> rawLeft = new ArrayList<>();
        List<RawSample> rawRight = new ArrayList<>();
        if (records != null) {
            for (GridPointRecord rec : records) {
                RawSample raw = toRawSample(rec);
                if (raw == null) continue;
                if (raw.rightHalf) rawRight.add(raw);
                else rawLeft.add(raw);
            }
        }

        totalRawPoints = rawLeft.size() + rawRight.size();
        independentHalves = rawLeft.size() >= 4 && rawRight.size() >= 4;

        if (independentHalves) {
            double[] lf = fitRayIntersection(rawLeft);
            double[] rf = fitRayIntersection(rawRight);
            fittedFromRays = (lf != null || rf != null);
            if (lf == null) lf = defaultSymmetricGoal(false);
            if (rf == null) rf = defaultSymmetricGoal(true);
            leftGoalFwdIn = lf[0];
            leftGoalRightIn = lf[1];
            rightGoalFwdIn = rf[0];
            rightGoalRightIn = rf[1];
        } else {
            List<RawSample> canonicalLeft = new ArrayList<>(totalRawPoints);
            canonicalLeft.addAll(rawLeft);
            for (RawSample s : rawRight) {
                canonicalLeft.add(new RawSample(
                        false,
                        s.launchFwdIn,
                        RobotConfig.FIELD_IN - s.launchRightIn,
                        Maths.wrap(-s.shotBearingRad),
                        s.targetRpm,
                        s.smallPitch,
                        s.bigPitch));
            }
            double[] lf = fitRayIntersection(canonicalLeft);
            fittedFromRays = (lf != null);
            if (lf == null) lf = defaultSymmetricGoal(false);
            leftGoalFwdIn = lf[0];
            leftGoalRightIn = lf[1];
            rightGoalFwdIn = lf[0];
            rightGoalRightIn = RobotConfig.FIELD_IN - lf[1];
        }

        for (RawSample s : rawLeft) {
            SamplePoint sp = buildSamplePoint(s, leftGoalFwdIn, leftGoalRightIn);
            if (sp == null) continue;
            leftPoints.add(sp);
            mirroredLeftForRight.add(mirrorSample(sp, true, rightGoalFwdIn, rightGoalRightIn));
        }
        for (RawSample s : rawRight) {
            SamplePoint sp = buildSamplePoint(s, rightGoalFwdIn, rightGoalRightIn);
            if (sp == null) continue;
            rightPoints.add(sp);
            mirroredRightForLeft.add(mirrorSample(sp, false, leftGoalFwdIn, leftGoalRightIn));
        }
    }

    private static RawSample toRawSample(GridPointRecord rec) {
        if (rec == null || rec.unreachable || rec.targetRpm <= 0.0) return null;
        double headingRad = Math.toRadians(rec.chassisHeadingDeg);
        double[] launch = RobotConfig.computeSmallBallLaunchPoint(
                rec.mecanumForwardIn, -rec.mecanumRightIn, headingRad);
        double launchFwdIn = launch[0];
        double launchRightIn = -launch[1];
        double shotBearingRad = RobotConfig.shotBearingFromHeading(headingRad);
        if (!Maths.finite(launchFwdIn, launchRightIn, shotBearingRad,
                rec.targetRpm, rec.smallPitch, rec.bigPitch)) {
            return null;
        }
        return new RawSample(rec.rightHalf, launchFwdIn, launchRightIn, shotBearingRad,
                rec.targetRpm, rec.smallPitch, rec.bigPitch);
    }

    private static double[] fitRayIntersection(List<RawSample> samples) {
        if (samples == null || samples.size() < 2) return null;
        double a11 = 0.0, a12 = 0.0, a22 = 0.0;
        double b1 = 0.0, b2 = 0.0;
        for (RawSample s : samples) {
            double nx = Math.sin(s.shotBearingRad);
            double ny = Math.cos(s.shotBearingRad);
            double c = nx * s.launchFwdIn + ny * s.launchRightIn;
            a11 += nx * nx;
            a12 += nx * ny;
            a22 += ny * ny;
            b1 += nx * c;
            b2 += ny * c;
        }
        double det = a11 * a22 - a12 * a12;
        if (!Double.isFinite(det) || det < 0.08) return null;
        double fitF = (a22 * b1 - a12 * b2) / det;
        double fitR = (-a12 * b1 + a11 * b2) / det;
        double maxCoord = RobotConfig.FIELD_IN + 36.0;
        if (!Maths.finite(fitF, fitR)
                || fitF < -36.0 || fitF > maxCoord
                || fitR < -36.0 || fitR > maxCoord) {
            return null;
        }
        double dotSum = 0.0;
        for (RawSample s : samples) {
            double ux = Math.cos(s.shotBearingRad);
            double uy = -Math.sin(s.shotBearingRad);
            dotSum += ux * (fitF - s.launchFwdIn) + uy * (fitR - s.launchRightIn);
        }
        if (dotSum / samples.size() <= 6.0) return null;
        return new double[]{fitF, fitR};
    }

    private static double[] defaultSymmetricGoal(boolean rightHalf) {
        boolean configuredSymmetric = Math.abs(RobotConfig.RED_GOAL_FORWARD_IN - RobotConfig.BLUE_GOAL_FORWARD_IN) < 2.0
                && Math.abs((RobotConfig.RED_GOAL_RIGHT_IN + RobotConfig.BLUE_GOAL_RIGHT_IN) - RobotConfig.FIELD_IN) < 2.0;
        if (configuredSymmetric) {
            return new double[]{
                    rightHalf ? RobotConfig.BLUE_GOAL_FORWARD_IN : RobotConfig.RED_GOAL_FORWARD_IN,
                    rightHalf ? RobotConfig.BLUE_GOAL_RIGHT_IN : RobotConfig.RED_GOAL_RIGHT_IN
            };
        }
        double rightCoord = rightHalf
                ? (RobotConfig.FIELD_IN - DEFAULT_SYMMETRIC_GOAL_LEFT_RIGHT_IN)
                : DEFAULT_SYMMETRIC_GOAL_LEFT_RIGHT_IN;
        return new double[]{DEFAULT_SYMMETRIC_GOAL_FWD_IN, rightCoord};
    }

    private static SamplePoint buildSamplePoint(RawSample s, double goalFwd, double goalRight) {
        double geoBearing = geometricShotBearing(s.launchFwdIn, s.launchRightIn, goalFwd, goalRight);
        double residual = Maths.clip(Maths.wrap(s.shotBearingRad - geoBearing),
                -MAX_RESIDUAL_BEARING_RAD, MAX_RESIDUAL_BEARING_RAD);
        double dist = Math.hypot(goalFwd - s.launchFwdIn, goalRight - s.launchRightIn);
        if (!Maths.finite(residual, dist)) return null;
        return new SamplePoint(s.rightHalf, s.launchFwdIn, s.launchRightIn, s.shotBearingRad,
                residual, dist, s.targetRpm, s.smallPitch, s.bigPitch);
    }

    private static SamplePoint mirrorSample(SamplePoint src, boolean targetRightHalf,
                                            double targetGoalFwd, double targetGoalRight) {
        double mirroredRight = RobotConfig.FIELD_IN - src.launchRightIn;
        double mirroredBearing = Maths.wrap(-src.shotBearingRad);
        double mirroredGeo = geometricShotBearing(src.launchForwardIn, mirroredRight, targetGoalFwd, targetGoalRight);
        double mirroredResidual = Maths.clip(Maths.wrap(mirroredBearing - mirroredGeo),
                -MAX_RESIDUAL_BEARING_RAD, MAX_RESIDUAL_BEARING_RAD);
        double mirroredDist = Math.hypot(targetGoalFwd - src.launchForwardIn, targetGoalRight - mirroredRight);
        return new SamplePoint(targetRightHalf, src.launchForwardIn, mirroredRight,
                mirroredBearing, mirroredResidual, mirroredDist,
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

    public boolean isFittedFromRays() {
        return fittedFromRays;
    }

    public double getVirtualGoalForwardIn(boolean rightHalf) {
        return rightHalf ? rightGoalFwdIn : leftGoalFwdIn;
    }

    public double getVirtualGoalRightIn(boolean rightHalf) {
        return rightHalf ? rightGoalRightIn : leftGoalRightIn;
    }

    public String summary() {
        if (totalRawPoints == 0) return "未打点(纯几何+默认参数)";
        if (independentHalves) {
            return String.format(Locale.US, "双半场独立模型(左%d/右%d%s)",
                    leftPoints.size(), rightPoints.size(), fittedFromRays ? "·射线拟合" : "");
        }
        return String.format(Locale.US, "镜像全半场模型(左%d/右%d%s)",
                leftPoints.size(), rightPoints.size(), fittedFromRays ? "·对称拟合" : "");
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
        double goalFwd = rightBlueGoal ? rightGoalFwdIn : leftGoalFwdIn;
        double goalRight = rightBlueGoal ? rightGoalRightIn : leftGoalRightIn;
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
            double idwEpsSq = IDW_EPS_IN * IDW_EPS_IN;
            for (int i = 0; i < active.size(); i++) {
                if (d[i] > MAX_RADIUS_2D_IN) continue;
                SamplePoint sp = active.get(i);
                double w = Math.exp(-(d[i] * d[i]) / twoSigmaSq) / (d[i] * d[i] + idwEpsSq);
                sumW += w;
                rpmSum += w * sp.targetRpm;
                psSum += w * sp.smallPitch;
                pbSum += w * sp.bigPitch;
                sinRes += w * Math.sin(sp.residualBearingRad);
                cosRes += w * Math.cos(sp.residualBearingRad);
            }
            double blend = dmin <= 24.0
                    ? 1.0
                    : Maths.clip(1.0 - 0.5 * (dmin - 24.0) / (MAX_RADIUS_2D_IN - 24.0), 0.5, 1.0);
            double residual = blend * Math.atan2(sinRes, cosRes);
            double finalBearing = Maths.wrap(geoBearing + Maths.clip(residual, -MAX_RESIDUAL_BEARING_RAD, MAX_RESIDUAL_BEARING_RAD));
            desc = String.format(Locale.US, "2D高斯IDW(%d点,最近%.1fin)", inCircle, dmin);
            return new ShotSolution(
                    finalBearing, RobotConfig.headingFromShotBearing(finalBearing),
                    Maths.clip(rpmSum / sumW, 0.0, 6000.0),
                    Maths.clip(psSum / sumW, RobotConfig.PITCH_MIN, RobotConfig.PITCH_MAX),
                    Maths.clip(pbSum / sumW, RobotConfig.PITCH_MIN, RobotConfig.PITCH_MAX),
                    distIn, nearestAny, launchFwdIn, launchLeftIn, inCircle, true, desc);
        }

        // 2. Outside 2D radius: smooth 1D radial-distance Gaussian-IDW fallback over calibrated points
        double dDistMin = Double.POSITIVE_INFINITY;
        double[] distErr = new double[active.size()];
        for (int i = 0; i < active.size(); i++) {
            distErr[i] = Math.abs(distIn - active.get(i).goalDistIn);
            if (distErr[i] < dDistMin) dDistMin = distErr[i];
        }
        double twoDistSq = 2.0 * SIGMA_1D_DIST_IN * SIGMA_1D_DIST_IN;
        double idw1dSq = IDW_EPS_1D_IN * IDW_EPS_1D_IN;
        for (int i = 0; i < active.size(); i++) {
            SamplePoint sp = active.get(i);
            double dd = distErr[i] - dDistMin;
            double w = Math.exp(-(dd * dd) / twoDistSq) / (dd * dd + idw1dSq);
            sumW += w;
            rpmSum += w * sp.targetRpm;
            psSum += w * sp.smallPitch;
            pbSum += w * sp.bigPitch;
            sinRes += w * Math.sin(sp.residualBearingRad);
            cosRes += w * Math.cos(sp.residualBearingRad);
        }
        double residual = 0.5 * Math.atan2(sinRes, cosRes);
        double finalBearing = Maths.wrap(geoBearing + Maths.clip(residual, -MAX_RESIDUAL_BEARING_RAD, MAX_RESIDUAL_BEARING_RAD));
        desc = String.format(Locale.US, "1D射距外推(%.1fin)", distIn);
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
        double goalFwd = rightBlueGoal ? rightGoalFwdIn : leftGoalFwdIn;
        double goalRight = rightBlueGoal ? rightGoalRightIn : leftGoalRightIn;
        double initBearing = geometricShotBearing(mecFwdIn, -mecLeftIn, goalFwd, goalRight);
        double heading = RobotConfig.headingFromShotBearing(initBearing);

        ShotSolution sol = null;
        for (int iter = 0; iter < 6; iter++) {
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
