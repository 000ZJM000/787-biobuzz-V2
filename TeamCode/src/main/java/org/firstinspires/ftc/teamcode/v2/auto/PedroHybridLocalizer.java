package org.firstinspires.ftc.teamcode.v2.auto;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.v2.config.RobotConfig;
import org.firstinspires.ftc.teamcode.v2.core.Maths;
import org.firstinspires.ftc.teamcode.v2.localization.HybridLocalizer;

/**
 * PedroPathing 3.0.2 Localizer adapter backed by V2 HybridLocalizer (Pinpoint + Control Hub IMU).
 *
 * Exact hangzhou1 field-frame rigid mapping (facing from Red Driver toward Blue Driver = +X = +forwardIn):
 *   pp_x       =  v2_forwardIn
 *   pp_y       =  RobotConfig.FIELD_IN + v2_leftIn (= RobotConfig.FIELD_IN - v2_rightIn)
 *   pp_heading =  wrap(v2_headingRad)  (0 deg = +pp_x = Red Driver looking toward Blue Driver)
 */
public final class PedroHybridLocalizer implements Localizer {
    private final HybridLocalizer localizer;
    private MotionState motionState = MotionState.zero();

    public PedroHybridLocalizer(HybridLocalizer localizer) {
        this.localizer = localizer;
        refreshCachedState();
    }

    public static Pose v2ToPedroPose(double forwardIn, double leftIn, double headingRad) {
        if (!Maths.finite(forwardIn, leftIn, headingRad)) {
            return Pose.zero();
        }
        return new Pose(forwardIn, RobotConfig.FIELD_IN + leftIn, Maths.wrap(headingRad));
    }

    public static Velocity v2ToPedroVelocity(double forwardVelIps, double leftVelIps, double yawRateRadPerSec) {
        if (!Maths.finite(forwardVelIps, leftVelIps, yawRateRadPerSec)) {
            return Velocity.zero();
        }
        return new Velocity(forwardVelIps, leftVelIps, yawRateRadPerSec);
    }

    public static double pedroToV2ForwardIn(Pose pedroPose) {
        return pedroPose != null && Double.isFinite(pedroPose.x()) ? pedroPose.x() : 0.0;
    }

    public static double pedroToV2RightIn(Pose pedroPose) {
        return pedroPose != null && Double.isFinite(pedroPose.y())
                ? (RobotConfig.FIELD_IN - pedroPose.y())
                : 0.0;
    }

    public static double pedroToV2LeftIn(Pose pedroPose) {
        return -pedroToV2RightIn(pedroPose);
    }

    public static double pedroToV2HeadingRad(Pose pedroPose) {
        return pedroPose != null && Double.isFinite(pedroPose.heading())
                ? Maths.wrap(pedroPose.heading())
                : 0.0;
    }

    /** Anchors both Pinpoint and Hub IMU to the specified Pedro field pose without throwing. */
    public boolean anchorPedroPose(Pose pose) {
        if (localizer == null || pose == null) return false;
        if (!Maths.finite(pose.x(), pose.y(), pose.heading())) return false;
        boolean ok = localizer.anchor(
                pedroToV2ForwardIn(pose),
                pedroToV2RightIn(pose),
                pedroToV2HeadingRad(pose));
        if (ok) {
            motionState = MotionState.ofVelocity(
                    new Pose(pose.x(), pose.y(), Maths.wrap(pose.heading())),
                    Velocity.zero());
        }
        return ok;
    }

    @Override
    public void setPose(Pose pose) {
        if (pose == null || !Maths.finite(pose.x(), pose.y(), pose.heading())) return;
        anchorPedroPose(pose);
        if (localizer == null) {
            motionState = MotionState.ofVelocity(pose, Velocity.zero());
        }
    }

    @Override
    public MotionState state() {
        return motionState != null ? motionState : MotionState.zero();
    }

    @Override
    public void update() {
        if (localizer == null) return;
        localizer.update();
        refreshCachedState();
    }

    @Override
    public void reset() {
        if (localizer != null) {
            localizer.startFreshImu();
        }
    }

    public boolean isPositionFresh() {
        return localizer != null && localizer.isPositionUsable();
    }

    public boolean isPoseValidForFollow() {
        return localizer != null && localizer.isPositionUsable() && localizer.isHeadingUsable();
    }

    public HybridLocalizer hybrid() {
        return localizer;
    }

    private void refreshCachedState() {
        if (localizer == null) return;
        Pose pose = v2ToPedroPose(
                localizer.getForwardIn(),
                localizer.getLeftIn(),
                localizer.getHeadingRad());
        Velocity vel = v2ToPedroVelocity(
                localizer.getForwardVelIps(),
                localizer.getLeftVelIps(),
                localizer.getYawRateRadPerSec());
        motionState = MotionState.ofVelocity(pose, vel);
    }
}
