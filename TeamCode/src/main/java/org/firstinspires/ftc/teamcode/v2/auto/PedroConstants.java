package org.firstinspires.ftc.teamcode.v2.auto;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;

import org.firstinspires.ftc.teamcode.v2.config.RobotConfig;
import org.firstinspires.ftc.teamcode.v2.core.Maths;

/**
 * Tuned PedroPathing 3.0.2 Foresight constants for 787C with Dashboard-tunable acceleration and full-power bounds.
 */
public final class PedroConstants {
    private PedroConstants() {}

    public static ForesightConfig foresightConfig() {
        return new ForesightConfig(c -> {
            Controller primaryForward = Controller.proportional(0.3273297009039939);
            Controller secondaryForward = Controller.proportional(0.12093957807333265);
            Controller primaryLateral = Controller.proportional(0.47014103566345544);
            Controller secondaryLateral = Controller.proportional(0.1737045502778088);

            c.forwardTranslational.set(Controller.piecewise(secondaryForward).put(2.5, primaryForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryLateral).put(2.5, primaryLateral));

            c.coast.set(Controller.proportionalFeedforward(Math.max(1e-4, RobotConfig.PEDRO_COAST_KV)));
            c.brake.set(Controller.proportionalFeedforward(Math.max(1e-4, RobotConfig.PEDRO_BRAKE_KV)));

            c.headingFeedback.set(Controller.proportional(Maths.clip(RobotConfig.PEDRO_HEADING_P, 0.5, 10.0)));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05681526016350793, 0.005475024422216216));

            c.linearBrakeCoefficients.set(Matrix.diag(
                    Math.max(1e-3, RobotConfig.PEDRO_LINEAR_BRAKE_FWD),
                    Math.max(1e-3, RobotConfig.PEDRO_LINEAR_BRAKE_STRAFE)));
            c.quadraticBrakeCoefficients.set(Matrix.diag(
                    Math.max(1e-5, RobotConfig.PEDRO_QUAD_BRAKE_FWD),
                    Math.max(1e-5, RobotConfig.PEDRO_QUAD_BRAKE_STRAFE)));

            c.maxAchievableForwardVelocity.set(Math.max(10.0, RobotConfig.PEDRO_MAX_FWD_VEL));
            c.maxAchievableStrafeVelocity.set(Math.max(10.0, RobotConfig.PEDRO_MAX_STRAFE_VEL));
            c.naturalForwardDeceleration.set(Math.max(10.0, RobotConfig.PEDRO_NAT_FWD_DECEL));
            c.naturalStrafeDeceleration.set(Math.max(10.0, RobotConfig.PEDRO_NAT_STRAFE_DECEL));

            c.maxPathSpeed.set(Maths.clip(RobotConfig.PEDRO_MAX_PATH_SPEED, 0.10, 1.0));
            c.maxAccelerationConstraint.set(RobotConfig.PEDRO_MAX_ACCEL > 0.0
                    ? RobotConfig.PEDRO_MAX_ACCEL : ForesightConfig.Constraint.NONE);
            c.maxVelocityConstraint.set(RobotConfig.PEDRO_MAX_VEL > 0.0
                    ? RobotConfig.PEDRO_MAX_VEL : ForesightConfig.Constraint.NONE);
            c.maxDecelerationConstraint.set(RobotConfig.PEDRO_MAX_DECEL > 0.0
                    ? RobotConfig.PEDRO_MAX_DECEL : ForesightConfig.Constraint.NONE);
            c.maxBrakingPower.set(Maths.clip(RobotConfig.PEDRO_MAX_BRAKE_POWER, 0.10, 1.0));
            c.brakeAggression.set(Maths.clip(RobotConfig.PEDRO_BRAKE_AGGRESSION, 0.50, 2.50));
            c.headingDriveRatio.set(Maths.clip(RobotConfig.PEDRO_HEADING_DRIVE_RATIO, 0.10, 0.90));
            c.headingDeviationTolerance.set(Math.toRadians(Maths.clip(RobotConfig.PEDRO_HEADING_DEV_TOL_DEG, 5.0, 90.0)));
            c.translationalDeviationTolerance.set(Maths.clip(RobotConfig.PEDRO_TRANS_DEV_TOL_IN, 1.0, 24.0));
            c.holdPointTranslationalScaling.set(Maths.clip(RobotConfig.PEDRO_HOLD_TRANS_SCALE, 0.20, 1.0));
            c.holdPointHeadingScaling.set(Maths.clip(RobotConfig.PEDRO_HOLD_HEADING_SCALE, 0.20, 1.0));
            c.cosineScale.set(RobotConfig.PEDRO_COSINE_SCALE);

            // Enable continuous chaining across CompoundPath segments (Path 2 -> Path 3).
            c.pathSkip.set(true);
        });
    }

    public static Follower createFollower(PedroHybridLocalizer localizer, PedroDriveAdapter drive) {
        return new Follower(localizer, drive, new Foresight(foresightConfig()));
    }
}
