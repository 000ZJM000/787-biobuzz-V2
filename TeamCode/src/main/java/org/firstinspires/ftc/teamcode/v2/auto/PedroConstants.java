package org.firstinspires.ftc.teamcode.v2.auto;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;

/**
 * Tuned PedroPathing 3.0.2 Foresight constants for 787C (matching 25787-biobuzz-code / config.json).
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

            c.coast.set(Controller.proportionalFeedforward(0.01335087059504063));
            c.brake.set(Controller.proportionalFeedforward(0.011348240005784535));

            c.headingFeedback.set(Controller.proportional(4.883900070453382));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05681526016350793, 0.005475024422216216));

            c.linearBrakeCoefficients.set(Matrix.diag(0.12209329215563336, 0.05891606940308479));
            c.quadraticBrakeCoefficients.set(Matrix.diag(7.850788698163614E-4, 0.0018659546951461036));

            c.maxAchievableForwardVelocity.set(76.35018619681838);
            c.maxAchievableStrafeVelocity.set(65.0957899199647);
            c.naturalForwardDeceleration.set(36.06259830279264);
            c.naturalStrafeDeceleration.set(141.62627008191924);

            // Enable continuous chaining across CompoundPath segments (Path 2 -> Path 3).
            c.pathSkip.set(true);
        });
    }

    public static Follower createFollower(PedroHybridLocalizer localizer, PedroDriveAdapter drive) {
        return new Follower(localizer, drive, new Foresight(foresightConfig()));
    }
}
