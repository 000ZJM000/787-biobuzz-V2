package org.firstinspires.ftc.teamcode.v2.config;

import org.firstinspires.ftc.teamcode.v2.core.Maths;

/**
 * Shared cross-OpMode handoff state between Autonomous and TeleOp (cloned from hangzhou1 RobotStateStorage).
 * Keeps field pose in inches/radians in static memory across the 8-second Auto -> TeleOp transition.
 */
public final class RobotStateStorage {
    public static volatile boolean autoPoseValid = false;
    public static volatile double autoForwardIn = 0.0;
    public static volatile double autoLeftIn = 0.0;
    public static volatile double autoHeadingRad = 0.0;

    private RobotStateStorage() {}

    public static void clear() {
        clearAutoPose();
    }

    public static void clearAutoPose() {
        autoPoseValid = false;
        autoForwardIn = 0.0;
        autoLeftIn = 0.0;
        autoHeadingRad = 0.0;
    }

    public static void recordAutoPose(double forwardIn, double leftIn, double headingRad) {
        if (!Double.isFinite(forwardIn) || !Double.isFinite(leftIn) || !Double.isFinite(headingRad)) return;
        autoForwardIn = forwardIn;
        autoLeftIn = leftIn;
        autoHeadingRad = Maths.wrap(headingRad);
        autoPoseValid = true;
    }

    public static boolean hasAutoPose() {
        return autoPoseValid;
    }

    public static boolean autoPoseMovedFromOrigin() {
        return autoPoseValid && (Math.hypot(autoForwardIn, autoLeftIn) > 1.0 || Math.abs(autoHeadingRad) > Math.toRadians(2.0));
    }
}
