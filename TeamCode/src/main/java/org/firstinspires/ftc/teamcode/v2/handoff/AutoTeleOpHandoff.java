package org.firstinspires.ftc.teamcode.v2.handoff;

import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore;
import org.firstinspires.ftc.teamcode.v2.config.RobotStateStorage;
import org.firstinspires.ftc.teamcode.v2.core.Maths;
import org.firstinspires.ftc.teamcode.v2.localization.HybridLocalizer;

import java.util.Locale;

/**
 * Autonomous -> TeleOp pose handoff cloned verbatim from 000ZJM000/FTC27570-26-27HangZhou1.
 * Uses static RobotStateStorage across OpMode transitions and inherits live Pinpoint hardware
 * registers directly unless Pinpoint hardware reset around (0, 0, 0).
 */
public final class AutoTeleOpHandoff {
    public enum Alliance {
        RED, BLUE, UNKNOWN
    }

    public enum RestoreStatus {
        INHERITED_LIVE_PINPOINT,
        RESTORED_FROM_SNAPSHOT,
        MANUAL_CORNER,
        WAITING_SENSOR
    }

    private static volatile Alliance savedAlliance = Alliance.UNKNOWN;
    private static volatile String savedSourceOpMode = "";

    private AutoTeleOpHandoff() {}

    /** Publishes final pose directly from HybridLocalizer into RobotStateStorage. */
    public static void publishFromLocalizer(HybridLocalizer localizer, Alliance alliance,
                                            String opModeName, CalibrationStore store) {
        if (localizer == null || !localizer.hasPositionAnchor()) return;
        publishPose(
                localizer.getForwardIn(),
                localizer.getLeftIn(),
                localizer.getHeadingRad(),
                localizer.getRawHubYawRad(),
                localizer.getPinpointRawHeadingRad(),
                alliance,
                opModeName,
                store);
    }

    public static void publishFromPedro(double pedroForwardIn, double pedroLeftIn,
                                        double pedroHeadingRad, double hubRawYawRad,
                                        Alliance alliance, String opModeName, CalibrationStore store) {
        publishPose(pedroForwardIn, pedroLeftIn, pedroHeadingRad, hubRawYawRad,
                pedroHeadingRad, alliance, opModeName, store);
    }

    public static void publishPose(double forwardIn, double leftIn, double headingRad,
                                   double hubRawYawRad, double pinpointRawHeadingRad,
                                   Alliance alliance, String opModeName, CalibrationStore store) {
        if (!Maths.finite(forwardIn, leftIn, headingRad)) return;
        RobotStateStorage.recordAutoPose(forwardIn, leftIn, headingRad);
        savedAlliance = alliance != null ? alliance : Alliance.UNKNOWN;
        savedSourceOpMode = opModeName != null ? opModeName : "Auto";
    }

    public static boolean hasValidHandoff(CalibrationStore store) {
        return RobotStateStorage.hasAutoPose();
    }

    /** Exact clone of hangzhou1 BioBuzzTeleOp.syncTeleOpPose(). */
    public static boolean syncTeleOpPose(HybridLocalizer pose, boolean poseInitialized) {
        if (pose == null) return false;
        pose.update();
        if (!poseInitialized && !pose.hasPositionAnchor() && pose.canAnchorPosition()) {
            if (RobotStateStorage.hasAutoPose()) {
                if (pose.looksHardwareReset() && RobotStateStorage.autoPoseMovedFromOrigin()) {
                    return pose.anchor(RobotStateStorage.autoForwardIn, -RobotStateStorage.autoLeftIn,
                            RobotStateStorage.autoHeadingRad);
                }
                return pose.acceptCurrentHardwarePose();
            }
            return pose.anchorManualCorner();
        }
        return poseInitialized || pose.hasPositionAnchor();
    }

    public static RestoreStatus restoreToLocalizer(HybridLocalizer localizer, CalibrationStore store) {
        if (localizer == null || !localizer.canAnchorPosition()) {
            return RestoreStatus.WAITING_SENSOR;
        }
        if (RobotStateStorage.hasAutoPose()) {
            if (localizer.looksHardwareReset() && RobotStateStorage.autoPoseMovedFromOrigin()) {
                return localizer.anchor(RobotStateStorage.autoForwardIn, -RobotStateStorage.autoLeftIn,
                        RobotStateStorage.autoHeadingRad)
                        ? RestoreStatus.RESTORED_FROM_SNAPSHOT
                        : RestoreStatus.WAITING_SENSOR;
            }
            return localizer.acceptCurrentHardwarePose()
                    ? RestoreStatus.INHERITED_LIVE_PINPOINT
                    : RestoreStatus.WAITING_SENSOR;
        }
        return localizer.anchorManualCorner()
                ? RestoreStatus.MANUAL_CORNER
                : RestoreStatus.WAITING_SENSOR;
    }

    public static void clear(CalibrationStore store) {
        RobotStateStorage.clearAutoPose();
        savedAlliance = Alliance.UNKNOWN;
        savedSourceOpMode = "";
    }

    public static Alliance alliance() {
        return savedAlliance;
    }

    public static String summary() {
        if (!RobotStateStorage.hasAutoPose()) return "无自动接续数据(将从左后角起点锚定)";
        return String.format(Locale.US, "已接续[%s/%s] 右%.1f 前%.1f 朝向%+.1f°",
                savedSourceOpMode, savedAlliance.name(),
                -RobotStateStorage.autoLeftIn, RobotStateStorage.autoForwardIn,
                Math.toDegrees(RobotStateStorage.autoHeadingRad));
    }
}
