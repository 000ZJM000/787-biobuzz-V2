package org.firstinspires.ftc.teamcode.v2.handoff;

import android.os.SystemClock;

import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore;
import org.firstinspires.ftc.teamcode.v2.core.Maths;
import org.firstinspires.ftc.teamcode.v2.localization.HybridLocalizer;
import org.json.JSONException;
import org.json.JSONObject;

import java.util.Locale;

/**
 * Intermediate Autonomous -> TeleOp localization & IMU/Pinpoint handoff bridge.
 *
 * Designed so any future Autonomous OpMode (e.g. PedroPathing or Pinpoint-based Auto) can publish
 * its final pose and raw sensor readings right before Auto stops, and TeleOp seamlessly inherits
 * coordinates and heading across the 8-second transition without touching the robot.
 */
public final class AutoTeleOpHandoff {
    private static final long MAX_MEMORY_HANDOFF_AGE_MS = 180_000L;
    private static final long MAX_DISK_HANDOFF_AGE_MS = 45_000L;

    public enum Alliance {
        RED, BLUE, UNKNOWN
    }

    public enum RestoreStatus {
        INHERITED_LIVE_PINPOINT,
        RESTORED_FROM_SNAPSHOT,
        MANUAL_CORNER,
        WAITING_SENSOR
    }

    private static volatile boolean valid = false;
    private static volatile double savedForwardIn = 0.0;
    private static volatile double savedLeftIn = 0.0;
    private static volatile double savedHeadingRad = 0.0;
    private static volatile double savedHubRawYawRad = 0.0;
    private static volatile double savedPinpointRawHeadingRad = 0.0;
    private static volatile Alliance savedAlliance = Alliance.UNKNOWN;
    private static volatile String savedSourceOpMode = "";
    private static volatile long savedElapsedRealtimeMs = 0L;

    private AutoTeleOpHandoff() {}

    /** Publishes final pose directly from HybridLocalizer at the end of Autonomous. */
    public static void publishFromLocalizer(HybridLocalizer localizer, Alliance alliance,
                                            String opModeName, CalibrationStore store) {
        if (localizer == null) return;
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

    /**
     * Explicit interface for future PedroPathing Autonomous OpModes.
     * Standard 787C field frame: X = forwardIn [0..144], Y = rightIn [0..144] (so leftIn = -pedroYIn),
     * or if Pedro uses left-positive Y directly, callers can pass pedroYIn with appropriate sign.
     */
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
        double safeHubYaw = Double.isFinite(hubRawYawRad) ? hubRawYawRad : 0.0;
        double safePpYaw = Double.isFinite(pinpointRawHeadingRad) ? pinpointRawHeadingRad : headingRad;
        long nowMs = safeElapsedMs();

        savedForwardIn = forwardIn;
        savedLeftIn = leftIn;
        savedHeadingRad = Maths.wrap(headingRad);
        savedHubRawYawRad = Maths.wrap(safeHubYaw);
        savedPinpointRawHeadingRad = Maths.wrap(safePpYaw);
        savedAlliance = alliance != null ? alliance : Alliance.UNKNOWN;
        savedSourceOpMode = opModeName != null ? opModeName : "Auto";
        savedElapsedRealtimeMs = nowMs;
        valid = true;

        if (store != null) {
            try {
                JSONObject doc = new JSONObject()
                        .put("valid", true)
                        .put("forwardIn", savedForwardIn)
                        .put("leftIn", savedLeftIn)
                        .put("headingRad", savedHeadingRad)
                        .put("hubRawYawRad", savedHubRawYawRad)
                        .put("pinpointRawHeadingRad", savedPinpointRawHeadingRad)
                        .put("alliance", savedAlliance.name())
                        .put("sourceOpMode", savedSourceOpMode)
                        .put("elapsedRealtimeMs", savedElapsedRealtimeMs)
                        .put("updatedAt", CalibrationStore.timestamp());
                store.writeJson(CalibrationStore.HANDOFF_FILE, doc);
            } catch (JSONException ignored) {
                // In-memory snapshot remains valid.
            }
        }
    }

    public static boolean hasValidHandoff(CalibrationStore store) {
        long nowMs = safeElapsedMs();
        if (valid && (nowMs - savedElapsedRealtimeMs) <= MAX_MEMORY_HANDOFF_AGE_MS) {
            return true;
        }
        if (store != null) {
            JSONObject doc = store.readLocalJson(CalibrationStore.HANDOFF_FILE);
            if (doc != null && doc.optBoolean("valid", false)) {
                long ts = doc.optLong("elapsedRealtimeMs", -1L);
                if (ts > 0L && nowMs >= ts && (nowMs - ts) <= MAX_DISK_HANDOFF_AGE_MS) {
                    double f = doc.optDouble("forwardIn", Double.NaN);
                    double l = doc.optDouble("leftIn", Double.NaN);
                    double h = doc.optDouble("headingRad", Double.NaN);
                    if (Maths.finite(f, l, h)) {
                        savedForwardIn = f;
                        savedLeftIn = l;
                        savedHeadingRad = Maths.wrap(h);
                        savedHubRawYawRad = doc.optDouble("hubRawYawRad", 0.0);
                        savedPinpointRawHeadingRad = doc.optDouble("pinpointRawHeadingRad", h);
                        savedSourceOpMode = doc.optString("sourceOpMode", "DiskHandoff");
                        savedElapsedRealtimeMs = ts;
                        try {
                            savedAlliance = Alliance.valueOf(doc.optString("alliance", "UNKNOWN"));
                        } catch (IllegalArgumentException ignored) {
                            savedAlliance = Alliance.UNKNOWN;
                        }
                        valid = true;
                        return true;
                    }
                }
            }
        }
        return false;
    }

    /**
     * Attempts to restore Autonomous pose or anchor manual back-left corner into HybridLocalizer.
     * Safe to call repeatedly during TeleOp INIT.
     */
    public static RestoreStatus restoreToLocalizer(HybridLocalizer localizer, CalibrationStore store) {
        if (localizer == null) return RestoreStatus.WAITING_SENSOR;

        if (!hasValidHandoff(store)) {
            if (!localizer.isReadyForAnchor()) return RestoreStatus.WAITING_SENSOR;
            return localizer.anchorManualCorner() ? RestoreStatus.MANUAL_CORNER : RestoreStatus.WAITING_SENSOR;
        }

        // Case 1: Live Pinpoint already retains non-reset Auto pose
        if (localizer.canAnchorPosition() && !localizer.looksHardwareReset()) {
            if (localizer.acceptCurrentHardwarePose()) {
                return RestoreStatus.INHERITED_LIVE_PINPOINT;
            }
        }

        // Case 2: Pinpoint reset to (0,0,0) or disconnected -> reconstruct heading using Control Hub IMU delta
        double reconstructedHeading = savedHeadingRad;
        double currentHubYaw = localizer.getRawHubYawRad();
        if (Double.isFinite(currentHubYaw) && Double.isFinite(savedHubRawYawRad)) {
            reconstructedHeading = Maths.wrap(savedHeadingRad + Maths.wrap(currentHubYaw - savedHubRawYawRad));
        }

        if (localizer.isReadyForAnchor()) {
            boolean ok = localizer.anchor(savedForwardIn, -savedLeftIn, reconstructedHeading);
            if (ok) return RestoreStatus.RESTORED_FROM_SNAPSHOT;
        }
        return RestoreStatus.WAITING_SENSOR;
    }

    public static void clear(CalibrationStore store) {
        valid = false;
        savedForwardIn = savedLeftIn = savedHeadingRad = savedHubRawYawRad = savedPinpointRawHeadingRad = 0.0;
        savedAlliance = Alliance.UNKNOWN;
        savedSourceOpMode = "";
        savedElapsedRealtimeMs = 0L;
        if (store != null) {
            try {
                store.writeJson(CalibrationStore.HANDOFF_FILE, new JSONObject().put("valid", false));
            } catch (JSONException ignored) {
                // Ignore.
            }
        }
    }

    public static Alliance alliance() {
        return savedAlliance;
    }

    public static String summary() {
        if (!valid) return "无自动接续数据(将从左后角起点锚定)";
        return String.format(Locale.US, "已接续[%s/%s] 右%.1f 前%.1f 朝向%+.1f°",
                savedSourceOpMode, savedAlliance.name(),
                -savedLeftIn, savedForwardIn, Math.toDegrees(savedHeadingRad));
    }

    private static long safeElapsedMs() {
        try {
            return SystemClock.elapsedRealtime();
        } catch (Throwable ignored) {
            // Pure-JVM unit tests without Android mock.
            return System.currentTimeMillis();
        }
    }
}
