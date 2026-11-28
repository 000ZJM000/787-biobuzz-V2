package org.firstinspires.ftc.teamcode.v2.core;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Manages Lynx manual bulk-read caching and exception-safe hardware shutdowns.
 * Never throws during construction, frame clearing, or closing.
 */
public final class ControlLoop implements AutoCloseable {
    private static final String TAG = "BioBuzzV2Loop";
    private final Map<LynxModule, LynxModule.BulkCachingMode> previousModes = new LinkedHashMap<>();

    public ControlLoop(HardwareMap hardware) {
        if (hardware == null) return;
        try {
            List<LynxModule> modules = hardware.getAll(LynxModule.class);
            for (LynxModule module : modules) {
                if (module == null) continue;
                try {
                    previousModes.put(module, module.getBulkCachingMode());
                    module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
                } catch (RuntimeException failure) {
                    RobotLog.ww(TAG, "Failed to configure bulk caching on hub: %s", failure.toString());
                }
            }
        } catch (RuntimeException failure) {
            RobotLog.ww(TAG, "Failed to enumerate LynxModules: %s", failure.toString());
        }
    }

    public double beginFrame() {
        double now = Maths.time();
        for (LynxModule module : previousModes.keySet()) {
            try {
                module.clearBulkCache();
            } catch (RuntimeException failure) {
                RobotLog.ww(TAG, "clearBulkCache failed: %s", failure.toString());
            }
        }
        return now;
    }

    public static void safeStop(String device, Runnable stopAction) {
        if (stopAction == null) return;
        try {
            stopAction.run();
        } catch (RuntimeException unavailable) {
            RobotLog.ww(TAG, "safeStop(%s): %s", device, unavailable.toString());
        }
    }

    @Override
    public void close() {
        for (Map.Entry<LynxModule, LynxModule.BulkCachingMode> entry : previousModes.entrySet()) {
            LynxModule module = entry.getKey();
            LynxModule.BulkCachingMode mode = entry.getValue();
            safeStop("Lynx bulk cache", new Runnable() {
                @Override
                public void run() {
                    module.clearBulkCache();
                    if (mode != null) {
                        module.setBulkCachingMode(mode);
                    }
                }
            });
        }
        previousModes.clear();
    }
}
