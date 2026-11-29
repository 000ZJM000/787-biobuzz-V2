package org.firstinspires.ftc.teamcode.v2.core;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.Collections;
import java.util.List;

/**
 * Periodic battery voltage monitor providing 12 V nominal compensation.
 * Safe against missing/unresponsive voltage sensors and non-finite readings.
 */
public final class BatteryVoltage {
    public static final double NOMINAL_VOLTS = 12.0;
    public static final double MIN_SAFE_VOLTS = 9.0;
    public static final double MAX_SAFE_VOLTS = 14.5;
    public static final double LOW_VOLTS_THRESHOLD = 10.5;
    private static final double SAMPLE_PERIOD_SEC = 0.10;

    private final List<VoltageSensor> sensors;
    private double nextSampleTime = Double.NEGATIVE_INFINITY;
    private double volts = NOMINAL_VOLTS;
    private boolean measured = false;

    public BatteryVoltage(HardwareMap map) {
        List<VoltageSensor> found = Collections.emptyList();
        if (map != null) {
            try {
                found = map.getAll(VoltageSensor.class);
            } catch (RuntimeException ignored) {
                found = Collections.emptyList();
            }
        }
        this.sensors = found != null ? found : Collections.<VoltageSensor>emptyList();
        update(Maths.time());
    }

    /** Constructor for pure-Java unit verification without HardwareMap. */
    public BatteryVoltage(double initialVolts, boolean measured) {
        this.sensors = Collections.emptyList();
        this.measured = measured && Double.isFinite(initialVolts) && initialVolts > 0.0;
        this.volts = this.measured ? Maths.clip(initialVolts, MIN_SAFE_VOLTS, MAX_SAFE_VOLTS) : NOMINAL_VOLTS;
    }

    public void update(double now) {
        if (sensors.isEmpty()) return;
        if (Double.isFinite(now) && now < nextSampleTime) return;
        nextSampleTime = (Double.isFinite(now) ? now : Maths.time()) + SAMPLE_PERIOD_SEC;
        double highest = 0.0;
        for (VoltageSensor sensor : sensors) {
            if (sensor == null) continue;
            try {
                double reading = sensor.getVoltage();
                if (Double.isFinite(reading) && reading > 1.0) {
                    highest = Math.max(highest, reading);
                }
            } catch (RuntimeException ignored) {
                // Continue checking remaining hubs.
            }
        }
        measured = highest > 0.0;
        volts = measured ? Maths.clip(highest, MIN_SAFE_VOLTS, MAX_SAFE_VOLTS) : NOMINAL_VOLTS;
    }

    public void setSimulatedVolts(double v) {
        if (Double.isFinite(v) && v > 1.0) {
            measured = true;
            volts = Maths.clip(v, MIN_SAFE_VOLTS, MAX_SAFE_VOLTS);
        } else {
            measured = false;
            volts = NOMINAL_VOLTS;
        }
    }

    public double volts() {
        return volts;
    }

    public boolean measured() {
        return measured;
    }

    public boolean low() {
        return measured && volts < LOW_VOLTS_THRESHOLD;
    }

    /** Multiplicative factor (12.0 / V_bat) to maintain 12 V-equivalent output. */
    public double scaleFactor() {
        return NOMINAL_VOLTS / Math.max(MIN_SAFE_VOLTS, volts);
    }

    /**
     * Boost-only voltage scale (max(1.0, 12.0 / V_bat)): boosts power when battery sags below 12 V,
     * without artificially throttling full-throttle 1.0 acceleration when battery is freshly charged (> 12 V).
     */
    public double boostOnlyScaleFactor() {
        return Math.max(1.0, scaleFactor());
    }

    /** Converts a 12 V-normalized command into actual duty cycle [-limit, limit]. */
    public double dutyFromNominal(double nominalCommand, double limit) {
        if (!Double.isFinite(nominalCommand) || !Double.isFinite(limit)) return 0.0;
        double safeLimit = Math.abs(limit);
        return Maths.clip(nominalCommand * scaleFactor(), -safeLimit, safeLimit);
    }

    /** Converts an applied duty cycle back into 12 V-normalized command. */
    public double nominalFromDuty(double duty) {
        if (!Double.isFinite(duty)) return 0.0;
        return duty * volts / NOMINAL_VOLTS;
    }
}
