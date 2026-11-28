package org.firstinspires.ftc.teamcode.v2.core;

import java.util.Arrays;

/**
 * Core scalar, angle, time, PIDF, and regularized least-squares utilities.
 * All helpers guard against non-finite values and never throw.
 */
public final class Maths {
    public static final double TURN = 2.0 * Math.PI;

    private Maths() {}

    public static double clip(double value, double low, double high) {
        if (!Double.isFinite(value)) return Double.isFinite(low) ? low : 0.0;
        if (low > high) {
            double tmp = low;
            low = high;
            high = tmp;
        }
        return Math.max(low, Math.min(high, value));
    }

    /** Wrap an angle in radians to [-pi, pi). */
    public static double wrap(double angle) {
        if (!Double.isFinite(angle)) return 0.0;
        double wrapped = angle % TURN;
        if (wrapped >= Math.PI) wrapped -= TURN;
        if (wrapped < -Math.PI) wrapped += TURN;
        return wrapped;
    }

    public static double deadzone(double command, double threshold) {
        if (!Double.isFinite(command)) return 0.0;
        double dz = Math.max(0.0, threshold);
        return Math.abs(command) < dz ? 0.0 : command;
    }

    public static double scaledDeadzone(double command, double threshold) {
        if (!Double.isFinite(command)) return 0.0;
        double dz = clip(threshold, 0.0, 0.95);
        double mag = Math.abs(command);
        return mag < dz ? 0.0 : Math.copySign((mag - dz) / (1.0 - dz), command);
    }

    public static boolean finite(double... values) {
        if (values == null) return false;
        for (double value : values) {
            if (!Double.isFinite(value)) return false;
        }
        return true;
    }

    public static double median(double[] values, int count) {
        if (values == null || count <= 0) return Double.NaN;
        int len = Math.min(count, values.length);
        double[] ordered = new double[len];
        int valid = 0;
        for (int i = 0; i < len; i++) {
            if (Double.isFinite(values[i])) {
                ordered[valid++] = values[i];
            }
        }
        if (valid == 0) return Double.NaN;
        Arrays.sort(ordered, 0, valid);
        return 0.5 * (ordered[(valid - 1) / 2] + ordered[valid / 2]);
    }

    public static double time() {
        return System.nanoTime() * 1e-9;
    }

    /** Anti-windup PIDF controller with optional I-zone and derivative on measurement. */
    public static final class SafePid {
        private double kP, kI, kD, kF;
        private double integralLimit = 0.25;
        private double iZone = Double.POSITIVE_INFINITY;
        private double integral = 0.0;

        public SafePid(double kP, double kI, double kD, double kF, double integralLimit, double iZone) {
            setGains(kP, kI, kD, kF);
            this.integralLimit = Math.max(0.0, Double.isFinite(integralLimit) ? integralLimit : 0.25);
            this.iZone = (Double.isFinite(iZone) && iZone > 0.0) ? iZone : Double.POSITIVE_INFINITY;
        }

        public void setGains(double kP, double kI, double kD, double kF) {
            this.kP = Double.isFinite(kP) ? kP : 0.0;
            this.kI = Double.isFinite(kI) ? kI : 0.0;
            this.kD = Double.isFinite(kD) ? kD : 0.0;
            this.kF = Double.isFinite(kF) ? kF : 0.0;
        }

        public double update(double error, double measuredRate, double ff, double dt,
                             double minOutput, double maxOutput) {
            if (!finite(error, measuredRate, ff, dt, minOutput, maxOutput)) {
                return 0.0;
            }
            double safeDt = clip(dt, 0.0, 0.25);
            double base = kP * error - kD * measuredRate + kF + ff;
            boolean inZone = Math.abs(error) <= iZone;
            double candidateIntegral = inZone
                    ? clip(integral + kI * error * safeDt, -integralLimit, integralLimit)
                    : 0.0;
            double requested = base + candidateIntegral;
            if (!inZone) {
                integral = 0.0;
            } else if ((requested <= maxOutput || candidateIntegral <= integral)
                    && (requested >= minOutput || candidateIntegral >= integral)) {
                integral = candidateIntegral;
            }
            return clip(base + integral, minOutput, maxOutput);
        }

        public double integral() {
            return integral;
        }

        public void reset() {
            integral = 0.0;
        }
    }

    /** Small weighted ridge-regularized linear least-squares solver. */
    public static final class LeastSquares {
        private final double[][] rows;

        public LeastSquares(double[] penalty, double[] prior) {
            int n = penalty != null ? penalty.length : 0;
            rows = new double[n][n + 1];
            for (int i = 0; i < n; i++) {
                double p = Double.isFinite(penalty[i]) && penalty[i] >= 0.0 ? penalty[i] : 1e-6;
                rows[i][i] = p;
                if (prior != null && i < prior.length && Double.isFinite(prior[i])) {
                    rows[i][n] = p * prior[i];
                }
            }
        }

        public void add(double[] features, double target, double weight) {
            int size = rows.length;
            if (size == 0 || features == null || features.length < size
                    || !Double.isFinite(target) || !Double.isFinite(weight) || weight <= 0.0) {
                return;
            }
            for (int i = 0; i < size; i++) {
                if (!Double.isFinite(features[i])) return;
            }
            for (int i = 0; i < size; i++) {
                double factor = weight * features[i];
                for (int j = 0; j < size; j++) {
                    rows[i][j] += factor * features[j];
                }
                rows[i][size] += factor * target;
            }
        }

        public double[] solve() {
            int size = rows.length;
            if (size == 0) return null;
            double[][] a = new double[size][size + 1];
            for (int i = 0; i < size; i++) {
                System.arraycopy(rows[i], 0, a[i], 0, size + 1);
            }
            for (int column = 0; column < size; column++) {
                int pivot = column;
                for (int row = column + 1; row < size; row++) {
                    if (Math.abs(a[row][column]) > Math.abs(a[pivot][column])) {
                        pivot = row;
                    }
                }
                if (Math.abs(a[pivot][column]) < 1e-12 || !Double.isFinite(a[pivot][column])) {
                    return null;
                }
                double[] swapped = a[column];
                a[column] = a[pivot];
                a[pivot] = swapped;
                double divisor = a[column][column];
                for (int j = column; j <= size; j++) {
                    a[column][j] /= divisor;
                }
                for (int row = 0; row < size; row++) {
                    if (row == column) continue;
                    double factor = a[row][column];
                    for (int j = column; j <= size; j++) {
                        a[row][j] -= factor * a[column][j];
                    }
                }
            }
            double[] result = new double[size];
            for (int i = 0; i < size; i++) {
                if (!Double.isFinite(a[i][size])) return null;
                result[i] = a[i][size];
            }
            return result;
        }
    }
}
