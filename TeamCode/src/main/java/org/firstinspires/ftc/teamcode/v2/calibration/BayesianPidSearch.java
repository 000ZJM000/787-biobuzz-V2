package org.firstinspires.ftc.teamcode.v2.calibration;

import org.firstinspires.ftc.teamcode.v2.core.Maths;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;
import java.util.Random;
import java.util.function.BooleanSupplier;

/**
 * Constrained Dual-Gaussian-Process Bayesian PID search.
 * Features space-filling warmup, 3-pool global + trust-region acquisition,
 * and non-collapsing trust-region radius so optimization does not converge prematurely.
 */
public final class BayesianPidSearch {
    public static final int MIN_ROUNDS = 14;
    public static final int MAX_ROUNDS = 24;
    public static final int HISTORY_STRIDE = 6;
    public static final int HISTORY_ROWS = 40;
    public static final int VERIFICATION_ROUNDS = 2;
    private static final int FINALISTS = 4;
    private static final int WARMUP_OBSERVATIONS = 6;

    // Diverse space-filling anchors in normalized [0, 1]^3 space
    private static final double[][] WARMUP_DESIGN = {
            {0.72, 0.10, 0.55}, // bold high-P + strong D
            {0.35, 0.05, 0.25}, // moderate safe damped
            {0.85, 0.02, 0.80}, // aggressive P + high D
            {0.55, 0.45, 0.40}, // mid P + active I + mid D
            {0.22, 0.25, 0.65}  // low P + high D
    };

    private final double[] min, max, scale, safeRecoveryCenter;
    private final Random random = new Random(System.nanoTime() ^ 78727L);
    private final List<Observation> data = new ArrayList<>();
    private final List<Review> reviews = new ArrayList<>();
    private int historyCount = 0;

    public interface Trial {
        Result test(double[] gains, boolean verification, int pattern) throws InterruptedException;
    }

    public static final class Result {
        public final double cost, margin, steadyErrorDeg;
        public final boolean settled;
        public final String reason;

        public Result(double cost, double margin, boolean settled, String reason, double steadyErrorDeg) {
            this.cost = cost;
            this.margin = margin;
            this.settled = settled;
            this.reason = reason != null ? reason : "";
            this.steadyErrorDeg = steadyErrorDeg;
        }

        public static Result unavailable(String reason) {
            return new Result(Double.NaN, Double.NaN, false, reason, Double.NaN);
        }
    }

    public static final class Review {
        public final double[] gains;
        public final int passed;
        public final double score, steadyErrorDeg, measuredScore;
        public final String firstFailure;

        Review(double[] gains, int passed, double score, String firstFailure,
               double steadyErrorDeg, double measuredScore) {
            this.gains = gains;
            this.passed = passed;
            this.score = score;
            this.firstFailure = firstFailure;
            this.steadyErrorDeg = steadyErrorDeg;
            this.measuredScore = measuredScore;
        }

        public boolean qualified() {
            return passed == VERIFICATION_ROUNDS && Double.isFinite(score);
        }
    }

    public BayesianPidSearch(double[] min, double[] max, double[] scale, double[] safeRecoveryCenter) {
        this.min = min.clone();
        this.max = max.clone();
        this.scale = scale.clone();
        this.safeRecoveryCenter = safeRecoveryCenter != null ? safeRecoveryCenter.clone() : new double[]{0.35, 0.05, 0.30};
    }

    public List<Review> reviews() { return new ArrayList<>(reviews); }
    public Review incumbent() { return reviews.isEmpty() ? null : reviews.get(0); }

    public Review bestCandidate() {
        Review best = null;
        for (int i = 1; i < reviews.size(); i++) {
            Review row = reviews.get(i);
            if (!row.qualified()) continue;
            if (best == null || row.score < best.score) best = row;
        }
        return best;
    }

    public Review bestFallbackCandidate() {
        Review best = null;
        for (int i = 1; i < reviews.size(); i++) {
            Review row = reviews.get(i);
            if (!Double.isFinite(row.measuredScore) || row.measuredScore >= 8.5) continue;
            if (best == null || row.passed > best.passed
                    || (row.passed == best.passed && row.measuredScore < best.measuredScore)) {
                best = row;
            }
        }
        return best;
    }

    public int searchCount() { return Math.max(0, data.size() - historyCount); }
    public int historyCount() { return historyCount; }

    public double bestSearchCost() {
        double best = Double.POSITIVE_INFINITY;
        for (int i = historyCount; i < data.size(); i++) {
            double c = data.get(i).result.cost;
            if (Double.isFinite(c) && c < best) best = c;
        }
        return Double.isFinite(best) ? best : Double.NaN;
    }

    public void tune(double[] existing, Trial trial, BooleanSupplier cancelled, double[] history)
            throws InterruptedException {
        if (existing == null || existing.length < 3 || trial == null || cancelled == null) return;
        loadHistory(history);
        double[] baseline = normalize(existing);
        double[] center = baseline;
        double radius = 0.48;
        double best = Double.POSITIVE_INFINITY;
        double record = Double.POSITIVE_INFINITY;

        for (Observation row : data) {
            if (row.result.settled && row.result.margin >= 0.0 && row.result.cost < best) {
                best = row.result.cost;
                center = row.x;
            }
        }

        int stagnant = 0, lastRecord = 0, gpRounds = 0;
        boolean resample = false;
        for (int round = 0, attempts = 0; round < MAX_ROUNDS && attempts < MAX_ROUNDS + 14
                && !cancelled.getAsBoolean(); attempts++) {
            boolean trySafeSeed = attempts == 1 && !data.isEmpty()
                    && (!data.get(data.size() - 1).result.settled || data.get(data.size() - 1).result.margin < 0.0)
                    && distance(safeRecoveryCenter, baseline) >= 0.04;
            boolean usedGp = attempts > 0 && !trySafeSeed && !resample && searchCount() >= WARMUP_OBSERVATIONS
                    && hasFeasibleObservation();
            double[] x = attempts == 0 ? baseline
                    : trySafeSeed ? safeRecoveryCenter.clone()
                    : resample ? sampleGlobalNovel()
                    : propose(center, radius, round, gpRounds, cancelled);
            if (cancelled.getAsBoolean()) return;

            double[] testedGains = gains(x);
            Result score = trial.test(testedGains, false, attempts);
            resample = !measured(score);
            if (resample) continue;

            data.add(new Observation(x, score));
            round++;
            if (usedGp) gpRounds++;
            if (score.settled && score.margin >= 0.0 && score.cost < record) {
                record = score.cost;
                lastRecord = round;
            }
            if (score.settled && score.margin >= 0.0 && score.cost < best - 0.015) {
                best = score.cost;
                center = x;
                stagnant = 0;
                radius = Math.min(0.55, radius * 1.15);
            } else {
                stagnant++;
                if (stagnant >= 6) {
                    // Rebound trust-region radius to escape local minima
                    radius = 0.45;
                    stagnant = 0;
                } else if (stagnant >= 4) {
                    radius = Math.max(0.14, radius * 0.80);
                }
            }
            if (round >= MIN_ROUNDS && gpRounds >= 6 && Double.isFinite(record) && (round - lastRecord >= 6)) {
                break;
            }
        }
        if (cancelled.getAsBoolean() || searchCount() < MIN_ROUNDS) return;

        List<double[]> finalists = new ArrayList<>();
        finalists.add(baseline);
        List<Observation> rankedCurrent = new ArrayList<>(data.subList(historyCount, data.size()));
        rankedCurrent.sort(new Comparator<Observation>() {
            @Override
            public int compare(Observation a, Observation b) {
                return Double.compare(a.result.cost, b.result.cost);
            }
        });
        for (Observation o : rankedCurrent) {
            if (!o.result.settled || o.result.margin < 0.0) continue;
            if (isDistinct(finalists, o.x)) finalists.add(o.x);
            if (finalists.size() == FINALISTS) break;
        }
        if (finalists.size() < FINALISTS && historyCount > 0) {
            List<Observation> rankedHistory = new ArrayList<>(data.subList(0, historyCount));
            rankedHistory.sort(new Comparator<Observation>() {
                @Override
                public int compare(Observation a, Observation b) {
                    return Double.compare(a.result.cost, b.result.cost);
                }
            });
            for (Observation o : rankedHistory) {
                if (!o.result.settled || o.result.margin < 0.0) continue;
                if (isDistinct(finalists, o.x)) finalists.add(o.x);
                if (finalists.size() == FINALISTS) break;
            }
        }
        if (finalists.size() < FINALISTS && data.size() >= WARMUP_OBSERVATIONS) {
            double[] gpOptimum = proposeFinalist(finalists, cancelled);
            if (gpOptimum != null && isDistinct(finalists, gpOptimum)) finalists.add(gpOptimum);
        }
        if (finalists.size() == 1 && !rankedCurrent.isEmpty()) {
            Observation safest = null;
            for (Observation o : rankedCurrent) {
                if (!isDistinct(finalists, o.x)) continue;
                if (safest == null || o.result.margin > safest.result.margin + 1e-6
                        || (Math.abs(o.result.margin - safest.result.margin) <= 1e-6 && o.result.cost < safest.result.cost)) {
                    safest = o;
                }
            }
            if (safest != null) finalists.add(safest.x);
        }

        double[][] costs = new double[finalists.size()][VERIFICATION_ROUNDS];
        double[] steadyErrors = new double[finalists.size()];
        Arrays.fill(steadyErrors, Double.NaN);
        double[] measuredSum = new double[finalists.size()];
        int[] measuredCount = new int[finalists.size()];
        int[] passed = new int[finalists.size()];
        String[] firstFailure = new String[finalists.size()];

        for (int repeat = 0; repeat < VERIFICATION_ROUNDS; repeat++) {
            for (int i = 0; i < finalists.size(); i++) {
                if (cancelled.getAsBoolean()) return;
                int j = (i + repeat) % finalists.size();
                double[] candidate = j == 0 ? new double[]{existing[0], existing[1], existing[2]} : gains(finalists.get(j));
                Result result = trial.test(candidate, true, repeat);
                if (!measured(result) && !cancelled.getAsBoolean()) {
                    Result retry = trial.test(candidate, true, repeat);
                    if (retry != null) result = retry;
                }
                if (measured(result)) {
                    measuredSum[j] += result.cost;
                    measuredCount[j]++;
                    if (Double.isFinite(result.steadyErrorDeg)) {
                        steadyErrors[j] = Double.isFinite(steadyErrors[j])
                                ? Math.max(steadyErrors[j], result.steadyErrorDeg)
                                : result.steadyErrorDeg;
                    }
                }
                boolean pass = measured(result) && result.settled && result.margin >= 0.0;
                costs[j][repeat] = pass ? result.cost : Double.POSITIVE_INFINITY;
                if (pass) {
                    passed[j]++;
                } else if (firstFailure[j] == null) {
                    String reason = result != null && !result.reason.isEmpty() ? result.reason
                            : !measured(result) ? "无有效读数"
                            : result.margin < 0.0 ? "超调/震荡超限" : "未停稳";
                    firstFailure[j] = "第" + (repeat + 1) + "组 " + reason;
                }
            }
        }

        reviews.clear();
        for (int i = 0; i < costs.length; i++) {
            double value = passed[i] == VERIFICATION_ROUNDS ? validationScore(costs[i]) : Double.POSITIVE_INFINITY;
            double measuredScore = measuredCount[i] > 0 ? measuredSum[i] / measuredCount[i] : Double.POSITIVE_INFINITY;
            reviews.add(new Review(
                    i == 0 ? new double[]{existing[0], existing[1], existing[2]} : gains(finalists.get(i)),
                    passed[i], value, firstFailure[i], steadyErrors[i], measuredScore));
        }
    }

    public double[] history() {
        int rows = Math.min(HISTORY_ROWS, data.size());
        double[] result = new double[rows * HISTORY_STRIDE];
        for (int i = 0; i < rows; i++) {
            Observation row = data.get(data.size() - rows + i);
            int j = i * HISTORY_STRIDE;
            System.arraycopy(gains(row.x), 0, result, j, 3);
            result[j + 3] = row.result.cost;
            result[j + 4] = row.result.margin;
            result[j + 5] = row.result.settled ? 1.0 : 0.0;
        }
        return result;
    }

    private void loadHistory(double[] history) {
        if (history == null) return;
        for (int i = 0; i + HISTORY_STRIDE <= history.length; i += HISTORY_STRIDE) {
            double[] old = {history[i], history[i + 1], history[i + 2]};
            boolean inBounds = true;
            for (int axis = 0; axis < 3; axis++) {
                inBounds &= Double.isFinite(old[axis]) && old[axis] >= min[axis] && old[axis] <= max[axis];
            }
            Result remembered = new Result(history[i + 3], history[i + 4], history[i + 5] == 1.0, "", Double.NaN);
            if (inBounds && measured(remembered)) {
                data.add(new Observation(normalize(old), remembered));
            }
        }
        historyCount = data.size();
    }

    private boolean hasFeasibleObservation() {
        for (Observation o : data) {
            if (o.result.margin >= 0.0) return true;
        }
        return false;
    }

    private static boolean measured(Result result) {
        return result != null && Maths.finite(result.cost, result.margin);
    }

    private double[] propose(double[] center, double radius, int round, int gpRounds, BooleanSupplier cancelled) {
        int done = searchCount();
        if (done < WARMUP_OBSERVATIONS) {
            int idx = Math.max(0, done - 1);
            if (idx < WARMUP_DESIGN.length) {
                double[] candidate = WARMUP_DESIGN[idx].clone();
                if (nearestDistance(candidate) >= 0.04) return candidate;
            }
            return sampleGlobalNovel();
        }
        if (!hasFeasibleObservation()) {
            return sampleGlobalNovel();
        }

        GaussianProcess objective = GaussianProcess.fit(data, false);
        GaussianProcess safety = GaussianProcess.fit(data, true);
        if (objective == null || safety == null) {
            return sampleGlobalNovel();
        }

        double progress = Maths.clip((round - WARMUP_OBSERVATIONS)
                / (double) Math.max(1, MAX_ROUNDS - WARMUP_OBSERVATIONS), 0.0, 1.0);
        boolean exploreRound = (gpRounds % 3 == 0);
        double beta = exploreRound ? 1.65 : (1.05 * (1.0 - progress) + 0.30 * progress);
        double safetyBeta = exploreRound ? 0.25 : 0.40;
        double minSep = progress >= 0.6 ? 0.020 : 0.032;

        double[] winner = null;
        double bestAcquisition = Double.POSITIVE_INFINITY;
        double[] fallback = null;
        double bestFallback = Double.NEGATIVE_INFINITY;
        double[] work = new double[data.size()];

        for (int i = 0; i < 3072; i++) {
            if (i % 64 == 0 && cancelled.getAsBoolean()) break;
            double[] x;
            if (i < 1075) {
                // 35% local refinement around best
                x = sample(center, Math.max(0.06, 0.40 * radius));
            } else if (i < 2150) {
                // 35% medium trust-region exploration
                x = sample(center, radius);
            } else {
                // 30% pure global exploration across [0, 1]^3
                x = new double[]{random.nextDouble(), random.nextDouble(), random.nextDouble()};
            }

            double nearest = Double.POSITIVE_INFINITY;
            boolean nearViolation = false;
            for (Observation o : data) {
                double separation = distance(x, o.x);
                nearest = Math.min(nearest, separation);
                nearViolation |= o.result.margin < -0.05 && separation < 0.05;
            }
            if (nearest < minSep) continue;
            double[] limit = safety.predict(x, work);
            double[] cost = objective.predict(x, work);
            if (!Maths.finite(limit[0], limit[1], cost[0], cost[1])) continue;
            if (nearest >= Math.max(0.02, minSep)) {
                double feasibility = limit[0] + 0.5 * limit[1] - 0.15 * cost[0];
                if (feasibility > bestFallback) {
                    bestFallback = feasibility;
                    fallback = x;
                }
            }
            if (nearViolation) continue;
            if (limit[0] - safetyBeta * limit[1] < 0.0) continue;
            double acquisition = cost[0] - beta * cost[1];
            if (acquisition < bestAcquisition) {
                bestAcquisition = acquisition;
                winner = x;
            }
        }
        if (winner != null) return winner;
        return fallback != null ? fallback : sampleGlobalNovel();
    }

    private double[] proposeFinalist(List<double[]> finalists, BooleanSupplier cancelled) {
        GaussianProcess objective = GaussianProcess.fit(data, false);
        GaussianProcess safety = GaussianProcess.fit(data, true);
        if (objective == null || safety == null) return null;
        double[] winner = null;
        double bestCost = Double.POSITIVE_INFINITY;
        double[] work = new double[data.size()];
        for (int i = 0; i < 1536; i++) {
            if (i % 64 == 0 && cancelled.getAsBoolean()) break;
            double[] x = {random.nextDouble(), random.nextDouble(), random.nextDouble()};
            if (!isDistinct(finalists, x)) continue;
            double[] limit = safety.predict(x, work);
            if (!Maths.finite(limit[0]) || limit[0] < 0.02) continue;
            double[] cost = objective.predict(x, work);
            if (Maths.finite(cost[0]) && cost[0] < bestCost) {
                bestCost = cost[0];
                winner = x;
            }
        }
        return winner;
    }

    private double[] sampleGlobalNovel() {
        double[] best = {random.nextDouble(), random.nextDouble(), random.nextDouble()};
        double bestNearest = nearestDistance(best);
        for (int attempt = 1; attempt < 48; attempt++) {
            double[] candidate = {random.nextDouble(), random.nextDouble(), random.nextDouble()};
            double nearest = nearestDistance(candidate);
            if (nearest >= 0.08) return candidate;
            if (nearest > bestNearest) {
                bestNearest = nearest;
                best = candidate;
            }
        }
        return best;
    }

    private double nearestDistance(double[] x) {
        double nearest = Double.POSITIVE_INFINITY;
        for (Observation o : data) nearest = Math.min(nearest, distance(x, o.x));
        return nearest;
    }

    private static boolean isDistinct(List<double[]> existing, double[] candidate) {
        for (double[] x : existing) {
            if (distance(x, candidate) <= 0.035) return false;
        }
        return true;
    }

    private double[] sample(double[] center, double radius) {
        double[] x = new double[3];
        for (int i = 0; i < 3; i++) {
            double lo = Math.max(0.0, center[i] - radius);
            double hi = Math.min(1.0, center[i] + radius);
            x[i] = lo + random.nextDouble() * (hi - lo);
        }
        return x;
    }

    private static double validationScore(double[] scores) {
        double med = Maths.median(scores, scores.length);
        double max = Double.NEGATIVE_INFINITY;
        for (double s : scores) max = Math.max(max, s);
        return 0.65 * med + 0.35 * max;
    }

    private double[] normalize(double[] gains) {
        double[] x = new double[3];
        for (int i = 0; i < 3; i++) {
            double denom = Math.max(1e-6, scale[i]);
            double span = Math.max(1e-6, max[i] - min[i]);
            x[i] = Maths.clip(Math.log1p((Maths.clip(gains[i], min[i], max[i]) - min[i]) / denom)
                    / Math.log1p(span / denom), 0.0, 1.0);
        }
        return x;
    }

    private double[] gains(double[] x) {
        double[] gains = new double[3];
        for (int i = 0; i < 3; i++) {
            double denom = Math.max(1e-6, scale[i]);
            double span = Math.max(1e-6, max[i] - min[i]);
            gains[i] = Maths.clip(min[i] + denom * Math.expm1(Maths.clip(x[i], 0.0, 1.0) * Math.log1p(span / denom)),
                    min[i], max[i]);
        }
        return gains;
    }

    private static double distance(double[] a, double[] b) {
        return Math.sqrt(square(a[0] - b[0]) + square(a[1] - b[1]) + square(a[2] - b[2]));
    }

    private static double square(double v) { return v * v; }

    private static final class Observation {
        final double[] x;
        final Result result;

        Observation(double[] x, Result result) {
            this.x = x;
            this.result = result;
        }
    }

    private static final class GaussianProcess {
        final List<Observation> data;
        final double mean, deviation, length, noise, loss;
        final double[][] lower;
        final double[] alpha;
        final boolean valid;

        static GaussianProcess fit(List<Observation> data, boolean constraint) {
            if (data == null || data.isEmpty()) return null;
            double[] y = new double[data.size()];
            double sum = 0.0;
            for (int i = 0; i < data.size(); i++) {
                y[i] = constraint ? data.get(i).result.margin : data.get(i).result.cost;
                sum += y[i];
            }
            double mean = sum / data.size();
            double sqSum = 0.0;
            for (double v : y) sqSum += square(v - mean);
            double deviation = Math.max(constraint ? 0.12 : 0.10, Math.sqrt(sqSum / data.size()));
            for (int i = 0; i < y.length; i++) y[i] = (y[i] - mean) / deviation;

            GaussianProcess best = null;
            for (double length : new double[]{0.10, 0.18, 0.30, 0.48, 0.75}) {
                for (double noise : new double[]{0.02, 0.06, 0.15}) {
                    GaussianProcess model = new GaussianProcess(data, y, mean, deviation, length, noise);
                    if (model.valid && (best == null || model.loss < best.loss)) best = model;
                }
            }
            return best;
        }

        GaussianProcess(List<Observation> data, double[] y, double mean, double deviation,
                        double length, double noise) {
            this.data = data;
            this.mean = mean;
            this.deviation = deviation;
            this.length = length;
            this.noise = noise;
            int n = data.size();
            lower = new double[n][n];

            boolean factored = false;
            double extraJitter = 0.0;
            for (double jitter : new double[]{0.0, 1e-6, 1e-4, 1e-2}) {
                if (tryCholesky(n, noise + jitter)) {
                    factored = true;
                    extraJitter = jitter;
                    break;
                }
            }
            if (!factored) {
                this.alpha = new double[n];
                this.loss = Double.POSITIVE_INFINITY;
                this.valid = false;
                return;
            }
            double likelihood = 0.0;
            for (int i = 0; i < n; i++) {
                likelihood += Math.log(Math.max(1e-12, lower[i][i]));
            }
            alpha = y.clone();
            forward(alpha);
            for (double value : alpha) likelihood += 0.5 * value * value;
            for (int i = n - 1; i >= 0; i--) {
                for (int j = i + 1; j < n; j++) alpha[i] -= lower[j][i] * alpha[j];
                alpha[i] /= lower[i][i];
            }
            this.loss = Double.isFinite(likelihood) ? likelihood + 10.0 * extraJitter : Double.POSITIVE_INFINITY;
            this.valid = Double.isFinite(this.loss);
        }

        private boolean tryCholesky(int n, double diagNoise) {
            for (int i = 0; i < n; i++) {
                for (int j = 0; j <= i; j++) {
                    double value = i == j ? 1.0 + diagNoise : kernel(data.get(i).x, data.get(j).x);
                    for (int k = 0; k < j; k++) value -= lower[i][k] * lower[j][k];
                    if (i == j) {
                        if (!Double.isFinite(value) || value <= 1e-10) return false;
                        lower[i][j] = Math.sqrt(value);
                    } else {
                        lower[i][j] = value / lower[j][j];
                    }
                }
            }
            return true;
        }

        double[] predict(double[] x, double[] work) {
            double value = 0.0;
            for (int i = 0; i < data.size(); i++) {
                work[i] = kernel(x, data.get(i).x);
                value += alpha[i] * work[i];
            }
            forward(work);
            double variance = 1.0 + noise * 0.25;
            for (int i = 0; i < data.size(); i++) variance -= square(work[i]);
            return new double[]{mean + deviation * value, deviation * Math.sqrt(Math.max(0.0, variance))};
        }

        private void forward(double[] values) {
            for (int i = 0; i < data.size(); i++) {
                for (int j = 0; j < i; j++) values[i] -= lower[i][j] * values[j];
                values[i] /= lower[i][i];
            }
        }

        private double kernel(double[] a, double[] b) {
            double d = Math.sqrt(5.0) * distance(a, b) / length;
            return (1.0 + d + d * d / 3.0) * Math.exp(-d);
        }
    }
}
