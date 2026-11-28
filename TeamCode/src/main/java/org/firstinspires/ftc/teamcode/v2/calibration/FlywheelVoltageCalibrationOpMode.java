package org.firstinspires.ftc.teamcode.v2.calibration;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore;
import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore.FlywheelCalibrationData;
import org.firstinspires.ftc.teamcode.v2.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.v2.core.ControlLoop;
import org.firstinspires.ftc.teamcode.v2.core.Maths;
import org.firstinspires.ftc.teamcode.v2.core.Maths.LeastSquares;
import org.firstinspires.ftc.teamcode.v2.subsystems.ShooterMechanism;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * Real 12 V Flywheel Voltage-Compensation & PID Calibration OpMode (Single-Gamepad: gamepad1 only).
 *
 * Procedure:
 *   1. 8-level open-loop voltage sweep (3.0 - 12.0 V) measuring steady RPM vs actual delivered volts.
 *   2. Quadratic curve fit V(r) = kS + kV*r + kQ*r^2 + 6-point closed-loop verification & refit.
 *   3. Optional 12 V normalized Flywheel PID Bayesian optimization (randomized upward step + coast-drop recovery).
 *   4. Optional live voltage-compensated test spin.
 * Results persist immediately to /sdcard/FIRST/biobuzz787/calibration.json for TeleOp & Grid Calibration.
 */
@TeleOp(name = "04 787C 飞轮12V电压补偿校准", group = "787C V2")
public final class FlywheelVoltageCalibrationOpMode extends LinearOpMode {
    private static final String TAG = "BioBuzzV2FlywheelCal";

    private static final double[] VOLTAGE_LEVELS = {3.0, 4.5, 6.0, 7.2, 8.4, 9.6, 10.8, 12.0};
    private static final double[] VERIFY_RATIOS = {0.35, 0.48, 0.60, 0.72, 0.82, 0.90};
    private static final double[] PID_MIN = {0.60, 0.20, 0.00};
    private static final double[] PID_MAX = {5.50, 4.50, 0.12};
    private static final double[] PID_SCALE = {1.50, 1.00, 0.025};
    private static final double[] PID_SAFE_NORM = {0.35, 0.25, 0.12};

    private CalibrationStore store;
    private BatteryVoltage battery;
    private ShooterMechanism shooter;
    private final Random rng = new Random(System.nanoTime());

    private String modelSummary = "沿用已有曲线";
    private String pidSummary = "未运行";
    private BayesianPidSearch completedSearch;
    private int pidTrials = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        store = new CalibrationStore(hardwareMap != null ? hardwareMap.appContext : null);
        store.applyOverridesToRobotConfig();
        battery = new BatteryVoltage(hardwareMap);
        shooter = new ShooterMechanism(hardwareMap, battery);

        FlywheelCalibrationData fw = store.readFlywheelCalibration();
        shooter.applyFlywheelConfig(fw);

        try (ControlLoop loop = new ControlLoop(hardwareMap)) {
            while (opModeInInit()) {
                double now = loop.beginFrame();
                battery.update(now);
                telemetry.addLine("=== 787C 飞轮 12V 电压补偿与 PID 校准 (单手柄) ===");
                telemetry.addLine("请清空弹仓和发射通道，手远离飞轮！");
                telemetry.addData("飞轮编码器", shooter.hasFlywheelEncoder() ? "就绪 (00)" : "缺失! 请检查配置");
                telemetry.addData("电池电压", battery.measured() ? String.format(Locale.US, "%.2f V", battery.volts()) : "未测(按12V)");
                telemetry.addData("当前电压模型", shooter.getVoltageModelSummary());
                double[] g12 = shooter.getPid12vGains();
                telemetry.addData("当前12V PID", "%s P=%.3f I=%.3f D=%.3f",
                        shooter.isPid12vCalibrated() ? "已标定" : "默认", g12[0], g12[1], g12[2]);
                telemetry.update();
                sleep(25);
            }
            if (isStopRequested()) return;

            loop.beginFrame();
            if (!shooter.hasFlywheelEncoder()) {
                modelSummary = "飞轮编码器 00 缺失，无法标定";
            } else {
                boolean refit = false;
                if (confirm(loop, "确认无球！按 A 开始 8 档电压扫描(3–12V)+闭环校准 | 按 B 跳过曲线直接进 PID")) {
                    refit = runVoltageCurveCalibration(loop);
                }
                if (opModeIsActive() && shooter.isVoltageModelCalibrated()) {
                    if (confirm(loop, "确认无球！按 A 开始 12V 飞轮 PID 贝叶斯优化 | 按 B 跳过保持当前 PID")) {
                        runFlywheelPidSearch(loop, refit);
                    }
                }
                if (opModeIsActive()) {
                    offerLiveVoltageTest(loop);
                }
            }
        } catch (RuntimeException fatalGuard) {
            modelSummary = "安全中止: " + fatalGuard.getClass().getSimpleName();
            RobotLog.ee(TAG, "Flywheel cal outer exception caught safely: %s", fatalGuard.toString());
        } finally {
            ControlLoop.safeStop("shooter", new Runnable() { @Override public void run() { shooter.stopAll(); } });
        }

        while (opModeIsActive()) {
            showResults();
            telemetry.update();
            sleep(80);
        }
    }

    private boolean runVoltageCurveCalibration(ControlLoop loop) throws InterruptedException {
        List<double[]> openLoopPoints = new ArrayList<>(); // [rpm, deliveredVolts, weight]
        shooter.resetFilteredRpm();
        try {
            for (int i = 0; i < VOLTAGE_LEVELS.length && opModeIsActive() && !gamepad1.b; i++) {
                double targetVolts = VOLTAGE_LEVELS[i];
                double[] pt = measureOpenLoopPlateau(loop, targetVolts, i + 1, VOLTAGE_LEVELS.length);
                if (pt != null && (openLoopPoints.isEmpty()
                        || pt[1] - openLoopPoints.get(openLoopPoints.size() - 1)[1] > 0.10)) {
                    openLoopPoints.add(pt);
                }
            }
        } finally {
            shooter.pulseCoast();
        }
        if (!opModeIsActive() || gamepad1.b) {
            modelSummary = "电压扫描已取消";
            return false;
        }
        if (openLoopPoints.size() < 4) {
            modelSummary = String.format(Locale.US, "有效稳态档位不足 (%d 组)，保留原模型", openLoopPoints.size());
            return false;
        }

        double maxRpm = 0.0;
        for (double[] p : openLoopPoints) maxRpm = Math.max(maxRpm, p[0]);
        if (maxRpm < 1200.0 || openLoopPoints.get(0)[0] > 0.90 * maxRpm) {
            modelSummary = "转速跨度不足，请检查 00 编码器方向与接线";
            return false;
        }

        double[] initCurve = fitVoltageCurve(openLoopPoints, maxRpm, true);
        if (initCurve == null || !ShooterMechanism.isValidVoltageModel(initCurve[0], initCurve[1], initCurve[2], initCurve[3])) {
            initCurve = fitVoltageCurve(openLoopPoints, maxRpm, false);
        }
        if (initCurve == null || !ShooterMechanism.isValidVoltageModel(initCurve[0], initCurve[1], initCurve[2], initCurve[3])) {
            modelSummary = "开环电压曲线拟合失败";
            return false;
        }

        // Closed-loop 6-point verification & refit
        double[] finalCurve = verifyAndRefitClosedLoop(loop, openLoopPoints, initCurve);
        if (finalCurve == null || !opModeIsActive() || gamepad1.b) {
            return false;
        }

        shooter.setVoltageModel(finalCurve[0], finalCurve[1], finalCurve[2], finalCurve[3]);
        boolean saved = store.saveFlywheelVoltageModel(finalCurve[0], finalCurve[1], finalCurve[2], finalCurve[3], finalCurve[4]);
        modelSummary = saved
                ? String.format(Locale.US, "已保存12V曲线(kS=%.2f kV=%.2f kQ=%.2f RMS=%.2fV)",
                finalCurve[1], finalCurve[2], finalCurve[3], finalCurve[4])
                : "SD写入失败: " + store.lastIoError();
        return saved;
    }

    private double[] measureOpenLoopPlateau(ControlLoop loop, double targetVolts, int idx, int total) throws InterruptedException {
        double maxDuration = 4.2;
        double minSettle = (idx == 1) ? 1.4 : 1.0;
        double start = Maths.time();
        double prev = start;
        double binTime = 0.0, binRpm = 0.0, binVolts = 0.0;
        double prevMeanRpm = Double.NaN, prevMeanVolts = Double.NaN;
        List<Double> tailRpms = new ArrayList<>();
        List<Double> tailVolts = new ArrayList<>();

        while (opModeIsActive() && !gamepad1.b) {
            double now = loop.beginFrame();
            double elapsed = now - start;
            if (elapsed >= maxDuration) break;
            double dt = Maths.clip(now - prev, 0.004, 0.20);
            prev = now;

            battery.update(now);
            shooter.sampleFlywheel(dt);
            shooter.commandOpenLoopVolts(targetVolts, dt);

            double rpm = shooter.getFilteredRpm();
            double delV = shooter.getDeliveredVolts();
            if (elapsed >= 1.5 && idx == 1 && rpm < 150.0) {
                return null;
            }
            if (elapsed >= minSettle && rpm > 200.0 && delV >= 1.0) {
                binTime += dt;
                binRpm += rpm * dt;
                binVolts += delV * dt;
                if (binTime >= 0.45) {
                    double meanRpm = binRpm / binTime;
                    double meanV = binVolts / binTime;
                    if (Double.isFinite(prevMeanRpm)
                            && Math.abs(meanRpm - prevMeanRpm) <= Math.max(40.0, 0.015 * Math.max(meanRpm, prevMeanRpm))
                            && Math.abs(meanV - prevMeanVolts) <= 0.30) {
                        return new double[]{0.5 * (meanRpm + prevMeanRpm), 0.5 * (meanV + prevMeanVolts), 1.0};
                    }
                    prevMeanRpm = meanRpm;
                    prevMeanVolts = meanV;
                    binTime = binRpm = binVolts = 0.0;
                }
            }
            if (elapsed >= 2.5 && rpm > 200.0 && delV >= 1.0) {
                tailRpms.add(rpm);
                tailVolts.add(delV);
            }

            telemetry.addData("飞轮开环电压扫描", "第 %d/%d 档 (目标 %.1fV) | %.1fs", idx, total, targetVolts, elapsed);
            telemetry.addData("实际输出 / 转速", "%.2f V (电池 %.2fV) | %.0f RPM", delV, battery.volts(), rpm);
            telemetry.addLine("B 中止");
            telemetry.update();
            sleep(15);
        }

        if (tailRpms.size() >= 5) {
            double medR = listMedian(tailRpms);
            double medV = listMedian(tailVolts);
            if (Double.isFinite(medR) && Double.isFinite(medV) && medR > 200.0) {
                return new double[]{medR, medV, 1.0};
            }
        }
        return null;
    }

    private double[] verifyAndRefitClosedLoop(ControlLoop loop, List<double[]> openLoopPoints, double[] initCurve)
            throws InterruptedException {
        shooter.setVoltageModel(initCurve[0], initCurve[1], initCurve[2], initCurve[3]);
        shooter.setPid12v(2.2, 2.0, 0.0);
        shooter.setRecoveryBoostEnabled(false);

        double maxRpm = shooter.maxAchievableRpmAtBattery();
        List<double[]> verifySamples = new ArrayList<>();
        List<double[]> combined = new ArrayList<>(openLoopPoints);
        double prevTarget = 0.0;

        try {
            for (double ratio : VERIFY_RATIOS) {
                if (!opModeIsActive() || gamepad1.b) return null;
                double targetRpm = Math.min(0.92 * maxRpm, Math.max(1200.0, ratio * maxRpm));
                if (targetRpm - prevTarget < 150.0) continue;
                prevTarget = targetRpm;

                double start = Maths.time();
                double prev = start;
                double holdTime = 0.0, sumRpm = 0.0, sumVolts = 0.0;
                List<Double> tailR = new ArrayList<>();
                List<Double> tailV = new ArrayList<>();

                while (opModeIsActive() && !gamepad1.b) {
                    double now = loop.beginFrame();
                    double elapsed = now - start;
                    if (elapsed >= 3.0) break;
                    double dt = Maths.clip(now - prev, 0.004, 0.20);
                    prev = now;

                    battery.update(now);
                    shooter.updateFlywheel(targetRpm, dt);
                    double rpm = shooter.getFilteredRpm();
                    double delV = shooter.getDeliveredVolts();
                    double errRpm = Math.abs(rpm - targetRpm);

                    if (elapsed >= 0.85) {
                        if (errRpm <= Math.max(55.0, 0.025 * targetRpm)) {
                            holdTime += dt;
                            sumRpm += rpm * dt;
                            sumVolts += delV * dt;
                            if (holdTime >= 0.50) break;
                        } else if (errRpm > Math.max(110.0, 0.055 * targetRpm)) {
                            holdTime = sumRpm = sumVolts = 0.0;
                        }
                    }
                    if (elapsed >= 1.9 && rpm > 400.0 && delV >= 1.0) {
                        tailR.add(rpm);
                        tailV.add(delV);
                    }

                    telemetry.addData("闭环电压校验", "目标 %.0f / 实际 %.0f RPM", targetRpm, rpm);
                    telemetry.addData("前馈 / 实测电压", "FF %.2fV | 实测 %.2fV (电池 %.2fV)",
                            shooter.getFeedforwardVolts(), delV, battery.volts());
                    telemetry.update();
                    sleep(15);
                }

                double avgR = Double.NaN, avgV = Double.NaN;
                if (holdTime >= 0.50) {
                    avgR = sumRpm / holdTime;
                    avgV = sumVolts / holdTime;
                } else if (tailR.size() >= 5) {
                    double mR = listMedian(tailR);
                    double mV = listMedian(tailV);
                    if (Math.abs(mR - targetRpm) <= Math.max(180.0, 0.08 * targetRpm)) {
                        avgR = mR;
                        avgV = mV;
                    }
                }
                if (Double.isFinite(avgR) && Double.isFinite(avgV)) {
                    verifySamples.add(new double[]{avgR, avgV, 4.0});
                    combined.add(new double[]{avgR, avgV, 4.0});
                }
            }
        } finally {
            shooter.pulseCoast();
            shooter.setRecoveryBoostEnabled(true);
        }

        double ref = initCurve[0];
        for (double[] row : combined) ref = Math.max(ref, row[0]);
        double[] finalCurve = initCurve;
        if (verifySamples.size() >= 4) {
            double[] direct = fitVoltageCurve(verifySamples, ref, true);
            if (direct == null || !ShooterMechanism.isValidVoltageModel(direct[0], direct[1], direct[2], direct[3])) {
                direct = fitVoltageCurve(verifySamples, ref, false);
            }
            if (direct != null && ShooterMechanism.isValidVoltageModel(direct[0], direct[1], direct[2], direct[3])) {
                finalCurve = direct;
            }
        } else if (verifySamples.size() >= 2) {
            double[] joined = fitVoltageCurve(combined, ref, true);
            if (joined != null && ShooterMechanism.isValidVoltageModel(joined[0], joined[1], joined[2], joined[3])) {
                finalCurve = joined;
            }
        }

        double sqErr = 0.0;
        for (double[] s : verifySamples) {
            double r = s[0] / finalCurve[0];
            double predV = finalCurve[1] + r * (finalCurve[2] + r * finalCurve[3]);
            double e = s[1] - predV;
            sqErr += e * e;
        }
        double rmsV = verifySamples.isEmpty() ? 0.0 : Math.sqrt(sqErr / verifySamples.size());
        return new double[]{finalCurve[0], finalCurve[1], finalCurve[2], finalCurve[3], rmsV};
    }

    /** Fits V(r) = kS + kV*r + kQ*r^2 where r = rpm / refRpm. */
    public static double[] fitVoltageCurve(List<double[]> points, double refRpm, boolean quadratic) {
        LeastSquares fit = new LeastSquares(
                quadratic ? new double[]{1e-6, 1e-6, 1e-5} : new double[]{1e-6, 1e-6}, null);
        for (double[] p : points) {
            double r = p[0] / Math.max(1000.0, refRpm);
            double w = p.length >= 3 ? p[2] : 1.0;
            fit.add(quadratic ? new double[]{1.0, r, r * r} : new double[]{1.0, r}, p[1], w);
        }
        double[] c = fit.solve();
        if (c == null) return null;
        return new double[]{refRpm, Math.max(0.0, c[0]), c[1], quadratic ? Math.max(0.0, c[2]) : 0.0};
    }

    private void runFlywheelPidSearch(final ControlLoop loop, boolean freshCurve) throws InterruptedException {
        double[] current = shooter.getPid12vGains();
        double[] existing = {
                Maths.clip(current[0], PID_MIN[0], PID_MAX[0]),
                Maths.clip(current[1], PID_MIN[1], PID_MAX[1]),
                Maths.clip(current[2], PID_MIN[2], PID_MAX[2])
        };
        BayesianPidSearch search = new BayesianPidSearch(PID_MIN, PID_MAX, PID_SCALE, PID_SAFE_NORM);
        double[] history = freshCurve ? new double[0]
                : store.readFlywheelPidHistory(BayesianPidSearch.HISTORY_STRIDE, BayesianPidSearch.HISTORY_ROWS);

        search.tune(existing, new BayesianPidSearch.Trial() {
            @Override
            public BayesianPidSearch.Result test(double[] gains, boolean verification, int pattern) throws InterruptedException {
                return runFlywheelTrial(loop, gains, verification, pattern);
            }
        }, new java.util.function.BooleanSupplier() {
            @Override
            public boolean getAsBoolean() {
                return !opModeIsActive() || gamepad1.b;
            }
        }, history);
        completedSearch = search;

        if (opModeIsActive() && !gamepad1.b && search.searchCount() > 0) {
            store.saveFlywheelPidHistory(search.history());
        }
        BayesianPidSearch.Review best = search.bestCandidate();
        if (best == null) best = search.bestFallbackCandidate();
        BayesianPidSearch.Review incumbent = search.incumbent();

        if (!opModeIsActive() || gamepad1.b) {
            pidSummary = "操作员中止";
            return;
        }
        if (best == null) {
            pidSummary = (incumbent != null && incumbent.qualified())
                    ? "原12V PID通过复测并保留"
                    : "保留原12V PID";
            return;
        }

        if (confirm(loop, String.format(Locale.US,
                "飞轮PID完成: 新 P%.2f I%.2f D%.3f (代价%.3f 稳态%.0fRPM) | A保存 B保留旧值",
                best.gains[0], best.gains[1], best.gains[2], best.measuredScore, best.steadyErrorDeg))) {
            shooter.setPid12v(best.gains[0], best.gains[1], best.gains[2]);
            boolean ok = store.saveFlywheel12vPid(best.gains[0], best.gains[1], best.gains[2]);
            pidSummary = ok ? String.format(Locale.US, "已保存12V PID: P%.2f I%.2f D%.3f",
                    best.gains[0], best.gains[1], best.gains[2]) : "写入失败";
        } else {
            pidSummary = "用户保留原12V PID";
        }
    }

    private BayesianPidSearch.Result runFlywheelTrial(ControlLoop loop, double[] gains,
                                                      boolean verification, int pattern) throws InterruptedException {
        double maxRpm = shooter.maxAchievableRpmAtBattery();
        if (maxRpm < 1800.0) return BayesianPidSearch.Result.unavailable("电压下飞轮上限过低");

        double baseRatio = verification ? (pattern % 2 == 0 ? 0.56 : 0.64) : (0.50 + rng.nextDouble() * 0.16);
        double deltaRpm = verification ? 420.0 : (300.0 + rng.nextDouble() * 320.0);
        double baseRpm = Math.min(maxRpm - deltaRpm - 120.0, baseRatio * maxRpm);
        baseRpm = Math.max(1200.0, baseRpm);
        double highRpm = Math.min(0.94 * maxRpm, baseRpm + deltaRpm);
        if (highRpm - baseRpm < 200.0) return BayesianPidSearch.Result.unavailable("阶跃幅值不足");

        pidTrials++;
        shooter.setRecoveryBoostEnabled(false);
        try {
            // Pre-spin to baseRpm
            shooter.setPid12v(2.0, 1.5, 0.005);
            double preStart = Maths.time(), prePrev = preStart, hold = 0.0;
            while (opModeIsActive() && !gamepad1.b && Maths.time() - preStart < 3.0) {
                double now = loop.beginFrame();
                double dt = Maths.clip(now - prePrev, 0.004, 0.20);
                prePrev = now;
                battery.update(now);
                shooter.updateFlywheel(baseRpm, dt);
                if (Math.abs(shooter.getFilteredRpm() - baseRpm) <= 80.0) hold += dt;
                else hold = 0.0;
                if (hold >= 0.18) break;
                sleep(15);
            }
            if (!opModeIsActive() || gamepad1.b) return null;

            shooter.setPid12v(gains[0], gains[1], gains[2]);
            double stepA = measureFlywheelStep(loop, highRpm, highRpm - shooter.getFilteredRpm(), "阶跃升速");
            if (!opModeIsActive() || gamepad1.b || !Double.isFinite(stepA)) return null;

            // Coast drop ~220 RPM to simulate ball shot energy loss
            double dropStart = Maths.time(), dropPrev = dropStart;
            while (opModeIsActive() && !gamepad1.b && Maths.time() - dropStart < 0.60) {
                double now = loop.beginFrame();
                double dt = Maths.clip(now - dropPrev, 0.004, 0.20);
                dropPrev = now;
                battery.update(now);
                shooter.sampleFlywheel(dt);
                shooter.pulseCoast();
                if (shooter.getFilteredRpm() <= highRpm - 220.0) break;
                sleep(15);
            }
            double stepB = measureFlywheelStep(loop, highRpm, highRpm - shooter.getFilteredRpm(), "掉速恢复");
            if (!opModeIsActive() || gamepad1.b || !Double.isFinite(stepB)) return null;

            double avgCost = 0.5 * (stepA + stepB);
            double steadyErr = Math.abs(shooter.getFilteredRpm() - highRpm);
            double margin = steadyErr <= 120.0 ? 0.15 : -0.10;
            return new BayesianPidSearch.Result(avgCost, margin, steadyErr <= 100.0, "", steadyErr);
        } finally {
            shooter.setRecoveryBoostEnabled(true);
            shooter.pulseCoast();
        }
    }

    private double measureFlywheelStep(ControlLoop loop, double targetRpm, double stepDelta, String phase) throws InterruptedException {
        double dur = 2.0;
        double start = Maths.time(), prev = start, within = 0.0;
        double area = 0.0, peak = targetRpm;
        double tol = Math.max(60.0, 0.025 * targetRpm);
        double settleTime = Double.NaN;
        double denom = Math.max(150.0, Math.abs(stepDelta));

        while (opModeIsActive() && !gamepad1.b) {
            double now = loop.beginFrame();
            double elapsed = now - start;
            if (elapsed >= dur) break;
            double dt = Maths.clip(now - prev, 0.004, 0.20);
            prev = now;

            battery.update(now);
            shooter.updateFlywheel(targetRpm, dt);
            double rpm = shooter.getFilteredRpm();
            peak = Math.max(peak, rpm);
            area += (Math.abs(targetRpm - rpm) / denom) * dt;
            if (Math.abs(targetRpm - rpm) <= tol) within += dt;
            else within = 0.0;
            if (within >= 0.25) {
                settleTime = elapsed;
                break;
            }
            telemetry.addData("飞轮PID搜索 #" + pidTrials, "%s | %.0f / %.0f RPM (%.2fV)",
                    phase, rpm, targetRpm, shooter.getDeliveredVolts());
            telemetry.update();
            sleep(15);
        }
        double overRatio = Math.max(0.0, peak - targetRpm) / denom;
        double settleScore = Double.isFinite(settleTime) ? (settleTime / dur) : 1.4;
        return Math.min(9.0, 1.8 * settleScore + 0.6 * (area / dur) + 1.5 * overRatio);
    }

    private void offerLiveVoltageTest(ControlLoop loop) throws InterruptedException {
        if (!confirm(loop, "按 A 进入实时 12V 补偿试转测试 | 按 B 结束")) return;
        double testRpm = 3600.0;
        boolean pUp = false, pDown = false;
        double last = Maths.time();
        while (opModeIsActive() && !gamepad1.b) {
            double now = loop.beginFrame();
            double dt = Maths.clip(now - last, 0.004, 0.20);
            last = now;
            battery.update(now);

            if (gamepad1.dpad_up && !pUp) testRpm = Maths.clip(testRpm + 100.0, 1000.0, 5800.0);
            if (gamepad1.dpad_down && !pDown) testRpm = Maths.clip(testRpm - 100.0, 1000.0, 5800.0);
            pUp = gamepad1.dpad_up; pDown = gamepad1.dpad_down;

            shooter.updateFlywheel(gamepad1.right_trigger > 0.2 ? testRpm : 0.0, dt);
            telemetry.addLine("=== 实时 12V 电压补偿测试 (按住 RT 起转, B 退出) ===");
            telemetry.addData("设定 / 实测 RPM", "%.0f / %.0f RPM (上下键±100)", testRpm, shooter.getFilteredRpm());
            telemetry.addData("前馈 / 实测 / 电池", "FF %.2fV | 输出 %.2fV | 电池 %.2fV",
                    shooter.getFeedforwardVolts(), shooter.getDeliveredVolts(), battery.volts());
            telemetry.update();
            sleep(15);
        }
        shooter.pulseCoast();
    }

    private boolean confirm(ControlLoop loop, String prompt) throws InterruptedException {
        while (opModeIsActive() && (gamepad1.a || gamepad1.b)) sleep(20);
        while (opModeIsActive()) {
            double now = loop.beginFrame();
            battery.update(now);
            telemetry.addLine(prompt);
            telemetry.addData("电池", "%.2f V | %s", battery.volts(), shooter.getVoltageModelSummary());
            telemetry.update();
            if (gamepad1.a) return true;
            if (gamepad1.b) return false;
            sleep(25);
        }
        return false;
    }

    private static double listMedian(List<Double> values) {
        double[] arr = new double[values.size()];
        for (int i = 0; i < arr.length; i++) arr[i] = values.get(i);
        return Maths.median(arr, arr.length);
    }

    private void showResults() {
        telemetry.addData("电压模型", modelSummary);
        telemetry.addData("飞轮12V PID", pidSummary);
        if (completedSearch != null) {
            telemetry.addData("搜索轮数", "历史%d / 本轮%d | 最低代价 %.3f",
                    completedSearch.historyCount(), completedSearch.searchCount(), completedSearch.bestSearchCost());
        }
    }
}
