package org.firstinspires.ftc.teamcode.v2.calibration;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore;
import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore.ChassisPidData;
import org.firstinspires.ftc.teamcode.v2.config.RobotConfig;
import org.firstinspires.ftc.teamcode.v2.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.v2.core.ControlLoop;
import org.firstinspires.ftc.teamcode.v2.core.Maths;
import org.firstinspires.ftc.teamcode.v2.localization.HybridLocalizer;
import org.firstinspires.ftc.teamcode.v2.shooting.ChassisAimController;
import org.firstinspires.ftc.teamcode.v2.subsystems.DriveSubsystem;

import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * Chassis Aim PID Bayesian Search Calibration OpMode (Single-Gamepad: gamepad1 only).
 *
 * - Randomized multi-scale bidirectional step tests: small [12, 28] deg + large [40, 95] deg,
 *   random sign per search round + fixed randomized suite for finalist verification.
 * - Explicit anti-oscillation penalty & safety margin (reversals + post-arrival oscillation travel).
 * - Hybrid Pinpoint + Control Hub IMU heading & yaw-rate feedback + 12 V battery voltage compensation.
 * - Defaults to ICR pivoting around the small-ball launch point (configurable in INIT).
 */
@TeleOp(name = "03 787C 底盘PID贝叶斯校准", group = "787C V2")
public final class ChassisPidBayesianOpMode extends LinearOpMode {
    private static final String TAG = "BioBuzzV2PidBayes";

    private static final double STEP_DURATION_SEC = 2.1;
    private static final double SETTLE_HOLD_SEC = 0.18;
    private static final double SETTLE_ANGLE_RAD = Math.toRadians(2.0);
    private static final double SETTLE_RATE_RAD_S = 0.16;
    private static final double MAX_OVERSHOOT = 0.18;
    private static final double MAX_DRIFT_IN = 24.0;

    private static final double[] PID_MIN = {0.40, 0.00, 0.00};
    private static final double[] PID_MAX = {6.00, 0.60, 0.85};
    private static final double[] PID_SCALE = {1.20, 0.08, 0.14};
    private static final double[] SAFE_SEED_NORM = {0.42, 0.05, 0.38};

    private CalibrationStore store;
    private BatteryVoltage battery;
    private DriveSubsystem drive;
    private HybridLocalizer localizer;
    private ChassisAimController aimController;

    private final Random stepRng = new Random(System.nanoTime());
    private final double[] verifySmallDeg = {18.0, 24.0};
    private final double[] verifyLargeDeg = {52.0, 82.0};
    private final double[] verifySign = {1.0, -1.0};

    private boolean pivotSmallBall = true;
    private boolean measureKs = true;
    private double measuredKs = 0.0;
    private double maxTurnLimit = 0.80;

    private boolean sensorFault = false;
    private boolean driverMoved = false;
    private String faultReason = "";
    private int trialCount = 0;
    private double peakTurnCommand = 0.0;
    private String lastStepAnglesText = "—";
    private String outcome = "等待开始";
    private BayesianPidSearch completedSearch;

    @Override
    public void runOpMode() throws InterruptedException {
        store = new CalibrationStore(hardwareMap != null ? hardwareMap.appContext : null);
        store.applyOverridesToRobotConfig();
        battery = new BatteryVoltage(hardwareMap);
        drive = new DriveSubsystem(hardwareMap, battery);
        localizer = new HybridLocalizer(hardwareMap, battery);
        aimController = new ChassisAimController();

        ChassisPidData existingPid = store.readChassisPid();
        measuredKs = existingPid.kS;
        maxTurnLimit = existingPid.maxTurn;
        aimController.loadFrom(existingPid);

        try (ControlLoop loop = new ControlLoop(hardwareMap)) {
            localizer.startFreshImu();
            boolean prevLeft = false, prevRight = false, prevUp = false, prevDown = false;

            while (opModeInInit()) {
                double now = loop.beginFrame();
                battery.update(now);
                localizer.update();

                boolean l = gamepad1.dpad_left && !gamepad1.start;
                boolean r = gamepad1.dpad_right && !gamepad1.start;
                boolean u = gamepad1.dpad_up && !gamepad1.start;
                boolean d = gamepad1.dpad_down && !gamepad1.start;
                if (l && !prevLeft) pivotSmallBall = true;
                if (r && !prevRight) pivotSmallBall = false;
                if (u && !prevUp) measureKs = true;
                if (d && !prevDown) measureKs = false;
                prevLeft = l; prevRight = r; prevUp = u; prevDown = d;

                telemetry.addLine("=== 787C 底盘 PID 贝叶斯搜索校准 (单手柄 · 随机角 · 抑震) ===");
                telemetry.addLine("周围留出至少 1.2 m 空旷场地，测试期间勿碰摇杆！");
                telemetry.addData("旋转中心(左右键)", pivotSmallBall ? "小球发射点 [推荐/命中优先]" : "麦轮中心");
                telemetry.addData("静态起转kS测量(上下键)", measureKs ? "开 [推荐]" : String.format(Locale.US, "关 (沿用 %.3f)", measuredKs));
                telemetry.addData("电池电压", battery.measured() ? String.format(Locale.US, "%.2f V (补偿×%.2f)", battery.volts(), battery.scaleFactor()) : "12V默认");
                telemetry.addData("定位状态", "%s | %s", localizer.getStatus(), localizer.getFusionSummary());
                telemetry.addData("当前保存 PID", "P=%.4f I=%.4f D=%.4f kS=%.3f (%s)",
                        existingPid.kP, existingPid.kI, existingPid.kD, existingPid.kS, existingPid.source);
                telemetry.update();
                sleep(25);
            }
            if (isStopRequested()) return;

            loop.beginFrame();
            if (!waitAnchorAfterStart(loop)) {
                outcome = "传感器未就绪，无法校准";
            } else {
                int choice = confirmAction(loop);
                if (choice == 1) {
                    if (measureKs) {
                        measuredKs = measureBreakawayKs(loop);
                    }
                    if (!sensorFault && !driverMoved && opModeIsActive() && !gamepad1.b) {
                        runBayesianTune(loop, existingPid);
                    }
                } else if (choice == 2) {
                    initRandomVerificationSuite();
                    double[] cur = {existingPid.kP, existingPid.kI, existingPid.kD};
                    BayesianPidSearch.Result res = runPidTrial(loop, cur, true, 0);
                    outcome = res == null ? "复测已中止"
                            : String.format(Locale.US, "当前PID复测: 代价%.3f 稳态%.2f° %s",
                            res.cost, res.steadyErrorDeg, res.settled ? "通过" : res.reason);
                } else {
                    outcome = "已跳过校准";
                }
            }

            if (opModeIsActive()) {
                offerLiveStepTest(loop);
            }
        } catch (RuntimeException fatalGuard) {
            outcome = "安全中止: " + fatalGuard.getClass().getSimpleName();
            RobotLog.ee(TAG, "Bayesian cal outer exception caught safely: %s", fatalGuard.toString());
        } finally {
            ControlLoop.safeStop("drive", new Runnable() { @Override public void run() { drive.stop(); } });
        }

        while (opModeIsActive()) {
            showFinalResults(existingPid);
            telemetry.update();
            sleep(80);
        }
    }

    private void initRandomVerificationSuite() {
        verifySmallDeg[0] = 14.0 + stepRng.nextDouble() * 14.0;
        verifySmallDeg[1] = 14.0 + stepRng.nextDouble() * 14.0;
        verifyLargeDeg[0] = 45.0 + stepRng.nextDouble() * 50.0;
        verifyLargeDeg[1] = 45.0 + stepRng.nextDouble() * 50.0;
        verifySign[0] = stepRng.nextBoolean() ? 1.0 : -1.0;
        verifySign[1] = -verifySign[0];
    }

    private boolean waitAnchorAfterStart(ControlLoop loop) throws InterruptedException {
        double deadline = Maths.time() + 3.5;
        while (opModeIsActive() && Maths.time() < deadline) {
            double now = loop.beginFrame();
            battery.update(now);
            localizer.update();
            if (!localizer.isAnchored() && localizer.isReadyForAnchor()) {
                if (localizer.anchor(36.0, 36.0, 0.0)) return true;
            }
            if (localizer.isAnchored() && localizer.isHeadingUsable()) return true;
            telemetry.addData("等待定位锚定", "%s | %s", localizer.getStatus(), localizer.getFusionSummary());
            telemetry.update();
            sleep(20);
        }
        return localizer.isHeadingUsable();
    }

    /** Returns 1 = Bayesian Search (A), 2 = Verify Current PID (X), 0 = Skip (B). */
    private int confirmAction(ControlLoop loop) throws InterruptedException {
        while (opModeIsActive() && (gamepad1.a || gamepad1.b || gamepad1.x)) sleep(20);
        while (opModeIsActive()) {
            double now = loop.beginFrame();
            battery.update(now);
            localizer.update();
            telemetry.addLine("确认场地四周安全，勿触碰手柄摇杆！");
            telemetry.addData("旋转中心", pivotSmallBall ? "小球发射点" : "麦轮中心");
            telemetry.addLine("按 A: 开始 14-24 轮随机角度贝叶斯搜索 + 复测");
            telemetry.addLine("按 X: 仅用当前 PID 跑一次随机多尺度阶跃验证");
            telemetry.addLine("按 B: 退出");
            telemetry.update();
            if (gamepad1.b) return 0;
            if (gamepad1.a) return 1;
            if (gamepad1.x) return 2;
            sleep(25);
        }
        return 0;
    }

    private double measureBreakawayKs(ControlLoop loop) throws InterruptedException {
        double leftKs = rampBreakaway(loop, 1);
        if (!opModeIsActive() || gamepad1.b || sensorFault || driverMoved) return measuredKs;
        double rightKs = rampBreakaway(loop, -1);
        if (Double.isFinite(leftKs) && Double.isFinite(rightKs)) {
            return Maths.clip(0.5 * (leftKs + rightKs), 0.0, 0.16);
        }
        if (Double.isFinite(leftKs)) return Maths.clip(leftKs, 0.0, 0.16);
        if (Double.isFinite(rightKs)) return Maths.clip(rightKs, 0.0, 0.16);
        return measuredKs;
    }

    private double rampBreakaway(ControlLoop loop, int dir) throws InterruptedException {
        drive.stop();
        sleep(250);
        localizer.update();
        if (!localizer.isHeadingUsable()) return Double.NaN;
        double startHeading = localizer.getHeadingRad();
        double start = Maths.time();
        double detected = Double.NaN;
        while (opModeIsActive() && !gamepad1.b) {
            double now = loop.beginFrame();
            double elapsed = now - start;
            if (elapsed > 1.5) break;
            if (driverTouchedStick()) { driverMoved = true; break; }
            battery.update(now);
            localizer.update();
            if (!localizer.isHeadingUsable()) {
                abortForSafety("传感器航向不可用");
                break;
            }
            double nominal = Math.min(0.32, 0.04 + 0.22 * elapsed);
            double duty = battery.dutyFromNominal(nominal, 0.45);
            drivePivot(dir * duty);
            double moved = dir * Maths.wrap(localizer.getHeadingRad() - startHeading);
            double rate = dir * localizer.getYawRateRadPerSec();
            if (moved >= Math.toRadians(2.0) && rate >= 0.14) {
                detected = Math.max(0.0, nominal - 0.02);
                break;
            }
            telemetry.addData("测起转死区 kS", "%s | 12V等效 %.3f | 转角 %+.1f°",
                    dir > 0 ? "左转" : "右转", nominal, Math.toDegrees(moved));
            telemetry.update();
            sleep(15);
        }
        drive.stop();
        return detected;
    }

    private void runBayesianTune(final ControlLoop loop, final ChassisPidData existingPid) throws InterruptedException {
        initRandomVerificationSuite();
        final double[] existing = {
                Maths.clip(existingPid.kP, PID_MIN[0], PID_MAX[0]),
                Maths.clip(existingPid.kI, PID_MIN[1], PID_MAX[1]),
                Maths.clip(existingPid.kD, PID_MIN[2], PID_MAX[2])
        };
        BayesianPidSearch search = new BayesianPidSearch(PID_MIN, PID_MAX, PID_SCALE, SAFE_SEED_NORM);
        double[] history = store.readChassisPidHistory(BayesianPidSearch.HISTORY_STRIDE, BayesianPidSearch.HISTORY_ROWS);

        search.tune(existing, new BayesianPidSearch.Trial() {
            @Override
            public BayesianPidSearch.Result test(double[] gains, boolean verification, int pattern) throws InterruptedException {
                return runPidTrial(loop, gains, verification, pattern);
            }
        }, new java.util.function.BooleanSupplier() {
            @Override
            public boolean getAsBoolean() {
                return !opModeIsActive() || gamepad1.b || sensorFault || driverMoved;
            }
        }, history);
        completedSearch = search;

        if (opModeIsActive() && !gamepad1.b && !sensorFault && !driverMoved && search.searchCount() > 0) {
            store.saveChassisPidHistory(search.history());
        }

        BayesianPidSearch.Review best = search.bestCandidate();
        if (best == null) best = search.bestFallbackCandidate();
        BayesianPidSearch.Review incumbent = search.incumbent();

        if (sensorFault) {
            outcome = "安全中止: " + faultReason;
            return;
        }
        if (driverMoved || gamepad1.b || !opModeIsActive()) {
            outcome = "操作员中止，保留原 PID";
            return;
        }
        if (best == null) {
            outcome = (incumbent != null && incumbent.qualified())
                    ? "原 PID 已是最佳并保留"
                    : "未找到更优通过复测的 PID，保留原参数";
            return;
        }

        while (opModeIsActive() && (gamepad1.a || gamepad1.b)) sleep(20);
        while (opModeIsActive()) {
            telemetry.addLine("=== 搜索完成：请确认是否覆盖 SD 校准文件 ===");
            telemetry.addData("旋转中心 / kS", "%s / %.3f", pivotSmallBall ? "小球发射点" : "麦轮中心", measuredKs);
            if (incumbent != null) {
                telemetry.addData("原 PID", "P=%.4f I=%.4f D=%.4f | 通过%d/2 代价%.3f",
                        incumbent.gains[0], incumbent.gains[1], incumbent.gains[2],
                        incumbent.passed, incumbent.measuredScore);
            }
            telemetry.addData("最佳新 PID", "P=%.4f I=%.4f D=%.4f | 通过%d/2 代价%.3f 稳态%.2f°",
                    best.gains[0], best.gains[1], best.gains[2],
                    best.passed, best.measuredScore, best.steadyErrorDeg);
            telemetry.addLine("按 A 保存新 PID 到 SD calibration.json | 按 B 放弃并保留原 PID");
            telemetry.update();
            if (gamepad1.a) {
                double steadyDeg = Double.isFinite(best.steadyErrorDeg) ? best.steadyErrorDeg : 2.0;
                ChassisPidData toSave = new ChassisPidData(
                        best.gains[0], best.gains[1], best.gains[2], measuredKs, maxTurnLimit,
                        BatteryVoltage.NOMINAL_VOLTS, steadyDeg,
                        pivotSmallBall ? "bayes_small_ball_pivot" : "bayes_mecanum_center");
                boolean ok = store.saveChassisPid(toSave);
                aimController.loadFrom(toSave);
                outcome = ok ? "已保存最佳 PID 与 kS 至 SD calibration.json" : "SD 写入失败: " + store.lastIoError();
                break;
            }
            if (gamepad1.b) {
                outcome = "用户选择保留原 PID";
                break;
            }
            sleep(25);
        }
    }

    private BayesianPidSearch.Result runPidTrial(ControlLoop loop, double[] gains,
                                                 boolean verification, int pattern) throws InterruptedException {
        if (!safeToMove(loop)) return null;
        aimController.setGains(gains[0], gains[1], gains[2], measuredKs, maxTurnLimit);

        double originFwd = localizer.getForwardIn();
        double originLeft = localizer.getLeftIn();
        double baseHeading = localizer.getHeadingRad();

        double smallDeg;
        double largeDeg;
        double sign;
        if (verification) {
            int idx = Math.abs(pattern) % 2;
            smallDeg = verifySmallDeg[idx];
            largeDeg = verifyLargeDeg[idx];
            sign = verifySign[idx];
        } else {
            smallDeg = 12.0 + stepRng.nextDouble() * 16.0;
            largeDeg = 40.0 + stepRng.nextDouble() * 55.0;
            sign = stepRng.nextBoolean() ? 1.0 : -1.0;
        }
        lastStepAnglesText = String.format(Locale.US, "%+.0f° / %+.0f°", sign * smallDeg, -sign * largeDeg);

        double[] targets = {
                Maths.wrap(baseHeading + Math.toRadians(sign * smallDeg)),
                baseHeading,
                Maths.wrap(baseHeading - Math.toRadians(sign * largeDeg)),
                baseHeading
        };
        double[] expectedSteps = {
                Math.toRadians(sign * smallDeg),
                Math.toRadians(-sign * smallDeg),
                Math.toRadians(-sign * largeDeg),
                Math.toRadians(sign * largeDeg)
        };

        double totalCost = 0.0;
        double worstCost = 0.0;
        double minMargin = 0.18;
        double maxSteadyDeg = 0.0;
        boolean allSettled = true;
        String firstReason = "";

        for (int s = 0; s < targets.length; s++) {
            double curHeading = localizer.getHeadingRad();
            double actualStep = Maths.wrap(targets[s] - curHeading);
            if (Math.abs(actualStep) < Math.toRadians(5.0)) actualStep = expectedSteps[s];
            StepResult step = measureStep(loop, targets[s], actualStep, originFwd, originLeft,
                    gains, verification, s + 1, targets.length);
            if (step == null || !safeToMove(loop)) return null;

            double overshootMargin = MAX_OVERSHOOT - step.overshoot;
            double oscMargin = 0.18;
            if (step.reversals >= 3) {
                oscMargin = Math.min(oscMargin, -0.12 * (step.reversals - 2));
            }
            double stepDegAbs = Math.abs(Math.toDegrees(actualStep));
            double maxPostTravelDeg = Math.max(10.0, 0.35 * stepDegAbs);
            if (step.postArrivalTravelDeg > maxPostTravelDeg) {
                oscMargin = Math.min(oscMargin, -0.025 * (step.postArrivalTravelDeg - maxPostTravelDeg));
            }
            double stepMargin = Math.min(overshootMargin, oscMargin);
            minMargin = Math.min(minMargin, stepMargin);

            allSettled &= step.settled;
            totalCost += step.cost;
            worstCost = Math.max(worstCost, step.cost);
            maxSteadyDeg = Math.max(maxSteadyDeg, step.endErrorDeg);

            if (firstReason.isEmpty()) {
                if (overshootMargin < 0.0) firstReason = String.format(Locale.US, "第%d段超调%.0f%%", s + 1, step.overshoot * 100.0);
                else if (oscMargin < 0.0) firstReason = String.format(Locale.US, "第%d段震荡(%d次/%.0f°)", s + 1, step.reversals, step.postArrivalTravelDeg);
                else if (!step.settled) firstReason = String.format(Locale.US, "第%d段未停稳", s + 1);
            }
        }

        double score = 0.65 * (totalCost / targets.length) + 0.35 * worstCost;
        trialCount++;
        return new BayesianPidSearch.Result(score, minMargin, allSettled, firstReason, maxSteadyDeg);
    }

    private StepResult measureStep(ControlLoop loop, double targetHeadingRad, double requestedStepRad,
                                   double originFwd, double originLeft,
                                   double[] gains, boolean verification, int stepIdx, int totalSteps) throws InterruptedException {
        if (Math.abs(requestedStepRad) < Math.toRadians(5.0)) {
            return new StepResult(0.0, 0.0, 0.0, 0.0, 0, true);
        }
        aimController.reset();
        double startTime = Maths.time();
        double prevTime = startTime;
        double withinSec = 0.0;
        double settlingTime = Double.NaN;
        double riseTime = Double.NaN;
        boolean settled = false;
        boolean enteredBand = false;

        double errorArea = 0.0;
        double maxOvershoot = 0.0;
        double tailSq = 0.0, tailTime = 0.0;
        double lastNormErr = 1.0;
        double lastEndErrorDeg = 0.0;
        double postArrivalTravelDeg = 0.0;
        int reversals = 0;
        double prevErrorSign = Math.signum(requestedStepRad);
        double riseBandRad = Math.max(Math.toRadians(3.0), 0.12 * Math.abs(requestedStepRad));

        while (opModeIsActive() && !gamepad1.b) {
            double now = loop.beginFrame();
            double elapsed = now - startTime;
            if (elapsed >= STEP_DURATION_SEC) break;
            if (driverTouchedStick()) {
                driverMoved = true;
                drive.stop();
                return null;
            }
            battery.update(now);
            localizer.update();
            if (!localizer.isHeadingUsable()) {
                abortForSafety("航向读数中断");
                return null;
            }
            if (localizer.isPositionUsable()
                    && Math.hypot(localizer.getForwardIn() - originFwd, localizer.getLeftIn() - originLeft) > MAX_DRIFT_IN) {
                abortForSafety("平移漂移超过安全上限");
                return null;
            }

            double dt = Maths.clip(now - prevTime, 0.004, 0.20);
            prevTime = now;
            double heading = localizer.getHeadingRad();
            double yawRate = localizer.getYawRateRadPerSec();
            double error = Maths.wrap(targetHeadingRad - heading);
            lastEndErrorDeg = Math.abs(Math.toDegrees(error));

            if (Math.abs(error) > Math.toRadians(45.0) + Math.abs(requestedStepRad)) {
                abortForSafety("超调角过大(>45°)");
                return null;
            }

            double turnCcw = aimController.updateTurn(targetHeadingRad, heading, yawRate, dt, battery);
            peakTurnCommand = Math.max(peakTurnCommand, Math.abs(turnCcw));
            drivePivot(turnCcw);

            if (!Double.isFinite(riseTime) && Math.abs(error) <= riseBandRad) {
                riseTime = elapsed;
            }
            if (!enteredBand && Math.abs(error) <= Math.toRadians(2.5)) {
                enteredBand = true;
            } else if (enteredBand) {
                postArrivalTravelDeg += Math.abs(Math.toDegrees(yawRate)) * dt;
            }

            double normErr = error / requestedStepRad;
            double progress = 1.0 - normErr;
            errorArea += Math.abs(normErr) * dt;
            maxOvershoot = Math.max(maxOvershoot, Math.max(0.0, progress - 1.0));
            if (elapsed >= STEP_DURATION_SEC * 0.65) {
                tailSq += normErr * normErr * dt;
                tailTime += dt;
            }
            lastNormErr = normErr;

            double errSign = Math.abs(error) > Math.toRadians(1.2) ? Math.signum(error) : 0.0;
            if (errSign != 0.0 && prevErrorSign != 0.0 && errSign != prevErrorSign) {
                reversals++;
                prevErrorSign = errSign;
            }

            boolean within = Math.abs(error) <= SETTLE_ANGLE_RAD && Math.abs(yawRate) <= SETTLE_RATE_RAD_S;
            withinSec = within ? withinSec + dt : 0.0;
            if (withinSec >= SETTLE_HOLD_SEC) {
                settled = true;
                settlingTime = elapsed;
                break;
            }

            telemetry.addData(verification ? "复测" : "搜索", "第%d轮 阶跃%d/%d (随机:%s) | %.2fs",
                    trialCount + 1, stepIdx, totalSteps, lastStepAnglesText, elapsed);
            telemetry.addData("候选 PID", "P=%.4f I=%.4f D=%.4f kS=%.3f", gains[0], gains[1], gains[2], measuredKs);
            telemetry.addData("误差 / 角速度 / 反转", "%+.1f° / %+.1f°/s / %d次 | %.2fV",
                    Math.toDegrees(error), Math.toDegrees(yawRate), reversals, battery.volts());
            telemetry.addData("融合", localizer.getFusionSummary());
            telemetry.addLine("B 停止 | 动摇杆立即急停");
            telemetry.update();
            sleep(15);
        }
        drive.stop();
        if (!opModeIsActive() || gamepad1.b || sensorFault || driverMoved) return null;

        double area = errorArea / STEP_DURATION_SEC;
        double tail = settled ? 0.0 : (tailTime > 0.0 ? Math.sqrt(tailSq / tailTime) : Math.abs(lastNormErr));
        double settleRatio = settled ? (settlingTime / STEP_DURATION_SEC) : 1.45;
        double riseRatio = Double.isFinite(riseTime) ? (riseTime / STEP_DURATION_SEC) : 1.0;
        double revPenalty = reversals <= 1 ? 0.0 : 0.35 * (reversals - 1);
        double travelPenalty = 0.04 * Math.max(0.0, postArrivalTravelDeg - 2.0);
        double endErrCost = 0.12 * Math.max(0.0, lastEndErrorDeg - 0.8);

        double cost = Math.min(10.0,
                2.2 * settleRatio
                        + 0.60 * riseRatio
                        + 0.50 * area
                        + 1.20 * maxOvershoot
                        + 0.30 * tail
                        + revPenalty
                        + travelPenalty
                        + endErrCost);
        return new StepResult(cost, maxOvershoot, lastEndErrorDeg, postArrivalTravelDeg, reversals, settled);
    }

    private void drivePivot(double turnCcw) {
        if (pivotSmallBall) {
            drive.driveRobotWithPivot(0.0, 0.0, turnCcw,
                    RobotConfig.smallBallLaunchForwardIn(), RobotConfig.smallBallLaunchLeftIn(),
                    1.0, false);
        } else {
            drive.driveRobot(0.0, 0.0, turnCcw, 1.0, false);
        }
    }

    private boolean safeToMove(ControlLoop loop) {
        if (!opModeIsActive() || gamepad1.b || sensorFault || driverMoved) return false;
        loop.beginFrame();
        battery.update(Maths.time());
        localizer.update();
        if (!localizer.isHeadingUsable()) {
            abortForSafety("传感器航向无效");
            return false;
        }
        return true;
    }

    private boolean driverTouchedStick() {
        return Math.abs(gamepad1.left_stick_x) > 0.05
                || Math.abs(gamepad1.left_stick_y) > 0.05
                || Math.abs(gamepad1.right_stick_x) > 0.05;
    }

    private void abortForSafety(String reason) {
        sensorFault = true;
        faultReason = reason;
        drive.stop();
    }

    private void offerLiveStepTest(ControlLoop loop) throws InterruptedException {
        while (opModeIsActive() && (gamepad1.x || gamepad1.b)) sleep(20);
        boolean enter = false;
        while (opModeIsActive()) {
            showFinalResults(store.readChassisPid());
            telemetry.addLine("按 X 进入实时转角测试(方向键±30°/±90°) | 按 B 退出");
            telemetry.update();
            if (gamepad1.x) { enter = true; break; }
            if (gamepad1.b) break;
            sleep(30);
        }
        if (!enter) return;

        double targetHdg = localizer.getHeadingRad();
        boolean pUp = false, pDown = false, pLeft = false, pRight = false;
        double lastT = Maths.time();
        while (opModeIsActive() && !gamepad1.b) {
            double now = loop.beginFrame();
            double dt = Maths.clip(now - lastT, 1e-4, 0.2);
            lastT = now;
            battery.update(now);
            localizer.update();

            if (gamepad1.dpad_left && !pLeft) targetHdg = Maths.wrap(targetHdg + Math.toRadians(30.0));
            if (gamepad1.dpad_right && !pRight) targetHdg = Maths.wrap(targetHdg - Math.toRadians(30.0));
            if (gamepad1.dpad_up && !pUp) targetHdg = Maths.wrap(targetHdg + Math.toRadians(90.0));
            if (gamepad1.dpad_down && !pDown) targetHdg = Maths.wrap(targetHdg - Math.toRadians(90.0));
            pLeft = gamepad1.dpad_left; pRight = gamepad1.dpad_right;
            pUp = gamepad1.dpad_up; pDown = gamepad1.dpad_down;

            double turn = localizer.isHeadingUsable()
                    ? aimController.updateTurn(targetHdg, localizer.getHeadingRad(), localizer.getYawRateRadPerSec(), dt, battery)
                    : 0.0;
            drivePivot(turn);
            telemetry.addLine("=== 实时 PID 转角验证 (B 退出) ===");
            telemetry.addData("目标 / 当前", "%+.1f° / %+.1f° (误差 %+.1f° | Hold:%s)",
                    Math.toDegrees(targetHdg), Math.toDegrees(localizer.getHeadingRad()),
                    aimController.getLastErrorDeg(), aimController.isHolding() ? "锁稳" : "调节");
            telemetry.addData("稳定 / 宽角锁", "%s | %.2fs", aimController.waitingReason(), aimController.getStillSeconds());
            telemetry.addLine("方向键左/右 ±30° | 上/下 ±90°");
            telemetry.update();
            sleep(15);
        }
        drive.stop();
    }

    private void showFinalResults(ChassisPidData active) {
        telemetry.addData("结果", outcome);
        telemetry.addData("当前生效 PID", "P=%.4f I=%.4f D=%.4f kS=%.3f",
                active.kP, active.kI, active.kD, active.kS);
        telemetry.addData("峰值转向命令", "%.2f", peakTurnCommand);
        if (completedSearch != null) {
            telemetry.addData("搜索统计", "历史%d / 本轮%d | 最低代价 %.3f",
                    completedSearch.historyCount(), completedSearch.searchCount(), completedSearch.bestSearchCost());
            List<BayesianPidSearch.Review> reviews = completedSearch.reviews();
            for (BayesianPidSearch.Review rev : reviews) {
                telemetry.addData(String.format(Locale.US, "P%.3f I%.3f D%.3f",
                                rev.gains[0], rev.gains[1], rev.gains[2]),
                        "通过%d/2 %s", rev.passed,
                        rev.firstFailure == null ? String.format(Locale.US, "代价%.3f", rev.score) : rev.firstFailure);
            }
        }
    }

    private static final class StepResult {
        final double cost, overshoot, endErrorDeg, postArrivalTravelDeg;
        final int reversals;
        final boolean settled;

        StepResult(double cost, double overshoot, double endErrorDeg,
                   double postArrivalTravelDeg, int reversals, boolean settled) {
            this.cost = cost;
            this.overshoot = overshoot;
            this.endErrorDeg = endErrorDeg;
            this.postArrivalTravelDeg = postArrivalTravelDeg;
            this.reversals = reversals;
            this.settled = settled;
        }
    }
}
