package org.firstinspires.ftc.teamcode.v2.opmode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.CompoundPath;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.v2.auto.PedroConstants;
import org.firstinspires.ftc.teamcode.v2.auto.PedroDriveAdapter;
import org.firstinspires.ftc.teamcode.v2.auto.PedroHybridLocalizer;
import org.firstinspires.ftc.teamcode.v2.auto.PedroRouteLoader;
import org.firstinspires.ftc.teamcode.v2.auto.PedroRouteLoader.Leg;
import org.firstinspires.ftc.teamcode.v2.auto.PedroRouteLoader.LoadResult;
import org.firstinspires.ftc.teamcode.v2.auto.PedroRouteLoader.Route;
import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore;
import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore.FlywheelCalibrationData;
import org.firstinspires.ftc.teamcode.v2.config.RobotConfig;
import org.firstinspires.ftc.teamcode.v2.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.v2.core.ControlLoop;
import org.firstinspires.ftc.teamcode.v2.core.Maths;
import org.firstinspires.ftc.teamcode.v2.handoff.AutoTeleOpHandoff;
import org.firstinspires.ftc.teamcode.v2.handoff.AutoTeleOpHandoff.Alliance;
import org.firstinspires.ftc.teamcode.v2.localization.HybridLocalizer;
import org.firstinspires.ftc.teamcode.v2.shooting.AutoShooter;
import org.firstinspires.ftc.teamcode.v2.shooting.ShotModel;
import org.firstinspires.ftc.teamcode.v2.shooting.ShotModel.ShotSolution;
import org.firstinspires.ftc.teamcode.v2.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.v2.subsystems.ShooterMechanism;

import java.util.Locale;

/**
 * 787C V2 Autonomous executing the compile-time PP/Experimental.pp.json route:
 * - Hybrid Pinpoint + Control Hub IMU localization & Auto->TeleOp handoff
 * - NO chassis auto-aim: shoots strictly along the PP-programmed headings while waiting for
 *   12 V compensated flywheel RPM readiness & feeding cleanly
 * - Continuous Path 2 -> Path 3 CompoundPath chaining, midpoint shovel triggers on Path 5 & 6,
 *   and timed open-loop dashes + intake tails on Paths 1, 4, and 6
 * - Zero-crash robustness: all hardware/asset exceptions are caught cleanly.
 */
@Autonomous(name = "05 787C 实验自动 Experimental", group = "787C V2")
public final class ExperimentalPedroAuto extends LinearOpMode {
    private static final String TAG = "BioBuzzV2ExpAuto";
    private static final double[] LEG_TIMEOUT_SEC = {4.5, 4.5, 3.5, 3.5, 3.5, 5.5, 6.5, 4.5};
    private static final double CHAIN_2_3_TIMEOUT_SEC = 7.5;
    private static final double POSE_INVALID_PAUSE_SEC = 0.30;

    private enum FollowStatus {
        REACHED,
        TIMED_OUT,
        STOPPED
    }

    private interface MidpointCallback {
        void onMidpoint();
    }

    private CalibrationStore store;
    private BatteryVoltage battery;
    private DriveSubsystem drive;
    private ShooterMechanism shooter;
    private HybridLocalizer localizer;
    private PedroHybridLocalizer pedroLocalizer;
    private PedroDriveAdapter pedroDrive;
    private Follower follower;
    private AutoShooter autoShooter;
    private ControlLoop controlLoop;

    private double matchStartTime = 0.0;
    private double lastLoopTime = 0.0;
    private double nextTelemetryTime = 0.0;
    private double nextHandoffPublishTime = 0.0;
    private String stageStatus = "初始化";
    private int timedOutLegs = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        try {
            store = new CalibrationStore(hardwareMap != null ? hardwareMap.appContext : null);
            store.applyOverridesToRobotConfig();
            AutoTeleOpHandoff.clear(store);

            LoadResult routeLoad = PedroRouteLoader.loadExperimental(
                    hardwareMap != null && hardwareMap.appContext != null ? hardwareMap.appContext.getAssets() : null);

            battery = new BatteryVoltage(hardwareMap);
            drive = new DriveSubsystem(hardwareMap, battery);
            shooter = new ShooterMechanism(hardwareMap, battery);
            localizer = new HybridLocalizer(hardwareMap, battery);

            FlywheelCalibrationData fwCal = store.readFlywheelCalibration();
            shooter.applyFlywheelConfig(fwCal);
            shooter.setGatesOpen(false);
            shooter.setIntakeTransfer(0.0, 0.0);
            shooter.setShovelHigh(true);

            ShotModel shotModel = new ShotModel(store);
            autoShooter = new AutoShooter(shooter, localizer, shotModel, fwCal, false);

            pedroLocalizer = new PedroHybridLocalizer(localizer);
            pedroDrive = new PedroDriveAdapter(drive, battery);
            follower = PedroConstants.createFollower(pedroLocalizer, pedroDrive);

            controlLoop = new ControlLoop(hardwareMap);

            if (!routeLoad.ok()) {
                stageStatus = routeLoad.error;
                while (opModeInInit()) {
                    telemetry.addLine("=== 787C 实验自动 Experimental (路径加载失败) ===");
                    telemetry.addData("错误", routeLoad.error);
                    telemetry.update();
                    sleep(50);
                }
                return;
            }

            Route route = routeLoad.route;
            boolean imuStarted = false;
            boolean initAnchored = false;
            double nextImuAttempt = 0.0;

            while (opModeInInit()) {
                double now = controlLoop.beginFrame();
                battery.update(now);
                if (!imuStarted && now >= nextImuAttempt) {
                    imuStarted = localizer.startFreshImu();
                    nextImuAttempt = now + 1.0;
                }
                pedroLocalizer.update();
                if (!initAnchored && localizer.isReadyForAnchor()) {
                    initAnchored = pedroLocalizer.anchorPedroPose(route.start);
                }
                if (now >= nextTelemetryTime) {
                    nextTelemetryTime = now + 0.10;
                    telemetry.addLine("=== 787C 实验自动 Experimental (PP航向发射 + 8段PP + 混合IMU + 12V补偿) ===");
                    telemetry.addData("电池电压", battery.measured()
                            ? String.format(Locale.US, "%.2f V (补偿×%.2f)", battery.volts(), battery.scaleFactor())
                            : "12.0V默认");
                    telemetry.addData("路线来源", "%s (%d 段)", route.source, route.legs.size());
                    telemetry.addData("Pinpoint", "%s | %s", localizer.getStatus(), localizer.getFusionSummary());
                    telemetry.addData("初始化锚定", initAnchored ? "已锁定起点" : "等待校零完成");
                    telemetry.addData("起点(PP)", "(%.2f, %.2f) in | %.0f°",
                            route.start.x(), route.start.y(), Math.toDegrees(route.start.heading()));
                    telemetry.addData("当前(V2)", "右 %.1f / 前 %.1f in | 车头 %+.1f°",
                            localizer.getRightIn(), localizer.getForwardIn(), Math.toDegrees(localizer.getHeadingRad()));
                    telemetry.addData("射表 / 飞轮", "%s | %s", shotModel.summary(), shooter.getVoltageModelSummary());
                    telemetry.addLine("保持底盘静止等待校零完成后按 START 启动（按PP航向射击，无底盘自瞄）");
                    telemetry.update();
                }
                sleep(20);
            }
            if (isStopRequested()) return;

            double settleDeadline = Maths.time() + 0.6;
            while (!initAnchored && opModeIsActive() && Maths.time() < settleDeadline) {
                controlLoop.beginFrame();
                pedroLocalizer.update();
                if (localizer.isReadyForAnchor()) {
                    initAnchored = pedroLocalizer.anchorPedroPose(route.start);
                }
                if (!initAnchored) sleep(10);
            }
            if (!initAnchored) {
                pedroLocalizer.anchorPedroPose(route.start);
            }

            publishHandoffNow();
            matchStartTime = lastLoopTime = Maths.time();
            executeExperimentalRoute(route);

            while (opModeIsActive() && !isStopRequested()) {
                double now = controlLoop.beginFrame();
                lastLoopTime = now;
                battery.update(now);
                pedroLocalizer.update();
                publishHandoffThrottled(now);
                if (now >= nextTelemetryTime) {
                    nextTelemetryTime = now + 0.12;
                    telemetry.addData("阶段", stageStatus);
                    telemetry.addData("耗时 / 超时段数", "%.2f s / %d", now - matchStartTime, timedOutLegs);
                    telemetry.addData("定位", "右 %.1f / 前 %.1f in | %+.1f° | %s",
                            localizer.getRightIn(), localizer.getForwardIn(),
                            Math.toDegrees(localizer.getHeadingRad()), localizer.getFusionSummary());
                    telemetry.addData("Auto->TeleOp接续", AutoTeleOpHandoff.summary());
                    telemetry.update();
                }
                sleep(20);
            }
        } catch (RuntimeException fatalGuard) {
            stageStatus = "异常保护停止：" + fatalGuard.getMessage();
            RobotLog.ee(TAG, "ExperimentalPedroAuto caught exception safely: %s", fatalGuard.toString());
        } finally {
            ControlLoop.safeStop("follower", new Runnable() {
                @Override public void run() { if (follower != null) follower.stop(); }
            });
            ControlLoop.safeStop("drive", new Runnable() {
                @Override public void run() { if (drive != null) drive.stop(); }
            });
            ControlLoop.safeStop("shooter", new Runnable() {
                @Override public void run() { if (shooter != null) shooter.stopAll(); }
            });
            publishHandoffNow();
            ControlLoop.safeStop("controlLoop", new Runnable() {
                @Override public void run() { if (controlLoop != null) controlLoop.close(); }
            });
        }
    }

    private void executeExperimentalRoute(Route route) {
        if (route == null || route.legs.size() < 8) {
            stageStatus = "路线段数不足 8 段，安全停止";
            return;
        }
        final Leg leg1 = route.legs.get(0);
        final Leg leg2 = route.legs.get(1);
        final Leg leg3 = route.legs.get(2);
        final Leg leg4 = route.legs.get(3);
        final Leg leg5 = route.legs.get(4);
        final Leg leg6 = route.legs.get(5);
        final Leg leg7 = route.legs.get(6);
        final Leg leg8 = route.legs.get(7);

        // 0. Before Path 1: spin up flywheel, wait until RPM ready, feed for 1.0 s along PP heading -> then start Path 1
        shooter.setShovelHigh(true);
        if (!runHoldShootUntilFed(RobotConfig.AUTO_PRE_PATH1_SHOOT_SEC, RobotConfig.AUTO_PRE_PATH1_SPINUP_MAX_SEC,
                "路径1前等达速发射", true)) return;

        // 1. Path 1: start intake & transfer at Path 1 start; keep running into 0.5s 0.8-power forward dash
        shooter.setGatesOpen(false);
        shooter.setIntakeTransfer(RobotConfig.INTAKE_POWER, RobotConfig.TRANSFER_POWER);
        Path p1 = leg1.fromMeasuredPose(follower.pose());
        if (p1 != null) {
            FollowStatus r1 = followPath(p1, leg1.endPose, LEG_TIMEOUT_SEC[0], "1/8 Path 1(吸取)",
                    false, null, 1, null);
            if (r1 == FollowStatus.STOPPED) return;
        }
        boolean dash1Ok = runOpenLoopForwardDash(
                RobotConfig.AUTO_PATH1_DASH_SEC, RobotConfig.AUTO_PATH1_DASH_POWER,
                "1/8 结束开环前冲(0.5s@0.8)", true);
        shooter.setIntakeTransfer(0.0, 0.0);
        if (!dash1Ok) return;

        // 2 & 3. Path 2 + Path 3 continuous CompoundPath; pre-spin flywheel for Path 3 end shot
        Path chain23 = PedroRouteLoader.chainContinuous(follower.pose(), leg2, leg3);
        int chain23Segments = (chain23 instanceof CompoundPath) ? ((CompoundPath) chain23).segments().size() : 1;
        FollowStatus r23 = followPath(chain23, leg3.endPose, CHAIN_2_3_TIMEOUT_SEC, "2-3/8 连贯路径(预加速)",
                true, leg3.endPose, chain23Segments, null);
        if (r23 == FollowStatus.STOPPED) return;

        // Path 3 end: 1 s wait shooting along PP heading
        double wait3Sec = resolveShootWaitSeconds(leg3);
        if (!runHoldShoot(wait3Sec, "路径3末PP航向射击(1s)", true)) return;

        // 4. Path 4: lower shovel at start; at end enter intake mode -> 1 s open-loop 0.8 dash -> 0.5 s intake tail
        shooter.setShovelHigh(false);
        shooter.setGatesOpen(false);
        shooter.setIntakeTransfer(0.0, 0.0);
        Path p4 = leg4.fromMeasuredPose(follower.pose());
        if (p4 != null) {
            FollowStatus r4 = followPath(p4, leg4.endPose, LEG_TIMEOUT_SEC[3], "4/8 Path 4(降铲)",
                    false, null, 1, null);
            if (r4 == FollowStatus.STOPPED) return;
        }
        if (!runFlowerIntakeDashAndTail("4/8 末端")) return;

        // 5. Path 5: raise shovel at halfway (t >= 0.5), pre-spin flywheel; at end 1 s wait shooting along PP heading
        final boolean[] leg5MidDone = {false};
        Path p5 = leg5.fromMeasuredPose(follower.pose());
        if (p5 != null) {
            FollowStatus r5 = followPath(p5, leg5.endPose, LEG_TIMEOUT_SEC[4], "5/8 Path 5(半程抬铲)",
                    true, leg5.endPose, 1, new MidpointCallback() {
                        @Override public void onMidpoint() {
                            if (!leg5MidDone[0]) {
                                leg5MidDone[0] = true;
                                shooter.setShovelHigh(true);
                            }
                        }
                    });
            if (r5 == FollowStatus.STOPPED) return;
        }
        if (!leg5MidDone[0]) shooter.setShovelHigh(true);

        double wait5Sec = resolveShootWaitSeconds(leg5);
        if (!runHoldShoot(wait5Sec, "路径5末PP航向射击(1s)", true)) return;

        // 6. Path 6: lower shovel at halfway; at end enter intake mode -> 1 s open-loop 0.8 dash -> 0.5 s intake tail
        final boolean[] leg6MidDone = {false};
        shooter.setGatesOpen(false);
        shooter.setIntakeTransfer(0.0, 0.0);
        Path p6 = leg6.fromMeasuredPose(follower.pose());
        if (p6 != null) {
            FollowStatus r6 = followPath(p6, leg6.endPose, LEG_TIMEOUT_SEC[5], "6/8 Path 6(半程降铲)",
                    false, null, 1, new MidpointCallback() {
                        @Override public void onMidpoint() {
                            if (!leg6MidDone[0]) {
                                leg6MidDone[0] = true;
                                shooter.setShovelHigh(false);
                            }
                        }
                    });
            if (r6 == FollowStatus.STOPPED) return;
        }
        if (!leg6MidDone[0]) shooter.setShovelHigh(false);
        if (!runFlowerIntakeDashAndTail("6/8 末端")) return;

        // 7. Path 7: raise shovel at start, pre-spin flywheel; at end 1 s wait shooting along PP heading
        shooter.setShovelHigh(true);
        Path p7 = leg7.fromMeasuredPose(follower.pose());
        if (p7 != null) {
            FollowStatus r7 = followPath(p7, leg7.endPose, LEG_TIMEOUT_SEC[6], "7/8 Path 7(抬铲返射)",
                    true, leg7.endPose, 1, null);
            if (r7 == FollowStatus.STOPPED) return;
        }

        double wait7Sec = resolveShootWaitSeconds(leg7);
        if (!runHoldShoot(wait7Sec, "路径7末PP航向射击(1s)", true)) return;

        // 8. Path 8: run normally to completion
        shooter.setGatesOpen(false);
        shooter.setIntakeTransfer(0.0, 0.0);
        shooter.updateFlywheel(0.0, 0.02);
        shooter.setShovelHigh(true);
        Path p8 = leg8.fromMeasuredPose(follower.pose());
        if (p8 != null) {
            FollowStatus r8 = followPath(p8, leg8.endPose, LEG_TIMEOUT_SEC[7], "8/8 Path 8(正常收尾)",
                    false, null, 1, null);
            if (r8 == FollowStatus.STOPPED) return;
        }

        publishHandoffNow();
        stageStatus = timedOutLegs == 0
                ? "实验路线 8 段全部完成"
                : String.format(Locale.US, "实验路线结束（超时接续 %d 段）", timedOutLegs);
    }

    private static double resolveShootWaitSeconds(Leg leg) {
        double waitSec = leg != null ? (leg.waitAfterMs / 1000.0) : RobotConfig.AUTO_DEFAULT_SHOOT_WAIT_SEC;
        return waitSec > 0.05 ? waitSec : RobotConfig.AUTO_DEFAULT_SHOOT_WAIT_SEC;
    }

    private boolean canContinue() {
        return opModeIsActive()
                && !isStopRequested()
                && (Maths.time() - matchStartTime) < RobotConfig.AUTO_TIME_LIMIT_SEC;
    }

    private FollowStatus followPath(Path path, Pose finalTarget, double timeoutSec, String label,
                                    boolean preSpinFlywheel, Pose preSpinTargetPedroPose,
                                    int segmentCount, MidpointCallback midpointCallback) {
        stageStatus = label;
        double legStart = Maths.time();
        double stalledSince = Double.NaN;
        double invalidSince = Double.NaN;
        boolean midpointFired = false;
        int lastSegmentIdx = Math.max(0, segmentCount - 1);

        try {
            pedroLocalizer.update();
            follower.follow(path);

            while (canContinue()) {
                double now = controlLoop.beginFrame();
                double dt = Maths.clip(now - lastLoopTime, 1e-4, 0.25);
                lastLoopTime = now;
                battery.update(now);

                if (now - legStart >= timeoutSec) {
                    timedOutLegs++;
                    RobotLog.ww(TAG, "%s timed out after %.2f s", label, timeoutSec);
                    return FollowStatus.TIMED_OUT;
                }

                follower.update();
                publishHandoffThrottled(now);

                if (!pedroLocalizer.isPositionFresh()) {
                    pedroDrive.stop(true);
                    stalledSince = Double.NaN;
                    if (!Double.isFinite(invalidSince)) invalidSince = now;
                    if (now - invalidSince >= POSE_INVALID_PAUSE_SEC) {
                        timedOutLegs++;
                        RobotLog.ww(TAG, "%s localization paused > %.2f s, advancing safely", label, POSE_INVALID_PAUSE_SEC);
                        return FollowStatus.TIMED_OUT;
                    }
                    if (preSpinFlywheel && preSpinTargetPedroPose != null) {
                        preSpinAtPedroPose(preSpinTargetPedroPose, dt);
                    }
                    continue;
                }
                invalidSince = Double.NaN;

                if (preSpinFlywheel && preSpinTargetPedroPose != null) {
                    preSpinAtPedroPose(preSpinTargetPedroPose, dt);
                }

                int curIdx = follower.pathIndex();
                Path active = follower.currentPath();
                double rem = active != null ? active.curve.remainingDistance(follower.parametricCompletion()) : 0.0;
                double len = active != null ? active.curve.length() : 0.0;

                if (!midpointFired && midpointCallback != null) {
                    boolean midReached = follower.holding()
                            || (curIdx > lastSegmentIdx)
                            || (curIdx == lastSegmentIdx && active != null && len > 1e-3 && rem <= 0.5 * len);
                    if (midReached) {
                        midpointFired = true;
                        midpointCallback.onMidpoint();
                    }
                }

                Pose curPose = follower.pose();
                double dist = curPose.distance(finalTarget);
                double headErr = Math.abs(Maths.wrap(finalTarget.heading() - curPose.heading()));
                double speed = follower.velocity().toVector2D().magnitude();
                double yawDegS = Math.toDegrees(Math.abs(follower.velocity().omega));

                boolean onLastSegment = follower.holding() || curIdx >= lastSegmentIdx;
                boolean nearEnd = follower.holding() || (onLastSegment && rem <= RobotConfig.AUTO_POS_TOL_IN);
                if (nearEnd && dist <= RobotConfig.AUTO_POS_TOL_IN
                        && headErr <= Math.toRadians(RobotConfig.AUTO_HEADING_TOL_DEG)
                        && speed <= RobotConfig.AUTO_DONE_SPEED_IPS
                        && yawDegS <= RobotConfig.AUTO_DONE_YAW_DEG_S) {
                    return FollowStatus.REACHED;
                }

                if (speed < RobotConfig.AUTO_STALL_SPEED_IPS && yawDegS < RobotConfig.AUTO_STALL_YAW_DEG_S) {
                    if (!Double.isFinite(stalledSince)) stalledSince = now;
                    if (now - stalledSince >= RobotConfig.AUTO_STALL_SECONDS) {
                        timedOutLegs++;
                        RobotLog.ww(TAG, "%s stalled after %.2f s (dist=%.1f in, hdg=%.1f deg)",
                                label, RobotConfig.AUTO_STALL_SECONDS, dist, Math.toDegrees(headErr));
                        return FollowStatus.TIMED_OUT;
                    }
                } else {
                    stalledSince = Double.NaN;
                }

                if (now >= nextTelemetryTime) {
                    nextTelemetryTime = now + 0.12;
                    telemetry.addData("当前路径", "%s (段 %d/%d)", label, Math.min(curIdx + 1, segmentCount), segmentCount);
                    telemetry.addData("终点偏差", "%.1f in / %.1f° | 速 %.1f in/s",
                            dist, Math.toDegrees(headErr), speed);
                    telemetry.addData("飞轮 / 铲子", "%.0f RPM | 铲:%s",
                            shooter.getFilteredRpm(), shooter.isShovelHigh() ? "升" : "降");
                    telemetry.addData("Auto时间", "%.2f / %.1f s", now - matchStartTime, RobotConfig.AUTO_TIME_LIMIT_SEC);
                    telemetry.update();
                }
            }
            return FollowStatus.STOPPED;
        } finally {
            follower.stop();
            pedroDrive.stop(true);
            publishHandoffNow();
        }
    }

    private void preSpinAtPedroPose(Pose targetPedroPose, double dt) {
        double mecFwd = PedroHybridLocalizer.pedroToV2ForwardIn(targetPedroPose);
        double mecLeft = PedroHybridLocalizer.pedroToV2LeftIn(targetPedroPose);
        autoShooter.preSpinForMecanumCenter(mecFwd, mecLeft, dt);
    }

    private boolean runHoldShoot(double durationSec, String label, boolean stopFlywheelAfter) {
        stageStatus = label;
        autoShooter.resetSession();
        drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        drive.stop();
        double started = Maths.time();
        double until = started + Math.max(0.0, durationSec);
        try {
            while (canContinue() && Maths.time() < until) {
                double now = controlLoop.beginFrame();
                double dt = Maths.clip(now - lastLoopTime, 1e-4, 0.25);
                lastLoopTime = now;
                battery.update(now);
                pedroLocalizer.update();
                drive.stop();
                boolean firing = autoShooter.updateHoldShoot(dt, true);
                publishHandoffThrottled(now);

                if (now >= nextTelemetryTime) {
                    nextTelemetryTime = now + 0.10;
                    ShotSolution sol = autoShooter.getLastSolution();
                    telemetry.addData("PP航向射击", "%s (剩余 %.2f s)", label, Math.max(0.0, until - now));
                    telemetry.addData("状态 / 供弹", "%s | %s (已供 %.2f s)",
                            autoShooter.getStatusText(), firing ? "开闸送料" : "等待达速", autoShooter.getFedSeconds());
                    if (sol != null) {
                        telemetry.addData("目标RPM / 实测", "%.0f / %.0f RPM",
                                sol.targetRpm, shooter.getFilteredRpm());
                    }
                    telemetry.update();
                }
            }
            return canContinue();
        } finally {
            autoShooter.releaseShoot(stopFlywheelAfter);
            drive.stop();
            publishHandoffNow();
        }
    }

    /**
     * Cold-start shoot before Path 1: waits for flywheel RPM to reach target, then accumulates
     * requiredFeedSec of active gate-open feeding along PP's starting heading (capped by maxTotalSec).
     */
    private boolean runHoldShootUntilFed(double requiredFeedSec, double maxTotalSec,
                                         String label, boolean stopFlywheelAfter) {
        stageStatus = label;
        autoShooter.resetSession();
        drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        drive.stop();
        double started = Maths.time();
        double deadline = started + Math.max(requiredFeedSec, maxTotalSec);
        try {
            while (canContinue() && Maths.time() < deadline && autoShooter.getFedSeconds() < requiredFeedSec) {
                double now = controlLoop.beginFrame();
                double dt = Maths.clip(now - lastLoopTime, 1e-4, 0.25);
                lastLoopTime = now;
                battery.update(now);
                pedroLocalizer.update();
                drive.stop();
                boolean firing = autoShooter.updateHoldShoot(dt, true);
                publishHandoffThrottled(now);

                if (now >= nextTelemetryTime) {
                    nextTelemetryTime = now + 0.10;
                    ShotSolution sol = autoShooter.getLastSolution();
                    telemetry.addData("开局等达速射", "%s | 耗时 %.2f/%.1fs | 供弹 %.2f/%.1fs",
                            label, now - started, maxTotalSec, autoShooter.getFedSeconds(), requiredFeedSec);
                    telemetry.addData("状态", "%s | %s",
                            autoShooter.getStatusText(), firing ? "★发射中★" : "预热中");
                    if (sol != null) {
                        telemetry.addData("飞轮 RPM", "%.0f / %.0f RPM (%s)",
                                shooter.getFilteredRpm(), sol.targetRpm,
                                shooter.isRpmReadyLatched() ? "达速" : "加速中");
                    }
                    telemetry.update();
                }
            }
            return canContinue();
        } finally {
            autoShooter.releaseShoot(stopFlywheelAfter);
            drive.stop();
            publishHandoffNow();
        }
    }

    private boolean runOpenLoopForwardDash(double seconds, double power, String label, boolean keepIntakeTransfer) {
        stageStatus = label;
        if (seconds <= 0.0) return canContinue();
        double safePower = Maths.clip(power, -1.0, 1.0);
        double started = Maths.time();
        double until = started + seconds;
        drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        try {
            while (canContinue() && Maths.time() < until) {
                double now = controlLoop.beginFrame();
                lastLoopTime = now;
                battery.update(now);
                pedroLocalizer.update();
                drive.driveRobot(safePower, 0.0, 0.0, 1.0, RobotConfig.ENABLE_OPEN_LOOP_DASH_VOLTAGE_COMP);
                if (keepIntakeTransfer) {
                    shooter.setGatesOpen(false);
                    shooter.setIntakeTransfer(RobotConfig.INTAKE_POWER, RobotConfig.TRANSFER_POWER);
                }
                publishHandoffThrottled(now);

                if (now >= nextTelemetryTime) {
                    nextTelemetryTime = now + 0.10;
                    telemetry.addData("开环冲刺", "%s %.2f / %.2f s (power %.2f)",
                            label, now - started, seconds, safePower);
                    telemetry.addData("V2定位", "右 %.1f / 前 %.1f in | %+.1f°",
                            localizer.getRightIn(), localizer.getForwardIn(), Math.toDegrees(localizer.getHeadingRad()));
                    telemetry.update();
                }
            }
            return canContinue();
        } finally {
            drive.stop();
            publishHandoffNow();
        }
    }

    /** Path 4 & Path 6 end sequence: enter intake mode -> 1.0s open-loop 0.8 dash -> 0.5s intake tail -> stop intake. */
    private boolean runFlowerIntakeDashAndTail(String labelPrefix) {
        shooter.setGatesOpen(false);
        shooter.setIntakeTransfer(RobotConfig.INTAKE_POWER, RobotConfig.TRANSFER_POWER);
        boolean dashOk = runOpenLoopForwardDash(
                RobotConfig.AUTO_FLOWER_DASH_SEC, RobotConfig.AUTO_FLOWER_DASH_POWER,
                labelPrefix + "吸球开环冲刺(1s@0.8)", true);
        if (!dashOk) {
            shooter.setIntakeTransfer(0.0, 0.0);
            return false;
        }
        boolean tailOk = holdStoppedWithIntake(RobotConfig.AUTO_FLOWER_INTAKE_TAIL_SEC, labelPrefix + "冲刺后延吸(0.5s)");
        shooter.setIntakeTransfer(0.0, 0.0);
        return tailOk;
    }

    private boolean holdStoppedWithIntake(double seconds, String label) {
        stageStatus = label;
        double until = Maths.time() + Math.max(0.0, seconds);
        drive.stop();
        shooter.setGatesOpen(false);
        shooter.setIntakeTransfer(RobotConfig.INTAKE_POWER, RobotConfig.TRANSFER_POWER);
        while (canContinue() && Maths.time() < until) {
            double now = controlLoop.beginFrame();
            lastLoopTime = now;
            battery.update(now);
            pedroLocalizer.update();
            publishHandoffThrottled(now);
            if (now >= nextTelemetryTime) {
                nextTelemetryTime = now + 0.10;
                telemetry.addData("收尾吸球", "%s 剩余 %.2f s", label, Math.max(0.0, until - now));
                telemetry.update();
            }
        }
        return canContinue();
    }

    private void publishHandoffThrottled(double now) {
        if (now >= nextHandoffPublishTime) {
            nextHandoffPublishTime = now + 0.25;
            publishHandoffNow();
        }
    }

    private void publishHandoffNow() {
        AutoTeleOpHandoff.publishFromLocalizer(localizer, Alliance.RED, "ExperimentalPedroAuto", store);
    }
}
