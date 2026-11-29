package org.firstinspires.ftc.teamcode.v2.opmode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathSegment;
import com.pedropathing.paths.curves.Curve;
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
import org.firstinspires.ftc.teamcode.v2.config.RobotConfig;
import org.firstinspires.ftc.teamcode.v2.config.RobotStateStorage;
import org.firstinspires.ftc.teamcode.v2.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.v2.core.ControlLoop;
import org.firstinspires.ftc.teamcode.v2.core.Maths;
import org.firstinspires.ftc.teamcode.v2.handoff.AutoTeleOpHandoff;
import org.firstinspires.ftc.teamcode.v2.handoff.AutoTeleOpHandoff.Alliance;
import org.firstinspires.ftc.teamcode.v2.localization.HybridLocalizer;
import org.firstinspires.ftc.teamcode.v2.subsystems.DriveSubsystem;

import java.util.Locale;

/**
 * Shared route-only Autonomous base OpMode executing any compile-time packaged PP route under
 * `assets/pp/*.pp.json`:
 * - Drivetrain + Hybrid Pinpoint/Control Hub IMU localization only (zero shooter/intake/shovel actuation)
 * - Identical hangzhou1 Auto->TeleOp pose & IMU handoff pipeline (RobotStateStorage + AutoTeleOpHandoff)
 * - Zero-crash robustness: catches runtime/asset exceptions safely without mid-match abort.
 */
public abstract class RouteOnlyPedroAuto extends LinearOpMode {
    private static final String TAG = "BioBuzzV2RouteAuto";
    private static final double POSE_INVALID_PAUSE_SEC = 0.30;
    private static final long TIMEOUT_BRAKE_MS = 100L;

    private enum FollowStatus {
        REACHED,
        TIMED_OUT,
        STOPPED
    }

    private final String routeFileName;
    private final String opModeName;
    private final Alliance alliance;

    private CalibrationStore store;
    private BatteryVoltage battery;
    private DriveSubsystem drive;
    private HybridLocalizer localizer;
    private PedroHybridLocalizer pedroLocalizer;
    private PedroDriveAdapter pedroDrive;
    private Follower follower;
    private ControlLoop controlLoop;

    private double matchStartTime = 0.0;
    private double lastLoopTime = 0.0;
    private double nextTelemetryTime = 0.0;
    private String stageStatus = "初始化";
    private String fatalError = null;
    private int timedOutLegs = 0;

    protected RouteOnlyPedroAuto(String routeFileName, String opModeName, Alliance alliance) {
        this.routeFileName = routeFileName;
        this.opModeName = opModeName != null ? opModeName : routeFileName;
        this.alliance = alliance != null ? alliance : Alliance.UNKNOWN;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        boolean autoStarted = false;
        try {
            RobotStateStorage.clearAutoPose();
            store = new CalibrationStore(hardwareMap != null ? hardwareMap.appContext : null);
            store.applyOverridesToRobotConfig();
            AutoTeleOpHandoff.clear(store);

            LoadResult routeLoad = PedroRouteLoader.loadAsset(
                    hardwareMap != null && hardwareMap.appContext != null ? hardwareMap.appContext.getAssets() : null,
                    routeFileName);

            battery = new BatteryVoltage(hardwareMap);
            drive = new DriveSubsystem(hardwareMap, battery);
            localizer = new HybridLocalizer(hardwareMap, battery);

            pedroLocalizer = new PedroHybridLocalizer(localizer);
            pedroDrive = new PedroDriveAdapter(drive, battery);
            follower = PedroConstants.createFollower(pedroLocalizer, pedroDrive);

            controlLoop = new ControlLoop(hardwareMap);

            if (!routeLoad.ok()) {
                stageStatus = routeLoad.error;
                while (opModeInInit()) {
                    telemetry.addLine(String.format(Locale.US, "=== %s (路径加载失败) ===", opModeName));
                    telemetry.addData("错误", routeLoad.error);
                    telemetry.update();
                    sleep(50);
                }
                return;
            }

            Route route = routeLoad.route;
            Leg firstLeg = route.legs.get(0);
            Leg lastLeg = route.legs.get(route.legs.size() - 1);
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
                    telemetry.addLine(String.format(Locale.US, "=== %s (纯路线 PP + 混合IMU接续) ===", opModeName));
                    telemetry.addData("电池电压", battery.measured()
                            ? String.format(Locale.US, "%.2f V (补偿×%.2f)", battery.volts(), battery.scaleFactor())
                            : "12.0V默认");
                    telemetry.addData("路线来源", "%s (%d 段)", route.source, route.legs.size());
                    telemetry.addData("Pinpoint", "%s | %s", localizer.getStatus(), localizer.getFusionSummary());
                    telemetry.addData("初始化锚定", initAnchored ? "已锁定起点" : "等待校零完成");
                    telemetry.addData("起点(PP)", "(%.2f, %.2f) in | %.0f°",
                            route.start.x(), route.start.y(), Math.toDegrees(firstLeg.startHeadingRad));
                    telemetry.addData("终点(PP)", "(%.2f, %.2f) in | %.0f°",
                            lastLeg.endPose.x(), lastLeg.endPose.y(), Math.toDegrees(lastLeg.endHeadingRad));
                    telemetry.addData("当前(V2)", "右 %.1f / 前 %.1f in | 车头 %+.1f°",
                            localizer.getRightIn(), localizer.getForwardIn(), Math.toDegrees(localizer.getHeadingRad()));
                    telemetry.addData("自动结束预选", "%s | RobotStateStorage接续", BioBuzzV2TeleOp.OPMODE_NAME);
                    telemetry.addLine("PP 角度：0°右 90°上 180°左 270°下；仅跑路线（无机构动作），校零完成后按 START");
                    telemetry.update();
                }
                sleep(20);
            }
            if (isStopRequested()) return;

            autoStarted = true;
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

            recordAutoPose();
            matchStartTime = lastLoopTime = Maths.time();
            executeRoute(route);
            recordAutoPose();
        } catch (RuntimeException fatalGuard) {
            fatalError = fatalGuard.getClass().getSimpleName() + ": " + fatalGuard.getMessage();
            stageStatus = "异常保护停止：" + fatalError;
            RobotLog.ee(TAG, "%s caught exception safely: %s", opModeName, fatalGuard.toString());
        } finally {
            ControlLoop.safeStop("follower", new Runnable() {
                @Override public void run() { if (follower != null) follower.stop(); }
            });
            ControlLoop.safeStop("drive", new Runnable() {
                @Override public void run() { if (drive != null) drive.stop(); }
            });
            if (autoStarted) {
                try {
                    if (localizer != null) localizer.update();
                } catch (RuntimeException ignored) {
                    // Preserve last known localizer state for handoff.
                }
                recordAutoPose();
            }
            ControlLoop.safeStop("controlLoop", new Runnable() {
                @Override public void run() { if (controlLoop != null) controlLoop.close(); }
            });
        }

        while (autoStarted && !isStopRequested()) {
            try {
                if (localizer != null) {
                    localizer.update();
                    recordAutoPose();
                }
            } catch (RuntimeException ignored) {
                // Keep showing status while waiting for TeleOp transition.
            }
            double now = Maths.time();
            if (now >= nextTelemetryTime) {
                nextTelemetryTime = now + 0.12;
                if (fatalError != null) {
                    telemetry.addLine(String.format(Locale.US, "=== %s 异常保护停机 ===", opModeName));
                    telemetry.addData("异常详情", fatalError);
                } else {
                    telemetry.addData("阶段", stageStatus);
                    telemetry.addData("耗时 / 超时段数", "%.2f s / %d", now - matchStartTime, timedOutLegs);
                }
                if (localizer != null) {
                    telemetry.addData("定位", "右 %.1f / 前 %.1f in | %+.1f° | %s",
                            localizer.getRightIn(), localizer.getForwardIn(),
                            Math.toDegrees(localizer.getHeadingRad()), localizer.getFusionSummary());
                }
                telemetry.addData("预选手动", BioBuzzV2TeleOp.OPMODE_NAME);
                telemetry.addData("Auto->TeleOp接续", RobotStateStorage.hasAutoPose()
                        ? AutoTeleOpHandoff.summary() : "接续数据不完整");
                telemetry.update();
            }
            sleep(50);
        }
    }

    private void executeRoute(Route route) {
        if (route == null || route.legs.isEmpty()) {
            stageStatus = "路线为空，安全停止";
            return;
        }
        int totalLegs = route.legs.size();
        boolean rejoin = false;
        for (int i = 0; i < totalLegs; i++) {
            Leg leg = route.legs.get(i);
            String label = String.format(Locale.US, "%d/%d %s", i + 1, totalLegs, leg.name);
            if (leg.waitBeforeMs > 0 && !waitAtStop(leg.waitBeforeMs, label + " 前等待")) {
                return;
            }
            double pathLen = (leg.path != null && leg.path.curve != null) ? leg.path.curve.length() : 0.0;
            double legTimeoutSec = Math.max(4.5, Math.min(12.0, pathLen / 12.0 + 3.0));
            FollowStatus result = followLeg(leg, legTimeoutSec, label, rejoin);
            if (result == FollowStatus.STOPPED) {
                return;
            }
            rejoin = (result == FollowStatus.TIMED_OUT);
            if (rejoin && !waitAtStop(TIMEOUT_BRAKE_MS, label + " 超时稳停")) {
                return;
            }
            if (leg.waitAfterMs > 0 && !waitAtStop(leg.waitAfterMs, label + " 后等待")) {
                return;
            }
        }
        recordAutoPose();
        stageStatus = timedOutLegs == 0
                ? String.format(Locale.US, "%s 路线 %d 段完成", opModeName, totalLegs)
                : String.format(Locale.US, "%s 路线结束（超时接续 %d 段）", opModeName, timedOutLegs);
    }

    private boolean canContinue() {
        return opModeIsActive()
                && !isStopRequested()
                && (Maths.time() - matchStartTime) < RobotConfig.AUTO_TIME_LIMIT_SEC;
    }

    private FollowStatus followLeg(Leg leg, double timeoutSec, String label, boolean rejoin) {
        stageStatus = label;
        Pose finalTarget = leg.endPose;
        double legStart = Maths.time();
        double stalledSince = Double.NaN;
        double invalidSince = Double.NaN;

        try {
            pedroLocalizer.update();
            Pose measured = follower.pose();
            if (rejoin && measured != null && measured.distance(finalTarget) <= RobotConfig.AUTO_POS_TOL_IN) {
                follower.hold(finalTarget);
            } else {
                Path path = rejoin ? leg.fromMeasuredPose(measured) : leg.path;
                if (path == null) {
                    follower.hold(finalTarget);
                } else {
                    follower.follow(path);
                }
            }

            while (canContinue()) {
                double now = controlLoop.beginFrame();
                double dt = Maths.clip(now - lastLoopTime, 1e-4, 0.25);
                lastLoopTime = now;
                battery.update(now);

                if (now - legStart >= timeoutSec) {
                    timedOutLegs++;
                    RobotLog.ww(TAG, "%s %s timed out after %.2f s", opModeName, label, timeoutSec);
                    return FollowStatus.TIMED_OUT;
                }

                follower.update();
                recordAutoPose();

                if (!pedroLocalizer.isPositionFresh()) {
                    pedroDrive.stop(true);
                    stalledSince = Double.NaN;
                    if (!Double.isFinite(invalidSince)) invalidSince = now;
                    if (now - invalidSince >= POSE_INVALID_PAUSE_SEC) {
                        timedOutLegs++;
                        RobotLog.ww(TAG, "%s %s localization paused > %.2f s, advancing safely",
                                opModeName, label, POSE_INVALID_PAUSE_SEC);
                        return FollowStatus.TIMED_OUT;
                    }
                    continue;
                }
                invalidSince = Double.NaN;

                // PedroPathing 3.0.2 currentCurve() throws NPE once Mode.HOLD sets currentSegment() to null; query currentSegment() safely.
                PathSegment activeSeg = follower.currentSegment();
                Curve activeCurve = activeSeg != null ? activeSeg.curve : null;
                double tParam = Maths.clip(follower.parametricCompletion(), 0.0, 1.0);
                double rem = activeCurve != null ? activeCurve.remainingDistance(tParam) : 0.0;

                Pose curPose = follower.pose();
                Velocity curVel = follower.velocity();
                if (curPose == null || curVel == null) continue;
                double dist = curPose.distance(finalTarget);
                double headErr = Math.abs(Maths.wrap(finalTarget.heading() - curPose.heading()));
                double speed = curVel.toVector2D().magnitude();
                double yawDegS = Math.toDegrees(Math.abs(curVel.omega));

                boolean nearEnd = follower.holding() || rem <= RobotConfig.AUTO_POS_TOL_IN;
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
                        RobotLog.ww(TAG, "%s %s stalled after %.2f s (dist=%.1f in, hdg=%.1f deg)",
                                opModeName, label, RobotConfig.AUTO_STALL_SECONDS, dist, Math.toDegrees(headErr));
                        return FollowStatus.TIMED_OUT;
                    }
                } else {
                    stalledSince = Double.NaN;
                }

                if (now >= nextTelemetryTime) {
                    nextTelemetryTime = now + 0.12;
                    telemetry.addData("当前路径", "%s (%.0fHz)", label, 1.0 / dt);
                    telemetry.addData("终点偏差", "%.1f in / %.1f° | 速 %.1f in/s | 轮 %.2f",
                            dist, Math.toDegrees(headErr), speed, drive.getLastPeakWheelPower());
                    telemetry.addData("Auto时间", "%.2f / %.1f s", now - matchStartTime, RobotConfig.AUTO_TIME_LIMIT_SEC);
                    telemetry.update();
                }
            }
            return FollowStatus.STOPPED;
        } finally {
            follower.stop();
            pedroDrive.stop(true);
            recordAutoPose();
        }
    }

    private boolean waitAtStop(long millis, String label) {
        if (millis <= 0) return canContinue();
        stageStatus = label;
        drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        drive.stop();
        double totalSec = millis / 1000.0;
        double until = Maths.time() + totalSec;
        while (canContinue() && Maths.time() < until) {
            double now = controlLoop.beginFrame();
            lastLoopTime = now;
            battery.update(now);
            pedroLocalizer.update();
            drive.stop();
            recordAutoPose();
            if (now >= nextTelemetryTime) {
                nextTelemetryTime = now + 0.12;
                telemetry.addData("等待中", "%s (剩余 %.2f / %.2f s)",
                        label, Math.max(0.0, until - now), totalSec);
                telemetry.addData("V2定位", "右 %.1f / 前 %.1f in | %+.1f°",
                        localizer.getRightIn(), localizer.getForwardIn(), Math.toDegrees(localizer.getHeadingRad()));
                telemetry.update();
            }
        }
        return canContinue();
    }

    /** Zero-I/O in-memory pose handoff update cloned from hangzhou1 BioBuzzPedroAuto. */
    private void recordAutoPose() {
        if (localizer != null && localizer.hasPositionAnchor()) {
            RobotStateStorage.recordAutoPose(
                    localizer.getForwardIn(),
                    localizer.getLeftIn(),
                    localizer.getHeadingRad());
            AutoTeleOpHandoff.publishFromLocalizer(localizer, alliance, opModeName, null);
        }
    }
}
