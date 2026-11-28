package org.firstinspires.ftc.teamcode.v2.calibration;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore;
import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore.ChassisPidData;
import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore.FlywheelCalibrationData;
import org.firstinspires.ftc.teamcode.v2.config.CalibrationStore.GridPointRecord;
import org.firstinspires.ftc.teamcode.v2.config.RobotConfig;
import org.firstinspires.ftc.teamcode.v2.core.BatteryVoltage;
import org.firstinspires.ftc.teamcode.v2.core.ControlLoop;
import org.firstinspires.ftc.teamcode.v2.core.Maths;
import org.firstinspires.ftc.teamcode.v2.localization.HybridLocalizer;
import org.firstinspires.ftc.teamcode.v2.shooting.ChassisAimController;
import org.firstinspires.ftc.teamcode.v2.shooting.ShotModel;
import org.firstinspires.ftc.teamcode.v2.shooting.ShotModel.ShotSolution;
import org.firstinspires.ftc.teamcode.v2.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.v2.subsystems.ShooterMechanism;

import java.util.List;
import java.util.Locale;

/**
 * 3x6 half-field grid shot calibration OpMode — 100% Single-Gamepad (gamepad1 ONLY).
 *
 * Modes:
 *   - 调参试射模式 (Default):
 *       D-pad Up/Down   -> 小俯仰 smallPitch (±0.01, 支持长按连发)
 *       D-pad Left/Right-> 大俯仰 bigPitch   (±0.01, 支持长按连发)
 *       LB / RB         -> 飞轮转速 targetRpm (±25 RPM, 支持长按连发)
 *       Right Stick X   -> 绕麦轮中心旋转 (0.42); Left Stick X -> 微调慢转 (0.18)
 *       R3              -> 自动预瞄 (基于旋转后小球发射点不动点求解)
 *       RT              -> 锁航向 + 12V电压补偿起转 + 试射
 *       A               -> 保存试射点至 SD calibration.json
 *       X               -> 切换进入【选格模式】
 *       Y               -> 将当前车头设为正前 0° 并锚定当前格心
 *       LT              -> 进弹吸球 (Back + LT 反转吐球)
 *       Back (单按)     -> 切换待机热转 / 松手停转
 *       L3              -> 进入/退出 数据查看界面
 *   - 选格模式 (Press X to enter, D-pad moves cell, A/X confirms back to 调参试射):
 *       D-pad           -> 移动 3×6 地垫格子
 *       Y               -> 标记 / 解除该格不可达 (×)
 */
@TeleOp(name = "02 787C 网格打点校准", group = "787C V2")
public final class GridShotCalibrationOpMode extends LinearOpMode {
    private static final String TAG = "BioBuzzV2GridCal";
    private static final int COLUMNS = 3;
    private static final int ROWS = 6;
    private static final double TRIGGER_THRESHOLD = 0.25;
    private static final double SPINUP_TIMEOUT_SEC = 5.5;
    private static final double RPM_TOL_GRID = 100.0;
    private static final double RPM_SETTLE_SEC = 0.12;
    private static final double MANUAL_TURN_SCALE = 0.42;
    private static final double FINE_TURN_SCALE = 0.18;

    private static final double PITCH_STEP = 0.01;
    private static final double RPM_STEP = 25.0;
    private static final double HOLD_DELAY_SEC = 0.35;
    private static final double HOLD_REPEAT_SEC = 0.08;

    private CalibrationStore store;
    private BatteryVoltage battery;
    private DriveSubsystem drive;
    private ShooterMechanism shooter;
    private HybridLocalizer localizer;
    private ChassisAimController aimController;
    private ShotModel shotModel;
    private FlywheelCalibrationData fwCal;

    private boolean rightHalf = false;
    private int col = 0;
    private int row = 0;
    private double targetRpm = RobotConfig.FLYWHEEL_DEFAULT_RPM;
    private double smallPitch = RobotConfig.DEFAULT_SMALL_PITCH;
    private double bigPitch = RobotConfig.DEFAULT_BIG_PITCH;
    private boolean hotSpinIdle = false;
    private boolean gridSelectMode = false;

    private boolean preAiming = false;
    private double preAimTargetHeadingRad = 0.0;
    private double preAimDeadline = 0.0;

    private boolean shooting = false;
    private boolean firedThisPress = false;
    private boolean cancelWaitRelease = false;
    private double lockedHeadingRad = 0.0;
    private double spinupDeadline = 0.0;
    private double rpmReadySince = Double.NaN;
    private double feedSeconds = 0.0;
    private double shotReleaseRpm = Double.NaN;

    private GridPointRecord pendingRecord = null;
    private boolean dataViewMode = false;
    private boolean detailView = false;
    private int dataPage = 0;
    private double confirmClearAllUntil = Double.NEGATIVE_INFINITY;
    private boolean backUsedWithCombo = false;
    private String status = "选格/调参(X切选格) · Dpad上下改小俯仰 · 扣RT试射";

    // Hold-to-repeat state for responsive smallPitch / bigPitch / RPM tuning
    private final RepeatKey repUp = new RepeatKey();
    private final RepeatKey repDown = new RepeatKey();
    private final RepeatKey repLeft = new RepeatKey();
    private final RepeatKey repRight = new RepeatKey();
    private final RepeatKey repLB = new RepeatKey();
    private final RepeatKey repRB = new RepeatKey();

    @Override
    public void runOpMode() throws InterruptedException {
        store = new CalibrationStore(hardwareMap != null ? hardwareMap.appContext : null);
        store.applyOverridesToRobotConfig();
        battery = new BatteryVoltage(hardwareMap);
        drive = new DriveSubsystem(hardwareMap, battery);
        shooter = new ShooterMechanism(hardwareMap, battery);
        localizer = new HybridLocalizer(hardwareMap, battery);
        aimController = new ChassisAimController();
        ChassisPidData pidData = store.readChassisPid();
        aimController.loadFrom(pidData);
        fwCal = store.readFlywheelCalibration();
        shooter.applyFlywheelConfig(fwCal);
        targetRpm = fwCal.defaultRpm;
        smallPitch = fwCal.calSmallPitchRed;
        bigPitch = fwCal.calBigPitchRed;
        shotModel = new ShotModel(store);

        try (ControlLoop loop = new ControlLoop(hardwareMap)) {
            localizer.startFreshImu();
            boolean prevLeft = false, prevRight = false;

            while (opModeInInit()) {
                double now = loop.beginFrame();
                battery.update(now);
                localizer.update();

                boolean left = gamepad1.dpad_left && !gamepad1.start;
                boolean right = gamepad1.dpad_right && !gamepad1.start;
                if (left && !prevLeft) rightHalf = false;
                if (right && !prevRight) rightHalf = true;
                prevLeft = left;
                prevRight = right;

                smallPitch = rightHalf ? fwCal.calSmallPitchBlue : fwCal.calSmallPitchRed;
                bigPitch = rightHalf ? fwCal.calBigPitchBlue : fwCal.calBigPitchRed;
                shooter.setPitches(smallPitch, bigPitch);

                telemetry.addLine("=== 787C 网格打点校准 (单手柄 · 小球发射点解算) ===");
                telemetry.addData("半场选择(左右键)", rightHalf ? "右半场 (4-6列 · 蓝方篮筐)" : "左半场 (1-3列 · 红方篮筐)");
                telemetry.addData("俯仰舵机", "小=%.3f 大=%.3f (%s)", smallPitch, bigPitch, shooter.pitchServoStatus());
                telemetry.addData("飞轮12V校准", shooter.getVoltageModelSummary());
                telemetry.addData("电池电压", battery.measured() ? String.format(Locale.US, "%.2f V", battery.volts()) : "默认12V");
                telemetry.addData("定位状态", "%s | %s", localizer.getStatus(), localizer.getFusionSummary());
                telemetry.addData("SD 文件", "master:%s | backup:%s | records:%s (%d点)",
                        store.hasLocalMasterFile() ? "有" : "无",
                        store.hasBackupFile() ? "有" : "无",
                        store.hasShotRecordsFile() ? "有" : "无",
                        shotModel.totalPoints());
                telemetry.addLine("车头朝场地正前方(0°)放置后按 START");
                telemetry.update();
                sleep(25);
            }
            if (isStopRequested()) return;

            loop.beginFrame();
            localizer.update();
            anchorSelectedCellCenter(0.0);
            loadCellExistingOrPredict();
            shooter.setPitches(smallPitch, bigPitch);

            Gamepad prevG1 = new Gamepad(), currG1 = new Gamepad();
            prevG1.copy(gamepad1);

            double lastTime = Maths.time();
            double nextDisplay = lastTime;

            while (opModeIsActive()) {
                try {
                    double now = loop.beginFrame();
                    double dt = Maths.clip(now - lastTime, 1e-4, 0.25);
                    lastTime = now;

                    currG1.copy(gamepad1);
                    battery.update(now);
                    localizer.update();

                    if (!localizer.isAnchored() && localizer.isReadyForAnchor()) {
                        anchorSelectedCellCenter(0.0);
                    }

                    handleControls(currG1, prevG1, now);
                    updateMotionAndShooting(currG1, now, dt);

                    if (now >= nextDisplay) {
                        nextDisplay = now + 0.12;
                        if (dataViewMode) showDataView();
                        else showCalibrationTelemetry();
                    }

                    Gamepad s1 = prevG1; prevG1 = currG1; currG1 = s1;
                } catch (RuntimeException loopFailure) {
                    RobotLog.ww(TAG, "Grid cal loop recovered: %s", loopFailure.toString());
                    drive.stop();
                    shooter.stopAll();
                    shooting = false;
                    preAiming = false;
                }
            }
        } catch (RuntimeException fatalGuard) {
            RobotLog.ee(TAG, "Grid cal outer exception caught safely: %s", fatalGuard.toString());
        } finally {
            ControlLoop.safeStop("drive", new Runnable() { @Override public void run() { drive.stop(); } });
            ControlLoop.safeStop("shooter", new Runnable() { @Override public void run() { shooter.stopAll(); } });
        }
    }

    private void handleControls(Gamepad curr, Gamepad prev, double now) {
        if (!curr.start && curr.b && !prev.b) {
            if (shooting) {
                finishShot(false, "试射已取消");
                cancelWaitRelease = curr.right_trigger > TRIGGER_THRESHOLD;
                return;
            }
            if (preAiming) {
                preAiming = false;
                drive.stop();
                status = "已取消自动预瞄";
                return;
            }
            if (dataViewMode) {
                dataViewMode = false;
                status = "返回打点校准界面";
                return;
            }
            if (gridSelectMode) {
                gridSelectMode = false;
                status = "返回调参试射模式";
                return;
            }
        }
        if (shooting) return;

        // File & reset shortcuts (START + Y export backup/records, START + Back double-press clear all)
        if (curr.start && curr.y && !(prev.start && prev.y)) {
            boolean ok = store.writeBackupJson() && store.exportShotRecordsJson();
            status = ok ? "已导出备份与 shot_records.json" : "JSON 导出失败";
            return;
        }
        if (curr.start && curr.back && !(prev.start && prev.back)) {
            if (now <= confirmClearAllUntil) {
                confirmClearAllUntil = Double.NEGATIVE_INFINITY;
                if (store.clearAllGridPoints()) {
                    shotModel = new ShotModel(store);
                    pendingRecord = null;
                    status = "已清空全部网格打点数据";
                } else {
                    status = "清空失败";
                }
            } else {
                confirmClearAllUntil = now + 3.0;
                status = "3秒内再按 START+Back 确认清空全部打点数据";
            }
            return;
        }

        if (!curr.start && curr.left_stick_button && !prev.left_stick_button) {
            dataViewMode = !dataViewMode;
            dataPage = 0;
            return;
        }

        if (dataViewMode) {
            handleDataViewControls(curr, prev);
            return;
        }

        if (curr.start) return;

        // Track Back + LT combo vs standalone Back press (toggle hot-spin on Back release)
        if (curr.back && curr.left_trigger > 0.2) {
            backUsedWithCombo = true;
        }
        if (!curr.back && prev.back) {
            if (!backUsedWithCombo) {
                hotSpinIdle = !hotSpinIdle;
                status = hotSpinIdle ? "待机: 持续热转(模拟比赛)" : "待机: 松手停转(安全默认)";
            }
            backUsedWithCombo = false;
        }

        // X toggles between Tune-Shoot Mode and Grid-Select Mode
        if (curr.x && !prev.x) {
            gridSelectMode = !gridSelectMode;
            status = gridSelectMode ? "【选格模式】方向键选格，A/X确认返回调参，Y标不可达"
                    : "【调参试射模式】上下改小俯仰 左右改大俯仰 LB/RB改转速";
            return;
        }

        if (gridSelectMode) {
            int nextCol = col;
            int nextRow = row;
            if (curr.dpad_left && !prev.dpad_left) nextCol = Math.max(0, col - 1);
            if (curr.dpad_right && !prev.dpad_right) nextCol = Math.min(COLUMNS - 1, col + 1);
            if (curr.dpad_down && !prev.dpad_down) nextRow = Math.max(0, row - 1);
            if (curr.dpad_up && !prev.dpad_up) nextRow = Math.min(ROWS - 1, row + 1);
            if (nextCol != col || nextRow != row) {
                col = nextCol;
                row = nextRow;
                pendingRecord = null;
                preAiming = false;
                anchorSelectedCellCenter(localizer.getHeadingRad());
                loadCellExistingOrPredict();
                status = String.format(Locale.US, "已选格 R%dC%d (麦轮中心右%.1f 前%.1f)",
                        row + 1, fieldColumn(), cellRightIn(), cellForwardIn());
            }
            if (curr.a && !prev.a) {
                gridSelectMode = false;
                status = String.format(Locale.US, "锁定格子 R%dC%d，可调俯仰/RPM并扣RT试射", row + 1, fieldColumn());
                return;
            }
            if (curr.y && !prev.y) {
                GridPointRecord cur = findSavedPoint(rightHalf, col, row);
                boolean nextUnreachable = cur == null || !cur.unreachable;
                if (store.setGridPointUnreachable(rightHalf, col, row, nextUnreachable)) {
                    pendingRecord = null;
                    shotModel = new ShotModel(store);
                    status = nextUnreachable ? "已标记该格不可达(×)" : "已解除不可达标记";
                } else {
                    status = "写入失败";
                }
            }
            return;
        }

        // ==================== Tune-Shoot Mode (100% Single Gamepad) ====================
        // Responsive D-pad Up/Down -> smallPitch (+0.01 / -0.01, hold-to-repeat)
        if (repUp.check(curr.dpad_up, now)) {
            smallPitch = Maths.clip(smallPitch + PITCH_STEP, RobotConfig.PITCH_MIN, RobotConfig.PITCH_MAX);
            status = String.format(Locale.US, "小俯仰 -> %.3f", smallPitch);
        }
        if (repDown.check(curr.dpad_down, now)) {
            smallPitch = Maths.clip(smallPitch - PITCH_STEP, RobotConfig.PITCH_MIN, RobotConfig.PITCH_MAX);
            status = String.format(Locale.US, "小俯仰 -> %.3f", smallPitch);
        }
        // D-pad Left/Right -> bigPitch (-0.01 / +0.01, hold-to-repeat)
        if (repLeft.check(curr.dpad_left, now)) {
            bigPitch = Maths.clip(bigPitch - PITCH_STEP, RobotConfig.PITCH_MIN, RobotConfig.PITCH_MAX);
            status = String.format(Locale.US, "大俯仰 -> %.3f", bigPitch);
        }
        if (repRight.check(curr.dpad_right, now)) {
            bigPitch = Maths.clip(bigPitch + PITCH_STEP, RobotConfig.PITCH_MIN, RobotConfig.PITCH_MAX);
            status = String.format(Locale.US, "大俯仰 -> %.3f", bigPitch);
        }
        // LB / RB -> targetRpm (-25 / +25, hold-to-repeat)
        if (repLB.check(curr.left_bumper, now)) {
            targetRpm = Maths.clip(targetRpm - RPM_STEP, 0.0, 6000.0);
            status = String.format(Locale.US, "目标转速 -> %.0f RPM", targetRpm);
        }
        if (repRB.check(curr.right_bumper, now)) {
            targetRpm = Maths.clip(targetRpm + RPM_STEP, 0.0, 6000.0);
            status = String.format(Locale.US, "目标转速 -> %.0f RPM", targetRpm);
        }

        // Y: set current chassis heading as field forward 0° at current tile center
        if (curr.y && !prev.y) {
            anchorSelectedCellCenter(0.0);
            status = "已将当前朝向设为正前 0° 并锚定格心";
        }

        // R3: Automatic pre-aim using rotated small-ball launch point solver
        if (curr.right_stick_button && !prev.right_stick_button) {
            ShotSolution sol = shotModel.solvePreAimForMecanumCenter(
                    cellForwardIn(), -cellRightIn(), rightHalf, fwCal);
            if (sol != null) {
                if (sol.fromModel) {
                    targetRpm = sol.targetRpm;
                    smallPitch = sol.smallPitch;
                    bigPitch = sol.bigPitch;
                }
                startPreAim(sol.targetChassisHeadingRad, now,
                        String.format(Locale.US, "预瞄中 -> 车头%+.1f° (射向%+.1f°)",
                                Math.toDegrees(sol.targetChassisHeadingRad), Math.toDegrees(sol.bearingRad)));
            }
            return;
        }

        // A: Save pending shot record to SD calibration.json & shot_records.json
        if (curr.a && !prev.a) {
            if (pendingRecord == null) {
                status = "请先扣 RT 完成一次试射再按 A 保存";
            } else if (store.saveGridPoint(pendingRecord)) {
                shotModel = new ShotModel(store);
                status = String.format(Locale.US, "已保存 %s 至 SD JSON (发射点 %.1f, %.1f)",
                        pendingRecord.cellId(), pendingRecord.launchRightIn, pendingRecord.launchForwardIn);
                pendingRecord = null;
            } else {
                status = "SD 保存失败: " + store.lastIoError();
            }
            return;
        }

        // RT: Start trial shot
        boolean rtPressed = curr.right_trigger > TRIGGER_THRESHOLD;
        if (!rtPressed) {
            cancelWaitRelease = false;
            return;
        }
        if (!cancelWaitRelease && prev.right_trigger <= TRIGGER_THRESHOLD) {
            beginShot(now);
        }
    }

    private void handleDataViewControls(Gamepad curr, Gamepad prev) {
        if (curr.start) return;
        if (curr.x && !prev.x) {
            detailView = !detailView;
            dataPage = 0;
        }
        if (curr.y && !prev.y) {
            boolean ok = store.exportShotRecordsJson() && store.writeBackupJson();
            status = ok ? "已重新导出 shot_records.json 与备份" : "导出失败";
        }
        List<GridPointRecord> all = store.readAllGridPoints();
        int perPage = detailView ? 3 : 8;
        int pages = Math.max(1, (all.size() + perPage - 1) / perPage);
        if (curr.dpad_left && !prev.dpad_left) dataPage = Math.max(0, dataPage - 1);
        if (curr.dpad_right && !prev.dpad_right) dataPage = Math.min(pages - 1, dataPage + 1);
    }

    private void startPreAim(double targetHeadingRad, double now, String message) {
        preAimTargetHeadingRad = Maths.wrap(targetHeadingRad);
        preAimDeadline = now + 2.8;
        preAiming = true;
        aimController.reset();
        pendingRecord = null;
        status = message;
    }

    private void beginShot(double now) {
        GridPointRecord existing = findSavedPoint(rightHalf, col, row);
        if (existing != null && existing.unreachable) {
            status = "当前格标记为不可达，按 X 进选格模式按 Y 解除";
            cancelWaitRelease = true;
            return;
        }
        if (targetRpm <= 0.0) {
            status = "目标 RPM 为 0，请按 RB 提高转速";
            cancelWaitRelease = true;
            return;
        }
        preAiming = false;
        lockedHeadingRad = localizer.getHeadingRad();
        aimController.reset();
        shooting = true;
        firedThisPress = false;
        rpmReadySince = Double.NaN;
        feedSeconds = 0.0;
        shotReleaseRpm = Double.NaN;
        spinupDeadline = now + SPINUP_TIMEOUT_SEC;
        pendingRecord = null;
        status = "锁向稳姿并起转飞轮中...";
    }

    private void updateMotionAndShooting(Gamepad curr, double now, double dt) {
        // Always apply live smallPitch & bigPitch every frame
        shooter.setPitches(smallPitch, bigPitch);

        if (shooting) {
            boolean triggerHeld = !dataViewMode && !curr.start && curr.right_trigger > TRIGGER_THRESHOLD;
            if (!triggerHeld) {
                finishShot(firedThisPress, firedThisPress ? null : "松开 RT 取消试射");
                return;
            }

            double turnCcw = localizer.isHeadingUsable()
                    ? aimController.updateTurn(lockedHeadingRad, localizer.getHeadingRad(),
                            localizer.getYawRateRadPerSec(), dt, battery)
                    : 0.0;
            drive.driveRobot(0.0, 0.0, turnCcw, 0.55, RobotConfig.ENABLE_CHASSIS_VOLTAGE_COMP);

            shooter.updateFlywheel(targetRpm, dt);
            double rpmErr = Math.abs(targetRpm - shooter.getFilteredRpm());
            boolean atRpm = rpmErr <= RPM_TOL_GRID;
            if (atRpm) {
                if (!Double.isFinite(rpmReadySince)) rpmReadySince = now;
            } else {
                rpmReadySince = Double.NaN;
            }
            boolean rpmSettled = Double.isFinite(rpmReadySince) && (now - rpmReadySince) >= RPM_SETTLE_SEC;
            boolean headingReady = !localizer.isHeadingUsable() || aimController.isAimReadyToFire();

            if (!firedThisPress) {
                if (rpmSettled && headingReady) {
                    firedThisPress = true;
                    shotReleaseRpm = shooter.getFilteredRpm();
                    pendingRecord = buildCurrentPointRecord(false);
                } else if (now >= spinupDeadline) {
                    finishShot(false, "起转或稳姿超时，请重试");
                    cancelWaitRelease = true;
                    return;
                }
            }

            if (firedThisPress) {
                feedSeconds += dt;
                shooter.setGatesOpen(true);
                shooter.setIntakeTransfer(RobotConfig.INTAKE_POWER, RobotConfig.TRANSFER_POWER);
            } else {
                shooter.setGatesOpen(false);
                shooter.setIntakeTransfer(0.0, 0.0);
            }
            return;
        }

        // Not shooting: pre-aim or manual rotation around mecanum center
        if (preAiming) {
            if (now >= preAimDeadline || !localizer.isHeadingUsable()) {
                preAiming = false;
                drive.stop();
                status = "预瞄结束(可用摇杆微调)";
            } else {
                double turnCcw = aimController.updateTurn(
                        preAimTargetHeadingRad, localizer.getHeadingRad(),
                        localizer.getYawRateRadPerSec(), dt, battery);
                drive.driveRobot(0.0, 0.0, turnCcw, 0.65, RobotConfig.ENABLE_CHASSIS_VOLTAGE_COMP);
                if (aimController.isTightAimReady() && aimController.isChassisStable()) {
                    preAiming = false;
                    drive.stop();
                    status = "预瞄到位，按住 RT 试射";
                }
            }
        } else {
            double coarseCcw = -Maths.deadzone(curr.right_stick_x, RobotConfig.STICK_DEADZONE);
            double fineCcw = -Maths.deadzone(curr.left_stick_x, RobotConfig.STICK_DEADZONE);
            double manualTurn = MANUAL_TURN_SCALE * coarseCcw + FINE_TURN_SCALE * fineCcw;
            if (Math.abs(manualTurn) > 0.0) {
                drive.driveRobot(0.0, 0.0, Maths.clip(manualTurn, -0.6, 0.6), 0.6, false);
            } else {
                drive.stop();
            }
        }

        shooter.updateFlywheel(hotSpinIdle ? targetRpm : 0.0, dt);
        shooter.setGatesOpen(false);

        // Single-gamepad ball loading / unjamming: LT = load, Back+LT = reverse
        boolean ltActive = !curr.start && curr.left_trigger > 0.2;
        if (ltActive) {
            double dir = curr.back ? -RobotConfig.GP2_REVERSE_POWER : 1.0;
            shooter.setIntakeTransfer(dir, dir);
        } else {
            shooter.setIntakeTransfer(0.0, 0.0);
        }
    }

    private void finishShot(boolean keepPending, String msg) {
        shooting = false;
        firedThisPress = false;
        drive.stop();
        shooter.setGatesOpen(false);
        shooter.setIntakeTransfer(0.0, 0.0);
        if (!hotSpinIdle) shooter.updateFlywheel(0.0, 0.02);
        if (keepPending && pendingRecord != null) {
            status = String.format(Locale.US, "供弹 %.2fs (放行%.0f RPM), 命中按 A 保存!", feedSeconds, shotReleaseRpm);
        } else {
            pendingRecord = null;
            status = msg != null ? msg : "试射结束";
        }
    }

    private GridPointRecord buildCurrentPointRecord(boolean unreachable) {
        double mecRightIn = cellRightIn();
        double mecFwdIn = cellForwardIn();
        double headingRad = localizer.getHeadingRad();
        double bearingRad = RobotConfig.shotBearingFromHeading(headingRad);
        double[] launch = RobotConfig.computeSmallBallLaunchPoint(mecFwdIn, -mecRightIn, headingRad);
        double launchFwdIn = launch[0];
        double launchRightIn = -launch[1];
        return new GridPointRecord(
                rightHalf, col, row,
                mecRightIn, mecFwdIn,
                Math.toDegrees(headingRad), Math.toDegrees(bearingRad),
                launchRightIn, launchFwdIn,
                targetRpm, smallPitch, bigPitch,
                battery.volts(), unreachable, CalibrationStore.timestamp());
    }

    private void loadCellExistingOrPredict() {
        GridPointRecord saved = findSavedPoint(rightHalf, col, row);
        if (saved != null && !saved.unreachable) {
            targetRpm = saved.targetRpm;
            smallPitch = saved.smallPitch;
            bigPitch = saved.bigPitch;
            return;
        }
        ShotSolution pred = shotModel.solvePreAimForMecanumCenter(
                cellForwardIn(), -cellRightIn(), rightHalf, fwCal);
        if (pred != null && pred.fromModel) {
            targetRpm = pred.targetRpm;
            smallPitch = pred.smallPitch;
            bigPitch = pred.bigPitch;
        }
    }

    private void anchorSelectedCellCenter(double headingRad) {
        localizer.anchor(cellForwardIn(), cellRightIn(), headingRad);
    }

    private int fieldColumn() {
        return (rightHalf ? 3 : 0) + col + 1;
    }

    private double cellRightIn() {
        return ((rightHalf ? 3 : 0) + col + 0.5) * RobotConfig.TILE_IN;
    }

    private double cellForwardIn() {
        return (row + 0.5) * RobotConfig.TILE_IN;
    }

    private GridPointRecord findSavedPoint(boolean half, int c, int r) {
        for (GridPointRecord rec : store.readGridPoints(half)) {
            if (rec.col == c && rec.row == r) return rec;
        }
        return null;
    }

    private void showCalibrationTelemetry() {
        double mecR = cellRightIn();
        double mecF = cellForwardIn();
        double hdgRad = localizer.getHeadingRad();
        double bearingRad = RobotConfig.shotBearingFromHeading(hdgRad);
        double[] launch = RobotConfig.computeSmallBallLaunchPoint(mecF, -mecR, hdgRad);
        double launchR = -launch[1];
        double launchF = launch[0];

        telemetry.addData("模式", gridSelectMode ? "★ 选格模式 ★ (X/A切回调参)" : "★ 调参试射模式 ★ (X切选格)");
        telemetry.addData("当前格", "第%d行 第%d列 (%s) | 麦轮中心(右%.1f, 前%.1f in)",
                row + 1, fieldColumn(), rightHalf ? "右蓝" : "左红", mecR, mecF);
        telemetry.addData("旋转后小球发射点", "右%.2f 前%.2f in (偏移 d右%+.2f, d前%+.2f)",
                launchR, launchF, launchR - mecR, launchF - mecF);
        telemetry.addData("车头 / 射球方向", "%+.1f° / %+.1f° | %s",
                Math.toDegrees(hdgRad), Math.toDegrees(bearingRad), localizer.getFusionSummary());
        telemetry.addData("飞轮 / 电压", "%.0f / %.0f RPM | FF %.2fV 输出 %.2fV | 电池 %.2fV (%s)",
                shooter.getFilteredRpm(), targetRpm, shooter.getFeedforwardVolts(),
                shooter.getDeliveredVolts(), battery.volts(), hotSpinIdle ? "热转" : "停转");
        telemetry.addData("飞轮12V标定", shooter.getVoltageModelSummary());
        telemetry.addData("俯仰舵机", "小=%.3f 大=%.3f (%s)", smallPitch, bigPitch, shooter.pitchServoStatus());
        telemetry.addData("状态", status);

        GridPointRecord saved = findSavedPoint(rightHalf, col, row);
        if (saved != null) {
            telemetry.addData("本格已存", saved.unreachable ? "不可达(×)"
                    : String.format(Locale.US, "射向%+.1f° | %.0f RPM | 小%.3f 大%.3f",
                    saved.shotBearingDeg, saved.targetRpm, saved.smallPitch, saved.bigPitch));
        }

        for (int r = ROWS - 1; r >= 0; r--) {
            StringBuilder line = new StringBuilder();
            for (int c = 0; c < COLUMNS; c++) {
                GridPointRecord rec = findSavedPoint(rightHalf, c, r);
                String mark = (rec == null) ? "·" : (rec.unreachable ? "×" : "✓");
                line.append(c == col && r == row ? "[" + mark + "]" : " " + mark + " ");
            }
            telemetry.addData(String.format(Locale.US, "行%d(%.0fin)", r + 1, (r + 0.5) * RobotConfig.TILE_IN), line.toString());
        }
        if (gridSelectMode) {
            telemetry.addLine("选格: 方向键移动格子 | A/X确认进调参 | Y标/解不可达 | L3看数据");
        } else {
            telemetry.addLine("调参: 上下小俯仰(±0.01) 左右大俯仰 LB/RB±25RPM 摇杆转 R3预瞄 RT射 A存 Y归0° LT吸(Back+LT退) Back热转 X选格");
        }
        telemetry.update();
    }

    private void showDataView() {
        List<GridPointRecord> all = store.readAllGridPoints();
        int perPage = detailView ? 3 : 8;
        int pages = Math.max(1, (all.size() + perPage - 1) / perPage);
        dataPage = Math.min(dataPage, pages - 1);
        telemetry.addData("已记录格点", "%d 点 | 第 %d/%d 页 (%s)",
                all.size(), dataPage + 1, pages, detailView ? "详情" : "紧凑");
        int start = dataPage * perPage;
        for (int i = start; i < Math.min(all.size(), start + perPage); i++) {
            GridPointRecord rec = all.get(i);
            if (detailView) {
                telemetry.addLine(String.format(Locale.US, "%s [%s] 麦轮(%.1f,%.1f) 发射点(%.1f,%.1f) 射向%+.1f° %.0fRPM 小%.3f 大%.3f",
                        rec.cellId(), rec.unreachable ? "不可达" : "已存",
                        rec.mecanumRightIn, rec.mecanumForwardIn,
                        rec.launchRightIn, rec.launchForwardIn,
                        rec.shotBearingDeg, rec.targetRpm, rec.smallPitch, rec.bigPitch));
            } else {
                telemetry.addLine(String.format(Locale.US, "%s: %s %.0fRPM 射%+.1f° 小%.3f",
                        rec.cellId(), rec.unreachable ? "×" : "✓",
                        rec.targetRpm, rec.shotBearingDeg, rec.smallPitch));
            }
        }
        telemetry.addData("SD 路径", store.directoryPath());
        telemetry.addData("状态", status);
        telemetry.addLine("左右翻页 | X 紧凑/详情 | Y 导出JSON+备份 | L3/B 返回");
        telemetry.update();
    }

    private static final class RepeatKey {
        private boolean wasDown = false;
        private double nextFire = 0.0;

        boolean check(boolean down, double now) {
            if (!down) {
                wasDown = false;
                return false;
            }
            if (!wasDown) {
                wasDown = true;
                nextFire = now + HOLD_DELAY_SEC;
                return true;
            }
            if (now >= nextFire) {
                nextFire = now + HOLD_REPEAT_SEC;
                return true;
            }
            return false;
        }
    }
}
