package org.firstinspires.ftc.teamcode.v2.config;

import android.content.Context;
import android.content.res.AssetManager;
import android.os.Environment;
import android.system.ErrnoException;
import android.system.Os;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.v2.core.Maths;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * SD card JSON persistence store under /sdcard/FIRST/biobuzz787/ for backup, download, and live updates.
 * Falls back to internal app storage and bundled APK assets if SD storage is unavailable.
 * Never throws uncaught exceptions.
 */
public final class CalibrationStore {
    private static final String TAG = "BioBuzzV2Store";
    public static final String MASTER_FILE = "calibration.json";
    public static final String BACKUP_FILE = "calibration_backup.json";
    public static final String SHOT_RECORDS_FILE = "shot_records.json";
    public static final String HANDOFF_FILE = "handoff_state.json";
    private static final String ASSET_PREFIX = "biobuzz787/";
    private static final int SCHEMA_VERSION = 3;
    private static final Object LOCK = new Object();

    private final File directory;
    private final AssetManager assets;
    private JSONObject root;
    private String lastIoError = "";

    public static final class ChassisPidData {
        public final double kP, kI, kD, kS, maxTurn, nominalVolts, steadyErrorDeg;
        public final String source;

        public ChassisPidData(double kP, double kI, double kD, double kS,
                              double maxTurn, double nominalVolts, double steadyErrorDeg, String source) {
            this.kP = Maths.clip(kP, 0.0, 10.0);
            this.kI = Maths.clip(kI, 0.0, 5.0);
            this.kD = Maths.clip(kD, 0.0, 3.0);
            this.kS = Maths.clip(kS, 0.0, 0.35);
            this.maxTurn = Maths.clip(maxTurn, 0.1, 1.0);
            this.nominalVolts = Maths.clip(nominalVolts, 9.0, 14.0);
            this.steadyErrorDeg = Maths.clip(steadyErrorDeg, 0.2, 20.0);
            this.source = source != null ? source : "default";
        }
    }

    public static final class FlywheelCalibrationData {
        public final double defaultRpm, kP, kI, kD, kF;
        public final double calRpmRed, calRpmBlue;
        public final double calSmallPitchRed, calSmallPitchBlue;
        public final double calBigPitchRed, calBigPitchBlue;
        public final boolean voltageModelCalibrated;
        public final double refRpm, kSVolts, kVVolts, kQVolts, rmsVoltsErr;
        public final boolean pid12vCalibrated;
        public final double pid12vKp, pid12vKi, pid12vKd;

        public FlywheelCalibrationData(
                double defaultRpm, double kP, double kI, double kD, double kF,
                double calRpmRed, double calRpmBlue,
                double calSmallPitchRed, double calSmallPitchBlue,
                double calBigPitchRed, double calBigPitchBlue) {
            this(defaultRpm, kP, kI, kD, kF,
                    calRpmRed, calRpmBlue, calSmallPitchRed, calSmallPitchBlue, calBigPitchRed, calBigPitchBlue,
                    false, 5200.0, 0.45, 10.5, 0.0, 0.0,
                    false, 2.0, 1.2, 0.01);
        }

        public FlywheelCalibrationData(
                double defaultRpm, double kP, double kI, double kD, double kF,
                double calRpmRed, double calRpmBlue,
                double calSmallPitchRed, double calSmallPitchBlue,
                double calBigPitchRed, double calBigPitchBlue,
                boolean voltageModelCalibrated, double refRpm, double kSVolts, double kVVolts, double kQVolts, double rmsVoltsErr,
                boolean pid12vCalibrated, double pid12vKp, double pid12vKi, double pid12vKd) {
            this.defaultRpm = Maths.clip(defaultRpm, 0.0, 6000.0);
            this.kP = Maths.clip(kP, 0.0, 0.05);
            this.kI = Maths.clip(kI, 0.0, 0.05);
            this.kD = Maths.clip(kD, 0.0, 0.05);
            this.kF = Maths.clip(kF, 0.0, 0.01);
            this.calRpmRed = Maths.clip(calRpmRed, 0.0, 6000.0);
            this.calRpmBlue = Maths.clip(calRpmBlue, 0.0, 6000.0);
            this.calSmallPitchRed = Maths.clip(calSmallPitchRed, 0.0, 1.0);
            this.calSmallPitchBlue = Maths.clip(calSmallPitchBlue, 0.0, 1.0);
            this.calBigPitchRed = Maths.clip(calBigPitchRed, 0.0, 1.0);
            this.calBigPitchBlue = Maths.clip(calBigPitchBlue, 0.0, 1.0);
            this.voltageModelCalibrated = voltageModelCalibrated;
            this.refRpm = Maths.clip(refRpm, 1000.0, 8000.0);
            this.kSVolts = Maths.clip(kSVolts, 0.0, 5.0);
            this.kVVolts = Maths.clip(kVVolts, 0.1, 16.0);
            this.kQVolts = Maths.clip(kQVolts, 0.0, 8.0);
            this.rmsVoltsErr = Maths.clip(rmsVoltsErr, 0.0, 5.0);
            this.pid12vCalibrated = pid12vCalibrated;
            this.pid12vKp = Maths.clip(pid12vKp, 0.0, 8.0);
            this.pid12vKi = Maths.clip(pid12vKi, 0.0, 8.0);
            this.pid12vKd = Maths.clip(pid12vKd, 0.0, 0.5);
        }
    }

    public static final class GridPointRecord {
        public final boolean rightHalf;
        public final int col, row;
        public final double mecanumRightIn, mecanumForwardIn;
        public final double chassisHeadingDeg, shotBearingDeg;
        public final double launchRightIn, launchForwardIn;
        public final double targetRpm, smallPitch, bigPitch, batteryVolts;
        public final boolean unreachable;
        public final String updatedAt;

        public GridPointRecord(
                boolean rightHalf, int col, int row,
                double mecanumRightIn, double mecanumForwardIn,
                double chassisHeadingDeg, double shotBearingDeg,
                double launchRightIn, double launchForwardIn,
                double targetRpm, double smallPitch, double bigPitch,
                double batteryVolts, boolean unreachable, String updatedAt) {
            this.rightHalf = rightHalf;
            this.col = col;
            this.row = row;
            this.mecanumRightIn = mecanumRightIn;
            this.mecanumForwardIn = mecanumForwardIn;
            this.chassisHeadingDeg = chassisHeadingDeg;
            this.shotBearingDeg = shotBearingDeg;
            this.launchRightIn = launchRightIn;
            this.launchForwardIn = launchForwardIn;
            this.targetRpm = targetRpm;
            this.smallPitch = smallPitch;
            this.bigPitch = bigPitch;
            this.batteryVolts = batteryVolts;
            this.unreachable = unreachable;
            this.updatedAt = updatedAt != null ? updatedAt : "";
        }

        public String cellId() {
            int fieldCol = (rightHalf ? 3 : 0) + col + 1;
            return String.format(Locale.US, "R%dC%d", row + 1, fieldCol);
        }
    }

    public CalibrationStore(Context context) {
        assets = context != null ? context.getAssets() : null;
        File dir = resolveDirectory(context);
        this.directory = dir;
        synchronized (LOCK) {
            JSONObject local = readLocalJson(MASTER_FILE);
            if (isValidRoot(local)) {
                int prevVersion = local.optInt("schemaVersion", 1);
                root = ensureSchemaFields(local);
                if (prevVersion < SCHEMA_VERSION && directory != null) {
                    writeJson(MASTER_FILE, root);
                }
            } else {
                JSONObject bundled = readBundledAssetJson(MASTER_FILE);
                if (isValidRoot(bundled)) {
                    root = ensureSchemaFields(bundled);
                } else {
                    root = buildDefaultRoot();
                }
                if (directory != null && !new File(directory, MASTER_FILE).exists()) {
                    writeJson(MASTER_FILE, root);
                }
            }
        }
    }

    private static File resolveDirectory(Context context) {
        try {
            File sdRoot = Environment.getExternalStorageDirectory();
            if (sdRoot != null) {
                File shared = new File(sdRoot, "FIRST/biobuzz787");
                if ((shared.isDirectory() || shared.mkdirs()) && shared.canWrite()) {
                    return shared;
                }
            }
        } catch (RuntimeException ignored) {
            // Fall through to app-private directory.
        }
        if (context != null) {
            try {
                File fallback = new File(context.getFilesDir(), "biobuzz787");
                if (fallback.isDirectory() || fallback.mkdirs()) {
                    return fallback;
                }
            } catch (RuntimeException ignored) {
                // Keep null if filesystem completely unavailable.
            }
        }
        return null;
    }

    public String directoryPath() {
        return directory != null ? directory.getAbsolutePath() : "内存模式(SD不可写)";
    }

    public String lastIoError() {
        return lastIoError;
    }

    public boolean hasLocalMasterFile() {
        return directory != null && new File(directory, MASTER_FILE).isFile();
    }

    public boolean hasBackupFile() {
        return directory != null && new File(directory, BACKUP_FILE).isFile();
    }

    public boolean hasShotRecordsFile() {
        return directory != null && new File(directory, SHOT_RECORDS_FILE).isFile();
    }

    public void reloadFromDisk() {
        synchronized (LOCK) {
            JSONObject local = readLocalJson(MASTER_FILE);
            if (isValidRoot(local)) {
                root = ensureSchemaFields(local);
            }
        }
    }

    /** Applies geometry, voltage, and goal overrides from calibration.json into RobotConfig safely. */
    public void applyOverridesToRobotConfig() {
        synchronized (LOCK) {
            JSONObject geom = root.optJSONObject("robotGeometry");
            if (geom != null) {
                RobotConfig.TILE_IN = finiteInRange(geom, "tileIn", RobotConfig.TILE_IN, 12.0, 36.0);
                RobotConfig.FIELD_IN = finiteInRange(geom, "fieldIn", RobotConfig.FIELD_IN, 72.0, 200.0);
                RobotConfig.CENTER_FROM_REAR_EDGE_IN = finiteInRange(geom, "centerFromRearEdgeIn", RobotConfig.CENTER_FROM_REAR_EDGE_IN, 2.0, 15.0);
                RobotConfig.CENTER_FROM_LEFT_EDGE_IN = finiteInRange(geom, "centerFromLeftEdgeIn", RobotConfig.CENTER_FROM_LEFT_EDGE_IN, 2.0, 15.0);
                RobotConfig.SMALL_BALL_LAUNCH_FORWARD_MM = finiteInRange(geom, "smallBallLaunchForwardMm", RobotConfig.SMALL_BALL_LAUNCH_FORWARD_MM, -300.0, 300.0);
                RobotConfig.SMALL_BALL_LAUNCH_LEFT_MM = finiteInRange(geom, "smallBallLaunchLeftMm", RobotConfig.SMALL_BALL_LAUNCH_LEFT_MM, -300.0, 300.0);
                RobotConfig.BIG_BALL_LAUNCH_FORWARD_MM = finiteInRange(geom, "bigBallLaunchForwardMm", RobotConfig.BIG_BALL_LAUNCH_FORWARD_MM, -300.0, 300.0);
                RobotConfig.BIG_BALL_LAUNCH_LEFT_MM = finiteInRange(geom, "bigBallLaunchLeftMm", RobotConfig.BIG_BALL_LAUNCH_LEFT_MM, -300.0, 300.0);
                RobotConfig.SHOOTER_BORE_OFFSET_DEG = finiteInRange(geom, "shooterBoreOffsetDeg", RobotConfig.SHOOTER_BORE_OFFSET_DEG, -180.0, 180.0);
                RobotConfig.MECANUM_EFFECTIVE_RADIUS_IN = finiteInRange(geom, "mecanumEffectiveRadiusIn", RobotConfig.MECANUM_EFFECTIVE_RADIUS_IN, 4.0, 24.0);
                RobotConfig.MECANUM_STRAFE_SCALE = finiteInRange(geom, "mecanumStrafeScale", RobotConfig.MECANUM_STRAFE_SCALE, 0.5, 2.0);
                RobotConfig.PINPOINT_X_POD_OFFSET_MM = finiteInRange(geom, "pinpointXPodOffsetMm", RobotConfig.PINPOINT_X_POD_OFFSET_MM, -300.0, 300.0);
                RobotConfig.PINPOINT_Y_POD_OFFSET_MM = finiteInRange(geom, "pinpointYPodOffsetMm", RobotConfig.PINPOINT_Y_POD_OFFSET_MM, -300.0, 300.0);
            }
            JSONObject volt = root.optJSONObject("voltageCompensation");
            if (volt != null) {
                RobotConfig.ENABLE_FLYWHEEL_VOLTAGE_COMP = volt.optBoolean("enableFlywheelVoltageComp", RobotConfig.ENABLE_FLYWHEEL_VOLTAGE_COMP);
                RobotConfig.ENABLE_CHASSIS_VOLTAGE_COMP = volt.optBoolean("enableChassisVoltageComp", RobotConfig.ENABLE_CHASSIS_VOLTAGE_COMP);
                RobotConfig.ENABLE_MANUAL_DRIVE_VOLTAGE_COMP = volt.optBoolean("enableManualDriveVoltageComp", RobotConfig.ENABLE_MANUAL_DRIVE_VOLTAGE_COMP);
            }
            JSONObject goals = root.optJSONObject("goals");
            if (goals != null) {
                RobotConfig.RED_GOAL_FORWARD_IN = finiteInRange(goals, "redGoalForwardIn", RobotConfig.RED_GOAL_FORWARD_IN, 0.0, 144.0);
                RobotConfig.RED_GOAL_RIGHT_IN = finiteInRange(goals, "redGoalRightIn", RobotConfig.RED_GOAL_RIGHT_IN, 0.0, 144.0);
                RobotConfig.BLUE_GOAL_FORWARD_IN = finiteInRange(goals, "blueGoalForwardIn", RobotConfig.BLUE_GOAL_FORWARD_IN, 0.0, 144.0);
                RobotConfig.BLUE_GOAL_RIGHT_IN = finiteInRange(goals, "blueGoalRightIn", RobotConfig.BLUE_GOAL_RIGHT_IN, 0.0, 144.0);
            }
        }
    }

    public ChassisPidData readChassisPid() {
        synchronized (LOCK) {
            JSONObject obj = root.optJSONObject("chassisAimPid");
            if (obj == null) {
                return new ChassisPidData(1.56, 0.0, 0.0965, 0.0, 0.80, 12.0, 2.0, "default");
            }
            return new ChassisPidData(
                    obj.optDouble("kP", 1.56),
                    obj.optDouble("kI", 0.0),
                    obj.optDouble("kD", 0.0965),
                    obj.optDouble("kS", 0.0),
                    obj.optDouble("maxTurn", 0.80),
                    obj.optDouble("nominalVolts", 12.0),
                    obj.optDouble("steadyErrorDeg", 2.0),
                    obj.optString("source", "calibration.json"));
        }
    }

    public boolean saveChassisPid(ChassisPidData pid) {
        if (pid == null) return false;
        synchronized (LOCK) {
            try {
                JSONObject copy = new JSONObject(root.toString());
                JSONObject obj = new JSONObject()
                        .put("kP", pid.kP)
                        .put("kI", pid.kI)
                        .put("kD", pid.kD)
                        .put("kS", pid.kS)
                        .put("maxTurn", pid.maxTurn)
                        .put("nominalVolts", pid.nominalVolts)
                        .put("steadyErrorDeg", pid.steadyErrorDeg)
                        .put("source", pid.source)
                        .put("updatedAt", timestamp());
                copy.put("chassisAimPid", obj);
                copy.put("updatedAt", timestamp());
                return commitMaster(copy);
            } catch (JSONException failure) {
                lastIoError = failure.toString();
                return false;
            }
        }
    }

    public double[] readChassisPidHistory(int stride, int maxRows) {
        return readHistoryArray("chassisPidHistory", stride, maxRows);
    }

    public boolean saveChassisPidHistory(double[] history) {
        return saveHistoryArray("chassisPidHistory", history);
    }

    public double[] readFlywheelPidHistory(int stride, int maxRows) {
        return readHistoryArray("flywheelPidHistory", stride, maxRows);
    }

    public boolean saveFlywheelPidHistory(double[] history) {
        return saveHistoryArray("flywheelPidHistory", history);
    }

    private double[] readHistoryArray(String key, int stride, int maxRows) {
        synchronized (LOCK) {
            JSONArray arr = root.optJSONArray(key);
            if (arr == null || stride <= 0 || maxRows <= 0) return new double[0];
            int len = Math.min(arr.length(), stride * maxRows);
            len -= (len % stride);
            double[] values = new double[len];
            for (int i = 0; i < len; i++) {
                double v = arr.optDouble(i, Double.NaN);
                if (!Double.isFinite(v)) return new double[0];
                values[i] = v;
            }
            return values;
        }
    }

    private boolean saveHistoryArray(String key, double[] history) {
        if (history == null || !Maths.finite(history)) return false;
        synchronized (LOCK) {
            try {
                JSONObject copy = new JSONObject(root.toString());
                JSONArray arr = new JSONArray();
                for (double v : history) arr.put(v);
                copy.put(key, arr);
                copy.put("updatedAt", timestamp());
                return commitMaster(copy);
            } catch (JSONException failure) {
                lastIoError = failure.toString();
                return false;
            }
        }
    }

    public FlywheelCalibrationData readFlywheelCalibration() {
        synchronized (LOCK) {
            JSONObject f = root.optJSONObject("flywheel");
            if (f == null) {
                return new FlywheelCalibrationData(
                        RobotConfig.FLYWHEEL_DEFAULT_RPM, RobotConfig.FLYWHEEL_KP,
                        RobotConfig.FLYWHEEL_KI, RobotConfig.FLYWHEEL_KD, RobotConfig.FLYWHEEL_KF,
                        RobotConfig.FLYWHEEL_DEFAULT_RPM, RobotConfig.FLYWHEEL_DEFAULT_RPM,
                        RobotConfig.DEFAULT_SMALL_PITCH, RobotConfig.DEFAULT_SMALL_PITCH,
                        RobotConfig.DEFAULT_BIG_PITCH, RobotConfig.DEFAULT_BIG_PITCH);
            }
            return new FlywheelCalibrationData(
                    f.optDouble("defaultRpm", RobotConfig.FLYWHEEL_DEFAULT_RPM),
                    f.optDouble("kP", RobotConfig.FLYWHEEL_KP),
                    f.optDouble("kI", RobotConfig.FLYWHEEL_KI),
                    f.optDouble("kD", RobotConfig.FLYWHEEL_KD),
                    f.optDouble("kF", RobotConfig.FLYWHEEL_KF),
                    f.optDouble("calRpmRed", RobotConfig.FLYWHEEL_DEFAULT_RPM),
                    f.optDouble("calRpmBlue", RobotConfig.FLYWHEEL_DEFAULT_RPM),
                    f.optDouble("calSmallPitchRed", RobotConfig.DEFAULT_SMALL_PITCH),
                    f.optDouble("calSmallPitchBlue", RobotConfig.DEFAULT_SMALL_PITCH),
                    f.optDouble("calBigPitchRed", RobotConfig.DEFAULT_BIG_PITCH),
                    f.optDouble("calBigPitchBlue", RobotConfig.DEFAULT_BIG_PITCH),
                    f.optBoolean("voltageModelCalibrated", false),
                    f.optDouble("refRpm", 5200.0),
                    f.optDouble("kSVolts", 0.45),
                    f.optDouble("kVVolts", 10.5),
                    f.optDouble("kQVolts", 0.0),
                    f.optDouble("rmsVoltsErr", 0.0),
                    f.optBoolean("pid12vCalibrated", false),
                    f.optDouble("pid12vKp", 2.0),
                    f.optDouble("pid12vKi", 1.2),
                    f.optDouble("pid12vKd", 0.01));
        }
    }

    public boolean saveFlywheelCalibration(FlywheelCalibrationData fw) {
        if (fw == null) return false;
        synchronized (LOCK) {
            try {
                JSONObject copy = new JSONObject(root.toString());
                JSONObject obj = new JSONObject()
                        .put("defaultRpm", fw.defaultRpm)
                        .put("kP", fw.kP)
                        .put("kI", fw.kI)
                        .put("kD", fw.kD)
                        .put("kF", fw.kF)
                        .put("calRpmRed", fw.calRpmRed)
                        .put("calRpmBlue", fw.calRpmBlue)
                        .put("calSmallPitchRed", fw.calSmallPitchRed)
                        .put("calSmallPitchBlue", fw.calSmallPitchBlue)
                        .put("calBigPitchRed", fw.calBigPitchRed)
                        .put("calBigPitchBlue", fw.calBigPitchBlue)
                        .put("voltageModelCalibrated", fw.voltageModelCalibrated)
                        .put("refRpm", fw.refRpm)
                        .put("kSVolts", fw.kSVolts)
                        .put("kVVolts", fw.kVVolts)
                        .put("kQVolts", fw.kQVolts)
                        .put("rmsVoltsErr", fw.rmsVoltsErr)
                        .put("pid12vCalibrated", fw.pid12vCalibrated)
                        .put("pid12vKp", fw.pid12vKp)
                        .put("pid12vKi", fw.pid12vKi)
                        .put("pid12vKd", fw.pid12vKd);
                copy.put("flywheel", obj);
                copy.put("updatedAt", timestamp());
                return commitMaster(copy);
            } catch (JSONException failure) {
                lastIoError = failure.toString();
                return false;
            }
        }
    }

    public boolean saveFlywheelVoltageModel(double refRpm, double kS, double kV, double kQ, double rmsVoltsErr) {
        if (!Maths.finite(refRpm, kS, kV, kQ, rmsVoltsErr)) return false;
        FlywheelCalibrationData cur = readFlywheelCalibration();
        return saveFlywheelCalibration(new FlywheelCalibrationData(
                cur.defaultRpm, cur.kP, cur.kI, cur.kD, cur.kF,
                cur.calRpmRed, cur.calRpmBlue, cur.calSmallPitchRed, cur.calSmallPitchBlue, cur.calBigPitchRed, cur.calBigPitchBlue,
                true, refRpm, kS, kV, kQ, rmsVoltsErr,
                cur.pid12vCalibrated, cur.pid12vKp, cur.pid12vKi, cur.pid12vKd));
    }

    public boolean saveFlywheel12vPid(double kP, double kI, double kD) {
        if (!Maths.finite(kP, kI, kD)) return false;
        FlywheelCalibrationData cur = readFlywheelCalibration();
        return saveFlywheelCalibration(new FlywheelCalibrationData(
                cur.defaultRpm, cur.kP, cur.kI, cur.kD, cur.kF,
                cur.calRpmRed, cur.calRpmBlue, cur.calSmallPitchRed, cur.calSmallPitchBlue, cur.calBigPitchRed, cur.calBigPitchBlue,
                cur.voltageModelCalibrated, cur.refRpm, cur.kSVolts, cur.kVVolts, cur.kQVolts, cur.rmsVoltsErr,
                true, kP, kI, kD));
    }

    public List<GridPointRecord> readGridPoints(boolean rightHalf) {
        synchronized (LOCK) {
            List<GridPointRecord> list = new ArrayList<>();
            JSONObject grid = root.optJSONObject("gridCalibration");
            if (grid == null) return list;
            JSONArray arr = grid.optJSONArray(rightHalf ? "right" : "left");
            if (arr == null) return list;
            for (int i = 0; i < arr.length(); i++) {
                JSONObject item = arr.optJSONObject(i);
                GridPointRecord rec = parseGridPoint(rightHalf, item);
                if (rec != null) list.add(rec);
            }
            return list;
        }
    }

    public List<GridPointRecord> readAllGridPoints() {
        List<GridPointRecord> all = new ArrayList<>();
        all.addAll(readGridPoints(false));
        all.addAll(readGridPoints(true));
        return all;
    }

    public boolean saveGridPoint(GridPointRecord record) {
        if (record == null || record.col < 0 || record.col >= 3 || record.row < 0 || record.row >= 6) {
            return false;
        }
        synchronized (LOCK) {
            try {
                JSONObject copy = new JSONObject(root.toString());
                JSONObject grid = copy.optJSONObject("gridCalibration");
                if (grid == null) {
                    grid = new JSONObject().put("left", new JSONArray()).put("right", new JSONArray());
                    copy.put("gridCalibration", grid);
                }
                String sideKey = record.rightHalf ? "right" : "left";
                JSONArray existing = grid.optJSONArray(sideKey);
                JSONArray updated = new JSONArray();
                if (existing != null) {
                    for (int i = 0; i < existing.length(); i++) {
                        JSONObject item = existing.optJSONObject(i);
                        if (item == null) continue;
                        if (item.optInt("col", -1) == record.col && item.optInt("row", -1) == record.row) {
                            continue;
                        }
                        updated.put(item);
                    }
                }
                updated.put(encodeGridPoint(record));
                grid.put(sideKey, updated);
                copy.put("updatedAt", timestamp());
                boolean ok = commitMaster(copy);
                if (ok) exportShotRecordsJson();
                return ok;
            } catch (JSONException failure) {
                lastIoError = failure.toString();
                return false;
            }
        }
    }

    public boolean setGridPointUnreachable(boolean rightHalf, int col, int row, boolean unreachable) {
        if (col < 0 || col >= 3 || row < 0 || row >= 6) return false;
        double mecRightIn = ((rightHalf ? 3 : 0) + col + 0.5) * RobotConfig.TILE_IN;
        double mecFwdIn = (row + 0.5) * RobotConfig.TILE_IN;
        double[] launch = RobotConfig.computeSmallBallLaunchPoint(mecFwdIn, -mecRightIn, 0.0);
        GridPointRecord rec = new GridPointRecord(
                rightHalf, col, row, mecRightIn, mecFwdIn,
                0.0, RobotConfig.SHOOTER_BORE_OFFSET_DEG,
                -launch[1], launch[0],
                RobotConfig.FLYWHEEL_DEFAULT_RPM, RobotConfig.DEFAULT_SMALL_PITCH, RobotConfig.DEFAULT_BIG_PITCH,
                12.0, unreachable, timestamp());
        return saveGridPoint(rec);
    }

    public boolean clearGridPoint(boolean rightHalf, int col, int row) {
        synchronized (LOCK) {
            try {
                JSONObject copy = new JSONObject(root.toString());
                JSONObject grid = copy.optJSONObject("gridCalibration");
                if (grid == null) return true;
                String sideKey = rightHalf ? "right" : "left";
                JSONArray existing = grid.optJSONArray(sideKey);
                JSONArray updated = new JSONArray();
                if (existing != null) {
                    for (int i = 0; i < existing.length(); i++) {
                        JSONObject item = existing.optJSONObject(i);
                        if (item == null) continue;
                        if (item.optInt("col", -1) == col && item.optInt("row", -1) == row) continue;
                        updated.put(item);
                    }
                }
                grid.put(sideKey, updated);
                copy.put("updatedAt", timestamp());
                boolean ok = commitMaster(copy);
                if (ok) exportShotRecordsJson();
                return ok;
            } catch (JSONException failure) {
                lastIoError = failure.toString();
                return false;
            }
        }
    }

    public boolean clearAllGridPoints() {
        synchronized (LOCK) {
            try {
                JSONObject copy = new JSONObject(root.toString());
                copy.put("gridCalibration", new JSONObject().put("left", new JSONArray()).put("right", new JSONArray()));
                copy.put("updatedAt", timestamp());
                boolean ok = commitMaster(copy);
                if (ok) exportShotRecordsJson();
                return ok;
            } catch (JSONException failure) {
                lastIoError = failure.toString();
                return false;
            }
        }
    }

    public boolean writeBackupJson() {
        synchronized (LOCK) {
            return writeJson(BACKUP_FILE, root);
        }
    }

    public boolean exportShotRecordsJson() {
        synchronized (LOCK) {
            try {
                JSONObject geometry = new JSONObject()
                        .put("tileIn", RobotConfig.TILE_IN)
                        .put("fieldIn", RobotConfig.FIELD_IN)
                        .put("smallBallLaunchForwardMm", RobotConfig.SMALL_BALL_LAUNCH_FORWARD_MM)
                        .put("smallBallLaunchLeftMm", RobotConfig.SMALL_BALL_LAUNCH_LEFT_MM)
                        .put("shooterBoreOffsetDeg", RobotConfig.SHOOTER_BORE_OFFSET_DEG);
                JSONArray arr = new JSONArray();
                for (GridPointRecord rec : readAllGridPoints()) {
                    arr.put(encodeGridPoint(rec).put("side", rec.rightHalf ? "BLUE_RIGHT" : "RED_LEFT").put("cellId", rec.cellId()));
                }
                JSONObject doc = new JSONObject()
                        .put("schemaVersion", SCHEMA_VERSION)
                        .put("kind", "biobuzz787-shot-records")
                        .put("updatedAt", timestamp())
                        .put("geometry", geometry)
                        .put("points", arr);
                return writeJson(SHOT_RECORDS_FILE, doc);
            } catch (JSONException failure) {
                lastIoError = failure.toString();
                return false;
            }
        }
    }

    public JSONObject readLocalJson(String name) {
        if (directory == null || name == null) return null;
        File source = new File(directory, name);
        if (!source.isFile() || source.length() > 4_000_000L) return null;
        try (FileInputStream stream = new FileInputStream(source)) {
            return parseJsonStream(stream);
        } catch (IOException | JSONException unavailable) {
            lastIoError = unavailable.toString();
            RobotLog.ww(TAG, "readLocalJson(%s): %s", name, unavailable.toString());
            return null;
        }
    }

    public JSONObject readBundledAssetJson(String name) {
        if (assets == null || name == null) return null;
        try (InputStream stream = assets.open(ASSET_PREFIX + name)) {
            return parseJsonStream(stream);
        } catch (IOException | JSONException unavailable) {
            RobotLog.ww(TAG, "readBundledAssetJson(%s): %s", name, unavailable.toString());
            return null;
        }
    }

    public boolean writeJson(String name, JSONObject document) {
        if (directory == null || name == null || document == null) return false;
        synchronized (LOCK) {
            if (!directory.isDirectory() && !directory.mkdirs()) {
                lastIoError = "mkdirs failed";
                return false;
            }
            File temporary = null;
            try {
                temporary = File.createTempFile(name + ".", ".tmp", directory);
                byte[] bytes = document.toString(2).getBytes(StandardCharsets.UTF_8);
                try (FileOutputStream stream = new FileOutputStream(temporary)) {
                    stream.write(bytes);
                    stream.getFD().sync();
                }
                File target = new File(directory, name);
                try {
                    Os.rename(temporary.getPath(), target.getPath());
                } catch (ErrnoException errno) {
                    if (target.exists() && !target.delete()) {
                        lastIoError = "delete target failed: " + errno.getMessage();
                        return false;
                    }
                    if (!temporary.renameTo(target)) {
                        lastIoError = "renameTo failed: " + errno.getMessage();
                        return false;
                    }
                }
                lastIoError = "";
                return true;
            } catch (IOException | JSONException unavailable) {
                lastIoError = unavailable.toString();
                RobotLog.ww(TAG, "writeJson(%s): %s", name, unavailable.toString());
                return false;
            } finally {
                if (temporary != null && temporary.exists()) {
                    temporary.delete();
                }
            }
        }
    }

    private boolean commitMaster(JSONObject nextRoot) {
        if (root != null) {
            writeJson(BACKUP_FILE, root);
        }
        if (!writeJson(MASTER_FILE, nextRoot)) return false;
        root = nextRoot;
        return true;
    }

    private static JSONObject parseJsonStream(InputStream stream) throws IOException, JSONException {
        try (ByteArrayOutputStream output = new ByteArrayOutputStream()) {
            byte[] buffer = new byte[8192];
            int count;
            while ((count = stream.read(buffer)) != -1) {
                if (output.size() + count > 4_000_000) return null;
                output.write(buffer, 0, count);
            }
            return new JSONObject(new String(output.toByteArray(), StandardCharsets.UTF_8));
        }
    }

    private static boolean isValidRoot(JSONObject doc) {
        return doc != null && doc.optInt("schemaVersion", 0) >= 1;
    }

    public static JSONObject ensureSchemaFields(JSONObject doc) {
        try {
            int prevVersion = doc.optInt("schemaVersion", 1);
            JSONObject def = buildDefaultRoot();
            doc.put("schemaVersion", SCHEMA_VERSION);
            if (!doc.has("robotGeometry")) {
                doc.put("robotGeometry", def.getJSONObject("robotGeometry"));
            } else if (prevVersion < 3) {
                JSONObject geom = doc.optJSONObject("robotGeometry");
                if (geom != null && Math.abs(geom.optDouble("pinpointYPodOffsetMm", 0.0) - 160.875) < 1.0) {
                    geom.put("pinpointYPodOffsetMm", -160.875);
                }
            }
            if (!doc.has("voltageCompensation")) doc.put("voltageCompensation", def.getJSONObject("voltageCompensation"));
            if (!doc.has("goals")) doc.put("goals", def.getJSONObject("goals"));
            if (!doc.has("chassisAimPid")) doc.put("chassisAimPid", def.getJSONObject("chassisAimPid"));
            if (!doc.has("chassisPidHistory")) doc.put("chassisPidHistory", new JSONArray());
            if (!doc.has("flywheelPidHistory")) doc.put("flywheelPidHistory", new JSONArray());
            if (!doc.has("flywheel")) doc.put("flywheel", def.getJSONObject("flywheel"));
            if (!doc.has("gridCalibration")) doc.put("gridCalibration", def.getJSONObject("gridCalibration"));
        } catch (JSONException ignored) {
            return buildDefaultRoot();
        }
        return doc;
    }

    private static JSONObject buildDefaultRoot() {
        JSONObject doc = new JSONObject();
        try {
            doc.put("schemaVersion", SCHEMA_VERSION);
            doc.put("updatedAt", timestamp());
            doc.put("robotGeometry", new JSONObject()
                    .put("tileIn", RobotConfig.TILE_IN)
                    .put("fieldIn", RobotConfig.FIELD_IN)
                    .put("centerFromRearEdgeIn", RobotConfig.CENTER_FROM_REAR_EDGE_IN)
                    .put("centerFromLeftEdgeIn", RobotConfig.CENTER_FROM_LEFT_EDGE_IN)
                    .put("smallBallLaunchForwardMm", RobotConfig.SMALL_BALL_LAUNCH_FORWARD_MM)
                    .put("smallBallLaunchLeftMm", RobotConfig.SMALL_BALL_LAUNCH_LEFT_MM)
                    .put("bigBallLaunchForwardMm", RobotConfig.BIG_BALL_LAUNCH_FORWARD_MM)
                    .put("bigBallLaunchLeftMm", RobotConfig.BIG_BALL_LAUNCH_LEFT_MM)
                    .put("shooterBoreOffsetDeg", RobotConfig.SHOOTER_BORE_OFFSET_DEG)
                    .put("mecanumEffectiveRadiusIn", RobotConfig.MECANUM_EFFECTIVE_RADIUS_IN)
                    .put("mecanumStrafeScale", RobotConfig.MECANUM_STRAFE_SCALE)
                    .put("pinpointXPodOffsetMm", RobotConfig.PINPOINT_X_POD_OFFSET_MM)
                    .put("pinpointYPodOffsetMm", RobotConfig.PINPOINT_Y_POD_OFFSET_MM));
            doc.put("voltageCompensation", new JSONObject()
                    .put("nominalVolts", 12.0)
                    .put("enableFlywheelVoltageComp", RobotConfig.ENABLE_FLYWHEEL_VOLTAGE_COMP)
                    .put("enableChassisVoltageComp", RobotConfig.ENABLE_CHASSIS_VOLTAGE_COMP)
                    .put("enableManualDriveVoltageComp", RobotConfig.ENABLE_MANUAL_DRIVE_VOLTAGE_COMP));
            doc.put("goals", new JSONObject()
                    .put("redGoalForwardIn", RobotConfig.RED_GOAL_FORWARD_IN)
                    .put("redGoalRightIn", RobotConfig.RED_GOAL_RIGHT_IN)
                    .put("blueGoalForwardIn", RobotConfig.BLUE_GOAL_FORWARD_IN)
                    .put("blueGoalRightIn", RobotConfig.BLUE_GOAL_RIGHT_IN));
            doc.put("chassisAimPid", new JSONObject()
                    .put("kP", 1.56)
                    .put("kI", 0.0)
                    .put("kD", 0.0965)
                    .put("kS", 0.0)
                    .put("maxTurn", 0.80)
                    .put("nominalVolts", 12.0)
                    .put("steadyErrorDeg", 2.0)
                    .put("source", "default"));
            doc.put("chassisPidHistory", new JSONArray());
            doc.put("flywheelPidHistory", new JSONArray());
            doc.put("flywheel", new JSONObject()
                    .put("defaultRpm", RobotConfig.FLYWHEEL_DEFAULT_RPM)
                    .put("kP", RobotConfig.FLYWHEEL_KP)
                    .put("kI", RobotConfig.FLYWHEEL_KI)
                    .put("kD", RobotConfig.FLYWHEEL_KD)
                    .put("kF", RobotConfig.FLYWHEEL_KF)
                    .put("calRpmRed", RobotConfig.FLYWHEEL_DEFAULT_RPM)
                    .put("calRpmBlue", RobotConfig.FLYWHEEL_DEFAULT_RPM)
                    .put("calSmallPitchRed", RobotConfig.DEFAULT_SMALL_PITCH)
                    .put("calSmallPitchBlue", RobotConfig.DEFAULT_SMALL_PITCH)
                    .put("calBigPitchRed", RobotConfig.DEFAULT_BIG_PITCH)
                    .put("calBigPitchBlue", RobotConfig.DEFAULT_BIG_PITCH)
                    .put("voltageModelCalibrated", false)
                    .put("refRpm", 5200.0)
                    .put("kSVolts", 0.45)
                    .put("kVVolts", 10.5)
                    .put("kQVolts", 0.0)
                    .put("rmsVoltsErr", 0.0)
                    .put("pid12vCalibrated", false)
                    .put("pid12vKp", 2.0)
                    .put("pid12vKi", 1.2)
                    .put("pid12vKd", 0.01));
            doc.put("gridCalibration", new JSONObject().put("left", new JSONArray()).put("right", new JSONArray()));
        } catch (JSONException ignored) {
            // Unreachable for fixed keys.
        }
        return doc;
    }

    private static GridPointRecord parseGridPoint(boolean rightHalf, JSONObject item) {
        if (item == null) return null;
        int col = item.optInt("col", -1);
        int row = item.optInt("row", -1);
        if (col < 0 || col >= 3 || row < 0 || row >= 6) return null;
        double mecR = item.optDouble("mecanumRightIn", Double.NaN);
        double mecF = item.optDouble("mecanumForwardIn", Double.NaN);
        double headingDeg = item.optDouble("chassisHeadingDeg", 0.0);
        double bearingDeg = item.optDouble("shotBearingDeg", 180.0);
        double launchR = item.optDouble("launchRightIn", mecR);
        double launchF = item.optDouble("launchForwardIn", mecF);
        double rpm = item.optDouble("targetRpm", RobotConfig.FLYWHEEL_DEFAULT_RPM);
        double ps = item.optDouble("smallPitch", RobotConfig.DEFAULT_SMALL_PITCH);
        double pb = item.optDouble("bigPitch", RobotConfig.DEFAULT_BIG_PITCH);
        double volts = item.optDouble("batteryVolts", 12.0);
        boolean unreachable = item.optBoolean("unreachable", false);
        String updated = item.optString("updatedAt", "");
        if (!Maths.finite(mecR, mecF, headingDeg, bearingDeg, launchR, launchF, rpm, ps, pb, volts)) {
            return null;
        }
        return new GridPointRecord(rightHalf, col, row, mecR, mecF, headingDeg, bearingDeg,
                launchR, launchF, rpm, ps, pb, volts, unreachable, updated);
    }

    private static JSONObject encodeGridPoint(GridPointRecord rec) throws JSONException {
        return new JSONObject()
                .put("col", rec.col)
                .put("row", rec.row)
                .put("mecanumRightIn", rec.mecanumRightIn)
                .put("mecanumForwardIn", rec.mecanumForwardIn)
                .put("chassisHeadingDeg", rec.chassisHeadingDeg)
                .put("shotBearingDeg", rec.shotBearingDeg)
                .put("launchRightIn", rec.launchRightIn)
                .put("launchForwardIn", rec.launchForwardIn)
                .put("targetRpm", rec.targetRpm)
                .put("smallPitch", rec.smallPitch)
                .put("bigPitch", rec.bigPitch)
                .put("batteryVolts", rec.batteryVolts)
                .put("unreachable", rec.unreachable)
                .put("updatedAt", rec.updatedAt.isEmpty() ? timestamp() : rec.updatedAt);
    }

    private static double finiteInRange(JSONObject obj, String key, double fallback, double lo, double hi) {
        double v = obj.optDouble(key, fallback);
        return (Double.isFinite(v) && v >= lo && v <= hi) ? v : fallback;
    }

    public static String timestamp() {
        return new SimpleDateFormat("yyyy-MM-dd'T'HH:mm:ss", Locale.US).format(new Date());
    }
}
