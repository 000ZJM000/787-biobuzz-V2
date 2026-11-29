package org.firstinspires.ftc.teamcode.v2.auto;

import android.content.res.AssetManager;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.Curve;
import com.pedropathing.paths.curves.Line;
import com.pedropathing.paths.curves.bezier.BezierCurve;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.v2.core.Maths;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Loads and parses compile-time packaged PP route JSON files strictly from APK assets
 * (`assets/pp/*.pp.json`, synced at build time by Gradle `syncExperimentalPpRoute`).
 * Normalizes wrapped degrees and supports continuous CompoundPath chaining.
 */
public final class PedroRouteLoader {
    public static final String ASSET_ROUTE_DIR = "pp/";
    public static final String ASSET_ROUTE_PATH = "pp/Experimental.pp.json";

    public enum HeadingMode {
        LINEAR,
        CONSTANT,
        TANGENTIAL,
        REVERSE_TANGENTIAL
    }

    private PedroRouteLoader() {}

    public static final class Leg {
        public final Path path;
        public final String name;
        public final long waitBeforeMs, waitAfterMs;
        public final double startHeadingRad, endHeadingRad;
        public final HeadingMode headingMode;
        public final Pose endPose;

        Leg(Path path, String name, long waitBeforeMs, long waitAfterMs,
            double startHeadingRad, double endHeadingRad, HeadingMode headingMode) {
            this.path = path;
            this.name = name;
            this.waitBeforeMs = waitBeforeMs;
            this.waitAfterMs = waitAfterMs;
            this.startHeadingRad = Maths.wrap(startHeadingRad);
            this.endHeadingRad = Maths.wrap(endHeadingRad);
            this.headingMode = headingMode != null ? headingMode : HeadingMode.LINEAR;
            this.endPose = path.endPose();
        }

        /**
         * Rebuilds this leg starting from measuredStart while keeping all intermediate Bezier controls,
         * endpoint, and heading mode fixed. Returns null if the leg would be degenerate zero-length near endPose.
         */
        public Path fromMeasuredPose(Pose measuredStart) {
            if (measuredStart == null || !Maths.finite(measuredStart.x(), measuredStart.y(), measuredStart.heading())) {
                return path;
            }
            if (measuredStart.distance(endPose) < 0.15) {
                return null;
            }
            Curve curve;
            if (path.curve instanceof BezierCurve) {
                List<Vector2D> pts = new ArrayList<>(((BezierCurve) path.curve).getControlPoints());
                if (pts.size() >= 2) {
                    pts.set(0, measuredStart.toVector2D());
                    curve = new BezierCurve(pts);
                } else {
                    curve = new Line(measuredStart, endPose);
                }
            } else {
                curve = new Line(measuredStart, endPose);
            }
            if (curve.length() < 0.15) {
                return null;
            }
            AtomicPath atomic = new AtomicPath(curve);
            switch (headingMode) {
                case CONSTANT:
                    return atomic.constant(endHeadingRad);
                case TANGENTIAL:
                    return atomic.tangent();
                case REVERSE_TANGENTIAL:
                    return atomic.reverseTangent();
                case LINEAR:
                default:
                    return linearHeading(atomic, measuredStart.heading(), endHeadingRad);
            }
        }
    }

    public static final class Route {
        public final Pose start;
        public final List<Leg> legs;
        public final String source;

        Route(Pose start, List<Leg> legs, String source) {
            this.start = start;
            this.legs = Collections.unmodifiableList(legs);
            this.source = source != null ? source : "unknown";
        }
    }

    public static final class LoadResult {
        public final Route route;
        public final String error;

        LoadResult(Route route, String error) {
            this.route = route;
            this.error = error != null ? error : "";
        }

        public boolean ok() {
            return route != null && route.legs != null && !route.legs.isEmpty();
        }
    }

    /** Loads Experimental.pp.json exclusively from compile-time synced APK asset (`pp/Experimental.pp.json`). Never throws. */
    public static LoadResult loadExperimental(AssetManager assets) {
        return loadAsset(assets, "Experimental.pp.json");
    }

    /** Loads any compile-time synced PP route JSON under `assets/pp/`. Never throws. */
    public static LoadResult loadAsset(AssetManager assets, String fileName) {
        if (assets == null) {
            return new LoadResult(null, "AssetManager 不可用");
        }
        if (fileName == null || fileName.trim().isEmpty()) {
            return new LoadResult(null, "路线文件名为空");
        }
        String trimmed = fileName.trim();
        String assetPath = trimmed.startsWith(ASSET_ROUTE_DIR) ? trimmed : (ASSET_ROUTE_DIR + trimmed);
        String displayName = trimmed.startsWith(ASSET_ROUTE_DIR)
                ? trimmed.substring(ASSET_ROUTE_DIR.length())
                : trimmed;
        try {
            JSONObject assetJson = readAssetJson(assets, assetPath);
            return new LoadResult(parse(assetJson, "BuildPP:" + displayName), "");
        } catch (IOException io) {
            return new LoadResult(null, "缺少编译打包路径 " + assetPath + ": " + io.getMessage());
        } catch (JSONException jsonEx) {
            return new LoadResult(null, "路径 JSON 解析失败 (" + assetPath + "): " + jsonEx.getMessage());
        } catch (RuntimeException ex) {
            return new LoadResult(null, "路径加载异常 (" + assetPath + "): " + ex.getMessage());
        }
    }

    private static JSONObject readAssetJson(AssetManager assets, String assetPath) throws IOException, JSONException {
        StringBuilder sb = new StringBuilder();
        try (BufferedReader reader = new BufferedReader(
                new InputStreamReader(assets.open(assetPath), StandardCharsets.UTF_8))) {
            String line;
            while ((line = reader.readLine()) != null) {
                sb.append(line);
            }
        }
        return new JSONObject(sb.toString());
    }

    /** Parses a PedroPathing Visualizer 2.0.0 JSON object. */
    public static Route parse(JSONObject project, String sourceLabel) throws JSONException {
        if (project == null) throw new JSONException("路线 JSON 为空");
        Pose startXY = point(project.getJSONObject("startPoint"));
        JSONArray lines = project.getJSONArray("lines");
        JSONArray sequence = project.getJSONArray("sequence");

        Map<String, JSONObject> byId = new HashMap<>();
        for (int i = 0; i < lines.length(); i++) {
            JSONObject line = lines.getJSONObject(i);
            byId.put(line.getString("id"), line);
        }

        List<Leg> legs = new ArrayList<>();
        Pose from = startXY;
        for (int i = 0; i < sequence.length(); i++) {
            JSONObject entry = sequence.getJSONObject(i);
            String kind = entry.optString("kind", "");
            JSONObject line = byId.get(entry.optString("lineId", ""));
            if (!"path".equals(kind) || line == null || !"atomic".equals(line.optString("kind", ""))) {
                throw new JSONException("不支持的路径段：" + (i + 1));
            }
            long waitBeforeMs = Math.max(0L, line.optLong("waitBeforeMs", 0L));
            long waitAfterMs = Math.max(0L, line.optLong("waitAfterMs", 0L));
            Pose end = point(line.getJSONObject("endPoint"));
            String rawName = line.optString("name", "").trim();
            String legName = rawName.isEmpty() ? ("Path " + (i + 1)) : rawName;
            Leg leg = buildLeg(from, end, line, legName, waitBeforeMs, waitAfterMs);
            legs.add(leg);
            from = end;
        }
        if (legs.isEmpty()) throw new JSONException("路径为空");
        return new Route(startXY.withHeading(legs.get(0).startHeadingRad), legs, sourceLabel);
    }

    private static Leg buildLeg(Pose start, Pose end, JSONObject line,
                                String name, long waitBeforeMs, long waitAfterMs) throws JSONException {
        JSONArray controls = line.getJSONArray("controlPoints");
        Path basePath;
        if (controls.length() == 0) {
            basePath = new AtomicPath(new Line(start, end));
        } else {
            Pose[] points = new Pose[controls.length() + 2];
            points[0] = start;
            for (int i = 0; i < controls.length(); i++) {
                points[i + 1] = point(controls.getJSONObject(i));
            }
            points[points.length - 1] = end;
            basePath = new AtomicPath(new BezierCurve(points));
        }

        JSONObject heading = line.getJSONObject("heading");
        String type = heading.getString("type");
        double startRad;
        double endRad;
        Path headedPath;
        HeadingMode headingMode;
        switch (type) {
            case "linear":
                startRad = wrapDegreesToRad(heading.getDouble("startDeg"));
                endRad = wrapDegreesToRad(heading.getDouble("endDeg"));
                headedPath = linearHeading(basePath, startRad, endRad);
                headingMode = HeadingMode.LINEAR;
                break;
            case "constant":
                startRad = endRad = wrapDegreesToRad(heading.getDouble("degrees"));
                headedPath = basePath.constant(startRad);
                headingMode = HeadingMode.CONSTANT;
                break;
            case "tangential":
                boolean rev = heading.optBoolean("reverse", false);
                headedPath = rev ? basePath.reverseTangent() : basePath.tangent();
                startRad = Maths.wrap(headedPath.heading(0.0));
                endRad = Maths.wrap(headedPath.heading(1.0));
                headingMode = rev ? HeadingMode.REVERSE_TANGENTIAL : HeadingMode.TANGENTIAL;
                break;
            default:
                throw new JSONException("不支持的航向模式：" + type);
        }
        return new Leg(headedPath, name, waitBeforeMs, waitAfterMs, startRad, endRad, headingMode);
    }

    private static Pose point(JSONObject obj) throws JSONException {
        double x = obj.getDouble("x");
        double y = obj.getDouble("y");
        if (!Maths.finite(x, y)) throw new JSONException("非有限坐标点");
        return new Pose(x, y);
    }

    public static double wrapDegreesToRad(double degrees) {
        if (!Double.isFinite(degrees)) return 0.0;
        return Maths.wrap(Math.toRadians(degrees));
    }

    private static Path linearHeading(Path path, final double startRad, final double endRad) {
        return path.heading(Interpolator.linear(Maths.wrap(startRad), Maths.wrap(endRad)));
    }

    /**
     * Combines two consecutive legs into a continuous CompoundPath so Foresight transitions
     * without stopping between them (Path 2 -> Path 3).
     */
    public static Path chainContinuous(Pose measuredStart, Leg first, Leg second) {
        if (first == null) return second != null ? second.path : null;
        if (second == null) return measuredStart != null ? first.fromMeasuredPose(measuredStart) : first.path;
        Path p1 = measuredStart != null ? first.fromMeasuredPose(measuredStart) : first.path;
        if (p1 == null) {
            Path p2 = first.endPose != null ? second.fromMeasuredPose(measuredStart) : second.path;
            return p2 != null ? p2 : second.path;
        }
        return Paths.path(p1, second.path);
    }
}
