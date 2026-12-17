package org.firstinspires.ftc.teamcode.pedroclass;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.Curve;
import com.pedropathing.paths.curves.Line;
import com.pedropathing.paths.curves.bezier.BezierCurve;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.paths.interpolator.PiecewiseInterpolator;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.Iterator;
import java.util.List;
import java.util.Map;

import static com.pedropathing.api.Paths.path;

// Reads a Pedro Visualizer project (.pp.json or .pp). The rules copy Pedro-Pathing/Visualizer commit
// 4115cae: src/io/project.ts, src/utils/normalize.ts and src/lib/codegen. Apache License 2.0.
public class PathFile {
    public static class Item {
        public final Path path;
        public final double waitMs;

        Item(Path path, double waitMs) {
            this.path = path;
            this.waitMs = waitMs;
        }
    }

    private static class Node {
        String label;
        Pose start;
        Pose end;
        Path path;
        double waitMs;
    }

    public Pose start;
    public Pose end;
    public final List<Item> items = new ArrayList<>();
    public final List<String> notes = new ArrayList<>();

    private final String file;
    private final Map<String, Node> nodeOfSegment = new HashMap<>();
    private double startDegrees;
    private double x;
    private double y;
    private int segments;

    private PathFile(String file) {
        this.file = file;
    }

    public static PathFile parse(String file, String text) {
        PathFile project = new PathFile(file);
        try {
            project.read(new JSONObject(text.replace("﻿", "")));
        } catch (JSONException e) {
            throw new IllegalArgumentException(file + " is damaged or is not a Visualizer file. Save it again. ("
                    + e.getMessage() + ")");
        }
        return project;
    }

    private IllegalArgumentException unusable(String reason) {
        return new IllegalArgumentException(file + ": " + reason);
    }

    private void note(String text) {
        notes.add(file + ": " + text);
    }

    private void allow(JSONObject object, String where, String... known) {
        for (Iterator<String> keys = object.keys(); keys.hasNext(); ) {
            String key = keys.next();
            if (!Arrays.asList(known).contains(key)) note("\"" + key + "\" in " + where + " is not supported and was ignored.");
        }
    }

    private void read(JSONObject root) throws JSONException {
        JSONObject startPoint = root.optJSONObject("startPoint");
        JSONArray lines = root.optJSONArray("lines");
        if (startPoint == null || lines == null) throw unusable("it has no start point or paths.");
        if (lines.length() == 0) throw unusable("it has no paths. Draw one first.");
        allow(root, "the project", "startPoint", "lines", "sequence", "shapes", "fieldPoints", "points", "dots", "robot",
                "settings", "activePaths", "version", "timestamp");

        x = number(startPoint, "x");
        y = number(startPoint, "y");
        Pose corner = new Pose(x, y, 0);
        startDegrees = startPoint.opt("headingDeg") instanceof Number ? number(startPoint, "headingDeg")
                : startAngle(legacyHeading(startPoint, startPoint.optString("heading")));

        List<Node> nodes = new ArrayList<>();
        for (int i = 0; i < lines.length(); i++) {
            JSONObject line = lines.getJSONObject(i);
            Node node = new Node();
            node.label = line.optString("name").isEmpty() ? "path " + (i + 1) : "\"" + line.optString("name") + "\"";
            node.start = new Pose(x, y, 0);
            node.path = build(line, node, false, true);
            node.end = new Pose(x, y, 0);
            nodes.add(node);
        }
        start = new Pose(corner.x(), corner.y(), Math.toRadians(startDegrees));
        order(root.optJSONArray("sequence"), nodes);
    }

    private void order(JSONArray sequence, List<Node> nodes) throws JSONException {
        List<Object> steps = new ArrayList<>();
        Node previous = null;
        for (int i = 0; sequence != null && i < sequence.length(); i++) {
            JSONObject step = sequence.getJSONObject(i);
            String kind = step.optString("kind");
            if (kind.equals("wait")) {
                steps.add(Math.max(0, number(step, "durationMs")));
                previous = null;
            } else if (kind.equals("path")) {
                Node node = nodeOfSegment.get(step.optString("lineId"));
                if (node == null) note("the sequence names a path that is not in the file. It was skipped.");
                else if (node != previous) steps.add(node);
                if (node != null) previous = node;
            } else {
                throw unusable("the sequence uses \"" + kind + "\", which is not supported. Remove it in the Visualizer.");
            }
        }
        if (steps.isEmpty()) steps.addAll(nodes);

        Pose at = start;
        for (Object step : steps) {
            if (step instanceof Double) {
                items.add(new Item(null, (Double) step));
                continue;
            }
            Node node = (Node) step;
            if (node.start.distance(at) > 1) {
                throw unusable(node.label + " does not begin where the path before it ends. Fix the order in the Visualizer.");
            }
            items.add(new Item(node.path, 0));
            if (node.waitMs > 0) items.add(new Item(null, node.waitMs));
            at = node.end;
        }
        end = at;
    }

    private Path build(JSONObject line, Node node, boolean overridden, boolean last) throws JSONException {
        if (wait(line, "waitBefore") > 0) note("the old \"wait before\" on " + node.label + " is not supported and was ignored.");
        double waitAfter = wait(line, "waitAfter");
        if (last) node.waitMs += waitAfter;
        else if (waitAfter > 0) note("a wait in the middle of the group " + node.label + " is not supported and was ignored.");

        JSONArray children = line.optJSONArray("segments");
        if (children == null) return segment(line, node, overridden);

        allow(line, node.label, "kind", "id", "name", "color", "locked", "segments", "heading", "waitBefore", "waitAfter",
                "waitBeforeMs", "waitAfterMs", "waitBeforeName", "waitAfterName");
        if (children.length() == 0) throw unusable("the group " + node.label + " is empty. Delete it or add a path to it.");
        JSONObject heading = line.optJSONObject("heading");
        Path[] paths = new Path[children.length()];
        for (int i = 0; i < paths.length; i++) {
            paths[i] = build(children.getJSONObject(i), node, overridden || heading != null, last && i == paths.length - 1);
        }
        Path group = path(paths);
        return heading == null || overridden ? group : turn(group, heading, group.curve, node);
    }

    private static double wait(JSONObject line, String key) {
        JSONObject old = line.optJSONObject(key);
        return line.has(key + "Ms") ? line.optDouble(key + "Ms", 0) : old == null ? 0 : old.optDouble("durationMs", 0);
    }

    private Path segment(JSONObject line, Node node, boolean overridden) throws JSONException {
        String kind = line.optString("kind", "atomic");
        if (!kind.equals("atomic")) throw unusable(node.label + " is a \"" + kind + "\", which is not supported.");
        allow(line, node.label, "kind", "id", "name", "color", "locked", "endPoint", "controlPoints", "throughPoints", "heading",
                "waitBefore", "waitAfter", "waitBeforeMs", "waitAfterMs", "waitBeforeName", "waitAfterName");
        JSONObject endPoint = line.optJSONObject("endPoint");
        if (endPoint == null) throw unusable(node.label + " has no end point.");
        segments++;
        if (line.has("id")) nodeOfSegment.put(line.getString("id"), node);

        Vector2D from = Vector2D.cartesian(x, y);
        Vector2D to = point(endPoint);
        x = to.x();
        y = to.y();
        List<Vector2D> through = points(line.optJSONArray("throughPoints"));
        List<Vector2D> all = new ArrayList<>();
        all.add(from);
        all.addAll(through.isEmpty() ? points(line.optJSONArray("controlPoints")) : through);
        all.add(to);
        Curve curve;
        if (all.size() == 2) {
            if (from.distance(to) < 0.01) throw unusable(node.label + " starts and ends at the same point.");
            curve = new Line(from, to);
        } else if (through.isEmpty()) {
            curve = new BezierCurve(all);
        } else {
            Pose[] poses = new Pose[all.size()];
            for (int i = 0; i < poses.length; i++) poses[i] = new Pose(all.get(i).x(), all.get(i).y(), 0);
            curve = BezierCurve.through(poses);
        }
        if (overridden) return path(curve);

        JSONObject heading = line.optJSONObject("heading");
        if (heading == null) heading = legacyHeading(endPoint, line.optString("heading", endPoint.optString("heading")));
        if (segments == 1 && heading.optString("type").equals("linear")) startDegrees = heading.optDouble("startDeg", 0);
        return turn(path(curve), heading, curve, node);
    }

    private static JSONObject legacyHeading(JSONObject point, String type) throws JSONException {
        JSONObject heading = new JSONObject();
        heading.put("type", type.isEmpty() ? "tangential" : type);
        for (String key : new String[]{"startDeg", "endDeg", "degrees", "reverse", "piecewiseHeading"}) {
            if (point.has(key)) heading.put(key, point.get(key));
        }
        return heading;
    }

    private static double startAngle(JSONObject heading) {
        String type = heading.optString("type");
        return type.equals("constant") ? heading.optDouble("degrees", 0) : type.equals("linear") ? heading.optDouble("startDeg", 0) : 0;
    }

    private static double radians(JSONObject values, String key) {
        return Math.toRadians(values.optDouble(key, 0));
    }

    private Path turn(Path path, JSONObject heading, Curve curve, Node node) throws JSONException {
        allow(heading, "the heading of " + node.label, "type", "startDeg", "endDeg", "degrees", "reverse", "piecewiseHeading");
        switch (heading.optString("type")) {
            case "constant":
                return path.constant(radians(heading, "degrees"));
            case "linear":
                return path.linear(radians(heading, "startDeg"), radians(heading, "endDeg"));
            case "tangential":
                return heading.optBoolean("reverse") ? path.reverseTangent() : path.tangent();
            case "piecewise":
                return path.heading(piecewise(heading, curve, node));
            default:
                throw unusable(node.label + " uses the heading \"" + heading.optString("type") + "\", which is not supported.");
        }
    }

    private Interpolator piecewise(JSONObject heading, Curve curve, Node node) throws JSONException {
        JSONObject outer = heading.optJSONObject("piecewiseHeading");
        JSONArray array = outer == null ? null : outer.optJSONArray("segments");
        if (array == null || array.length() == 0) throw unusable(node.label + " has a piecewise heading with no parts.");
        List<JSONObject> parts = new ArrayList<>();
        for (int i = 0; i < array.length(); i++) parts.add(array.getJSONObject(i));
        parts.sort((a, b) -> Double.compare(a.optDouble("startProgress", 0), b.optDouble("startProgress", 0)));

        PiecewiseInterpolator result = Interpolator.piecewise();
        Interpolator previous = null;
        double reached = 0;
        for (int i = 0; i < parts.size(); i++) {
            double until = Math.min(Math.max(parts.get(i).optDouble("endProgress", 1), 0), 1);
            if (until <= reached) {
                note("part " + (i + 1) + " of the heading of " + node.label + " has no length and was skipped.");
                continue;
            }
            if (i == parts.size() - 1) until = 1;
            previous = interpolator(parts, i, curve, node);
            result = result.until(until, previous);
            reached = until;
        }
        if (previous == null) throw unusable(node.label + " has a piecewise heading with no usable parts.");
        return reached < 1 ? result.until(1, previous) : result;
    }

    private Interpolator interpolator(List<JSONObject> parts, int i, Curve curve, Node node) throws JSONException {
        JSONObject part = parts.get(i);
        JSONObject values = part.has("parameters") ? part.getJSONObject("parameters") : new JSONObject();
        Double linked = part.optBoolean("continueFromPrevious") && i > 0 ? endAngle(parts, i - 1, curve) : null;
        String type = part.optString("interpolationType", "linear");
        Interpolator result;
        switch (type) {
            case "constant":
                return Interpolator.constant(linked != null ? linked : radians(values, "degrees"));
            case "linear":
                result = Interpolator.linear(linked != null ? linked : radians(values, "startDeg"), radians(values, "endDeg"));
                break;
            case "tangential":
                result = Interpolator.tangent;
                break;
            case "facing-point":
                if (!values.has("point")) throw unusable(node.label + " faces a point that is missing.");
                result = Interpolator.facingPoint(point(values.getJSONObject("point")));
                break;
            default:
                throw unusable(node.label + " uses the heading \"" + type + "\", which is not supported.");
        }
        return part.optBoolean("reversed") ? result.reverse() : result;
    }

    private Double endAngle(List<JSONObject> parts, int i, Curve curve) throws JSONException {
        JSONObject part = parts.get(i);
        JSONObject values = part.has("parameters") ? part.getJSONObject("parameters") : new JSONObject();
        String type = part.optString("interpolationType", "linear");
        if (type.equals("linear")) return radians(values, "endDeg");
        if (type.equals("constant")) {
            if (part.optBoolean("continueFromPrevious") && i > 0) return endAngle(parts, i - 1, curve);
            return radians(values, "degrees");
        }
        double t = curve.parameter(part.optDouble("endProgress", 1));
        Vector2D direction = type.equals("tangential") ? curve.tangent(t) : point(values.getJSONObject("point")).minus(curve.get(t));
        return direction.theta() + (part.optBoolean("reversed") ? Math.PI : 0);
    }

    private List<Vector2D> points(JSONArray array) throws JSONException {
        List<Vector2D> points = new ArrayList<>();
        for (int i = 0; array != null && i < array.length(); i++) points.add(point(array.getJSONObject(i)));
        return points;
    }

    private Vector2D point(JSONObject point) throws JSONException {
        return Vector2D.cartesian(number(point, "x"), number(point, "y"));
    }

    private double number(JSONObject object, String key) throws JSONException {
        double value = object.getDouble(key);
        if (Double.isNaN(value) || Double.isInfinite(value)) throw unusable(key + " is not a number.");
        return value;
    }
}
