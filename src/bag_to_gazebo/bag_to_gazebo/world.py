"""Gazebo Fortress export and planar traversability checks.

The visual mesh and physics collision shapes are separate.
Dimensions in layout, track and SDF poses are metres, world Z points up.
"""

import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

import cv2
import numpy as np


# The planar check uses the vertical range of the robot, not ceiling geometry.
CHECK_HEIGHT = 1.35


def _child(parent, tag, text=None, **attrs):
    node = ET.SubElement(parent, tag, attrs)
    node.text = text
    return node


def _numbers(*args):
    return " ".join(f"{n:.12g}" for n in args)


def _validate(layout, xy, name, radius):
    if not re.fullmatch(r"[\w-][\w.-]*", name):
        raise ValueError("Use an alphanumeric scene name without spaces or directory separators")
    if xy.ndim != 2 or not len(xy) or xy.shape[1] < 2 or not np.isfinite(xy).all():
        raise ValueError("Track requires at least one finite pose")
    if not math.isfinite(radius) or radius <= 0:
        raise ValueError("Footprint radius must be positive")
    names = {"observed_surfaces", "floor", "sun"}
    for key in ("columns", "boxes"):
        for row in layout[key]:
            label = row[0]
            if not re.fullmatch(r"[\w.-]+", label) or label in names:
                raise ValueError(f"Invalid or duplicate model name {label!r}")
            names.add(label)
            if key == "columns":
                _, x, y, r, h, *_ = row
                valid = np.isfinite([x, y, r, h]).all() and r > 0 and h > 0
            else:
                _, x, y, u, v, z, h, _ = row
                valid = np.isfinite([x, y, u, v, z, h]).all() and u > x and v > y and h > z
            if not valid:
                raise ValueError(f"Invalid geometry for {label}")
    x, y, u, v = layout["floor"]
    if not np.isfinite(layout["floor"]).all() or x >= u or y >= v:
        raise ValueError("Floor bounds must be finite and ordered")


def _sdf(layout, name):
    root = ET.Element("sdf", version="1.8")
    world = _child(root, "world", name=name)
    scene = _child(world, "scene")
    _child(scene, "grid", "false")
    _child(scene, "ambient", "1 1 1 1")
    _child(scene, "background", "0.21 0.25 0.29 1")
    _child(world, "gravity", "0 0 -9.81")
    physics = _child(world, "physics", name="physics", type="ignored")
    _child(physics, "max_step_size", "0.001")
    _child(physics, "real_time_factor", "1")
    for filename, kind in [
        ("physics", "Physics"), ("user-commands", "UserCommands"),
        ("scene-broadcaster", "SceneBroadcaster"), ("imu", "Imu"), ("sensors", "Sensors")
    ]:
        plugin = _child(world, "plugin", filename=f"ignition-gazebo-{filename}-system",
                        name=f"ignition::gazebo::systems::{kind}")
        if kind == "Sensors":
            _child(plugin, "render_engine", "ogre")
    sun = _child(world, "light", name="sun", type="directional")
    _child(sun, "pose", "0 0 8 0 0 0")
    _child(sun, "cast_shadows", "false")
    _child(sun, "diffuse", "0.035 0.035 0.035 1")
    _child(sun, "specular", "0 0 0 1")
    _child(sun, "direction", "-0.4 0.3 -1")

    def collision(label, x, y, z):
        model = _child(world, "model", name=label)
        _child(model, "static", "true")
        _child(model, "pose", _numbers(x, y, z, 0, 0, 0))
        link = _child(model, "link", name="link")
        return _child(_child(link, "collision", name="collision"), "geometry")

    ground = ["floor", *layout["floor"], -0.1, 0, "base"]
    for label, x, y, u, v, z, top, _ in [ground, *layout["boxes"]]:
        shape = collision(label, (x + u) / 2, (y + v) / 2, (z + top) / 2)
        _child(_child(shape, "box"), "size", _numbers(u - x, v - y, top - z))
    for label, x, y, r, height, *_ in layout["columns"]:
        cylinder = _child(collision(label, x, y, height / 2), "cylinder")
        _child(cylinder, "radius", _numbers(r))
        _child(cylinder, "length", _numbers(height))

    model = _child(world, "model", name="observed_surfaces")
    _child(model, "static", "true")
    body = _child(model, "link", name="envelope")
    visual = _child(body, "visual", name="rgb")
    _child(visual, "cast_shadows", "false")
    mesh = _child(_child(visual, "geometry"), "mesh")
    _child(mesh, "uri", f"model://{name}/scene.obj")
    ET.indent(root)
    return ET.ElementTree(root)


def _gui(pose):
    """Fortress reads a sequence of top-level XML elements, not a single root."""
    root = ET.Element("config")
    _child(root, "dialog", name="quick_start", show_again="false")
    window = _child(root, "window")
    _child(window, "width", "1170")
    _child(window, "height", "710")
    _child(window, "dialog_on_exit", "true")
    for plugin, title in [
        ("MinimalScene", "3D View"),
        ("EntityContextMenuPlugin", "Entity context menu"),
        ("GzSceneManager", "Scene Manager"),
        ("InteractiveViewControl", "Interactive view control"),
        ("CameraTracking", "Camera Tracking"),
        ("MarkerManager", "Marker manager"),
        ("SelectEntities", "Select Entities"),
        ("VisualizationCapabilities", "Visualization Capabilities"),
        ("WorldControl", "World control"),
    ]:
        block = _child(root, "plugin", filename=plugin, name=title)
        gui = _child(block, "ignition-gui")
        _child(gui, "title", title)
        _child(gui, "property", "false", type="bool", key="showTitleBar")
        docked = plugin == "MinimalScene"
        _child(gui, "property", "docked" if docked else "floating", type="string", key="state")
        if docked:
            _child(block, "engine", "ogre")
            _child(block, "scene", "scene")
            _child(block, "ambient_light", "0.4 0.4 0.4")
            _child(block, "background_color", "0.21 0.25 0.29")
            _child(block, "camera_pose", _numbers(*pose))
        else:
            _child(gui, "property", "false", type="bool", key="resizable")
            control = plugin == "WorldControl"
            _child(gui, "property", "121" if control else "5", type="double", key="width")
            _child(gui, "property", "72" if control else "5", type="double", key="height")
            if control:
                anchors = _child(gui, "anchors", target="3D View")
                for edge in ("left", "bottom"):
                    _child(anchors, "line", own=edge, target=edge)
                for flag in ("play_pause", "step", "start_paused", "use_event"):
                    _child(block, flag, "true")
    ET.indent(root)
    return '<?xml version="1.0"?>\n' + "".join(ET.tostring(e, encoding="unicode") for e in root)


def _clearance(xy, bounds, boxes, columns):
    """Minimum centre distances for the start and entire polyline in metres."""
    x, y = xy.T
    l, b, r, t = bounds
    edge = np.minimum.reduce([x - l, r - x, y - b, t - y])
    start, minimum, nearest = edge[0], edge.min(), "floor_edge"
    dx, dy = np.diff(x), np.diff(y)
    lengths2 = dx * dx + dy * dy
    lengths2[lengths2 == 0] = 1

    def point_distance(u, v):
        if len(x) == 1:
            return math.hypot(x[0] - u, y[0] - v)
        a, c = u - x[:-1], v - y[:-1]
        k = np.clip((a * dx + c * dy) / lengths2, 0, 1)
        return np.hypot(a - k * dx, c - k * dy).min()

    for name, u, v, rad, *_ in columns:
        start = min(start, math.hypot(x[0] - u, y[0] - v) - rad)
        d = point_distance(u, v) - rad
        if d < minimum:
            minimum, nearest = d, name
    for name, l, b, r, t, *_ in boxes:
        d = np.hypot(np.maximum(np.maximum(l - x, x - r), 0),
                     np.maximum(np.maximum(b - y, y - t), 0))
        start = min(start, d[0])
        best = d.min()
        if len(x) > 1 and best > 0 and best <= max(0, minimum) + np.hypot(dx, dy).max():
            # Segment vs rectangle separating axes are X, Y and the segment normal.
            a, c = 2 * x[:-1] + dx - l - r, 2 * y[:-1] + dy - b - t
            hits = ((abs(a) <= r - l + abs(dx)) & (abs(c) <= t - b + abs(dy))
                    & (abs(a * dy - c * dx) <= abs(dy) * (r - l) + abs(dx) * (t - b)))
            if hits.any():
                best = 0.
            else:
                # Closest pair includes a vertex from at least one of the two shapes.
                best = min(best, *(point_distance(u, v) for u in (l, r) for v in (b, t)))
        if best < minimum:
            minimum, nearest = best, name
    return float(max(start, 0)), float(max(minimum, 0)), nearest


def _checks(layout, xy, boxes, radius):
    bounds = np.array(layout["floor"], dtype=float).reshape(2, 2)
    extent = bounds[1] - bounds[0]
    columns = layout["columns"]
    start, least, nearest = _clearance(xy, bounds.ravel(), boxes, columns)
    step = max(0.02, extent.max() / 4096)
    size = np.ceil(extent / step).astype(int) + 1
    occ = np.zeros(size[::-1], np.uint8)

    def pixel(point):
        return tuple(np.rint((point - bounds[0]) / step).astype(np.int32))

    cv2.rectangle(occ, (0, 0), tuple(size - 1), 1, 1)
    for _, x, y, u, v, *_ in boxes:
        cv2.rectangle(occ, pixel((x, y)), pixel((u, v)), 1, -1)
    for _, x, y, r, *_ in columns:
        cv2.circle(occ, pixel((x, y)), round(r / step), 1, -1)
    free = np.uint8(cv2.distanceTransform(1 - occ, cv2.DIST_L2, 5) > radius / step)
    connected = False
    if start > radius and np.all((xy >= bounds[0]) & (xy <= bounds[1])):
        ids = np.rint((xy - bounds[0]) / step).astype(int)
        if free[tuple(ids[0, ::-1])]:
            cv2.floodFill(free, None, tuple(ids[0]), 2, flags=4)
            connected = bool((free[ids[:, 1], ids[:, 0]] == 2).all())
    warnings = []
    if start <= radius:
        warnings.append("Starting footprint overlaps an obstacle or floor edge")
    if least <= radius:
        warnings.append(f"Recorded path has insufficient clearance near {nearest}")
    if not connected:
        warnings.append("Not all recorded positions share a traversable region on the inflated grid")
    return dict(collision_count=1 + len(layout["boxes"]) + len(columns),
                boxes=1 + len(layout["boxes"]), cylinders=len(columns), radius_m=float(radius),
                plane_length_m=float(np.linalg.norm(np.diff(xy, axis=0), axis=1).sum()),
                check_height_m=CHECK_HEIGHT, grid_step_m=float(step),
                start_clearance_m=start, min_clearance_m=least, nearest=nearest,
                start_safe=start > radius, track_safe=least > radius,
                connected=connected, warnings=warnings)

def _view(layout, xy):
    """Choose a forward view along the traversed path using eye-height ray tests."""
    lo, hi = np.asarray(layout["floor"], dtype=float).reshape(2, 2)
    cell = max(0.05, (hi - lo).max() / 2048)
    mask = np.zeros(np.ceil((hi - lo)[::-1] / cell).astype(int) + 1, np.uint8)

    def pixel(p):
        return tuple(np.rint((p - lo) / cell).astype(np.int32))

    eye = 1.48
    for _, x, y, u, v, z, height, _ in layout["boxes"]:
        if z <= eye <= height:
            cv2.rectangle(mask, pixel((x, y)), pixel((u, v)), 1, -1)
    for _, x, y, r, h, *_ in layout["columns"]:
        if h >= eye:
            cv2.circle(mask, pixel((x, y)), round(r / cell), 1, -1)
    distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    ray = np.arange(0, 21, max(0.05, cell))
    score, best = -np.inf, None
    for at in np.linspace(0, distance[-1], 64):
        idx = np.searchsorted(distance, at)
        if idx >= len(xy):
            break
        pos = xy[idx]
        aim = xy[min(len(xy) - 1, np.searchsorted(distance, at + 3))] - pos
        if np.linalg.norm(aim) < 0.5 and distance[-1] > 1:
            continue
        yaw = math.atan2(aim[1], aim[0])
        angles = yaw + np.linspace(-0.55, 0.55, 15)
        dirs = np.c_[np.cos(angles), np.sin(angles)]
        uv = np.rint((pos - lo + ray[:, None, None] * dirs) / cell).astype(int)
        inside = ((uv >= 0) & (uv < mask.shape[::-1])).all(axis=2)
        hits = np.zeros_like(inside)
        hits[inside] = mask[uv[:, :, 1][inside], uv[:, :, 0][inside]]
        blocked = hits | ~inside
        depths = np.where(blocked.any(axis=0), ray[blocked.argmax(axis=0)], ray[-1])
        value = np.minimum(depths, 7).mean() + min(depths[7], 13) + 4 * hits.any(axis=0).mean()
        if value > score:
            score, best = value, [float(pos[0]), float(pos[1]), eye, 0, 0.08, yaw]
    if best is None or score < 1:
        return [float(xy[0, 0]), float(xy[0, 1]), eye, 0, 0.08, 0]
    return best


def _plan(layout, xy, boxes, stats, dest):
    """Draw fitted collision footprints at their true scale with a metric grid."""
    lo, hi = np.asarray(layout["floor"], dtype=float).reshape(2, 2)
    lo, hi = np.minimum(lo, xy.min(0)), np.maximum(hi, xy.max(0))
    span = hi - lo
    scale = min(1420 / span[0], 1320 / span[1])
    width, height = np.maximum(np.ceil(span * scale).astype(int), [890, 460])
    page = np.full((height + 244, width + 160, 3), (249, 248, 245), dtype=np.uint8)
    center = np.array([width / 2 + 95, height / 2 + 135])
    middle = (lo + hi) / 2
    ink, path, green = (80, 55, 28), (28, 90, 229), (106, 115, 0)
    thin, grey = (231, 225, 217), (118, 99, 73)

    def px(p):
        return tuple(np.rint(center + (p - middle) * [scale, -scale]).astype(int))

    def text(point, s, size=0.68, color=grey, weight=1, align=0):
        span = cv2.getTextSize(s, cv2.FONT_HERSHEY_SIMPLEX, size, weight)[0][0]
        point = (round(point[0] - align * span), point[1])
        cv2.putText(page, s, point, cv2.FONT_HERSHEY_SIMPLEX, size, color, weight, cv2.LINE_AA)

    text((95, 53), "BAG TO GAZEBO", 1.04, ink, 2)
    text((95, 94), f"{stats['plane_length_m']:.1f} m recorded path", .70)
    for i, (label, color) in enumerate([("Obstacle", ink), ("Track", path), ("Start", green)]):
        x = width - 370 + i * 178
        if label == "Start":
            cv2.circle(page, (x, 74), 8, color, -1, cv2.LINE_AA)
        else:
            cv2.line(page, (x - 14, 74), (x + 14, 74), color, 5, cv2.LINE_AA)
        text((x + 25, 82), label, .72, ink)
    target = 125. / scale
    base = 10. ** math.floor(math.log10(target))
    tick = next(k * base for k in [1, 2, 5, 10] if k * base >= target)
    edge = (width + 95, height + 135)
    cv2.rectangle(page, (95, 135), edge, (255, 255, 255), -1)
    for axis, length in enumerate((width, height)):
        start = middle[axis] - length / (2 * scale)
        end = middle[axis] + length / (2 * scale)
        for k in range(math.ceil(start / tick), math.floor(end / tick) + 1):
            t = k * tick
            if axis == 0:
                x = px((t, 0))[0]
                cv2.line(page, (x, 135), (x, edge[1]), thin, 1)
                text((x, edge[1] + 32), f"{t:g}", .61, align=.5)
            else:
                y = px((0, t))[1]
                cv2.line(page, (95, y), (edge[0], y), thin, 1)
                text((79, y + 7), f"{t:g}", .61, align=1)
    cv2.rectangle(page, (95, 135), edge, thin)
    for _, x, y, u, v, _, top, _ in boxes:
        cv2.rectangle(page, px((x, v)), px((u, y)), ink if top > CHECK_HEIGHT else grey, -1)
    for _, x, y, rad, *_ in layout["columns"]:
        cv2.circle(page, px((x, y)), max(1, round(rad * scale)), ink, -1, cv2.LINE_AA)
    points = np.int32([px(p) for p in xy])
    cv2.polylines(page, [points], False, path, 3, cv2.LINE_AA)
    cv2.circle(page, tuple(points[0]), 11, (255, 255, 255), -1, cv2.LINE_AA)
    cv2.circle(page, tuple(points[0]), 8, green, -1, cv2.LINE_AA)
    text((95, height + 218), "World coordinates (m)    +X right    +Y up", .68)
    text((edge[0], height + 218), f"{stats['collision_count']} collision shapes", align=1)
    ok, png = cv2.imencode(".png", page)
    if not ok:
        raise RuntimeError("Could not encode plan")
    (dest / "plan.png").write_bytes(png.tobytes())


def export(layout, track, dest, name, radius=0.48):
    """Write a portable scene directory and return JSON-serializable diagnostics.

    Set IGN_GAZEBO_RESOURCE_PATH to the parent of the directory named 'name'.
    Connectivity is a raster estimate and does not certify vehicle clearance.
    """
    dest = Path(dest)
    track = np.asarray(track, dtype=float)
    radius = float(radius)
    _validate(layout, track, name, radius)
    for asset in ("scene.obj", "scene.mtl", "texture.png"):
        if not (dest / asset).is_file():
            raise FileNotFoundError(dest / asset)
    xy = track[:, :2]
    boxes = [b for b in layout["boxes"] if b[5] < CHECK_HEIGHT and b[6] > 0]
    stats = _checks(layout, xy, boxes, radius)
    stats["camera_pose"] = _view(layout, xy)
    _sdf(layout, name).write(dest / f"{name}.sdf", encoding="utf-8", xml_declaration=True)
    (dest / f"{name}_gui.config").write_text(_gui(stats["camera_pose"]), encoding="utf-8")
    _plan(layout, xy, boxes, stats, dest)
    return stats
