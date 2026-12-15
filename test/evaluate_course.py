"""Evaluate recorded navigator reports against the default static scene, offline only."""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]


def outlines():
    for model in ET.parse(ROOT / "worlds/obstacle_course.world").findall(".//include"):
        uri = model.findtext("uri").split("/")[-1]
        if not uri.startswith("uoa_cube_soft_"):
            continue
        d = ROOT / "models" / uri
        sdf = ET.parse(d / "model.sdf")
        mesh = sdf.find(".//collision/geometry/mesh")
        vertices = np.fromfile(d / mesh.findtext("uri"), dtype="3f4,(3,3)f4,u2", offset=84)[
            "f1"
        ].reshape(-1, 3)
        points = vertices * np.fromstring(mesh.findtext("scale"), sep=" ")
        for pose in (sdf.findtext(".//link/pose"), model.findtext("pose")):
            v = np.fromstring(pose, sep=" ")
            points = Rotation.from_euler("xyz", v[3:]).apply(points) + v[:3]
        yield model.findtext("name"), points[ConvexHull(points[:, :2]).vertices, :2]


def distances(xy, polygon):
    edges = np.roll(polygon, -1, axis=0) - polygon
    offset = xy[:, None, :] - polygon
    t = np.clip((edges * offset).sum(axis=-1) / (edges * edges).sum(axis=-1), 0, 1)
    d = np.linalg.norm(offset - edges * t[:, :, None], axis=-1).min(axis=1)
    d[np.all(np.cross(edges, offset) >= 0, axis=1)] = 0
    return d


def evaluate(rows):
    first = next((i for i, r in enumerate(rows) if r["mode"] == "TRACK"), None)
    last = next((i for i, r in enumerate(rows) if r["mode"] == "ARRIVED"), None)
    if first is None or last is None:
        raise ValueError("Recording must include both TRACK and ARRIVED")
    segment = rows[first : last + 1]
    if not segment or any(r["goal"] != rows[last]["goal"] for r in segment):
        raise ValueError("Expected a single mission")
    xyz = np.array([r["position"] for r in segment])
    xy = xyz[:, :2]
    gap, name = min((distances(xy, p).min(), n) for n, p in outlines())
    goal = segment[-1].get("target", [-57, -28])
    errors = np.abs(xyz[:, 2] - segment[-1].get("depth", -76))
    print(
        "Duration %.2f s, length %.2f m, final error %.3f m, max depth error %.3f m, RMS %.3f m, closest center distance %.3f m (%s)"
        % (
            segment[-1]["time"] - segment[0]["time"],
            np.linalg.norm(np.diff(xy, axis=0), axis=1).sum(),
            np.linalg.norm(xy[-1] - goal),
            errors.max(),
            np.sqrt(np.mean(errors**2)),
            gap,
            name,
        )
    )
    # Include startup scans when comparing planners with different initialization.
    start = next(i for i, r in enumerate(rows) if r["mode"] in ("SCAN", "TRACK", "TURN"))
    mission = rows[start : last + 1]
    scan_time = sum(
        b["time"] - a["time"] for a, b in zip(mission, mission[1:]) if a["mode"] == "SCAN"
    )
    tracked = [r.get("decision") or {} for r in mission if r["mode"] == "TRACK"]
    multiple = sum(len(d.get("branches", [])) > 1 for d in tracked)
    secondary = sum((d.get("selected") or 0) > 0 for d in tracked)
    print(
        "Including initial scan %.2f s, scanning %.2f s, "
        "TRACK reports %d, multiple branches %d, secondary selected %d"
        % (mission[-1]["time"] - mission[0]["time"], scan_time, len(tracked), multiple, secondary)
    )
    return segment


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "record", type=argparse.FileType("r"), help="one /navigator/report JSON object per line"
    )
    args = parser.parse_args()
    evaluate([json.loads(line) for line in args.record])
