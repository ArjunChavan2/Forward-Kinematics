"""Retarget one arm of a dual-arm choreography onto the RX200 (needs src/ for the check; otherwise stdlib).

    python3 tools/retarget_one_arm.py scuba            # fsm/scuba.json -> fsm/rx200_scuba.json
    python3 tools/retarget_one_arm.py scuba --arm right   # -> fsm/rx200_scuba_right.json
    python3 tools/retarget_one_arm.py --self-test

The two robots differ at zero: the dual arm HANGS DOWN, the RX200's upper arm points UP. So the dance is
mirrored through the horizontal plane (z -> -z), which turns "arm hanging" into "arm upright" and every rotation
angle into its negative. Per joint: shoulder = -shoulder_pitch; elbow = -elbow_pitch - pi/2 (the RX200's elbow
at 0 is already a 90-degree bend; the dual arm's is straight); wrist_angle = -wrist_pitch; wrist_rotate = -wrist_roll;
waist = +shoulder_roll (with the arm raised that axis is nearly vertical, so it sweeps the arm sideways).
Joints with no counterpart (shoulder yaw, elbow roll and yaw, wrist yaw) are dropped. Every target is clamped
MARGIN rad inside the RX200's limits; poses that need the arm above the shoulder or hanging down cannot be reached
and end up clamped (the count is printed). State names, epsilons and transitions are kept.

The script prints, on every run, how far the RX200's wrist direction is from the mirrored dual arm's, in the vertical plane.
Still check every dance with
`make dry-run` in the Robot-Interfacing driver before `make arm`; the mirror assumes both URDFs' zero poses as written.
"""
from __future__ import annotations

import json
import math
import os
import sys
import xml.etree.ElementTree as ET

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
MARGIN = 0.10  # rad kept clear of each RX200 joint limit
# dual-arm joint (without its left_/right_ prefix) -> (RX200 joint, sign, offset): rx200 = sign * dual + offset
MAP = {"shoulder_roll": ("waist", 1.0, 0.0), "shoulder_pitch": ("shoulder", -1.0, 0.0),
       "elbow_pitch": ("elbow", -1.0, -math.pi / 2), "wrist_pitch": ("wrist_angle", -1.0, 0.0),
       "wrist_roll": ("wrist_rotate", -1.0, 0.0)}


def rx200_limits() -> dict[str, tuple[float, float]]:
    robot = ET.parse(os.path.join(ROOT, "robots", "rx200.urdf")).getroot()
    out = {}
    for j in robot.findall("joint"):
        limit = j.find("limit")
        if j.get("type") == "revolute" and limit is not None:
            out[j.get("name")] = (float(limit.get("lower")), float(limit.get("upper")))
    return out


def retarget(doc: dict, arm: str) -> tuple[dict, int]:
    limits, clamped, states = rx200_limits(), 0, []
    for state in doc["states"]:
        names, positions = [], []
        for name, value in zip(state["target"]["joint_names"], state["target"]["positions"]):
            if not name.startswith(arm + "_") or name[len(arm) + 1:] not in MAP:
                continue
            joint, sign, offset = MAP[name[len(arm) + 1:]]
            lo, hi = limits[joint]
            want = sign * value + offset
            v = min(hi - MARGIN, max(lo + MARGIN, want))
            clamped += v != want
            names.append(joint)
            positions.append(v)
        states.append({**state, "target": {"joint_names": names, "positions": positions}})
    return {"initial_state": doc["initial_state"], "states": states}, clamped


def direction_error(doc: dict, out: dict, arm: str) -> float:
    """Mean angle (deg) between the RX200's wrist direction and the mirrored dual arm's, in the vertical plane."""
    sys.path.insert(0, os.path.join(ROOT, "src"))
    import fk, transform, urdf  # noqa: E402

    def where(model, link, q):
        world = fk.link_transforms(model.root_link, fk.joint_edges(model, q), fk.identity_pose())
        return transform.transform_translation(world[link])

    def read(name):
        with open(os.path.join(ROOT, "robots", name), encoding="utf-8") as f:
            return urdf.parse_urdf(f.read())

    dual, rx = read("dual_arm_robot.urdf"), read("rx200.urdf")
    base_d, base_r = where(dual, f"{arm}_shoulder_link", {}), where(rx, "rx200/shoulder_link", {})
    angles = []
    for sd, sr in zip(doc["states"], out["states"]):
        qd = dict(zip(sd["target"]["joint_names"], sd["target"]["positions"]))
        qr = dict(zip(sr["target"]["joint_names"], sr["target"]["positions"]))
        vd = [a - b for a, b in zip(where(dual, f"{arm}_wrist_link", qd), base_d)]
        vr = [a - b for a, b in zip(where(rx, "rx200/wrist_link", qr), base_r)]
        a, b = (vd[0], -vd[2]), (vr[0], vr[2])  # mirror z; compare in the x-z plane
        norm = math.hypot(*a) * math.hypot(*b)
        angles.append(math.degrees(math.acos(max(-1.0, min(1.0, (a[0] * b[0] + a[1] * b[1]) / norm)))) if norm else 0.0)
    return sum(angles) / len(angles)


def self_test() -> None:
    names = ["left_shoulder_pitch", "left_shoulder_yaw", "left_elbow_pitch", "right_shoulder_pitch"]
    doc = {"initial_state": "a", "states": [{"name": "a", "target": {"joint_names": names, "positions": [9.0, 1.0, -9.0, 1.0]}}]}
    out, clamped = retarget(doc, "left")
    t, limits = out["states"][0]["target"], rx200_limits()
    assert t["joint_names"] == ["shoulder", "elbow"], t  # yaw has no MAP entry, right_* is the other arm
    assert all(limits[n][0] <= p <= limits[n][1] for n, p in zip(t["joint_names"], t["positions"])) and clamped == 2
    print("self-test ok")


def main() -> None:
    if "--self-test" in sys.argv:
        return self_test()
    argv, arm = sys.argv[1:], "left"
    if "--arm" in argv:  # take the value out so it is not mistaken for the dance name
        k = argv.index("--arm")
        arm = argv[k + 1] if k + 1 < len(argv) else ""
        del argv[k:k + 2]
    args = [a for a in argv if not a.startswith("--")]
    if len(args) != 1 or arm not in ("left", "right"):
        sys.exit(__doc__)
    src = os.path.join(ROOT, "fsm", args[0] + ".json")
    if not os.path.isfile(src):
        sys.exit(f"no choreography {src}")
    with open(src, encoding="utf-8") as f:
        doc = json.load(f)
    out, clamped = retarget(doc, arm)
    dst = os.path.join(ROOT, "fsm", f"rx200_{args[0]}{'_right' if arm == 'right' else ''}.json")
    with open(dst, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2)
    print(f"{dst}: {len(out['states'])} states, {clamped} targets clamped to the RX200's limits; "
          f"wrist direction off the mirrored dual arm by {direction_error(doc, out, arm):.0f} deg on average")


if __name__ == "__main__":
    main()
