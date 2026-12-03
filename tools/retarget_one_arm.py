"""Retarget one arm of a dual-arm choreography onto the RX200 (stdlib only).

    python3 tools/retarget_one_arm.py scuba            # fsm/scuba.json -> fsm/rx200_scuba.json
    python3 tools/retarget_one_arm.py scuba --arm right

Each state's target keeps only the chosen arm's joints, renamed to RX200 joints by MAP and scaled by
SIGN, then clamped to the RX200's limits (read from robots/rx200.urdf) less MARGIN radians so no
target sits on a hard stop. State names, epsilons and transitions are kept. Joints with no RX200
counterpart (the shoulder roll, the elbow roll and yaw, the wrist yaw) are dropped.

SIGN and the zero poses of the two robots are assumptions: the RX200's zero pose is not the
dual-arm robot's, so check every dance with `make dry-run` in the Robot-Interfacing driver before
`make drive`. Flip a SIGN here if an arm moves the wrong way.
"""
from __future__ import annotations

import json
import math
import os
import sys
import xml.etree.ElementTree as ET

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
MARGIN = 0.10  # rad kept clear of each RX200 joint limit
# dual-arm joint (without its left_/right_ prefix) -> (RX200 joint, sign)
MAP = {"shoulder_yaw": ("waist", 1.0), "shoulder_pitch": ("shoulder", 1.0), "elbow_pitch": ("elbow", 1.0),
       "wrist_pitch": ("wrist_angle", 1.0), "wrist_roll": ("wrist_rotate", 1.0)}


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
            joint, sign = MAP[name[len(arm) + 1:]]
            lo, hi = limits[joint]
            v = min(hi - MARGIN, max(lo + MARGIN, sign * value))
            clamped += v != sign * value
            names.append(joint)
            positions.append(v)
        states.append({**state, "target": {"joint_names": names, "positions": positions}})
    return {"initial_state": doc["initial_state"], "states": states}, clamped


def main() -> None:
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    arm = sys.argv[sys.argv.index("--arm") + 1] if "--arm" in sys.argv else "left"
    if len(args) != 1 or arm not in ("left", "right") or arm == args[0]:
        sys.exit(__doc__)
    src = os.path.join(ROOT, "fsm", args[0] + ".json")
    with open(src, encoding="utf-8") as f:
        out, clamped = retarget(json.load(f), arm)
    dst = os.path.join(ROOT, "fsm", f"rx200_{args[0]}.json")
    with open(dst, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2)
    print(f"{dst}: {len(out['states'])} states, {clamped} targets clamped to the RX200's limits")


if __name__ == "__main__":
    main()
