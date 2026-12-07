"""Build fsm/rx200_vertical_wave_smooth.json: the vertical wave as timed waypoints with velocities, for the panel's
quintic player (one quintic per segment, position and velocity matched at every knot).

    python3 tools/vertical_wave_smooth.py [cycles] [seconds_per_cycle]    # defaults 3 and 11

11 s per wave keeps the fastest joint (wrist, +-45 deg) near 0.5 rad/s, the driver's slew limit; go faster and the arm lags.
Pose = home + a * sin(phase - lag) per joint, same amplitudes and lags as tools/vertical_wave.py.
"""
import json, math, os, sys

cycles = int(sys.argv[1]) if len(sys.argv) > 1 else 3
period = float(sys.argv[2]) if len(sys.argv) > 2 else 11.0
KNOTS, LEAD, TAIL = 24, 4.0, 4.0  # knots per wave, seconds from home to the wave, seconds back to home
WAVE = {"shoulder": (0.0, math.radians(30), 0.0), "elbow": (-math.pi / 2, 0.25, 0.9), "wrist_angle": (0.0, math.radians(45), 1.8)}
HOME = {"waist": 0.0, "shoulder": 0.0, "elbow": -math.pi / 2, "wrist_angle": 0.0, "wrist_rotate": 0.0}
w = 2 * math.pi / period

def knot(t, phase):
    q, v = dict(HOME), {n: 0.0 for n in HOME}
    for n, (c, a, lag) in WAVE.items():
        q[n] = round(c + a * math.sin(phase - lag), 5)
        v[n] = round(a * w * math.cos(phase - lag), 5)
    return {"t": round(t, 4), "q": q, "v": v}

pts = [{"t": 0.0, "q": dict(HOME), "v": {n: 0.0 for n in HOME}}]
for k in range(cycles * KNOTS + 1):
    pts.append(knot(LEAD + k * period / KNOTS, 2 * math.pi * k / KNOTS))
pts.append({"t": round(pts[-1]["t"] + TAIL, 4), "q": dict(HOME), "v": {n: 0.0 for n in HOME}})
out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "fsm", "rx200_vertical_wave_smooth.json")
json.dump({"waypoints": pts}, open(out, "w"))
print("wrote fsm/rx200_vertical_wave_smooth.json:", len(pts), "knots,", pts[-1]["t"], "s")
