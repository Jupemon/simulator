#!/usr/bin/env python3
import math
import os
import re
import subprocess
import time

WORLD = os.getenv("GZ_WORLD", "Oulu_market_square")
ACTOR_ID = os.getenv("WALKER_ACTOR_ID", "walker_0")
GAIT_HZ = float(os.getenv("WALKER_GAIT_HZ", "0.8"))
RATE_HZ = float(os.getenv("WALKER_GAIT_RATE_HZ", "20"))
ENABLED = os.getenv("WALKER_GAIT_ENABLED", "1") == "1"
GZ_PARTITION = os.getenv("GZ_PARTITION", "oulu-simulation")

JOINTS = [
    "torso_joint",
    "head_joint",
    "upper_arm_l_joint",
    "lower_arm_l_joint",
    "upper_arm_r_joint",
    "lower_arm_r_joint",
    "upper_leg_l_joint",
    "lower_leg_l_joint",
    "foot_l_joint",
    "upper_leg_r_joint",
    "lower_leg_r_joint",
    "foot_r_joint",
]

_clock_re = re.compile(r"sec:\s*(\d+).*?nsec:\s*(\d+)", re.S)


def gz_env():
    env = os.environ.copy()
    env["GZ_PARTITION"] = GZ_PARTITION
    return env


def read_sim_time():
    # Reads sim clock. Returns seconds as float or None.
    try:
        p = subprocess.run(
            ["gz", "topic", "-e", "-t", f"/world/{WORLD}/clock", "-n", "1"],
            capture_output=True,
            text=True,
            timeout=2,
            env=gz_env(),
        )
        if p.returncode != 0:
            return None
        m = _clock_re.search(p.stdout)
        if not m:
            return None
        sec = int(m.group(1))
        nsec = int(m.group(2))
        return sec + nsec * 1e-9
    except Exception:
        return None


def publish_joint(joint, value):
    topic = f"/model/{ACTOR_ID}/joint/{joint}/0/cmd_pos"
    try:
        subprocess.run(
            [
                "gz",
                "topic",
                "-t",
                topic,
                "-m",
                "gz.msgs.Double",
                "-p",
                f"data: {value}",
                "-n",
                "1",
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=1,
            env=gz_env(),
        )
    except Exception:
        pass


def targets(t):
    phase = 2.0 * math.pi * GAIT_HZ * t
    s = math.sin(phase)
    return {
        "upper_leg_l_joint": 0.4 * s,
        "upper_leg_r_joint": -0.4 * s,
        "lower_leg_l_joint": 0.5 * max(0.0, s),
        "lower_leg_r_joint": 0.5 * max(0.0, -s),
        "foot_l_joint": -0.25 * max(0.0, s) + 0.05 * max(0.0, -s),
        "foot_r_joint": -0.25 * max(0.0, -s) + 0.05 * max(0.0, s),
        # Arms swing opposite legs for a natural gait.
        "upper_arm_l_joint": -0.6 * s,
        "upper_arm_r_joint": 0.6 * s,
        "lower_arm_l_joint": -0.3 - 0.25 * s,
        "lower_arm_r_joint": -0.3 + 0.25 * s,
        "torso_joint": 0.03 * math.sin(phase * 2.0),
        "head_joint": -0.02 * math.sin(phase * 2.0),
    }


def main():
    if not ENABLED:
        print(f"[gait] disabled for {ACTOR_ID}")
        return
    print(f"[gait] starting for actor={ACTOR_ID} world={WORLD} gait_hz={GAIT_HZ} rate_hz={RATE_HZ}")
    period = 1.0 / max(RATE_HZ, 1.0)
    last_sim_t = None
    while True:
        loop_start = time.time()
        sim_t = read_sim_time()
        if sim_t is None:
            time.sleep(1.0)
            continue
        # Only animate when sim time advances (pause-safe)
        if last_sim_t is None or sim_t > last_sim_t + 1e-4:
            vals = targets(sim_t)
            for j in JOINTS:
                publish_joint(j, vals.get(j, 0.0))
            last_sim_t = sim_t
        dt = time.time() - loop_start
        time.sleep(max(0.0, period - dt))


if __name__ == "__main__":
    main()
