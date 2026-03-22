# Copyright 1996-2024 Cyberbotics Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     https://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Description: Pioneer3 AT autonomous rover — Perceive → Decide → Act loop.
#   States: EXPLORE (random walk until sample detected) →
#           NAVIGATE (GPS to sample) → AVOID (LIDAR Braitenberg) →
#           COLLECT (10 s extraction) → RETURN (back to base after MAX_SAMPLES).

import math
import random
from enum import Enum
from controller import Supervisor as Robot

# ── Timing ────────────────────────────────────────────────────────────────────
TIME_STEP = 32

# ── Motion ────────────────────────────────────────────────────────────────────
MAX_SPEED        = 6.4
CRUISING_SPEED   = 5.0
BACK_SLOWDOWN    = 0.9
HEADING_GAIN     = 3.0

# ── Obstacle avoidance ────────────────────────────────────────────────────────
OBSTACLE_THRESHOLD = 0.1
DECREASE_FACTOR    = 0.9

# ── Navigation ────────────────────────────────────────────────────────────────
GOAL_THRESHOLD  = 0.5    # metres — robot considered "at" target
DETECTION_RANGE = 8.0    # metres — sample detected when robot within this radius

# ── Mission ───────────────────────────────────────────────────────────────────
MAX_SAMPLES       = 3                          # samples before returning to base
BASE_X, BASE_Y    = -25.0, -25.0   # bottom-left corner of arena
SAMPLE_WAIT_STEPS = int(10_000 / TIME_STEP)   # 10 s of extraction wait

# ── Exploration ───────────────────────────────────────────────────────────────
EXPLORE_TURN_STEPS = int(3_000 / TIME_STEP)   # pick new random heading every ~3 s

# ── LED indices (world file color list) ───────────────────────────────────────
LED_RED    = 1   # AVOID
LED_GREEN  = 2   # NAVIGATE
LED_YELLOW = 3   # COLLECT
LED_BLUE   = 4   # EXPLORE
LED_WHITE  = 5   # RETURN


class State(Enum):
    EXPLORE  = "EXPLORE"
    NAVIGATE = "NAVIGATE"
    AVOID    = "AVOID"
    COLLECT  = "COLLECT"
    RETURN   = "RETURN"


def wrap_pi(a):
    """Normalise angle to (−π, π]."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def gaussian(x, mu, sigma):
    return (1.0 / (sigma * math.sqrt(2.0 * math.pi))) * math.exp(-((x - mu) ** 2) / (2 * sigma ** 2))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


# ── Robot & devices ───────────────────────────────────────────────────────────
robot = Robot()

lms291            = robot.getDevice("Sick LMS 291")
front_left_wheel  = robot.getDevice("front left wheel")
front_right_wheel = robot.getDevice("front right wheel")
back_left_wheel   = robot.getDevice("back left wheel")
back_right_wheel  = robot.getDevice("back right wheel")
gps               = robot.getDevice("gps")
inertial_unit     = robot.getDevice("inertial unit")
keyboard          = robot.getKeyboard()
status_led        = robot.getDevice("status_led")

# ── Init LIDAR ────────────────────────────────────────────────────────────────
lms291.enable(TIME_STEP)
lms291_width    = lms291.getHorizontalResolution()
half_width      = lms291_width // 2
max_range       = lms291.getMaxRange()
range_threshold = max_range / 40.0

braitenberg_coefficients = [gaussian(i, half_width, lms291_width / 5) for i in range(lms291_width)]

# ── Init other sensors ────────────────────────────────────────────────────────
gps.enable(TIME_STEP)
inertial_unit.enable(TIME_STEP)
keyboard.enable(TIME_STEP)

# ── Supervisor node handles ───────────────────────────────────────────────────
robot_node     = robot.getSelf()
rug_node       = robot.getFromDef("EXTRACTION_RUG")
obstacle_nodes = [robot.getFromDef(f"OBSTACLE_{i}") for i in range(1, 41)]


def randomize_obstacles():
    for node in obstacle_nodes:
        if node is not None:
            node.getField('translation').setSFVec3f([
                random.uniform(-27.0, 27.0),
                random.uniform(-27.0, 27.0),
                1.0
            ])


def place_rug_random():
    # Ensure sample spawns at least 2 m from robot start (0, 0) — TC-02 requirement
    while True:
        x = random.uniform(-20.0, 20.0)
        y = random.uniform(-20.0, 20.0)
        if math.hypot(x, y) >= 2.0:
            break
    rug_node.getField('translation').setSFVec3f([x, y, 0.01])
    return x, y


# ── Init motors (velocity mode) ───────────────────────────────────────────────
wheels = [front_left_wheel, front_right_wheel, back_left_wheel, back_right_wheel]
for w in wheels:
    w.setPosition(float("inf"))
    w.setVelocity(0.0)

# ── Mission state ─────────────────────────────────────────────────────────────
state             = State.EXPLORE
goal_x            = None   # None = sample position unknown
goal_y            = None
samples_collected = 0
sample_wait_end   = 0
explore_heading   = random.uniform(-math.pi, math.pi)
explore_turn_at   = 0
step_count        = 0
mission_complete  = False

# Randomize world at startup; sample position starts unknown
randomize_obstacles()
place_rug_random()

print("=" * 50, flush=True)
print("  PATHFINDER — AUTONOMOUS ROVER", flush=True)
print("=" * 50, flush=True)
print("  Keybindings:", flush=True)
print("    T — reveal target location (demo shortcut)", flush=True)
print("    R — reset: teleport robot + randomize world", flush=True)
print("=" * 50, flush=True)
print("[MISSION] Starting. Exploring to find sample...", flush=True)

# ── Control loop ──────────────────────────────────────────────────────────────
while robot.step(TIME_STEP) != -1:
    step_count += 1

    # ── Keyboard: R = reset ──────────────────────────────────────────────────
    key = keyboard.getKey()
    if key == ord('T'):
        # T = reveal target location (demo shortcut)
        if goal_x is None and state == State.EXPLORE:
            rug_pos = rug_node.getField('translation').getSFVec3f()
            goal_x, goal_y = rug_pos[0], rug_pos[1]
            state = State.NAVIGATE
            print(f"[DEMO] Target revealed at ({goal_x:.2f}, {goal_y:.2f})! Navigating...", flush=True)

    if key == ord('R'):
        spawn_x     = random.uniform(-25.0, 25.0)
        spawn_y     = random.uniform(-25.0, 25.0)
        spawn_angle = random.uniform(-math.pi, math.pi)
        robot_node.getField('translation').setSFVec3f([spawn_x, spawn_y, 0.1])
        robot_node.getField('rotation').setSFRotation([0, 0, 1, spawn_angle])
        randomize_obstacles()
        place_rug_random()
        state             = State.EXPLORE
        goal_x            = None
        goal_y            = None
        samples_collected = 0
        sample_wait_end   = 0
        mission_complete  = False
        explore_heading   = random.uniform(-math.pi, math.pi)
        explore_turn_at   = 0
        print(f"[RESET] Teleported to ({spawn_x:.2f}, {spawn_y:.2f}). Mission restarted.", flush=True)

    if mission_complete:
        continue

    # ════════════════════════════════════════════════════════════════════════════
    # 1. PERCEIVE
    # ════════════════════════════════════════════════════════════════════════════

    # GPS: own position
    gps_values = gps.getValues()
    robot_x = gps_values[0]
    robot_y = gps_values[1]

    # InertialUnit: yaw (radians, 0=east, CCW+)
    yaw = inertial_unit.getRollPitchYaw()[2]

    # LIDAR: Braitenberg obstacle sums
    lms291_values  = lms291.getRangeImage()
    left_obstacle  = 0.0
    right_obstacle = 0.0
    for i in range(half_width):
        if lms291_values[i] < range_threshold:
            left_obstacle += braitenberg_coefficients[i] * (1.0 - lms291_values[i] / max_range)
        j = lms291_width - i - 1
        if lms291_values[j] < range_threshold:
            right_obstacle += braitenberg_coefficients[i] * (1.0 - lms291_values[j] / max_range)
    obstacle = left_obstacle + right_obstacle

    # Sample detection: robot "discovers" rug when within DETECTION_RANGE
    if goal_x is None:
        rug_pos = rug_node.getField('translation').getSFVec3f()
        if math.hypot(rug_pos[0] - robot_x, rug_pos[1] - robot_y) < DETECTION_RANGE:
            goal_x, goal_y = rug_pos[0], rug_pos[1]
            print(f"[DETECT] Sample detected at ({goal_x:.2f}, {goal_y:.2f})! Navigating...", flush=True)

    dist_to_goal = math.hypot(goal_x - robot_x, goal_y - robot_y) if goal_x is not None else float('inf')
    dist_to_base = math.hypot(BASE_X - robot_x, BASE_Y - robot_y)

    # ════════════════════════════════════════════════════════════════════════════
    # 2. DECIDE — state machine transitions
    # ════════════════════════════════════════════════════════════════════════════

    if state == State.COLLECT:
        if step_count >= sample_wait_end:
            samples_collected += 1
            print(f"[COLLECT] Sample {samples_collected}/{MAX_SAMPLES} extracted!", flush=True)
            if samples_collected >= MAX_SAMPLES:
                state = State.RETURN
                print(f"[MISSION] All {MAX_SAMPLES} samples collected. Returning to base...", flush=True)
            else:
                place_rug_random()
                goal_x = None
                goal_y = None
                state = State.EXPLORE
                print("[MISSION] Exploring to find next sample...", flush=True)

    elif state == State.RETURN:
        if dist_to_base < GOAL_THRESHOLD:
            mission_complete = True
            for w in wheels:
                w.setVelocity(0.0)
            status_led.set(LED_WHITE)
            print(f"[MISSION] Base reached! Mission complete. {samples_collected} samples collected.", flush=True)
            continue

    else:  # EXPLORE, NAVIGATE, AVOID
        if dist_to_goal < GOAL_THRESHOLD:
            state = State.COLLECT
            sample_wait_end = step_count + SAMPLE_WAIT_STEPS
            for w in wheels:
                w.setVelocity(0.0)
            status_led.set(LED_YELLOW)
            print("[COLLECT] Sample reached! Extracting for 10 s...", flush=True)
            continue
        elif obstacle > OBSTACLE_THRESHOLD and dist_to_goal > 4.0:
            state = State.AVOID
        elif goal_x is None:
            state = State.EXPLORE
        else:
            state = State.NAVIGATE

    # ════════════════════════════════════════════════════════════════════════════
    # 3. ACT
    # ════════════════════════════════════════════════════════════════════════════

    left_speed  = 0.0
    right_speed = 0.0

    if state == State.COLLECT:
        status_led.set(LED_YELLOW)
        left_speed = right_speed = 0.0

    elif state == State.EXPLORE:
        status_led.set(LED_BLUE)
        # Change random heading periodically or when obstacle blocks path
        if step_count >= explore_turn_at or obstacle > OBSTACLE_THRESHOLD:
            explore_heading = random.uniform(-math.pi, math.pi)
            explore_turn_at = step_count + EXPLORE_TURN_STEPS
        err = wrap_pi(explore_heading - yaw)
        left_speed  = clamp(CRUISING_SPEED - HEADING_GAIN * err, -MAX_SPEED, MAX_SPEED)
        right_speed = clamp(CRUISING_SPEED + HEADING_GAIN * err, -MAX_SPEED, MAX_SPEED)

    elif state == State.NAVIGATE:
        status_led.set(LED_GREEN)
        heading_des = math.atan2(goal_y - robot_y, goal_x - robot_x)
        err = wrap_pi(heading_des - yaw)
        left_speed  = clamp(CRUISING_SPEED - HEADING_GAIN * err, -MAX_SPEED, MAX_SPEED)
        right_speed = clamp(CRUISING_SPEED + HEADING_GAIN * err, -MAX_SPEED, MAX_SPEED)

    elif state == State.AVOID:
        status_led.set(LED_RED)
        speed_factor = (1.0 - DECREASE_FACTOR * obstacle) * MAX_SPEED / obstacle
        left_speed  = speed_factor * left_obstacle
        right_speed = speed_factor * right_obstacle

    elif state == State.RETURN:
        status_led.set(LED_WHITE)
        heading_des = math.atan2(BASE_Y - robot_y, BASE_X - robot_x)
        err = wrap_pi(heading_des - yaw)
        left_speed  = clamp(CRUISING_SPEED - HEADING_GAIN * err, -MAX_SPEED, MAX_SPEED)
        right_speed = clamp(CRUISING_SPEED + HEADING_GAIN * err, -MAX_SPEED, MAX_SPEED)

    front_left_wheel.setVelocity(left_speed)
    front_right_wheel.setVelocity(right_speed)
    back_left_wheel.setVelocity(BACK_SLOWDOWN * left_speed)
    back_right_wheel.setVelocity(BACK_SLOWDOWN * right_speed)

    # ── Periodic status print ────────────────────────────────────────────────
    if step_count % 50 == 0:
        goal_str = f"({goal_x:.1f},{goal_y:.1f}) dist={dist_to_goal:.1f}m" if goal_x is not None else "unknown"
        obs_str  = f" [OBS={obstacle:.3f}]" if obstacle > OBSTACLE_THRESHOLD else ""
        print(
            f"[{state.value}] pos=({robot_x:.2f},{robot_y:.2f}) "
            f"yaw={math.degrees(yaw):.1f}° goal={goal_str} "
            f"samples={samples_collected}/{MAX_SAMPLES}{obs_str}",
            flush=True
        )
