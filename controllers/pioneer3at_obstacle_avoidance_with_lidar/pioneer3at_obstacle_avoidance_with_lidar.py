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

# Description: Pioneer3 AT navigates toward the EXTRACTION_RUG using GPS + InertialUnit.
#              Obstacle avoidance (Braitenberg/LIDAR) only outside 4 m from goal;
#              pure GPS heading control is used for the final approach.

import math
import random
from controller import Supervisor as Robot

TIME_STEP = 32
MAX_SPEED = 6.4
CRUISING_SPEED = 5.0
OBSTACLE_THRESHOLD = 0.1
DECREASE_FACTOR = 0.9
BACK_SLOWDOWN = 0.9

# EXTRACTION_RUG world coordinates (translation 3.5 4 0.01 → x=3.5, y=4.0)
GOAL_X = 3.5
GOAL_Y = 4.0
GOAL_THRESHOLD = 0.5   # metres
HEADING_GAIN = 3.0     # proportional gain for heading correction


def wrap_pi(a):
    """Normalise angle to (−π, π]."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def gaussian(x, mu, sigma):
    return (1.0 / (sigma * math.sqrt(2.0 * math.pi))) * math.exp(-((x - mu) ** 2) / (2 * sigma ** 2))


robot = Robot()

# --- devices ---
lms291 = robot.getDevice("Sick LMS 291")
front_left_wheel = robot.getDevice("front left wheel")
front_right_wheel = robot.getDevice("front right wheel")
back_left_wheel = robot.getDevice("back left wheel")
back_right_wheel = robot.getDevice("back right wheel")
gps = robot.getDevice("gps")
inertial_unit = robot.getDevice("inertial unit")
keyboard = robot.getKeyboard()
status_led = robot.getDevice("status_led")

# --- init LIDAR ---
lms291.enable(TIME_STEP)
lms291_width = lms291.getHorizontalResolution()
half_width = lms291_width // 2
max_range = lms291.getMaxRange()
range_threshold = max_range / 40.0  # react to obstacles within ~2 m

braitenberg_coefficients = [gaussian(i, half_width, lms291_width / 5) for i in range(lms291_width)]

# --- init GPS, InertialUnit & Keyboard ---
gps.enable(TIME_STEP)
inertial_unit.enable(TIME_STEP)
keyboard.enable(TIME_STEP)

# --- supervisor node handles ---
robot_node = robot.getSelf()
rug_node = robot.getFromDef("EXTRACTION_RUG")
obstacle_nodes = [robot.getFromDef(f"OBSTACLE_{i}") for i in range(1, 41)]


def randomize_obstacles():
    for node in obstacle_nodes:
        if node is not None:
            ox = random.uniform(-27.0, 27.0)
            oy = random.uniform(-27.0, 27.0)
            node.getField('translation').setSFVec3f([ox, oy, 1.0])


# Randomize obstacle positions at startup
randomize_obstacles()

# --- init motors (velocity mode) ---
for wheel in [front_left_wheel, front_right_wheel, back_left_wheel, back_right_wheel]:
    wheel.setPosition(float("inf"))
    wheel.setVelocity(0.0)

goal_reached = False
step_count = 0
sample_wait_end = 0   # step at which the "extracting" pause ends
SAMPLE_WAIT_STEPS = int(10_000 / TIME_STEP)  # 10 seconds worth of steps

# --- control loop ---
while robot.step(TIME_STEP) != -1:

    step_count += 1

    # ── Keyboard: R = teleport to random position ─────────────────────────
    key = keyboard.getKey()
    if key == ord('R'):
        spawn_x = random.uniform(-25.0, 25.0)
        spawn_y = random.uniform(-25.0, 25.0)
        spawn_angle = random.uniform(-math.pi, math.pi)
        robot_node.getField('translation').setSFVec3f([spawn_x, spawn_y, 0.1])
        robot_node.getField('rotation').setSFRotation([0, 0, 1, spawn_angle])
        randomize_obstacles()
        goal_reached = False
        print(f"[SPAWN] Teleported to ({spawn_x:.2f}, {spawn_y:.2f}) angle={math.degrees(spawn_angle):.1f}°", flush=True)

    # ── GPS: position and distance to goal ───────────────────────────────
    gps_values = gps.getValues()
    robot_x = gps_values[0]
    robot_y = gps_values[1]

    dx = GOAL_X - robot_x
    dy = GOAL_Y - robot_y
    distance_to_goal = math.sqrt(dx * dx + dy * dy)

    if distance_to_goal < GOAL_THRESHOLD:
        if not goal_reached:
            goal_reached = True
            sample_wait_end = step_count + SAMPLE_WAIT_STEPS
            # LEVEL 3 — Goal reached: YELLOW LED, stop wheels
            status_led.set(3)  # yellow
            for wheel in [front_left_wheel, front_right_wheel, back_left_wheel, back_right_wheel]:
                wheel.setVelocity(0.0)
            print(f"[GPS] EXTRACTION_RUG reached! Extracting sample for 10 s...", flush=True)
        
    if step_count < sample_wait_end:
        # Still waiting — keep stopped
        continue

        if goal_reached:
            # Wait finished — move rug and resume
            goal_reached = False
            GOAL_X = random.uniform(-20.0, 20.0)
            GOAL_Y = random.uniform(-20.0, 20.0)
            rug_node.getField('translation').setSFVec3f([GOAL_X, GOAL_Y, 0.01])
            print(f"[RUG] Sample extracted! New target at ({GOAL_X:.2f}, {GOAL_Y:.2f})", flush=True)
        continue

    # ── Yaw from InertialUnit (radians, standard atan2 convention: 0=east, CCW+) ──
    yaw = inertial_unit.getRollPitchYaw()[2]

    # ── Desired heading toward goal (same convention as yaw) ─────────────
    heading_des = math.atan2(dy, dx)

    # ── Signed heading error normalised to (−π, π] ───────────────────────
    angle_error = wrap_pi(heading_des - yaw)

    # ── LIDAR obstacle detection ──────────────────────────────────────────
    lms291_values = lms291.getRangeImage()
    left_obstacle = 0.0
    right_obstacle = 0.0

    for i in range(half_width):
        if lms291_values[i] < range_threshold:
            left_obstacle += braitenberg_coefficients[i] * (1.0 - lms291_values[i] / max_range)
        j = lms291_width - i - 1
        if lms291_values[j] < range_threshold:
            right_obstacle += braitenberg_coefficients[i] * (1.0 - lms291_values[j] / max_range)

    obstacle = left_obstacle + right_obstacle

    if obstacle > OBSTACLE_THRESHOLD and distance_to_goal > 4.0:
        # Braitenberg obstacle avoidance: RED LED
        speed_factor = (1.0 - DECREASE_FACTOR * obstacle) * MAX_SPEED / obstacle
        front_left_speed = speed_factor * left_obstacle
        front_right_speed = speed_factor * right_obstacle
        status_led.set(1)   # red
    else:
        # GPS navigation: heading control, GREEN LED
        # err > 0: goal CCW (left) → right wheel faster → turns left
        # err < 0: goal CW (right) → left wheel faster → turns right
        front_left_speed = CRUISING_SPEED - HEADING_GAIN * angle_error
        front_right_speed = CRUISING_SPEED + HEADING_GAIN * angle_error
        front_left_speed = max(-MAX_SPEED, min(MAX_SPEED, front_left_speed))
        front_right_speed = max(-MAX_SPEED, min(MAX_SPEED, front_right_speed))
        status_led.set(2)   # green

    back_left_speed = BACK_SLOWDOWN * front_left_speed
    back_right_speed = BACK_SLOWDOWN * front_right_speed

    front_left_wheel.setVelocity(front_left_speed)
    front_right_wheel.setVelocity(front_right_speed)
    back_left_wheel.setVelocity(back_left_speed)
    back_right_wheel.setVelocity(back_right_speed)

    if step_count % 50 == 0:
        avoid_str = f" [OBS={obstacle:.3f}]" if obstacle > OBSTACLE_THRESHOLD else ""
        print(f"[NAV] pos=({robot_x:.2f},{robot_y:.2f}) dist={distance_to_goal:.2f}m "
              f"yaw={math.degrees(yaw):.1f}° des={math.degrees(heading_des):.1f}° "
              f"err={math.degrees(angle_error):.1f}°{avoid_str}", flush=True)
