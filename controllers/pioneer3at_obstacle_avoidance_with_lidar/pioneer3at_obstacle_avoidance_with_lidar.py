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

# Description: Example of Sick LMS 291.
#              The velocity of each wheel is set
#              according to a Braitenberg-like algorithm which takes the values returned by the Sick as input.

import math
from controller import Robot

TIME_STEP = 32
MAX_SPEED = 6.4
CRUISING_SPEED = 5.0
OBSTACLE_THRESHOLD = 0.1
DECREASE_FACTOR = 0.9
BACK_SLOWDOWN = 0.9


def gaussian(x, mu, sigma):
    return (1.0 / (sigma * math.sqrt(2.0 * math.pi))) * math.exp(-((x - mu) ** 2) / (2 * sigma ** 2))


robot = Robot()

# get devices
lms291 = robot.getDevice("Sick LMS 291")
front_left_wheel = robot.getDevice("front left wheel")
front_right_wheel = robot.getDevice("front right wheel")
back_left_wheel = robot.getDevice("back left wheel")
back_right_wheel = robot.getDevice("back right wheel")

# init lms291
lms291.enable(TIME_STEP)
lms291_width = lms291.getHorizontalResolution()
half_width = lms291_width // 2
max_range = lms291.getMaxRange()
range_threshold = max_range / 20.0

# init braitenberg coefficients
braitenberg_coefficients = [gaussian(i, half_width, lms291_width / 5) for i in range(lms291_width)]

# init motors (velocity mode)
front_left_wheel.setPosition(float("inf"))
front_right_wheel.setPosition(float("inf"))
back_left_wheel.setPosition(float("inf"))
back_right_wheel.setPosition(float("inf"))

# init speed for each wheel
front_left_wheel.setVelocity(0.0)
front_right_wheel.setVelocity(0.0)
back_left_wheel.setVelocity(0.0)
back_right_wheel.setVelocity(0.0)

# control loop
while robot.step(TIME_STEP) != -1:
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

    if obstacle > OBSTACLE_THRESHOLD:
        speed_factor = (1.0 - DECREASE_FACTOR * obstacle) * MAX_SPEED / obstacle
        front_left_speed = speed_factor * left_obstacle
        front_right_speed = speed_factor * right_obstacle
        back_left_speed = BACK_SLOWDOWN * front_left_speed
        back_right_speed = BACK_SLOWDOWN * front_right_speed
    else:
        front_left_speed = CRUISING_SPEED
        front_right_speed = CRUISING_SPEED
        back_left_speed = CRUISING_SPEED
        back_right_speed = CRUISING_SPEED

    front_left_wheel.setVelocity(front_left_speed)
    front_right_wheel.setVelocity(front_right_speed)
    back_left_wheel.setVelocity(back_left_speed)
    back_right_wheel.setVelocity(back_right_speed)
