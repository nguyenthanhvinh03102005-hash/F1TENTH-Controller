# F1Tenth Final Project – Reactive Follow-the-Gap Controller

## 1. Project Overview

This project implements reactive autonomous driving controllers for the F1Tenth simulator using ROS 2 Humble.
The main objective is to navigate the Catalunya track safely and efficiently while avoiding static and dynamic obstacles.
The project consists of two challenges:
- **Static Obstacle Challenge:** Navigate the track with five static obstacles and complete consecutive laps without collisions.
- **Dynamic Obstacle Challenge:** Navigate behind three opponent vehicles, detect them as dynamic obstacles, and overtake them safely.

## 2. Development Environment

| Component | Configuration |
|---|---|
| Operating System | Ubuntu |
| ROS Distribution | ROS 2 Humble |
| Simulator | F1Tenth Gym |
| Programming Language | Python 3 |
| Main Algorithm | Reactive Follow-the-Gap |
| Assigned Track | Catalunya |

## 3. Controller Approach
### 3.1 Follow-the-Gap Algorithm

The Follow-the-Gap algorithm uses LiDAR measurements to identify safe driving directions.
The controller performs the following steps:
1. Subscribe to the LiDAR scan topic.
2. Process and filter LiDAR distance measurements.
3. Identify nearby obstacles and unsafe regions.
4. Find available free-space gaps.
5. Select a suitable target direction.
6. Calculate steering and speed commands.
7. Publish driving commands to the vehicle.
The controller continuously repeats this process while the vehicle is moving.

### 3.2 Steering and Speed Control

The controller calculates steering based on the selected target direction.
Vehicle speed is adjusted according to the driving situation:
- Higher speed is permitted when the road is clear.
- Speed is reduced when approaching obstacles.
- Speed is reduced when sharp steering is required.
- Steering smoothing helps reduce sudden left-right movements.

## 4. Static Obstacle Challenge

The static challenge uses the Catalunya track with five additional static obstacles.
The controller uses LiDAR measurements to detect obstacles and select a safe driving gap.

**Main controller file:**
src/controllers/controllers/gap_node.py
**Map files:**
src/f1tenth_gym_ros/maps/
The static obstacle map is:
Catalunya_static_obs.yaml
Catalunya_static_obs.png
## 5. Dynamic Obstacle Challenge

The dynamic challenge contains four vehicles in total:
- One Ego vehicle.
- Three opponent vehicles.
The Ego vehicle starts behind the three opponents. Its controller uses LiDAR data and opponent odometry information to detect nearby vehicles and plan overtaking maneuvers.

**Main dynamic controller:**
src/controllers/controllers/dynamic_gap_node.py
**Dynamic simulator configuration:**
src/f1tenth_gym_ros/config/sim_dynamic.yaml
**Dynamic simulator bridge:**
src/f1tenth_gym_ros/f1tenth_gym_ros/gym_bridge_dynamic.py

The dynamic controller aims to:
1. Detect opponent vehicles.
2. Estimate their relative positions.
3. Identify a safe passing direction.
4. Select a suitable free-space gap.
5. Adjust steering and speed during overtaking.
6. Return to a stable driving direction after passing.
## 6. Project Structure
F1Tenth-Repository/
│
├── src/
│   ├── controllers/
│   │   ├── controllers/
│   │   │   ├── gap_node.py
│   │   │   └── dynamic_gap_node.py
│   │   └── setup.py
│   │
│   └── f1tenth_gym_ros/
│       ├── config/
│       │   ├── sim.yaml
│       │   └── sim_dynamic.yaml
│       │
│       ├── launch/
│       │   └── gym_bridge_dynamic_launch.py
│       │
│       ├── maps/
│       │   ├── Catalunya_map.yaml
│       │   ├── Catalunya_map.png
│       │   ├── Catalunya_static_obs.yaml
│       │   └── Catalunya_static_obs.png
│       │
│       └── f1tenth_gym_ros/
│           └── gym_bridge_dynamic.py
│
└── README.md
```

## 7. Installation and Build

### Requirements
- Ubuntu
- ROS 2 Humble
- F1Tenth simulator dependencies
### Clone the repository
git clone https://github.com/YOUR_USERNAME/F1Tenth-Final-Project.git
cd F1Tenth-Final-Project
### Source ROS 2
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=11
### Build the workspace
colcon build --packages-select f1tenth_gym_ros controllers
source install/setup.bash
## 8. Execution Instructions

### Static Obstacle Challenge

Open the first terminal:
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=11
cd ~/F1Tenth-Final-Project
source install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
Open a second terminal:
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=11
cd ~/F1Tenth-Final-Project
source install/setup.bash
ros2 run controllers gap_node
### Dynamic Obstacle Challenge
Open a terminal:
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=11
cd ~/F1Tenth-Final-Project
source install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_dynamic_launch.py
The dynamic launch configuration starts the multi-agent simulation and its configured controllers.

## 9. ROS 2 Topics

The main Ego vehicle topics include:
| Topic | Message Type | Purpose |
|---|---|---|
| `/scan` | LaserScan | LiDAR measurements |
| `/ego_racecar/odom` | Odometry | Ego vehicle position |
| `/drive` | AckermannDriveStamped | Vehicle driving commands |
The dynamic challenge additionally uses opponent topics, including:

/opp_scan
/opp_drive
/opp_racecar/odom

/opp2_scan
/opp2_drive
/opp2_racecar/odom

/opp3_scan
/opp3_drive
/opp3_racecar/odom
```

## 10. ROS Bag Recording
To record the simulation:

ros2 bag record -a -o f1tenth_run_0
Press `Ctrl + C` to stop recording.
Check the recorded data:
ros2 bag info f1tenth_run_01
Replay the recording:
ros2 bag play f1tenth_run_01

## 11. Evidence and Results

https://youtu.be/LHAw9wszg-o?si=0OevtH2CfGevTxX2

msg.drive.steering_angle = float(steering)

        self.drive_pub.publish(msg)

    # =====================================
    # ODOM / LAP COUNTER / TIMER
    # =====================================

    def odom_callback(self, msg):

        position = msg.pose.pose.position

        x = position.x
        y = position.y

        dx = x - self.start_x
        dy = y - self.start_y

        signed_distance = (
            dx * math.cos(self.start_yaw)
            + dy * math.sin(self.start_yaw)
        )

        lateral_distance = abs(
            -dx * math.sin(self.start_yaw)
            + dy * math.cos(self.start_yaw)
        )

        # Start race timer
        if not self.race_started:

            if self.previous_x is not None:

                movement = math.hypot(
                    x - self.previous_x,
                    y - self.previous_y
                )

                if movement > 0.01:
                    self.race_started = True
                    self.lap_start_time = time.monotonic()

                    self.get_logger().info('Race started!')

        # Arm lap counter
        if signed_distance > 2.0 and lateral_distance < 2.5:
            self.lap_armed = True

        # Detect start-line crossing
        if self.lap_previous_signed is not None:

            crossed = (
                self.lap_previous_signed < 0.0
                and signed_distance >= 0.0
            )

            if (
                crossed
                and self.lap_armed
                and lateral_distance < 2.5
            ):

                self.lap_count += 1
                self.lap_armed = False

                now = time.monotonic()

                if self.lap_start_time is not None:

                    lap_time = now - self.lap_start_time

                    self.get_logger().info(
                        'Lap %d completed | Time: %.2f seconds'
                        % (self.lap_count, lap_time)
                    )

                self.lap_start_time = now

        self.lap_previous_signed = signed_distance

        self.previous_x = x
        self.previous_y = y


# =====================================
# MAIN
# =====================================

def main(args=None):

    rclpy.init(args=args)

    node = ReactiveFollowGap()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info('Controller stopped')

    finally:
        node.publish_drive(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
https://youtu.be/YBCPIVxDV6Q?si=ZV1UTfLFA_lDo6IU
https://youtu.be/LHAw9wszg-o?si=2JP84CHvLxpEbg8a

[dynamic_gap_node.py](https://github.com/user-attachments/files/35962063/dynamic_gap_node.py)
#!/usr/bin/env python3

import math
import time
import numpy as np
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped


class DynamicFollowGap(Node):

    def __init__(self):
        super().__init__('dynamic_reactive_node')

        # =====================================
        # ROS PARAMETERS
        # =====================================

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odom_topic', '/ego_racecar/odom')
        self.declare_parameter('drive_topic', '/drive')
        self.declare_parameter('max_speed', 30.0)
        self.declare_parameter('frame_id', 'ego_racecar/base_link')

        self.scan_topic = self.get_parameter('scan_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.drive_topic = self.get_parameter('drive_topic').value

        self.max_speed = float(
            self.get_parameter('max_speed').value
        )

        self.frame_id = self.get_parameter('frame_id').value

        # Only Ego overtakes.
        self.is_ego = self.max_speed > 5.0

        # =====================================
        # LIDAR SETTINGS
        # =====================================

        self.max_range = 30.0
        self.front_fov = 1.40
        self.lookahead_distance = 30.0
        self.smoothing_window = 3

        # =====================================
        # VEHICLE SAFETY
        # =====================================

        self.vehicle_width = 0.30
        self.safety_margin = 0.40

        self.disparity_threshold = 0.60
        self.min_gap_distance = 2.2
        self.min_gap_beams = 5

        # =====================================
        # OVERTAKING SETTINGS
        # =====================================

        self.overtake_detection_distance = 9.0
        self.overtake_lateral_limit = 1.8

        self.overtake_active = False
        self.overtake_side = 0.0

        self.current_opponent = None
        self.opponent_distance = float('inf')
        self.opponent_angle = 0.0

        # Opponent odometry cache.
        self.opponent_states = {
            'opp1': None,
            'opp2': None,
            'opp3': None
        }

        # =====================================
        # GAP SCORING
        # =====================================

        self.center_weight = 1.8
        self.direction_weight = 2.5
        self.clearance_weight = 1.0

        # =====================================
        # STEERING
        # =====================================

        self.max_steering_angle = 0.4189

        self.steering_alpha = 0.30
        self.max_steering_rate = 3.0

        self.previous_steering = 0.0
        self.previous_target = 0.0

        self.previous_time = time.monotonic()

        # =====================================
        # SPEED
        # =====================================

        self.min_speed = 1.0
        self.previous_speed = 0.0

        self.acceleration_alpha = 0.40
        self.deceleration_alpha = 0.90

        self.braking_acceleration = 8.0
        self.reaction_time = 0.15
        self.safety_distance = 2.0

        # =====================================
        # LAP COUNTER
        # =====================================

        self.start_x = 0.5549085
        self.start_y = -0.6243834
        self.start_yaw = 4.1367500

        self.lap_count = 0
        self.lap_armed = False
        self.lap_previous_signed = None

        self.lap_start_time = None
        self.race_started = False

        self.previous_x = None
        self.previous_y = None

        # =====================================
        # ROS SUBSCRIPTIONS
        # =====================================

        self.scan_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.lidar_callback,
            10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            10
        )

        # Ego subscribes to all three opponent odometry topics.
        if self.is_ego:

            self.opp1_sub = self.create_subscription(
                Odometry,
                '/opp_racecar/odom',
                lambda msg: self.opponent_odom_callback(msg, 'opp1'),
                10
            )

            self.opp2_sub = self.create_subscription(
                Odometry,
                '/opp2_racecar/odom',
                lambda msg: self.opponent_odom_callback(msg, 'opp2'),
                10
            )

            self.opp3_sub = self.create_subscription(
                Odometry,
                '/opp3_racecar/odom',
                lambda msg: self.opponent_odom_callback(msg, 'opp3'),
                10
            )

        # =====================================
        # DRIVE PUBLISHER
        # =====================================

        self.drive_pub = self.create_publisher(
            AckermannDriveStamped,
            self.drive_topic,
            10
        )

        self.get_logger().info(
            f'Dynamic controller started | '
            f'Drive: {self.drive_topic} | '
            f'Max speed: {self.max_speed} m/s | '
            f'Ego overtaking: {self.is_ego}'
        )

    # =====================================
    # QUATERNION TO YAW
    # =====================================

    def get_yaw(self, orientation):

        q = orientation

        siny_cosp = (
            2.0 * (q.w * q.z + q.x * q.y)
        )

        cosy_cosp = (
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        return math.atan2(
            siny_cosp,
            cosy_cosp
        )

    # =====================================
    # OPPONENT ODOMETRY
    # =====================================

    def opponent_odom_callback(self, msg, name):

        position = msg.pose.pose.position

        yaw = self.get_yaw(
            msg.pose.pose.orientation
        )

        self.opponent_states[name] = (
            float(position.x),
            float(position.y),
            float(yaw)
        )

    # =====================================
    # DETECT OPPONENT AHEAD
    # =====================================

    def detect_opponent_ahead(self):

        if not self.is_ego:
            return False

        if self.previous_x is None:
            return False

        # Ego position and heading.
        ego_x = self.previous_x
        ego_y = self.previous_y

        nearest = None
        nearest_distance = float('inf')

        for name, state in self.opponent_states.items():

            if state is None:
                continue

            opp_x, opp_y, opp_yaw = state

            dx = opp_x - ego_x
            dy = opp_y - ego_y

            # Convert world coordinates into Ego coordinates.
            # Forward is positive X.
            relative_x = (
                math.cos(self.current_ego_yaw) * dx
                + math.sin(self.current_ego_yaw) * dy
            )

            relative_y = (
                -math.sin(self.current_ego_yaw) * dx
                + math.cos(self.current_ego_yaw) * dy
            )

            distance = math.hypot(
                relative_x,
                relative_y
            )

            # Opponent must be ahead and near the racing line.
            if (
                relative_x > 0.5
                and relative_x < self.overtake_detection_distance
                and abs(relative_y) < self.overtake_lateral_limit
            ):

                if distance < nearest_distance:

                    nearest_distance = distance

                    nearest = {
                        'name': name,
                        'distance': distance,
                        'relative_x': relative_x,
                        'relative_y': relative_y,
                        'angle': math.atan2(
                            relative_y,
                            relative_x
                        )
                    }

        if nearest is None:

            self.current_opponent = None
            self.opponent_distance = float('inf')
            self.opponent_angle = 0.0

            self.overtake_active = False
            self.overtake_side = 0.0

            return False

        self.current_opponent = nearest['name']
        self.opponent_distance = nearest['distance']
        self.opponent_angle = nearest['angle']

        # Keep the chosen passing side while an opponent is ahead.
        if not self.overtake_active:

            self.overtake_side = 0.0

        self.overtake_active = True

        return True

    # =====================================
    # PUBLISH DRIVE
    # =====================================

    def publish_drive(self, speed, steering):

        speed = max(
            0.0,
            min(float(speed), self.max_speed)
        )

        steering = max(
            -self.max_steering_angle,
            min(
                float(steering),
                self.max_steering_angle
            )
        )

        msg = AckermannDriveStamped()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        msg.drive.speed = speed
        msg.drive.steering_angle = steering

        self.drive_pub.publish(msg)

    # =====================================
    # FIND GAPS
    # =====================================

    def find_gaps(self, free_mask):

        gaps = []

        inside_gap = False
        start = 0

        for i in range(len(free_mask)):

            if free_mask[i] and not inside_gap:

                start = i
                inside_gap = True

            elif not free_mask[i] and inside_gap:

                gaps.append((start, i - 1))
                inside_gap = False

        if inside_gap:

            gaps.append(
                (start, len(free_mask) - 1)
            )

        return gaps

    # =====================================
    # DISPARITY EXTENSION
    # =====================================

    def extend_disparities(self, ranges, angle_increment):

        result = ranges.copy()

        half_width = (
            self.vehicle_width / 2.0
            + self.safety_margin
        )

        for i in range(len(ranges) - 1):

            difference = abs(
                float(ranges[i + 1] - ranges[i])
            )

            if difference < self.disparity_threshold:
                continue

            if ranges[i] < ranges[i + 1]:

                close_index = i
                far_index = i + 1

            else:

                close_index = i + 1
                far_index = i

            close_distance = max(
                float(ranges[close_index]),
                0.1
            )

            extension_angle = math.atan2(
                half_width,
                close_distance
            )

            beam_count = int(
                extension_angle /
                max(abs(angle_increment), 1e-6)
            )

            if far_index > close_index:

                end = min(
                    len(result),
                    far_index + beam_count + 1
                )

                result[far_index:end] = np.minimum(
                    result[far_index:end],
                    close_distance
                )

            else:

                start = max(
                    0,
                    far_index - beam_count
                )

                result[start:far_index + 1] = np.minimum(
                    result[start:far_index + 1],
                    close_distance
                )

        return result

    # =====================================
    # SELECT OVERTAKING SIDE
    # =====================================

    def select_overtaking_side(self, ranges, angles):

        if not self.overtake_active:
            return

        # Do not change side repeatedly.
        if self.overtake_side != 0.0:
            return

        left_mask = (
            (angles >= 0.40)
            & (angles <= 1.10)
        )

        right_mask = (
            (angles <= -0.40)
            & (angles >= -1.10)
        )

        if np.any(left_mask):

            left_clearance = float(
                np.mean(ranges[left_mask])
            )

        else:

            left_clearance = 0.0

        if np.any(right_mask):

            right_clearance = float(
                np.mean(ranges[right_mask])
            )

        else:

            right_clearance = 0.0

        if left_clearance >= right_clearance:

            self.overtake_side = 1.0

        else:

            self.overtake_side = -1.0

        self.get_logger().info(
            f'Overtaking {self.current_opponent} | '
            f'Distance: {self.opponent_distance:.2f} m | '
            f'Side: {"LEFT" if self.overtake_side > 0 else "RIGHT"}'
        )

    # =====================================
    # CHOOSE BEST GAP
    # =====================================

    def choose_gap(self, gaps, processed, angles):

        best_gap = None
        best_score = -float('inf')

        for start, end in gaps:

            if end - start + 1 < self.min_gap_beams:
                continue

            gap_ranges = processed[start:end + 1]
            gap_angles = angles[start:end + 1]

            center_angle = float(
                (gap_angles[0] + gap_angles[-1]) / 2.0
            )

            gap_width = abs(
                float(gap_angles[-1] - gap_angles[0])
            )

            average_range = float(
                np.mean(gap_ranges)
            )

            center_range = float(
                np.max(gap_ranges)
            )

            score = (
                gap_width * 4.0
                + average_range * self.clearance_weight
                + center_range * 0.8
                - abs(center_angle) * self.center_weight
                - abs(
                    center_angle - self.previous_target
                ) * self.direction_weight
            )

            # Prefer the locked passing side.
            if self.is_ego and self.overtake_active:

                if center_angle * self.overtake_side > 0.05:

                    score += 5.0

                elif center_angle * self.overtake_side < -0.05:

                    score -= 2.0

            if score > best_score:

                best_score = score
                best_gap = (start, end)

        return best_gap

    # =====================================
    # CHOOSE TARGET
    # =====================================

    def choose_target(self, processed, angles, start, end):

        gap_ranges = processed[start:end + 1]
        gap_angles = angles[start:end + 1]

        if len(gap_ranges) == 0:
            return 0.0, 0.0

        center_index = len(gap_ranges) // 2

        left = max(
            0,
            center_index - 5
        )

        right = min(
            len(gap_ranges),
            center_index + 6
        )

        local_ranges = gap_ranges[left:right]
        local_angles = gap_angles[left:right]

        scores = []

        for distance, angle in zip(
            local_ranges,
            local_angles
        ):

            score = (
                float(distance) * 0.8
                - abs(float(angle)) * 1.5
                - abs(
                    float(angle) - self.previous_target
                ) * 2.0
            )

            # Small preference for the locked passing side.
            if self.is_ego and self.overtake_active:

                if angle * self.overtake_side > 0.0:
                    score += 1.0

            scores.append(score)

        best = int(
            np.argmax(scores)
        )

        return (
            float(local_angles[best]),
            float(local_ranges[best])
        )

    # =====================================
    # CALCULATE SAFE SPEED
    # =====================================

    def calculate_speed(
        self,
        steering,
        ranges,
        angles,
        target_distance
    ):

        # Speed reduction according to steering angle.
        turn_speed = np.interp(
            abs(steering),
            [
                0.0,
                0.02,
                0.04,
                0.06,
                0.10,
                0.14,
                0.18,
                0.24,
                0.32,
                0.42
            ],
            [
                30.0,
                27.0,
                23.0,
                19.0,
                15.0,
                12.0,
                10.0,
                8.0,
                5.5,
                3.0
            ]
        )

        # Distance in the direction of travel.
        path_angle = np.clip(
            steering * 0.8,
            -0.45,
            0.45
        )

        path_mask = (
            np.abs(angles - path_angle) <= 0.18
        )

        if np.any(path_mask):

            front_distance = float(
                np.min(ranges[path_mask])
            )

        else:

            front_distance = 0.0

        available_distance = max(
            front_distance - self.safety_distance,
            0.0
        )

        distance_speed = (
            math.sqrt(
                (
                    self.braking_acceleration
                    * self.reaction_time
                ) ** 2
                + 2.0
                * self.braking_acceleration
                * available_distance
            )
            - self.braking_acceleration
            * self.reaction_time
        )

        distance_speed = max(
            0.0,
            distance_speed
        )

        # Speed according to target distance.
        target_speed = np.interp(
            target_distance,
            [
                0.5,
                1.0,
                1.5,
                2.0,
                3.0,
                5.0,
                7.0,
                10.0,
                15.0,
                20.0,
                25.0,
                30.0
            ],
            [
                0.5,
                1.5,
                2.5,
                3.5,
                5.0,
                8.0,
                11.0,
                15.0,
                20.0,
                24.0,
                27.0,
                30.0
            ]
        )

        speed = min(
            self.max_speed,
            turn_speed,
            distance_speed,
            target_speed
        )

        return max(
            self.min_speed if speed > 0.0 else 0.0,
            speed
        )

    # =====================================
    # MAIN LIDAR CALLBACK
    # =====================================

    def lidar_callback(self, scan):

        raw = np.asarray(
            scan.ranges,
            dtype=np.float32
        )

        if len(raw) < 10:

            self.previous_speed = 0.0

            self.publish_drive(
                0.0,
                self.previous_steering
            )

            return

        sensor_max = scan.range_max

        if not np.isfinite(sensor_max) or sensor_max <= 0:

            sensor_max = self.max_range

        usable_range = min(
            self.max_range,
            float(sensor_max)
        )

        ranges = np.nan_to_num(
            raw,
            nan=0.0,
            posinf=usable_range,
            neginf=0.0
        )

        ranges = np.clip(
            ranges,
            0.0,
            usable_range
        )

        # Smooth LiDAR.
        kernel = np.ones(
            self.smoothing_window,
            dtype=np.float32
        ) / self.smoothing_window

        ranges = np.convolve(
            ranges,
            kernel,
            mode='same'
        )

        angles = (
            scan.angle_min
            + np.arange(len(ranges))
            * scan.angle_increment
        )

        # Front field of view.
        mask = (
            (angles >= -self.front_fov)
            & (angles <= self.front_fov)
        )

        roi = ranges[mask].copy()
        roi_angles = angles[mask]

        if len(roi) < 10:

            self.previous_speed = 0.0

            self.publish_drive(
                0.0,
                self.previous_steering
            )

            return

        roi = np.minimum(
            roi,
            min(
                self.lookahead_distance,
                usable_range
            )
        )

        # =================================
        # DETECT REAL OPPONENT USING ODOM
        # =================================

        self.detect_opponent_ahead()

        # Choose one passing side and keep it locked.
        self.select_overtaking_side(
            roi,
            roi_angles
        )

        # =================================
        # DISPARITY EXTENSION
        # =================================

        processed = self.extend_disparities(
            roi,
            scan.angle_increment
        )

        # =================================
        # FIND FREE GAPS
        # =================================

        free_mask = (
            processed >= self.min_gap_distance
        )

        # Block the opponent's actual angular sector.
        # This is only applied when odometry confirms
        # an opponent is ahead.
        if self.is_ego and self.overtake_active:

            block_half_angle = (
                math.atan2(
                    self.vehicle_width / 2.0
                    + self.safety_margin,
                    max(self.opponent_distance, 0.5)
                )
                + 0.025
            )

            block_half_angle = min(
                block_half_angle,
                0.55
            )

            opponent_mask = (
                np.abs(
                    roi_angles - self.opponent_angle
                )
                <= block_half_angle
            )

            free_mask[opponent_mask] = False

        gaps = self.find_gaps(
            free_mask
        )

        # =================================
        # SELECT BEST GAP
        # =================================

        best_gap = self.choose_gap(
            gaps,
            processed,
            roi_angles
        )

        if best_gap is None:

            self.previous_speed = 0.0

            self.publish_drive(
                0.0,
                self.previous_steering
            )

            return

        start, end = best_gap

        # =================================
        # SELECT TARGET
        # =================================

        target_angle, target_distance = self.choose_target(
            processed,
            roi_angles,
            start,
            end
        )

        target_angle = float(
            np.clip(
                target_angle,
                -self.max_steering_angle,
                self.max_steering_angle
            )
        )

        self.previous_target = target_angle

        # =================================
        # STEERING FILTER
        # =================================

        now = time.monotonic()

        dt = max(
            now - self.previous_time,
            0.001
        )

        self.previous_time = now

        filtered = (
            self.steering_alpha * target_angle
            + (1.0 - self.steering_alpha)
            * self.previous_steering
        )

        max_change = (
            self.max_steering_rate * dt
        )

        change = np.clip(
            filtered - self.previous_steering,
            -max_change,
            max_change
        )

        steering = (
            self.previous_steering + change
        )

        self.previous_steering = float(
            steering
        )

        # =================================
        # SPEED CONTROL
        # =================================

        target_speed = self.calculate_speed(
            steering,
            roi,
            roi_angles,
            target_distance
        )

        if target_speed < self.previous_speed:

            alpha = self.deceleration_alpha

        else:

            alpha = self.acceleration_alpha

        speed = (
            alpha * target_speed
            + (1.0 - alpha) * self.previous_speed
        )

        self.previous_speed = float(speed)

        self.publish_drive(
            speed,
            steering
        )

    # =====================================
    # ODOMETRY / LAP COUNTER
    # =====================================

    def odom_callback(self, msg):

        position = msg.pose.pose.position

        x = float(position.x)
        y = float(position.y)

        self.current_ego_yaw = self.get_yaw(
            msg.pose.pose.orientation
        )

        dx = x - self.start_x
        dy = y - self.start_y

        signed_distance = (
            dx * math.cos(self.start_yaw)
            + dy * math.sin(self.start_yaw)
        )

        lateral_distance = abs(
            -dx * math.sin(self.start_yaw)
            + dy * math.cos(self.start_yaw)
        )

        if not self.race_started:

            if self.previous_x is not None:

                movement = math.hypot(
                    x - self.previous_x,
                    y - self.previous_y
                )

                if movement > 0.01:

                    self.race_started = True
                    self.lap_start_time = time.monotonic()

                    self.get_logger().info(
                        'Race started!'
                    )

        if (
            signed_distance > 2.0
            and lateral_distance < 2.5
        ):

            self.lap_armed = True

        if self.lap_previous_signed is not None:

            crossed = (
                self.lap_previous_signed < 0.0
                and signed_distance >= 0.0
            )

            if (
                crossed
                and self.lap_armed
                and lateral_distance < 2.5
            ):

                self.lap_count += 1
                self.lap_armed = False

                now = time.monotonic()

                if self.lap_start_time is not None:

                    lap_time = (
                        now - self.lap_start_time
                    )

                    self.get_logger().info(
                        'Lap %d completed | Time: %.2f seconds'
                        % (self.lap_count, lap_time)
                    )

                self.lap_start_time = now

        self.lap_previous_signed = signed_distance

        self.previous_x = x
        self.previous_y = y


# =====================================
# MAIN
# =====================================

def main(args=None):

    rclpy.init(args=args)

    node = DynamicFollowGap()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        node.get_logger().info(
            'Dynamic controller stopped'
        )

    finally:

        node.publish_drive(
            0.0,
            0.0
        )

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()



