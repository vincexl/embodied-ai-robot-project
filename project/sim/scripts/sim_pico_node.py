#!/usr/bin/env python3
"""Simulated Pico 2 W: the sim presents exactly the real car's micro-ROS interface (SM-4, SM-6).

Claude-written, 2026-11-20. Logic lives in sim_pico_logic.py (unit-tested); this file is
only the ROS plumbing. Same topics, types and QoS as pico_fusion.c:

Subscribes  /pico/cmd_vel        geometry_msgs/Twist         best effort
            /pico/pen/cmd        std_msgs/Int32              reliable (0 up, 1 down, 2 home)
            /sim/joint_states    sensor_msgs/JointState      wheel angles from Gazebo
            /sim/imu_raw         sensor_msgs/Imu             Gazebo IMU
Publishes   /pico/wheel_ticks    std_msgs/Int32MultiArray    [left, right] total counts, 50 Hz, best effort
            /pico/imu/data       sensor_msgs/Imu             frame imu_link, 50 Hz, best effort
            /pico/drive/status   std_msgs/Int32MultiArray    [drive, battery_mV, pen_state,
                                                             pen_position], on change and every 1 s
            /sim/cmd_vel_gz      geometry_msgs/Twist         ramped command to the Gazebo motors
            /sim/pen_lift_cmd    std_msgs/Float64            pen carriage drop (m) for pen_lift_joint

Clock: the node clock. The launch runs every sim node with use_sim_time:=true (Gazebo's
/clock), as W3's system.launch.py does for the rest of the stack in mode:=sim; the IMU
stamp is set to now().
"""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64, Int32, Int32MultiArray

from sim_pico_logic import DriveControl, PenStage, TickCounter, pen_lift_m

# Firmware defaults (pico_fusion.c): 1-sigma uncertainty reported with each IMU message
ORIENTATION_STD_RAD = math.radians(2.0)
GYRO_STD = 0.02
ACCEL_STD = 0.30


def diag(variance: float) -> list[float]:
    return [variance, 0.0, 0.0, 0.0, variance, 0.0, 0.0, 0.0, variance]


class SimPico(Node):
    def __init__(self) -> None:
        super().__init__("sim_pico")
        self.declare_parameter("track", 0.1338)
        self.declare_parameter("battery_mv", 12000)
        self.declare_parameter("slip_std", 0.005)     # per-update wheel slip (odometry noise)
        self.declare_parameter("left_scale", 1.0)     # >1: left wheel counts too many
        self.declare_parameter("right_scale", 1.0)
        self.declare_parameter("seed", 0)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.battery_mv = int(p("battery_mv"))
        self.drive = DriveControl(track=float(p("track")))
        self.pen = PenStage()
        seed = int(p("seed"))
        self.ticks_left = TickCounter(slip_std=float(p("slip_std")), scale=float(p("left_scale")), seed=seed)
        self.ticks_right = TickCounter(slip_std=float(p("slip_std")), scale=float(p("right_scale")),
                                       seed=seed + 1)
        self.angles: tuple[float, float] | None = None
        self.last_status: list[int] | None = None
        self.next_status = 0.0
        self.log_index = 0

        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.ticks_pub = self.create_publisher(Int32MultiArray, "/pico/wheel_ticks", qos_profile_sensor_data)
        self.imu_pub = self.create_publisher(Imu, "/pico/imu/data", qos_profile_sensor_data)
        self.status_pub = self.create_publisher(Int32MultiArray, "/pico/drive/status", reliable)
        self.gz_cmd_pub = self.create_publisher(Twist, "/sim/cmd_vel_gz", 10)
        # Pen carriage height for Gazebo's pen_lift_joint (the pen is seen moving)
        self.pen_lift_pub = self.create_publisher(Float64, "/sim/pen_lift_cmd", 10)
        self.create_subscription(Twist, "/pico/cmd_vel", self.on_cmd_vel, qos_profile_sensor_data)
        self.create_subscription(Int32, "/pico/pen/cmd", self.on_pen_cmd, reliable)
        self.create_subscription(JointState, "/sim/joint_states", self.on_joints, qos_profile_sensor_data)
        self.create_subscription(Imu, "/sim/imu_raw", self.on_imu, qos_profile_sensor_data)

        self.pen.start(self.now())                 # power-on homing, as the firmware does
        self.create_timer(0.02, self.step)         # PUBLISH_PERIOD_MS 20
        self.get_logger().info("Simulated Pico ready: /pico/* topics as on the car")

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ----- callbacks -----
    def on_cmd_vel(self, msg: Twist) -> None:
        self.drive.command(msg.linear.x, msg.angular.z, self.now())

    def on_pen_cmd(self, msg: Int32) -> None:
        self.pen.command(int(msg.data), self.now())

    def on_joints(self, msg: JointState) -> None:
        pos = dict(zip(msg.name, msg.position))
        if "left_wheel_joint" in pos and "right_wheel_joint" in pos:
            self.angles = (pos["left_wheel_joint"], pos["right_wheel_joint"])

    def on_imu(self, msg: Imu) -> None:
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "imu_link"
        msg.orientation_covariance = diag(ORIENTATION_STD_RAD ** 2)
        msg.angular_velocity_covariance = diag(GYRO_STD ** 2)
        msg.linear_acceleration_covariance = diag(ACCEL_STD ** 2)
        self.imu_pub.publish(msg)

    # ----- 50 Hz step -----
    def step(self) -> None:
        now = self.now()
        v, w = self.drive.update(now)
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = v, w
        self.gz_cmd_pub.publish(cmd)
        self.pen.update(now)
        self.pen_lift_pub.publish(Float64(data=pen_lift_m(self.pen.position)))
        while self.log_index < len(self.pen.log):
            self.get_logger().info(self.pen.log[self.log_index])
            self.log_index += 1

        if self.angles is not None:
            ticks = Int32MultiArray()
            ticks.data = [self.ticks_left.update(self.angles[0]), self.ticks_right.update(self.angles[1])]
            self.ticks_pub.publish(ticks)

        # battery_mv is read every step so a scenario can lower it live (S7):
        #   ros2 param set /sim_pico battery_mv 10800
        self.battery_mv = int(self.get_parameter("battery_mv").value)
        status = [self.drive.status, self.battery_mv, self.pen.state(), self.pen.position]
        if status[0] != (self.last_status or [None])[0] or status[2] != (self.last_status or [0, 0, None])[2] \
                or now >= self.next_status:
            msg = Int32MultiArray()
            msg.data = status
            self.status_pub.publish(msg)
            self.last_status = status
            self.next_status = now + 1.0


def main() -> None:
    rclpy.init()
    node = SimPico()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
