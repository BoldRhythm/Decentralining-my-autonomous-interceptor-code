#!/usr/bin/env python3

import math
import time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    QoSReliabilityPolicy,
    QoSHistoryPolicy,
    QoSDurabilityPolicy
)

from px4_msgs.msg import (
    VehicleStatus,
    VehicleLocalPosition,
    OffboardControlMode,
    VehicleCommand,
    TrajectorySetpoint
)

from geometry_msgs.msg import Point, Vector3

SETPOINT_RATE_HZ = 200.0
SETPOINT_WARMUP_COUNT = 200  # 1 s at 200 Hz before requesting Offboard

class ARM(Node):
    def __init__(self):
        super().__init__('ARM')

        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5
        )

        # PARAMETERS
        self.declare_parameter("instance", 1)
        self.declare_parameter("mav_sys_id", 2)
        
        self.instance = self.get_parameter("instance").value
        self.mav_sys_id = self.get_parameter("mav_sys_id").value

        self.prefix = f"/px4_{self.instance}"

        # PUBLISHERS
        self.ctrl_mode_pub = self.create_publisher(
            OffboardControlMode,
            f"{self.prefix}/fmu/in/offboard_control_mode",
            qos
        )

        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint,
            f"{self.prefix}/fmu/in/trajectory_setpoint",
            qos
        )

        self.cmd_pub = self.create_publisher(
            VehicleCommand,
            f"{self.prefix}/fmu/in/vehicle_command",
            qos
        )

        # SUBSCRIPTIONS

        self.create_subscription(
            VehicleStatus,
            f"{self.prefix}/fmu/out/vehicle_status_v4",
            self.status_cb,
            qos
        )

        # STATE
        self.status = VehicleStatus()
        self.armed = False
        self.position = VehicleLocalPosition()
        self.offboard_counter = 0

        # CONTROL STATE
        self.phase = "WARMUP"

        # TIMER
        self.create_timer(
            1.0 / SETPOINT_RATE_HZ,
            self.loop
        )

    # CALLBACKS

    def status_cb(self, msg):
        self.status = msg
        self.armed = (
            msg.arming_state == VehicleStatus.ARMING_STATE_ARMED
        )

    # helpers

    def micros(self): # TIMESTAMP
        return int(
            self.get_clock().now().nanoseconds / 1000
        )

    # TRAJECTORY SETPOINT
    def publish_setpoint(
        self,
        vx,
        vy,
        vz,
        yawspeed
    ):
        msg = TrajectorySetpoint()
        msg.timestamp = self.micros()
        # Position unused
        msg.position = [
            float('nan'),
            float('nan'),
            float('nan')
        ]
        # Velocity control
        msg.velocity = [
            float(vx),
            float(vy),
            float(vz)
        ]
        # Acceleration unused
        msg.acceleration = [
            float('nan'),
            float('nan'),
            float('nan')
        ]
        # Jerk unused
        msg.jerk = [
            float('nan'),
            float('nan'),
            float('nan')
        ]
        # We don't want absolute yaw.
        msg.yaw = float('nan')
        # We want a yaw rate.
        msg.yawspeed = float(yawspeed)
        self.setpoint_pub.publish(msg)

    # VEHICLE COMMAND
    def publish_cmd(
        self,
        cmd,
        **params
    ):
        msg = VehicleCommand()
        msg.timestamp = self.micros()
        msg.command = cmd
        msg.target_system = self.mav_sys_id
        msg.target_component = 1
        msg.source_system = self.mav_sys_id
        msg.source_component = 1
        msg.from_external = True
        for parameter in [
            "param1",
            "param2",
            "param3",
            "param4",
            "param5",
            "param6",
            "param7"
        ]:
            setattr(
                msg,
                parameter,
                params.get(parameter, 0.0)
            )
        self.cmd_pub.publish(msg)

    # OFFBOARD MODE

    def publish_mode(self):
        msg = OffboardControlMode()
        msg.timestamp = self.micros()
        # Select the active Offboard interface.
        # Velocity mode is used for warmup/takeoff; body-rate mode is used for tracking.
        msg.position = False
        msg.velocity = self.control_mode == "velocity"
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = self.control_mode == "body_rate"
        self.ctrl_mode_pub.publish(msg)
    
    # main loop
    def loop(self):
        self.control_mode = "velocity"
        self.publish_mode()

        # PHASE 1: WARMUP
        if self.offboard_counter < SETPOINT_WARMUP_COUNT:
            self.phase = "WARMUP"
            self.publish_setpoint(
                0.0,
                0.0,
                0.0,
                0.0
            )
            self.offboard_counter += 1
            return
        
        # PHASE 2: ENTER OFFBOARD + ARM
        if self.phase == "WARMUP":
            self.phase = "OFFBOARD_REQUEST"
            self.get_logger().info(
                "Warmup complete. Requesting OFFBOARD."
            )

        if self.phase == "OFFBOARD_REQUEST":
            # Keep sending a valid velocity setpoint.
            self.publish_setpoint(
                0.0,
                0.0,
                0.0,
                0.0
            )

        # Request OFFBOARD.

            if (
                self.status.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD
            ):
                self.publish_cmd(
                    VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                    param1=1.0,
                    param2=6.0
                )
                self.get_logger().info(
                    "OFFBOARD command sent.",
                    throttle_duration_sec=1.0
                )
                return

            # PX4 accepted OFFBOARD.
            self.get_logger().info(
                "OFFBOARD accepted."
            )
            self.phase = "ARM"
            return

        # PHASE 3: ARM
        if self.phase == "ARM":
            self.publish_setpoint(
                0.0,
                0.0,
                0.0,
                0.0
            )

            if not self.armed:
                self.publish_cmd(
                    VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                    param1=1.0
                )
                self.get_logger().info(
                    "ARM command sent.",
                    throttle_duration_sec=1.0
                )
                return

            # PX4 reports armed.
            self.get_logger().info(
                "Vehicle ARMED and ready for TAKEOFF."
            )
            self.phase = "TAKEOFF"
            return

def main(args=None):
    rclpy.init(args=args)
    node = ARM()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info(
            "ARM node shutting down."
        )
    finally:
        node.destroy_node()
        # ROS 2 may already have shut down its context after Ctrl-C.
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()