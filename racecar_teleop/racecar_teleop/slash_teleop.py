#!/usr/bin/env python
import rclpy
from rclpy.node import Node
import numpy as np
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist


def _map_controller_inputs(axes, buttons, controller_mapping):
    if controller_mapping == "f710_dinput":
        return axes[3], axes[0], buttons

    if controller_mapping == "xbox":
        xbox_buttons = [
            buttons[2],  # X: autopilot
            buttons[0],  # A: closed-loop control
            buttons[1],  # B: parking
            buttons[3],  # Y: reset encoder
            buttons[4],  # LB: deadman
            buttons[5],  # RB: open-loop control
            axes[2] < 0.0,  # LT: suppress command publishing
            axes[5] < 0.0,  # RT: fixed-position mode
            buttons[6],  # Back: reserved
            buttons[7],  # Start: reserved
            buttons[9],  # Left stick: fixed-speed mode
        ]
        return axes[4], axes[0], xbox_buttons

    if controller_mapping == "ps4":
        left_stick_x = axes[0]
        #left_stick_y = axes[1]
        #right_stick_x = axes[2]
        right_stick_y = axes[5]
        ps4_buttons = [
            buttons[0],  # Square: autopilot
            buttons[1],  # Cross: closed-loop control
            buttons[2],  # Circle: parking
            buttons[3],  # Triangle: reset encoder
            buttons[4],   # L1 deadman
            buttons[5],  # R1: open-loop control
            axes[3] < 0.0,  # L2: suppress command publishing
            axes[4] < 0.0,  # R2: fixed-position mode
            False, # Back: Not identified
            False, # Start: Not identified
            buttons[11],  # Left stick: fixed-speed mode (To be confirmed)
        ]
        return right_stick_y, left_stick_x, ps4_buttons

    raise ValueError(f"Unsupported controller mapping: {controller_mapping}")


#########################################
class Teleop(Node):
    """
    teleoperation
    """

    def __init__(self):

        super().__init__("Teleop")

        self.max_vel = self.declare_parameter("max_vel", 4.0).value
        self.max_volt = self.declare_parameter("max_volt", 8.0).value
        self.maxStAng = self.declare_parameter("max_angle", 40).value
        self.ps4 = self.declare_parameter("ps4", False).value
        self.controller_mapping = self.declare_parameter(
            "controller_mapping", "f710_dinput"
        ).value
        if self.controller_mapping not in ("f710_dinput", "xbox", "ps4"):
            raise ValueError(
                f"Unsupported controller mapping: {self.controller_mapping}"
            )

        self.cmd2rad = self.maxStAng * 2 * 3.1416 / 360
        self.joystickCompatibilityWarned = False

        self.pub_cmd = self.create_publisher(Twist, "ctl_ref", 1)

        # Always create subscribers last
        self.sub_joy = self.create_subscription(Joy, "joy", self.joy_callback, 1)

    #######################################

    def joy_callback(self, joy_msg):
        """ """
        min_axes = {
            "f710_dinput": 5 if self.ps4 else 4,
            "xbox": 6,
            "ps4": 11,
        }[self.controller_mapping]
        min_buttons = 14 if self.controller_mapping == "ps4" else 11
        if len(joy_msg.axes) < min_axes or len(joy_msg.buttons) < min_buttons:
            if not self.joystickCompatibilityWarned:
                self.get_logger().info(
                    f"slash_teleop: Received {self.controller_mapping} input "
                    "doesn't have enough axes and/or buttons. Will not warn again."
                )
                self.joystickCompatibilityWarned = True
            return

        self.joystickCompatibilityWarned = (
            False  # reset in case we switch mode on the gamepad
        )

        propulsion_user_input, steering_user_input, buttons = (
            _map_controller_inputs(
                joy_msg.axes, joy_msg.buttons, self.controller_mapping
            )
        )

        self.cmd_msg = Twist()

        # Software deadman switch
        # If left button is active
        if buttons[4]:

            # No button pressed (see below)
            # Closed-loop velocity, Open-loop steering, control mode = 0

            # If right button is active
            if buttons[5]:
                # Fully Open-Loop
                self.cmd_msg.linear.x = propulsion_user_input * self.max_volt  # [volts]
                self.cmd_msg.angular.z = steering_user_input * self.cmd2rad
                self.cmd_msg.linear.z = 1.0  # CtrlChoice

            elif buttons[10]:  # L3 (mode D)
                """
                GRO501-1: closed-loop velocity fixed @ X m/s, open-loop
                steering, where X is determined "on-site".
                """
                self.cmd_msg.linear.x = 2.0  # m/s
                self.cmd_msg.angular.z = steering_user_input * self.cmd2rad
                self.cmd_msg.linear.z = 0.0  # high-level mode

            # If right trigger is active
            elif buttons[7]:  # RT (mode D)
                """
                GRO501-1: closed-loop position fixed @ X m, open-loop
                steering, where X is determined "on-site".
                """
                self.cmd_msg.linear.x = 2.0  # [m]
                self.cmd_msg.angular.z = steering_user_input * self.cmd2rad
                self.cmd_msg.linear.z = 2.0  # CtrlChoice

            # If button A is active
            elif buttons[1]:
                # Closed-loop velocity, Closed-loop steering
                self.cmd_msg.linear.x = propulsion_user_input * self.max_vel  # [m/s]
                self.cmd_msg.angular.z = steering_user_input  # [m]
                self.cmd_msg.linear.z = 3.0  # Control mode

            # If button B is active
            elif buttons[2]:
                # Closed-loop position, Closed-loop steering
                self.cmd_msg.linear.x = propulsion_user_input  # [m]
                self.cmd_msg.angular.z = steering_user_input  # [m]
                self.cmd_msg.linear.z = 4.0  # Control mode

            # If button x is active
            elif buttons[0]:
                # Autopilot at a fixed 2 m/s, zero lateral ref (same high-level mode as A)
                self.cmd_msg.linear.x = 2.0  # [m/s]
                self.cmd_msg.angular.z = 0.0  # [m]
                self.cmd_msg.linear.z = 3.0  # Control mode

            # If button y is active
            elif buttons[3]:
                # Reset Encoder
                self.cmd_msg.linear.x = 0.0
                self.cmd_msg.angular.z = 0.0
                self.cmd_msg.linear.z = 6.0  # Control mode

            # If left trigger is active
            elif buttons[6]:
                # No ctl_ref msg published!
                return

            # If right joy pushed
            # elif(joy_msg.buttons[11]):
            #      # Template for a custom mode
            #     self.cmd_msg.linear.x  = 0.0
            #     self.cmd_msg.angular.z = 0.0
            #     self.cmd_msg.linear.z  = 7.0 # Control mode

            # If bottom arrow is active
            # elif(joy_msg.axes[7]):
            #     # Template for a custom mode
            #     self.cmd_msg.linear.x  = 0.0
            #     self.cmd_msg.angular.z = 0.0
            #     self.cmd_msg.linear.z  = 8.0 # Control mode

            # Defaults operation
            # No active button
            else:
                # Closed-loop velocity, Open-loop steering
                self.cmd_msg.linear.x = propulsion_user_input * self.max_vel  # [m/s]
                self.cmd_msg.angular.z = steering_user_input * self.cmd2rad
                self.cmd_msg.linear.z = 0.0  # Control mode

        # Deadman is un-pressed
        else:
            # All-stop
            self.cmd_msg.linear.x = 0.0
            self.cmd_msg.linear.y = 0.0
            self.cmd_msg.linear.z = -1.0
            self.cmd_msg.angular.x = 0.0
            self.cmd_msg.angular.y = 0.0
            self.cmd_msg.angular.z = 0.0

        # Publish cmd msg
        self.pub_cmd.publish(self.cmd_msg)


def main(args=None):
    rclpy.init(args=args)
    node = Teleop()
    rclpy.spin(node)
    rclpy.shutdown()


##############
if __name__ == "__main__":
    main()
