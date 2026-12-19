#!/usr/bin/env python3
"""Turtlesim controller covering assignments 1-4.

A1: drive in a circle, speed depends on the x coordinate (pose subscriber + cmd_vel publisher)
A2: service client on /turtle1/set_pen, called only when the turtle changes side
A3: service server (std_srvs/SetBool) to start/stop the turtle
A4: color_1, color_2 and turtle_velocity are ROS 2 parameters
"""
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node

from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool
from turtlesim.msg import Pose
from turtlesim.srv import SetPen

SIDE_THRESHOLD = 5.5   # x value dividing the left and right halves of the screen
PEN_WIDTH = 3


class TurtleController(Node):

    def __init__(self):
        super().__init__('turtle_controller')

        # --- A4: parameters (validation callback registered before declaring) ---
        self.add_on_set_parameters_callback(self.callback_parameters)
        self.declare_parameter('color_1', [255, 0, 0])   # right side: red
        self.declare_parameter('color_2', [0, 255, 0])   # left side: green
        self.declare_parameter('turtle_velocity', 1.0)   # left side; right = 2x

        # --- State ---
        self.is_active_ = True      # A3: start/stop flag
        self.is_right_ = None       # A2: last known side (None = unknown yet)

        # --- A1: publisher and subscriber ---
        self.cmd_vel_pub_ = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.pose_sub_ = self.create_subscription(
            Pose, '/turtle1/pose', self.callback_pose, 10)

        # --- A2: pen service client ---
        self.set_pen_client_ = self.create_client(SetPen, '/turtle1/set_pen')

        # --- A3: start/stop service server ---
        self.activate_server_ = self.create_service(
            SetBool, 'activate_turtle', self.callback_activate)

        self.get_logger().info('Turtle controller started.')

    # ------------------------------------------------------------------ A1 + A2 + A3
    def callback_pose(self, pose: Pose):
        is_right = pose.x >= SIDE_THRESHOLD

        # A2: only call the service when the turtle crosses to the other side
        if is_right != self.is_right_:
            color_param = 'color_1' if is_right else 'color_2'
            r, g, b = self.get_parameter(color_param).value
            if self.call_set_pen(r, g, b):
                self.is_right_ = is_right   # only remember the side if the call was sent

        # A3: no velocity command while inactive (turtlesim stops by itself ~1 s later)
        if not self.is_active_:
            return

        # A1 + A4: left side uses the base speed, right side uses twice that
        base = self.get_parameter('turtle_velocity').value
        speed = 2.0 * base if is_right else base

        cmd = Twist()
        cmd.linear.x = speed
        cmd.angular.z = speed
        self.cmd_vel_pub_.publish(cmd)

    # ------------------------------------------------------------------ A2
    def call_set_pen(self, r: int, g: int, b: int) -> bool:
        if not self.set_pen_client_.service_is_ready():
            self.get_logger().warn('/turtle1/set_pen not available yet, will retry.')
            return False

        request = SetPen.Request()
        request.r = int(r)
        request.g = int(g)
        request.b = int(b)
        request.width = PEN_WIDTH
        request.off = 0

        future = self.set_pen_client_.call_async(request)
        future.add_done_callback(self.callback_set_pen_done)
        return True

    def callback_set_pen_done(self, future):
        try:
            future.result()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'set_pen call failed: {e}')

    # ------------------------------------------------------------------ A3
    def callback_activate(self, request: SetBool.Request, response: SetBool.Response):
        self.is_active_ = request.data
        response.success = True
        response.message = 'Turtle activated' if self.is_active_ else 'Turtle deactivated'
        self.get_logger().info(response.message)
        return response

    # ------------------------------------------------------------------ A4
    def callback_parameters(self, params):
        for p in params:
            if p.name in ('color_1', 'color_2'):
                value = list(p.value) if p.value is not None else []
                if len(value) != 3 or not all(0 <= c <= 255 for c in value):
                    return SetParametersResult(
                        successful=False,
                        reason=f'{p.name} must be [r, g, b] with values in 0-255')
                # force a pen update on the next pose so a live change shows up
                self.is_right_ = None
            elif p.name == 'turtle_velocity':
                if p.value < 0.0:
                    return SetParametersResult(
                        successful=False, reason='turtle_velocity must be >= 0')
        return SetParametersResult(successful=True)


def main(args=None):
    rclpy.init(args=args)
    node = TurtleController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
