#!usr/bin/env python3

"""
This node drives the turtle around a square with corners at 
(2,2), (9,2), (9,9), (2,9).

Start: (5.5, 5.5). The turtle first goes straight right to (9, 5.5), then up to (9,9)
and loops the square counter-clockwise forever.

Each corner is handled in two phases:
  TURN  - rotate in place (no forward motion) until the heading points at the next
          corner, within ANGLE_TOL radians. This gives a clean 90-degree corner.
  DRIVE - move straight to the corner, making small heading corrections on the way.

Run (ROS 2):
  ros2 run turtlesim turtlesim_node
  python3 square_turtle.py
"""

import rclpy
from rclpy.node import Node
from turtlesim.msg import Pose
from geometry_msgs.msg import Twist
import math

CORNERS = [(9.0, 5.5), (9.0, 9.0), (2.0, 9.0), (2.0, 2.0), (9.0, 2.0)]   #(x,y)

ANGLE_TOL = 0.01      # rad - "perpendicular enough" to stop turning
DIST_TOL = 0.02       # m   - "at the corner"
K_ANG = 4.0           # turning gain
K_LIN = 1.5           # forward gain
MAX_ANG = 2.0         # rad/s
MAX_LIN = 2.0         # m/s
LOOP_START = 1

def wrap(angle): # To keep the angles read between -pi and pi
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))

def clamp(v, lo, hi): # To constrain the gains between the negative & positive Max values.
    return max(lo, min(hi, v))

class TurtleControllerNode(Node):

    def __init__(self):
        super().__init__("draw_square")
        self.cmd_vel_publisher = self.create_publisher(
            Twist, "turtle1/cmd_vel", 10
        )
        self.pose_subscriber_ = self.create_subscription(
            Pose, "/turtle1/pose", self.pose_cb,10
        )
        self.pose = None
        self.idx = 0 # index of corner headed to
        self.state = 'TURN' # turtle state
        self.create_timer(0.02, self.pose_callback) # 50 Hz
        self.get_logger().info("Turtle controller has been started")

    def pose_cb(self, msg):
        self.pose = msg

    def pose_callback(self):
        if self.pose is None:
            return

        tx, ty = CORNERS[self.idx]
        dx = tx - self.pose.x
        dy = ty - self.pose.y
        dist = math.hypot(dx, dy)
        target_heading = math.atan2(dy, dx)
        err = wrap(target_heading - self.pose.theta)

        cmd = Twist()

        if self.state == 'TURN':
            if abs(err) < ANGLE_TOL:
                self.state = 'DRIVE' # aligned: stop turning
            else:
                cmd.angular.z = clamp(K_ANG * err, -MAX_ANG, MAX_ANG)

        elif self.state == 'DRIVE':
            if dist < DIST_TOL:
                self.idx += 1
                if self.idx >= len(CORNERS):
                    self.idx = LOOP_START
                self.state = 'TURN'
                self.get_logger().info(f'Reached corner, next: {CORNERS[self.idx]}')
            else:
                cmd.linear.x = clamp(K_LIN * dist, 0.0, MAX_LIN)
                # small steering correction; skip it right at the corner where atan2 becomes noisy
                if dist > 0.1:
                    cmd.angular.z = clamp(K_ANG * err, -MAX_ANG, MAX_ANG)
        
        self.cmd_vel_publisher.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = TurtleControllerNode()
    rclpy.spin(node)
    rclpy.shutdown()