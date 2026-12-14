"""
gate_task.py: drive through the gate in GUIDED.
Run after the launch file is up:  ros2 run wauv_controls gate_task

START -> DIVE -> SEARCH -> APPROACH -> PASS -> SURFACE -> DONE
Leaving GUIDED (/wauv/hold or /wauv/disarm) at any point -> DONE, stop sending commands.
ZED odometry stops for ODOM_TIMEOUT -> /wauv/hold, DONE (the pilot drives).
"""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger
from geometry_msgs.msg import Vector3, PoseStamped
from nav_msgs.msg import Odometry
from mavros_msgs.msg import PositionTarget, State

DEPTH = 1.5          # m, target depth
SEARCH_TURN = 0.25   # rad/s while searching
FORWARD = 0.3        # m/s toward the gate
PASS_DIST = 1.5      # m, closer than this the camera loses the gate
PASS_TIME = 6.0      # s driving straight through
SEARCH_TIME = 60.0   # s, give up and surface
ODOM_TIMEOUT = 5.0   # s without ZED odometry -> hand back to the pilot


class GateTask(Node):

    def __init__(self):
        super().__init__('gate_task')
        self.cmd_pub = self.create_publisher(PositionTarget, '/mavros/setpoint_raw/local', 10)
        self.create_subscription(State, '/mavros/state', self.state_cb, 10)
        self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.pose_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/mavros/odometry/out', self.odom_cb, 10)  # ZED, from yolo_detector
        self.create_subscription(Vector3, 'vision/gate_raw', self.gate_cb, 10)
        self.engage = self.create_client(Trigger, '/wauv/engage')
        self.hold = self.create_client(Trigger, '/wauv/hold')

        self.mav = State()
        self.depth = 0.0
        self.gate = None
        self.gate_time = 0.0
        self.odom_time = 0.0
        self.state = 'START'
        self.state_time = time.time()
        self.pass_count = 0
        self.create_timer(0.05, self.loop)  # 20 Hz

    def state_cb(self, msg):
        self.mav = msg

    def pose_cb(self, msg):
        self.depth = -msg.pose.position.z  # EKF z is up, 0 = surface (baro zeroed at boot)

    def odom_cb(self, msg):
        self.odom_time = time.time()

    def gate_cb(self, msg):
        self.gate = msg  # x forward, y left, z up (m)
        self.gate_time = time.time()

    def loop(self):
        if self.state == 'DONE':
            return

        now = time.time()
        t = now - self.state_time                 # seconds in this state
        see_gate = now - self.gate_time < 1.0
        guided = self.mav.armed and self.mav.mode == 'GUIDED'

        # Each state sets these. Default: stay still and hold DEPTH.
        forward = 0.0
        turn = 0.0
        up = max(-0.4, min(0.4, 0.8 * (self.depth - DEPTH)))  # too deep -> go up
        next_state = self.state

        if self.state == 'START':
            if guided:
                next_state = 'DIVE'
            elif t > 2.0:  # ask every 2 s (refused until the EKF has a position)
                self.engage.call_async(Trigger.Request())
                self.state_time = now

        elif not guided:
            self.get_logger().warn('Left GUIDED: pilot has control')
            next_state = 'DONE'

        elif now - self.odom_time > ODOM_TIMEOUT:
            # GUIDED would keep driving on IMU dead-reckoning. ALT_HOLD holds depth instead.
            self.get_logger().warn('ZED odometry lost: holding, pilot has control')
            self.hold.call_async(Trigger.Request())
            next_state = 'DONE'

        elif self.state == 'DIVE':
            if abs(self.depth - DEPTH) < 0.15:
                next_state = 'SEARCH'

        elif self.state == 'SEARCH':
            turn = SEARCH_TURN
            if see_gate:
                next_state = 'APPROACH'
            elif t > SEARCH_TIME:
                next_state = 'SURFACE'

        elif self.state == 'APPROACH':
            if self.gate.x < PASS_DIST:
                next_state = 'PASS'
            elif not see_gate:
                next_state = 'SEARCH'
            else:
                angle = math.atan2(self.gate.y, self.gate.x)  # + = gate on the left
                turn = max(-0.5, min(0.5, 0.8 * angle))
                if abs(angle) < 0.2:  # only drive forward when roughly centred
                    forward = FORWARD

        elif self.state == 'PASS':
            forward = FORWARD
            if t > PASS_TIME:
                if self.pass_count >= 2:
                    next_state = 'SURFACE'
                    self.pass_count = 0
                else:
                    next_state = 'DIVE'
                    self.pass_count += 1
                    self.get_logger().info(f'PASS COUNT: {self.pass_count}')

        elif self.state == 'SURFACE':
            up = 0.3
            if self.depth < 0.3:
                self.hold.call_async(Trigger.Request())
                next_state = 'DONE'

        # Send the velocity command (only while we are in control)
        if guided and next_state != 'DONE':
            cmd = PositionTarget()
            cmd.coordinate_frame = 8  # body frame
            cmd.type_mask = 1991      # xyz velocity + yaw rate only
            cmd.velocity.x = float(forward)
            cmd.velocity.z = float(up)
            cmd.yaw_rate = float(turn)
            self.cmd_pub.publish(cmd)

        if next_state != self.state:
            self.get_logger().info(f'{self.state} -> {next_state}')
            self.state = next_state
            self.state_time = now


def main():
    # NO: otherwise Ctrl-C shuts ROS down before the stop below can be sent
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = GateTask()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # ArduSub keeps the last yaw rate forever (only velocity times out),
        # so send all-zero commands before exiting.
        stop = PositionTarget()
        stop.coordinate_frame = 8
        stop.type_mask = 1991
        for _ in range(5):
            node.cmd_pub.publish(stop)
            time.sleep(0.05)
        rclpy.shutdown()


if __name__ == '__main__':
    main()
