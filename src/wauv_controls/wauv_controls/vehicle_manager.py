"""
Filename: vehicle_manager.py
Author: Keiji Toriumi
Description: ROS2 node to wait for vehicle status and manage AUV operation
"""
import time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped
from geographic_msgs.msg import GeoPointStamped
from mavros_msgs.srv import CommandBool
from mavros_msgs.srv import SetMode
from mavros_msgs.msg import State

POSITION_TIMEOUT = 2.0

class VehicleManager(Node):

    def __init__(self):
        super().__init__('vehicle_manager')

        # Publish the vehicle ready status
        self.ready_pub = self.create_publisher(
            Bool,
            '/wauv/vehicle_ready',
            10
        )

        # MAVROS service clients to AUV
        self.arm_client = self.create_client(
            CommandBool,
            '/mavros/cmd/arming'
        )

        self.mode_client = self.create_client(
            SetMode,
            '/mavros/set_mode'
        )

        self.state_sub = self.create_subscription(
            State,
            '/mavros/state',
            self.state_callback,
            10
        )

        # the EKF's position estimate. If this topic is publishing,
        # ArduSub has a position and will accept GUIDED.
        self.pose_sub = self.create_subscription(
            PoseStamped,
            '/mavros/local_position/pose',
            self.pose_callback,
            qos_profile_sensor_data
        )

        # there is no GPS underwater, so we tell the EKF where "zero" is.
        self.origin_pub = self.create_publisher(
            GeoPointStamped,
            '/mavros/global_position/set_gp_origin',
            10
        )

        self.get_logger().info("Waiting for MAVROS services...")
        self.arm_client.wait_for_service()
        self.mode_client.wait_for_service()
        self.get_logger().info("MAVROS services available")

        # track if the AUV is ready
        self.vehicle_ready = False

        # track AUV state
        self.state = State()

        # prevent repeated service spam
        self.mode_request_sent = False
        self.arm_request_sent = False

        # target state for vehicle, to be controlled externally
        self.declare_parameter('mode', 'ALT_HOLD')
        self.declare_parameter('armed', False)
        self.target_mode = self.get_parameter('mode').value
        self.target_armed = self.get_parameter('armed').value

        self.mode_pending = True
        self.arm_pending = True
        self.syncing = False

        # EKF origin
        self.origin_lat = 47.0
        self.origin_lon = 8.0
        self.last_pose_time = 0.0

        self.add_on_set_parameters_callback(self.param_callback)

        # main loop
        self.timer = self.create_timer(
            1.0,
            self.manager_loop
        )

    def set_mode(self, mode):
        req = SetMode.Request()
        req.custom_mode = mode

        future = self.mode_client.call_async(req)
        future.add_done_callback(self.mode_response)

    def mode_response(self, future):
        res = future.result()

        if self.state.mode == self.target_mode:
            self.get_logger().info(f"Mode confirmed {self.target_mode}")
        else:
            self.get_logger().warn("Mode request sent but not yet active")

    def arm_vehicle(self, value=True):
        req = CommandBool.Request()
        req.value = value  # True = arm, False = disarm

        future = self.arm_client.call_async(req)
        future.add_done_callback(self.arm_response)

    def arm_response(self, future):
        res = future.result()

        if res is not None and res.success:
            self.get_logger().info(f"Arm request accepted (armed={self.target_armed})")
        else:
            self.get_logger().warn("Arm request rejected, will retry")
        self.arm_request_sent = False  # allow retry

    # ---- parameter callback. It only changes the targets;
    # ---- manager_loop does the actual work on its next pass.
    def param_callback(self, params):
        if self.syncing:
            return SetParametersResult(successful=True)
        for p in params:
            if p.name == 'mode':
                self.target_mode = p.value
                self.mode_pending = True
            elif p.name == 'armed':
                self.target_armed = p.value
                self.arm_pending = True
        return SetParametersResult(successful=True)

    def follow(self, name, value):
        self.syncing = True
        self.set_parameters([Parameter(name, value=value)])
        self.syncing = False

    def state_callback(self, msg):
        self.state = msg

    def pose_callback(self, msg):
        self.last_pose_time = time.monotonic()

    def have_position(self):
        return time.monotonic() - self.last_pose_time < POSITION_TIMEOUT

    def send_origin(self):
        msg = GeoPointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.position.latitude = self.origin_lat
        msg.position.longitude = self.origin_lon
        msg.position.altitude = 0.0
        self.origin_pub.publish(msg)

    def manager_loop(self):
        # wait for FCU connection
        if not self.state.connected:
            self.get_logger().info("Waiting for FCU...")
            return

        # send the origin every second. ArduSub keeps the first one and ignores
        # the rest. Don't stop when a position shows up: with ZED odometry the
        # EKF can report a position before it has an origin, and 4.8 won't arm
        # without one.
        self.send_origin()

        if self.state.mode == self.target_mode:
            self.mode_pending = False
        if self.state.armed == self.target_armed:
            self.arm_pending = False

        # 1) disarm always goes first, whatever the mode is
        if self.state.armed and not self.target_armed:
            self.arm_vehicle(False)

        # 2) get into the target mode
        elif self.state.mode != self.target_mode:
            if not self.mode_pending:
                self.get_logger().warn(f"Vehicle changed to {self.state.mode}; following it")
                self.target_mode = self.state.mode
                self.follow('mode', self.target_mode)
            # GUIDED is rejected without a position, so don't spam it
            elif self.target_mode == "GUIDED" and not self.have_position():
                self.get_logger().warn("GUIDED needs an EKF position, check ZED/EKF, waiting...")
            else:
                self.set_mode(self.target_mode)

        # 3) mode is right: arm if we want to be armed
        elif not self.state.armed and self.target_armed:
            if not self.arm_pending:
                self.get_logger().warn("Vehicle disarmed on its own; set armed true to re-arm")
                self.target_armed = False
                self.follow('armed', False)
            else:
                self.arm_vehicle(True)

        self.vehicle_ready = (
            self.state.connected and
            self.state.armed and
            self.state.mode == self.target_mode
        )

        msg = Bool()
        msg.data = self.vehicle_ready
        self.ready_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)

    node = VehicleManager()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()