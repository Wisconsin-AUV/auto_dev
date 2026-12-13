"""
Filename: vehicle_manager.py
Author: Keiji Toriumi
Description: ROS2 node to wait for vehicle status and manage AUV operation
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped
from geographic_msgs.msg import GeoPointStamped


from mavros_msgs.srv import CommandBool
from mavros_msgs.srv import SetMode
from mavros_msgs.msg import State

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

        self.pose_sub = self.create_subscription(
            PoseStamped,
            '/mavros/local_position/pose',
            self.pose_callback,
            qos_profile_sensor_data
        )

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

        self.target_mode = "ALT_HOLD"
        self.target_armed = True

        # EKF needs to have a position set (without GPS) for relative positioning
        self.origin_lat = 67.0
        self.origin_lon = 69.0
        self.have_position = False

        # main loop (now also does the mode/arm retries)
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

        if self.state.armed:
            self.get_logger().info("Vehicle confirmed as armed")
            self.vehicle_ready = True
            self.arm_request_sent = False
        else:
            self.get_logger().warn("Arming failed")
            self.arm_request_sent = False  # allow retry

    def state_callback(self, msg):
        self.state = msg

    def pose_callback(self, msg):
        self.have_position = True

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

        # keep sending the origin until the EKF reports a position
        if not self.have_position:
            self.send_origin()

        # 1) disarm always goes first, whatever the mode is
        if self.state.armed and not self.target_armed:
            self.arm_vehicle(False)

        # 2) get into the target mode
        elif self.state.mode != self.target_mode:
            if self.target_mode == "GUIDED" and not self.have_position:
                self.get_logger().warn("GUIDED needs an EKF position, waiting...")
            else:
                self.set_mode(self.target_mode)

        # 3) mode is right: arm if we want to be armed
        elif not self.state.armed and self.target_armed:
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
