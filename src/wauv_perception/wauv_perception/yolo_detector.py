import faulthandler
import socket
import os
import threading
import time
import traceback
import cv2  # noqa: E402
import numpy as np  # noqa: E402
import pyzed.sl as sl
import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.time import Time
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
from ament_index_python.packages import get_package_share_directory

faulthandler.enable()  # print Python stack on segfault

LAPTOP_ADDR = ('192.168.137.1', 5000)
STREAM_SIZE = (640, 360)
JPEG_QUALITY = 70

GREEN = (0, 255, 0)
RED = (0, 0, 255)
GATE_CLASS = 0   # gate_sos (1 = gate_hammer, 2 = bins, 3 = bin_blood, 4 = bin_fire)

CAMERA_FPS = 30
MAX_LAT_S = 0.150        # frame older than this = backlog -> skip heavy work so the queue drains
SETTLE_S = 2.0           # don't publish odometry until tracking has been OK this long
STREAM_EVERY = 3         # send every Nth frame to the laptop (30/3 = 10 Hz)

# Fixed measurement noise sent to the EKF. ZED's own covariance is accumulated drift
# (it only grows), which is the wrong quantity for the EKF. Tune these, not the ZED values.
POS_VAR = 0.01           # m^2   -> 10 cm sigma
ANG_VAR = 0.0025         # rad^2 -> ~3 deg sigma
POSE_COV = np.diag([POS_VAR] * 3 + [ANG_VAR] * 3).flatten().tolist()


class YoloDetectorZedNative(Node):
    def __init__(self):
        super().__init__('yolo_detector')
        self.zed = sl.Camera()

        # ---- Parameters ----
        self.svo_file = self.declare_parameter('svo_file', '').value
        self.yolo = self.declare_parameter('yolo', True).value
        self.vslam = self.declare_parameter('vslam', True).value
        self.model_name = self.declare_parameter('model', 'gate_bins_v1.onnx').value
        self.stream = self.declare_parameter('stream', True).value
        self.get_logger().info(
            f'svo_file="{self.svo_file}" yolo={self.yolo} vslam={self.vslam} '
            f'model={self.model_name} stream={self.stream}')

        init_params = sl.InitParameters()
        init_params.depth_mode = sl.DEPTH_MODE.NEURAL_LIGHT
        init_params.coordinate_units = sl.UNIT.METER
        # ROS convention (REP-103): x forward, y left, z up.
        init_params.coordinate_system = sl.COORDINATE_SYSTEM.RIGHT_HANDED_Z_UP_X_FWD
        init_params.depth_maximum_distance = 8.0
        init_params.camera_fps = CAMERA_FPS
        init_params.camera_resolution = sl.RESOLUTION.SVGA
        if self.svo_file:
            init_params.set_from_svo_file(self.svo_file)
            init_params.svo_real_time_mode = True

        self.output_path = "data/"
        self.recordingParameters = sl.RecordingParameters()
        self.recordingParameters.compression_mode = sl.SVO_COMPRESSION_MODE.H264
        os.makedirs(self.output_path, exist_ok=True)
        self.recordingParameters.video_filename = os.path.join(
            self.output_path, time.strftime('run_%Y%m%d_%H%M%S.svo2'))

        err = self.zed.open(init_params)
        if err != sl.ERROR_CODE.SUCCESS:
            raise RuntimeError(f'Camera Open Error: {err}')
        res = self.zed.get_camera_information().camera_configuration.resolution
        self.get_logger().info(f'{res.width}x{res.height}')
        # Scale factors from camera image -> stream image (boxes drawn after resize).
        self.sx = STREAM_SIZE[0] / res.width
        self.sy = STREAM_SIZE[1] / res.height

        # Positional tracking (VSLAM). Must be enabled BEFORE object detection.
        if self.vslam:
            tracking_params = sl.PositionalTrackingParameters()
            tracking_params.enable_imu_fusion = True
            tracking_params.set_floor_as_origin = False
            tracking_params.enable_area_memory = False
            tracking_params.set_gravity_as_origin = True     # world z = up (start the sub level!)
            tracking_params.mode = sl.POSITIONAL_TRACKING_MODE.GEN_3
            err = self.zed.enable_positional_tracking(tracking_params)
            if err != sl.ERROR_CODE.SUCCESS:
                raise RuntimeError(f'Positional Tracking Enable Error: {err}')
        else:
            self.get_logger().info('VSLAM disabled: no odometry published')

        # Don't write a duplicate .svo2 when playing a recording.
        if not self.svo_file:
            err = self.zed.enable_recording(self.recordingParameters)
            if err != sl.ERROR_CODE.SUCCESS:
                raise RuntimeError(f'Recording Enable Error: {err}')
        self.pose = sl.Pose()
        self.cam_pose = sl.Pose()
        self.last_track_state = None
        self.ok_since = None

        # ---- YOLO (only loaded when yolo:=true) ----
        if self.yolo:
            package_share = get_package_share_directory('wauv_perception')
            onnx_path = os.path.join(package_share, 'models', self.model_name)
            if not os.path.exists(onnx_path):
                raise FileNotFoundError(f'ONNX file not found at: {onnx_path}')

            self.get_logger().info(f'Loading {onnx_path} into ZED TensorRT...')
            obj_param = sl.ObjectDetectionParameters()
            obj_param.detection_model = sl.OBJECT_DETECTION_MODEL.CUSTOM_YOLOLIKE_BOX_OBJECTS
            obj_param.custom_onnx_file = onnx_path
            obj_param.enable_tracking = False
            obj_param.enable_segmentation = False
            err = self.zed.enable_object_detection(obj_param)
            if err != sl.ERROR_CODE.SUCCESS:
                raise RuntimeError(f'Object Detection Enable Error: {err}')
            self.get_logger().info('ZED YOLO TensorRT Engine Ready!')

            self.od_runtime_params = sl.CustomObjectDetectionRuntimeParameters()
            self.od_runtime_params.object_detection_properties.detection_confidence_threshold = 50
            self.objects = sl.Objects()
            self.gate_pub = self.create_publisher(Vector3, 'vision/gate_raw', 10)
        else:
            self.get_logger().info('YOLO disabled: odometry + stream only')

        self.runtime_params = sl.RuntimeParameters()
        self.runtime_params.measure3D_reference_frame = sl.REFERENCE_FRAME.CAMERA

        self.image = sl.Mat()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if self.vslam:
            self.odom_pub = self.create_publisher(Odometry, '/mavros/odometry/out', 10)

        # Stats, printed once per second by the executor (main thread)
        self.n_pub = self.n_stale = self.n_err = 0

        # The grab loop runs in its own thread at camera rate. No other grab() caller!
        self.frame_i = 0
        self.running = True
        self.grab_thread = threading.Thread(target=self.grab_loop, daemon=True)
        self.grab_thread.start()

    # ---------------- loop ----------------
    def grab_loop(self):
        while self.running and rclpy.ok():
            try:
                self.process_frame()
            except Exception:
                # Never let one bad frame kill the thread silently (VO would just stop).
                self.n_err += 1
                self.get_logger().error(traceback.format_exc())
                time.sleep(0.05)


    def process_frame(self):
        err = self.zed.grab(self.runtime_params)
        if err == sl.ERROR_CODE.END_OF_SVOFILE_REACHED:
            # Loop the recording and reset tracking so odometry doesn't jump.
            self.get_logger().info('End of SVO, looping to frame 0')
            self.zed.set_svo_position(0)
            if self.vslam:
                self.zed.reset_positional_tracking(sl.Transform())
                self.ok_since = None
            return
        if err != sl.ERROR_CODE.SUCCESS:
            return

        # Stale frame -> skip the heavy work so the next grab comes sooner and the queue drains.
        # Tracking still runs inside grab(), so nothing is lost for VSLAM.
        lat_s = (self.zed.get_timestamp(sl.TIME_REFERENCE.CURRENT).get_nanoseconds()
                 - self.zed.get_timestamp(sl.TIME_REFERENCE.IMAGE).get_nanoseconds()) / 1e9
        if lat_s > MAX_LAT_S:
            self.n_stale += 1
            return

        if self.vslam:
            self.publish_pose()          # the ONLY place odometry is published
        draws = self.run_yolo() if self.yolo else []
        self.frame_i += 1
        if self.stream and self.frame_i % STREAM_EVERY == 0:
            self.send_stream(draws)

    # ---------------- odometry ----------------
    def publish_pose(self):
        state = self.zed.get_position(self.pose, sl.REFERENCE_FRAME.WORLD)
        if state != self.last_track_state:
            self.get_logger().info(f'Tracking state: {state}')
            self.last_track_state = state
        if state != sl.POSITIONAL_TRACKING_STATE.OK:
            self.ok_since = None
            return
        now = time.monotonic()
        if self.ok_since is None:
            self.ok_since = now
        if now - self.ok_since < SETTLE_S:
            return                       # let gravity alignment settle before the EKF sees it

        t = self.pose.get_translation(sl.Translation()).get()
        q = self.pose.get_orientation(sl.Orientation()).get()

        msg = Odometry()
        msg.header.stamp = Time(nanoseconds=self.pose.timestamp.get_nanoseconds()).to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = map(float, t)
        (msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
         msg.pose.pose.orientation.z, msg.pose.pose.orientation.w) = map(float, q)
        msg.pose.covariance = POSE_COV # not using zed sdk's covariance cause it was literally at like fucking 6 meters in logs

        self.zed.get_position(self.cam_pose, sl.REFERENCE_FRAME.CAMERA)
        tw = [float(v) for v in self.cam_pose.twist]
        (msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z,
         msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z) = map(float, tw)
        msg.twist.covariance = [float(c) for c in self.cam_pose.twist_covariance] # ardusub wont use this https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html

        self.odom_pub.publish(msg)
        self.n_pub += 1

    # ---------------- detection ----------------
    def run_yolo(self):
        """Run detection, publish best valid detection. Returns list of
        (x1, y1, x2, y2, color, label) in full-res image pixels for drawing."""
        draws = []
        status = self.zed.retrieve_custom_objects(self.objects, self.od_runtime_params)
        if status != sl.ERROR_CODE.SUCCESS:
            return draws

        best = None
        for obj in self.objects.object_list:
            bb = obj.bounding_box_2d
            x1, y1 = bb[0][0], bb[0][1]
            x2, y2 = bb[2][0], bb[2][1]

            x, y, z = (float(v) for v in obj.position)
            class_id = obj.raw_label
            score = obj.confidence

            if not np.isfinite(x) or x <= 0.0:
                # Detected but no valid depth -> red box, not published.
                draws.append((x1, y1, x2, y2, RED, f'{class_id} {score:.0f} no depth'))
                continue

            # only the gate symbol is published; other classes are still drawn
            if class_id == GATE_CLASS and (best is None or score > best[0]):
                best = (score, x, y, z)

            # debug, not info: at 30 Hz info-level logging per object slows the loop
            self.get_logger().debug(f'{class_id} {score:.2f}: x={x:.2f} y={y:.2f} z={z:.2f}')
            draws.append((x1, y1, x2, y2, GREEN,
                          f'{class_id} {score:.0f} | {x:.2f} {y:.2f} {z:.2f}m'))

        if best is not None:
            msg = Vector3()
            _, msg.x, msg.y, msg.z = best
            self.gate_pub.publish(msg)
        return draws

    def send_stream(self, draws):
        self.zed.retrieve_image(self.image, sl.VIEW.LEFT, sl.MEM.CPU)
        frame = cv2.cvtColor(self.image.get_data(), cv2.COLOR_BGRA2BGR)
        # Resize first, then draw, so boxes/text stay crisp at stream resolution.
        frame = cv2.resize(frame, STREAM_SIZE, interpolation=cv2.INTER_AREA)

        for x1, y1, x2, y2, color, label in draws:
            p1 = (int(x1 * self.sx), int(y1 * self.sy))
            p2 = (int(x2 * self.sx), int(y2 * self.sy))
            cv2.rectangle(frame, p1, p2, color, 2)
            cv2.putText(frame, label, (p1[0], max(12, p1[1] - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)

        ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        if not ok:
            return
        if len(buf) >= 65000:
            self.get_logger().warn(f'frame too big: {len(buf)} bytes, dropped')
            return
        try:
            self.sock.sendto(buf.tobytes(), LAPTOP_ADDR)
        except OSError:
            pass

    def shutdown(self):
        # Stop the grab thread BEFORE closing the camera, or grab() races zed.close().
        self.running = False
        self.grab_thread.join(timeout=2.0)
        if not self.svo_file:
            self.zed.disable_recording()
        if self.yolo:
            self.zed.disable_object_detection()
        if self.vslam:
            self.zed.disable_positional_tracking()
        self.zed.close()
        self.sock.close()


def main(args=None):
    rclpy.init(args=args)
    node = YoloDetectorZedNative()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()