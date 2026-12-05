"""Finds the orange RoboSub path marker in the downward-facing camera. Everything is in this one file.

    INPUT    a camera picture (sensor_msgs/Image from ROS, or any BGR numpy array)
    OUTPUT   /path_marker   std_msgs/Float32MultiArray   [found, x, y, angle], every frame
                 found  1.0 if a marker is visible, else 0.0 (x, y, angle are then 0)
                 x, y   marker centre, each -1..1 from the picture centre (x right, y down)
                 angle  tilt of the marker's axis in degrees: 0 = straight up and down, + = top leans right, (-90, 90]
             ~/debug_image  sensor_msgs/Image   the frame with the detection drawn on it, built only while subscribed

A straight bar looks the same turned 180 degrees, so the angle is the marker's AXIS, not which end points to the next
task; the caller picks the end. A blob counts as the marker only if it is orange, bar-shaped and solid.

Rules (RoboSub 2026 handbook, 3.2.8): two path markers, each one orange straight segment about 4 ft x 6 in. The gate and
slalom pipes are red, so the accepted hue range stops short of red.

The colour-mask / morphology / largest-blob approach follows the pipe detector in itu-auv/auv-software (BSD-3-Clause).
"""

import math
from dataclasses import dataclass
from typing import Optional, Tuple

import cv2
import numpy as np

try:  # ROS is only needed to run the node; the picture code below and its tests work without it
    import rclpy
    from rcl_interfaces.msg import SetParametersResult
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import Float32MultiArray

    HAVE_ROS = True
except ImportError:
    HAVE_ROS = False


# ============================================================ settings
@dataclass(frozen=True)
class DetectorConfig:
    hsv_low: tuple = (8, 70, 45)       # lowest hue, saturation, value that counts as orange (OpenCV hue 0-179)
    hsv_high: tuple = (50, 255, 255)   # highest (yellow-orange is what orange looks like through water)
    morph_close: int = 7               # fills small holes in the marker, kernel pixels (0 = off)
    morph_open: int = 3                # removes specks, kernel pixels (0 = off)
    min_area_px: int = 150             # ignore blobs smaller than this


MIN_ASPECT = 2.0       # the marker is 8:1; a blob much shorter than this is not a marker
MIN_SOLIDITY = 0.80    # blob area / convex hull area: a bar is near 1, a bent or ragged shape is lower


# ============================================================ INPUT: ROS picture -> BGR array
def image_to_bgr(msg):
    """sensor_msgs/Image -> BGR numpy array. Raises ValueError for an unsupported encoding."""
    enc = msg.encoding.lower()
    channels = {"bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4, "mono8": 1}.get(enc)
    if channels is None:
        raise ValueError(f"unsupported image encoding: {msg.encoding}")
    data = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    img = data.reshape(msg.height, msg.step)[:, : msg.width * channels].reshape(msg.height, msg.width, channels)
    if enc == "bgr8":
        return img.copy()
    conversion = {"rgb8": cv2.COLOR_RGB2BGR, "bgra8": cv2.COLOR_BGRA2BGR, "rgba8": cv2.COLOR_RGBA2BGR}.get(enc)
    return cv2.cvtColor(img, conversion) if conversion else cv2.cvtColor(img[:, :, 0], cv2.COLOR_GRAY2BGR)


# ============================================================ DETECT: the orange blob
def orange_mask(img_bgr, cfg=DetectorConfig()):
    """A mask (uint8, 255 = marker) holding only the biggest orange blob, or all zero."""
    hsv = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(cfg.hsv_low, np.uint8), np.array(cfg.hsv_high, np.uint8))
    for size, op in ((cfg.morph_close, cv2.MORPH_CLOSE), (cfg.morph_open, cv2.MORPH_OPEN)):
        if size and size >= 3:
            k = int(size) | 1                                    # kernel sizes must be odd
            mask = cv2.morphologyEx(mask, op, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))

    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    out = np.zeros_like(mask)
    if count > 1:
        biggest = int(np.argmax(stats[1:, cv2.CC_STAT_AREA])) + 1
        if stats[biggest, cv2.CC_STAT_AREA] >= cfg.min_area_px:
            out[labels == biggest] = 255
    return out


# ============================================================ MEASURE: bar check, angle, position
@dataclass(frozen=True)
class MarkerEstimate:
    found: bool
    angle_deg: Optional[float] = None                # tilt of the marker's axis (see the top of this file)
    center: Optional[Tuple[float, float]] = None     # each -1..1 from the picture centre (x right, y down)
    area_px: int = 0
    aspect: float = 0.0                              # length / width of the marker
    reason: str = ""                                 # why nothing was found, for debugging


def estimate_marker(img_bgr, cfg=DetectorConfig(), min_aspect=MIN_ASPECT, min_solidity=MIN_SOLIDITY):
    """BGR picture -> (MarkerEstimate, mask). The mask is all zero when nothing was found."""
    mask = orange_mask(img_bgr, cfg)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return MarkerEstimate(False, reason="no orange blob"), mask

    cnt = max(cnts, key=cv2.contourArea)
    area = cv2.contourArea(cnt)
    (cx, cy), (w, h), angle = cv2.minAreaRect(cnt)
    aspect = max(w, h) / max(min(w, h), 1.0)
    hull = cv2.contourArea(cv2.convexHull(cnt))
    if aspect < min_aspect or (area / hull if hull > 0 else 0.0) < min_solidity:
        return MarkerEstimate(False, area_px=int(area), aspect=aspect, reason="orange blob is not bar-shaped"), np.zeros_like(mask)

    tilt = angle if w < h else angle + 90.0              # OpenCV reports the angle of whichever side it calls the width
    while tilt > 90.0:
        tilt -= 180.0
    while tilt <= -90.0:
        tilt += 180.0
    m = cv2.moments(cnt)
    rows, cols = mask.shape[:2]
    center = ((m["m10"] / m["m00"] - cols / 2.0) / (cols / 2.0), (m["m01"] / m["m00"] - rows / 2.0) / (rows / 2.0))
    return MarkerEstimate(True, float(tilt), center, int(area), aspect), mask


# ============================================================ OUTPUT: debug picture and the ROS node
def draw_debug(img, mask, estimate):
    """The frame with the marker tinted red, its axis drawn and the angle written in the corner."""
    out = img.copy()
    sel = mask > 0
    out[sel] = (0.45 * out[sel] + 0.55 * np.array([0, 0, 255])).astype(np.uint8)
    if estimate.found:
        h, w = out.shape[:2]
        cx, cy = estimate.center[0] * w / 2.0 + w / 2.0, estimate.center[1] * h / 2.0 + h / 2.0
        a = math.radians(estimate.angle_deg)
        dx, dy = math.sin(a) * max(h, w), -math.cos(a) * max(h, w)
        cv2.line(out, (int(cx - dx), int(cy - dy)), (int(cx + dx), int(cy + dy)), (255, 255, 0), 2, cv2.LINE_AA)
        text = f"angle {estimate.angle_deg:+.1f} deg"
    else:
        text = "no marker"
    cv2.putText(out, text, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
    return out


if HAVE_ROS:
    class PathMarkerNode(Node):
        def __init__(self):
            super().__init__("path_marker")
            d = DetectorConfig()
            self.declare_parameter("image_topic", "/bottom_cam/image_raw")
            self.declare_parameter("hsv_low", list(d.hsv_low))
            self.declare_parameter("hsv_high", list(d.hsv_high))
            self.declare_parameter("morph_close", d.morph_close)
            self.declare_parameter("morph_open", d.morph_open)
            self.declare_parameter("min_area_px", d.min_area_px)
            self.cfg = self._build_cfg({})
            self.add_on_set_parameters_callback(self._on_params)

            self.pub_path_marker = self.create_publisher(Float32MultiArray, "/path_marker", 10)  # [found, x, y, angle]
            self.pub_debug = self.create_publisher(Image, "~/debug_image", 1)

            topic = self.get_parameter("image_topic").value
            self.create_subscription(Image, topic, self.on_image, qos_profile_sensor_data)
            self.get_logger().info(f"path_marker: listening on {topic}")

        def _build_cfg(self, new):
            def p(name):
                return new[name] if name in new else self.get_parameter(name).value
            low, high = [int(v) for v in p("hsv_low")], [int(v) for v in p("hsv_high")]
            if len(low) != 3 or len(high) != 3:
                raise ValueError("hsv_low and hsv_high need three numbers each: hue, saturation, value")
            return DetectorConfig(tuple(low), tuple(high), int(p("morph_close")), int(p("morph_open")), int(p("min_area_px")))

        # settings can be changed while running: ros2 param set /path_marker min_area_px 100
        def _on_params(self, params):
            try:
                self.cfg = self._build_cfg({p.name: p.value for p in params})
                return SetParametersResult(successful=True)
            except Exception as e:  # a bad value must not crash the node
                return SetParametersResult(successful=False, reason=str(e))

        def on_image(self, msg):
            try:
                img = image_to_bgr(msg)                                  # INPUT
            except ValueError as e:
                self.get_logger().warn(str(e), throttle_duration_sec=5.0)
                return

            estimate, mask = estimate_marker(img, self.cfg)             # DETECT + MEASURE
            out_msg = Float32MultiArray()                               # OUTPUT: [found, x, y, angle]
            out_msg.data = [0.0, 0.0, 0.0, 0.0]
            if estimate.found:
                out_msg.data = [1.0, float(estimate.center[0]), float(estimate.center[1]), float(estimate.angle_deg)]
            self.pub_path_marker.publish(out_msg)

            if self.pub_debug.get_subscription_count() > 0:             # only pay for the picture if someone is looking
                shown = draw_debug(img, mask, estimate)
                out = Image()
                out.header, out.height, out.width = msg.header, shown.shape[0], shown.shape[1]
                out.encoding, out.is_bigendian, out.step, out.data = "bgr8", 0, shown.shape[1] * 3, shown.tobytes()
                self.pub_debug.publish(out)


def main(args=None):
    if not HAVE_ROS:
        raise SystemExit("ROS2 (rclpy) was not found: source /opt/ros/humble/setup.bash first")
    rclpy.init(args=args)
    node = PathMarkerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
