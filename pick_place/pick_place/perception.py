"""
Find an item in the RGB-D image and return its centre in base_link.

Steps:
  1. colour mask   HSV threshold for the item's colour
  2. blobs         connected regions of the mask
  3. deproject     pixel (u, v) + depth Z -> 3D point in the optical frame
                   X = (u - cx) Z / fx,  Y = (v - cy) Z / fy
  4. transform     optical frame -> base_link using TF
  5. centre        estimate the centre from the visible surface and the item size
  6. filter        keep the biggest blob that lies inside the shelf

The Camera class at the bottom handles the ROS subscriptions.
"""

import threading
import time

import cv2
import numpy as np

from pick_place import scene

# ---- 1. colour bands (OpenCV HSV: H 0-179, S and V 0-255) --------------------
# S >= 150 filters out the wooden shelf and grey surfaces.
# Red wraps around H = 0, so it needs two ranges.
COLOUR_BANDS = {
    "red": [((0, 150, 40), (8, 255, 255)), ((170, 150, 40), (179, 255, 255))],
    "yellow": [((20, 150, 40), (35, 255, 255))],
    "green": [((45, 150, 40), (85, 255, 255))],
    "blue": [((100, 150, 40), (130, 255, 255))],
}
MIN_BLOB_PIXELS = 30


def item_colour(item):
    """'red_box' -> 'red'."""
    return item.split("_")[0]


def colour_mask(rgb, colour):
    """Binary mask of the pixels with the given colour."""
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    mask = np.zeros(rgb.shape[:2], np.uint8)
    for lo, hi in COLOUR_BANDS[colour]:
        mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    # Erode to remove noisy edge pixels.
    return cv2.erode(mask, np.ones((3, 3), np.uint8))


def blobs(mask):
    """List of (pixel_count, bbox, mask) for each connected region, biggest first."""
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    out = []
    for i in range(1, n):  # 0 is the background
        area = int(stats[i, cv2.CC_STAT_AREA])
        if area >= MIN_BLOB_PIXELS:
            x, y, w, h = (int(stats[i, k]) for k in (cv2.CC_STAT_LEFT, cv2.CC_STAT_TOP,
                                                     cv2.CC_STAT_WIDTH, cv2.CC_STAT_HEIGHT))
            out.append((area, (x, y, w, h), labels == i))
    out.sort(key=lambda b: -b[0])
    return out


# ---- 3-4. pixels -> 3D -------------------------------------------------------
def deproject(us, vs, zs, K):
    """Pixels + depth -> Nx3 points in the camera optical frame."""
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    return np.stack([(us - cx) * zs / fx, (vs - cy) * zs / fy, zs], axis=1)


def quat_to_matrix(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def transform_points(points, R, t):
    return points @ np.asarray(R).T + np.asarray(t)


# ---- 5. visible surface -> item centre ----------------------------------------
def half_depth(item):
    """Distance from the item's front surface to its centre."""
    return scene.item_half_depth(item)


def estimate_center(points, item):
    """
    Estimate the item centre from its visible points (Nx3, base_link).
    x: front surface + half the item depth
    y: middle of the visible width
    z: bottom edge + half the height (the top can be hidden by the board above)
    Percentiles are used instead of min/max to ignore outliers.
    """
    x_front = np.percentile(points[:, 0], 2)
    y_lo, y_hi = np.percentile(points[:, 1], [3, 97])
    z_bottom = np.percentile(points[:, 2], 1)
    return (float(x_front + half_depth(item)), float((y_lo + y_hi) / 2),
            float(z_bottom + scene.item_height(item) / 2))


def in_shelf(c):
    lo, hi = scene.shelf_interior()
    return all(lo[i] <= c[i] <= hi[i] for i in range(3))


def find_item(item, rgb, depth, K, R, t):
    """
    Run the detection on one frame. R, t give the camera pose in base_link.
    Returns (centre or None, info dict).
    """
    info = {"item": item, "blobs": 0, "rejected": [], "bbox": None, "pixels": 0}
    valid_depth = np.isfinite(depth) & (depth > scene.CAMERA_NEAR) & (depth < scene.CAMERA_FAR)
    candidates = blobs(colour_mask(rgb, item_colour(item)))
    info["blobs"] = len(candidates)
    for area, bbox, region in candidates:
        vs, us = np.nonzero(region & valid_depth)
        if len(us) < MIN_BLOB_PIXELS:
            info["rejected"].append((bbox, "no depth"))
            continue
        pts_cam = deproject(us.astype(float), vs.astype(float), depth[vs, us].astype(float), K)
        centre = estimate_center(transform_points(pts_cam, R, t), item)
        if not in_shelf(centre):
            info["rejected"].append((bbox, "outside shelf at ({:.2f}, {:.2f}, {:.2f})".format(*centre)))
            continue
        info.update(bbox=bbox, pixels=area)
        return centre, info
    return None, info


def draw(rgb, results):
    """Draw the detections on the image (for debugging)."""
    img = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    for item, centre, info in results:
        for bbox, _ in info["rejected"]:
            x, y, w, h = bbox
            cv2.rectangle(img, (x, y), (x + w, y + h), (128, 128, 128), 1)
        if centre is None or info["bbox"] is None:
            continue
        x, y, w, h = info["bbox"]
        cv2.rectangle(img, (x, y), (x + w, y + h), (255, 255, 255), 1)
        label = "{} ({:.2f},{:.2f},{:.2f})".format(item, *centre)
        cv2.putText(img, label, (x - 40, y - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1, cv2.LINE_AA)
    return img


# ---- ROS side ------------------------------------------------------------------
def image_to_numpy(msg):
    """Convert sensor_msgs/Image to a numpy array."""
    if msg.encoding in ("rgb8", "bgr8"):
        a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, : msg.width * 3]
        a = a.reshape(msg.height, msg.width, 3)
        return a[:, :, ::-1].copy() if msg.encoding == "bgr8" else a.copy()
    if msg.encoding == "32FC1":
        a = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.step // 4)[:, : msg.width]
        return a.copy()
    raise ValueError(f"unsupported image encoding {msg.encoding}")


class Camera:
    """
    Keeps the latest camera images and runs the detection on request.
    Detections are published as RViz markers on /detections.
    """

    TOPIC_RGB = "/camera/image"
    TOPIC_DEPTH = "/camera/depth_image"
    TOPIC_INFO = "/camera/camera_info"

    def __init__(self, node):
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image
        from tf2_ros import Buffer, TransformListener
        from visualization_msgs.msg import MarkerArray

        self.node = node
        self.log = node.get_logger()
        self._lock = threading.Lock()
        self._latest = {"rgb": None, "depth": None, "info": None}
        group = ReentrantCallbackGroup()
        for key, topic, mtype in (("rgb", self.TOPIC_RGB, Image),
                                  ("depth", self.TOPIC_DEPTH, Image),
                                  ("info", self.TOPIC_INFO, CameraInfo)):
            node.create_subscription(mtype, topic, self._store(key), qos_profile_sensor_data,
                                     callback_group=group)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)
        self.marker_pub = node.create_publisher(MarkerArray, "/detections", 10)

    def _store(self, key):
        def cb(msg):
            with self._lock:
                self._latest[key] = msg
        return cb

    @staticmethod
    def _stamp_ns(msg):
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

    def frame(self, fresh=True, timeout_sec=10.0):
        """Return (rgb, depth, K, R, t), or None. With fresh=True, wait for a new frame."""
        after = self.node.get_clock().now().nanoseconds if fresh else 0
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            with self._lock:
                rgb, depth, info = self._latest["rgb"], self._latest["depth"], self._latest["info"]
            if (rgb is not None and depth is not None and info is not None
                    and self._stamp_ns(rgb) >= after and self._stamp_ns(depth) >= after):
                break
            time.sleep(0.05)
        else:
            missing = [k for k, v in self._latest.items() if v is None]
            self.log.error(f"no fresh camera frame within {timeout_sec:.0f} s"
                           + (f" (never received: {', '.join(missing)})" if missing else ""))
            return None
        pose = self.optical_in_base()
        if pose is None:
            return None
        K = np.array(info.k, dtype=float).reshape(3, 3)
        return image_to_numpy(rgb), image_to_numpy(depth), K, pose[0], pose[1]

    def optical_in_base(self):
        """Camera optical frame pose in base_link as (R, t)."""
        from rclpy.time import Time
        try:
            tf = self.tf_buffer.lookup_transform("base_link", scene.CAMERA_OPTICAL_FRAME, Time())
        except Exception as e:
            self.log.error(f"no TF base_link -> {scene.CAMERA_OPTICAL_FRAME}: {e}")
            return None
        q, p = tf.transform.rotation, tf.transform.translation
        return quat_to_matrix(q.x, q.y, q.z, q.w), np.array([p.x, p.y, p.z])

    def locate(self, item):
        """Centre of the item in base_link, or None if not found."""
        f = self.frame(fresh=True)
        if f is None:
            return None
        centre, info = find_item(item, *f)
        if centre is None:
            self.log.warn(f"{item}: not found ({info['blobs']} {item_colour(item)} blobs; "
                          f"rejected: {[r for _, r in info['rejected']] or 'none'})")
        else:
            self.publish_markers([(item, centre)])
        return centre

    def publish_markers(self, found):
        from visualization_msgs.msg import Marker, MarkerArray
        arr = MarkerArray()
        for item, c in found:
            i = list(scene.ITEMS).index(item)
            r, g, b = scene.ITEMS[item]["rgb"]
            for kind in (Marker.SPHERE, Marker.TEXT_VIEW_FACING):
                m = Marker()
                m.header.frame_id = "base_link"
                m.header.stamp = self.node.get_clock().now().to_msg()
                m.ns, m.type, m.action = "detections", kind, Marker.ADD
                m.id = 2 * i + (1 if kind == Marker.TEXT_VIEW_FACING else 0)
                m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in c)
                m.pose.orientation.w = 1.0
                if kind == Marker.SPHERE:
                    m.scale.x = m.scale.y = m.scale.z = 0.03
                    m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 1.0
                else:
                    m.pose.position.z += 0.09
                    m.scale.z = 0.03
                    m.text = item
                    m.color.r = m.color.g = m.color.b = m.color.a = 1.0
                arr.markers.append(m)
        self.marker_pub.publish(arr)
