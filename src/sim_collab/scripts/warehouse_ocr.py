#!/usr/bin/env python3
"""Read warehouse labels from a calibrated Gazebo robot RGB-D camera."""

import math
import threading
import time
import unicodedata

import cv2
import message_filters
import numpy as np
import rospy
import tf2_ros
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image
from tf.transformations import quaternion_matrix

from sim_collab.srv import DetectWarehouse, DetectWarehouseResponse


# These are words to recognize. No warehouse pose is associated with a word.
CATEGORY_WORDS = {
    "Food": ("食品", "食物"),
    "Daily_Necessities": ("日用品", "日用", "生活用品"),
    "Electronics": ("电子", "电器"),
}

# Matches urdf/warehouse_camera.urdf.xacro. Noetic's depth camera plugin
# publishes aligned image pairs but skips camera info in its image callback.
CAMERA_HORIZONTAL_FOV = 1.12


def clean_text(text):
    normalized = unicodedata.normalize("NFKC", text)
    return "".join(char for char in normalized if char.isalnum())


def sign_geometry(box, depth, transform):
    """Locate the recognized label and its viewing-side normal in map."""
    x, y, width, height = cv2.boundingRect(box.astype(np.float32))
    height_limit, width_limit = depth.shape
    x0, x1 = max(x, 0), min(x + width, width_limit)
    y0, y1 = max(y, 0), min(y + height, height_limit)
    if x1 - x0 < 8 or y1 - y0 < 8:
        raise ValueError("small label box")

    mask = np.zeros((y1 - y0, x1 - x0), dtype=np.uint8)
    cv2.fillConvexPoly(mask, np.int32(np.rint(box - (x0, y0))), 1)
    v, u = np.where(mask[::3, ::3])
    u, v = x0 + u * 3, y0 + v * 3
    z = depth[v, u]
    valid = np.isfinite(z) & (z > 0.10) & (z < 2.5)
    u, v, z = u[valid], v[valid], z[valid]
    if len(z) < 20:
        raise ValueError("insufficient label depth")

    focal = width_limit / (2.0 * math.tan(CAMERA_HORIZONTAL_FOV * 0.5))
    cx, cy = (width_limit + 1.0) * 0.5, (height_limit + 1.0) * 0.5
    quaternion = transform.rotation
    rotation = quaternion_matrix([quaternion.x, quaternion.y, quaternion.z, quaternion.w])[:3, :3]
    camera = np.array([transform.translation.x, transform.translation.y, transform.translation.z])
    optical = np.column_stack(((u - cx) * z / focal, (v - cy) * z / focal, z))
    world = optical @ rotation.T + camera
    world = world[(world[:, 2] > 0.025) & (world[:, 2] < 0.36)]
    if len(world) < 20:
        raise ValueError("label depth is outside the sign height")

    # The label lies on a vertical board. A robust plane removes depth pixels
    # belonging to a cone or arm that partly occludes the text's bounding box.
    direction = camera[:2] - np.median(world[:, :2], axis=0)
    view_size = np.linalg.norm(direction)
    if view_size < 0.10:
        raise ValueError("camera is too close to the board")
    direction /= view_size
    angles = np.arctan2(direction[1], direction[0]) + np.linspace(-1.15, 1.15, 67)
    normals = np.vstack((np.cos(angles), np.sin(angles)))
    projections = world[:, :2] @ normals
    offsets = np.median(projections, axis=0)
    inliers = np.abs(projections - offsets) < 0.012
    best = np.argmax(inliers.sum(axis=0))
    points = world[inliers[:, best]]
    if len(points) < 20 or len(points) < 0.65 * len(world):
        raise ValueError("label depth does not form a vertical board")
    centroid = points.mean(axis=0)
    _, spread, axes = np.linalg.svd(points[:, :2] - centroid[:2], full_matrices=False)
    if spread[0] / math.sqrt(len(points)) < 0.028:
        raise ValueError("label is too narrow to estimate board direction")
    normal = axes[-1]
    if np.dot(normal, direction) < 0.0:
        normal = -normal

    center = box.mean(axis=0)
    ray = rotation @ np.array([(center[0] - cx) / focal, (center[1] - cy) / focal, 1.0])
    denominator = np.dot(ray[:2], normal)
    if abs(denominator) < 0.25:
        raise ValueError("view too oblique to locate the sign")
    center_world = camera + ray * (np.dot(centroid[:2] - camera[:2], normal) / denominator)
    if abs(center_world[2] - centroid[2]) > 0.08:
        raise ValueError("label center does not agree with depth")
    return center_world, normal


class WarehouseOcr:
    def __init__(self):
        self.camera = rospy.get_param("~camera_namespace", "/warehouse_camera").rstrip("/")
        self.frame = rospy.get_param("~map_frame", "map")
        self.min_confidence = rospy.get_param("~min_confidence", 0.70)
        self.bridge = CvBridge()
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf)
        try:
            from rapidocr_onnxruntime import RapidOCR
            self.ocr = RapidOCR(intra_op_num_threads=2, inter_op_num_threads=1,
                                det_limit_side_len=640, det_limit_type="max")
        except (ImportError, RuntimeError, OSError) as exc:
            self.ocr = None
            rospy.logerr("Warehouse OCR unavailable (%s). Install sim_collab/config/warehouse_ocr_requirements.txt",
                         exc)
        self.request_lock = threading.Lock()
        self.debug_image = rospy.Publisher("~recognized_image", Image, queue_size=1, latch=True)
        self.service = rospy.Service("/sim_collab/detect_warehouse", DetectWarehouse, self.detect)
        if self.ocr is not None:
            rospy.loginfo("Warehouse OCR ready: PP-OCRv4 via ONNX Runtime, RGB-D %s", self.camera)

    def detect(self, request):
        if request.category not in CATEGORY_WORDS:
            return DetectWarehouseResponse(detail="unknown warehouse category")
        if self.ocr is None:
            return DetectWarehouseResponse(detail="warehouse OCR dependencies unavailable")
        if not self.request_lock.acquire(blocking=False):
            return DetectWarehouseResponse(detail="warehouse OCR already in progress")
        frames = []
        frame_ready = threading.Condition()
        start = rospy.Time.now()

        def captured(rgb, depth):
            if rgb.header.stamp <= start:
                return
            with frame_ready:
                frames[:] = [(rgb, depth)]
                frame_ready.notify()

        subs = [message_filters.Subscriber(self.camera + topic, Image, queue_size=2,
                                           buff_size=8 * 1024 * 1024)
                for topic in ("/rgb/image_raw", "/depth/image_raw")]
        try:
            sync = message_filters.ApproximateTimeSynchronizer(subs, 5, 0.045)
            sync.registerCallback(captured)
            deadline = time.monotonic() + 3.0
            with frame_ready:
                while not frames and not rospy.is_shutdown():
                    remaining = deadline - time.monotonic()
                    if remaining <= 0.0:
                        break
                    frame_ready.wait(timeout=remaining)
                pair = frames[0] if frames else None
            if pair is None:
                return DetectWarehouseResponse(detail="no fresh synchronized RGB-D frame")
            return self.read_label(request.category, *pair)
        finally:
            for sub in subs:
                sub.unregister()
            self.request_lock.release()

    def read_label(self, category, rgb_msg, depth_msg):
        try:
            transform = self.tf.lookup_transform(self.frame, rgb_msg.header.frame_id,
                                                  rgb_msg.header.stamp, rospy.Duration(0.4)).transform
            image = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding="bgr8")
            depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding="32FC1")
        except (CvBridgeError, tf2_ros.TransformException) as exc:
            return DetectWarehouseResponse(detail=str(exc))

        seen = []
        hint, best_score = 0.0, 0.0
        for mirror in (False, True):
            # Some scenes put the same card on the other side of a panel.
            # Undo a mirrored read's image coordinates before depth projection.
            view = cv2.flip(image, 1) if mirror else image
            results, _ = self.ocr(view, use_cls=False)
            for box, text, score in sorted(results or [], key=lambda line: -line[2]):
                if score < self.min_confidence:
                    continue
                seen.append(text)
                normalized = clean_text(text)
                # A clipped single character cannot identify a warehouse. Use
                # its image ray only to frame a subsequent, independent read.
                if (score > best_score and len(normalized) == 1 and
                        any(normalized in word for word in CATEGORY_WORDS[category])):
                    h, w = depth.shape
                    u, v = np.mean(box, axis=0)
                    u = w - 1 - u if mirror else u
                    focal = w / (2 * math.tan(CAMERA_HORIZONTAL_FOV / 2))
                    ray = (0.5 * (w - 1) - u) / focal
                    if abs(math.atan(ray)) > CAMERA_HORIZONTAL_FOV / 4 and 0 <= u < w and 0 <= v < h:
                        z = depth[int(v), int(u)]
                        if np.isfinite(z) and 0.10 < z < 2.5:
                            # The optical centre sits 0.21 m ahead of the yaw axis.
                            hint = math.atan2(ray * z, 0.21 + z)
                            best_score = score
                labels = {label for label, words in CATEGORY_WORDS.items()
                          if any(word in normalized for word in words)}
                if labels != {category}:
                    continue
                pixels = np.asarray(box, dtype=np.float64)
                if mirror:
                    pixels[:, 0] = image.shape[1] - 1 - pixels[:, 0]
                    pixels = pixels[::-1]
                try:
                    center, normal = sign_geometry(pixels, depth, transform)
                except ValueError as exc:
                    seen.append(str(exc))
                    continue
                result = DetectWarehouseResponse(found=True, text=text, confidence=score,
                                                  detail="RGB-D sign, mirrored" if mirror else "RGB-D sign")
                result.marker.header.stamp = rgb_msg.header.stamp
                result.marker.header.frame_id = self.frame
                result.marker.pose.position.x, result.marker.pose.position.y, result.marker.pose.position.z = center
                half_yaw = 0.5 * math.atan2(normal[1], normal[0])
                result.marker.pose.orientation.z = math.sin(half_yaw)
                result.marker.pose.orientation.w = math.cos(half_yaw)
                marked = image.copy()
                cv2.polylines(marked, [np.int32(np.rint(pixels))], True, (20, 210, 35), 2)
                output = self.bridge.cv2_to_imgmsg(marked, encoding="bgr8")
                output.header = rgb_msg.header
                self.debug_image.publish(output)
                rospy.loginfo("Warehouse OCR %s read %r (%.3f) marker (%.3f, %.3f), normal (%.3f, %.3f)",
                              category, text, score, center[0], center[1], normal[0], normal[1])
                return result
        detail = "visible OCR: " + ", ".join(dict.fromkeys(seen)) if seen else "no reliable text"
        rospy.loginfo("Warehouse OCR %s: %s", category, detail)
        return DetectWarehouseResponse(detail=detail, recenter_yaw=hint)


if __name__ == "__main__":
    rospy.init_node("warehouse_ocr")
    WarehouseOcr()
    rospy.spin()
