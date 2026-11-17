#!/usr/bin/env python3
"""Read the printed label of a pickup cube and locate it with RGB-D."""

from pathlib import Path
import math
import threading

import cv2
import message_filters
import numpy as np
import rospkg
import rospy
import tf2_ros
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image
from tf.transformations import quaternion_matrix

from sim_collab.srv import DetectWarehouse, DetectWarehouseResponse


CUBE_SIDE = 0.04
PATCH_SIZE = 48
CATEGORIES = ("Food", "Daily_Necessities", "Electronics")
LABELS = {
    "Food": "食品",
    "Daily_Necessities": "日用品",
    "Electronics": "电子产品",
}


def normalized_patch(image):
    # Retain the printed strokes while removing lighting differences between
    # the material file and the rendered top or side of the cube.
    patch = image.astype(np.float32)
    patch -= cv2.GaussianBlur(patch, (0, 0), 5.0)
    patch = patch[2:-2, 2:-2].ravel()
    patch -= patch.mean()
    size = np.linalg.norm(patch)
    return patch / size if size > 1e-5 else patch


class TextureMatcher:
    def __init__(self, directory):
        # Rendered faces can have a different raster orientation from OBJ UV
        # coordinates. Keep all rotations and reflections of each real label.
        records = []
        for category in CATEGORIES:
            image = cv2.imread(str(directory / f"{category}.png"), cv2.IMREAD_GRAYSCALE)
            if image is None:
                raise ValueError(f"Cannot open pickup label for {category}")
            patch = cv2.resize(image, (PATCH_SIZE, PATCH_SIZE), interpolation=cv2.INTER_AREA)
            records.append([normalized_patch(np.rot90(side, turn))
                            for blur in (0.6, 1.0, 1.5, 2.2, 3.1)
                            for filtered in [cv2.GaussianBlur(patch, (0, 0), blur)]
                            for side in (filtered, np.fliplr(filtered)) for turn in range(4)])
        self.templates = np.asarray(records)

    def scores(self, patch):
        if np.percentile(patch, 95) - np.percentile(patch, 5) < 15:
            return None
        return np.einsum("cvp,p->cv", self.templates, normalized_patch(patch)).max(axis=1)



class PrintedLabelOcr:
    patch_size = 192
    item_codes = {"食品": "Food", "日用": "Daily_Necessities", "电子": "Electronics"}

    def __init__(self):
        from rapidocr_onnxruntime import RapidOCR
        self.ocr = RapidOCR(intra_op_num_threads=2, inter_op_num_threads=1,
                            det_limit_side_len=640, det_limit_type="max")

    def read(self, patch):
        # The same label appears on all six faces. Rectified face orientation
        # depends on the projected corners and the rendering texture axes.
        for side in (np.fliplr(patch), patch):
            for turns in (0, 1, 3, 2):
                upright = np.ascontiguousarray(np.rot90(side, turns))
                bordered = cv2.copyMakeBorder(upright, 12, 12, 12, 12,
                                              cv2.BORDER_CONSTANT, value=255)
                rows, _ = self.ocr(cv2.cvtColor(bordered, cv2.COLOR_GRAY2BGR), use_cls=False)
                words = {"".join(text.split()): float(score)
                         for _, text, score in rows or [] if score >= 0.85}
                for text, category in self.item_codes.items():
                    if text + "物块" in words:
                        return category, text + "物块", words[text + "物块"], upright
                    if text in words and "物块" in words:
                        return category, text + "物块", min(words[text], words["物块"]), upright
        return None


def world_points(depth, transform, focal, cx, cy):
    vv, uu = np.nonzero(np.isfinite(depth) & (depth > 0.10) & (depth < 2.10))
    z = depth[vv, uu]
    optical = np.column_stack(((uu - cx) * z / focal, (vv - cy) * z / focal, z))
    quaternion = transform.rotation
    rotation = quaternion_matrix([quaternion.x, quaternion.y, quaternion.z, quaternion.w])[:3, :3]
    camera = np.array([transform.translation.x, transform.translation.y, transform.translation.z])
    return vv, uu, np.einsum("ij,kj->ik", optical, rotation) + camera, rotation, camera


def cube_tops(vv, uu, world, shape):
    # A floor pixel has height zero. The walls and cones are too large to
    # satisfy the depth shape of a small square that ends one cube above it.
    raised = (world[:, 2] > 0.010) & (world[:, 2] < 0.053)
    mask = np.zeros(shape, dtype=np.uint8)
    mask[vv[raised], uu[raised]] = 1
    count, regions, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    labels = regions[vv, uu]
    for label in range(1, count):
        left, top, width, height, area = stats[label]
        if area < 24 or area > 14000 or min(width, height) < 5:
            continue
        if left < 2 or top < 2 or left + width > shape[1] - 2 or top + height > shape[0] - 2:
            continue
        points = world[labels == label]
        roof_z = np.percentile(points[:, 2], 90)
        if not 0.032 <= roof_z <= 0.049:
            continue
        roof = points[np.abs(points[:, 2] - roof_z) < 0.0018]
        if len(roof) < 12:
            continue
        xy = np.asarray(roof[:, :2], dtype=np.float32)
        center, sides, angle = cv2.minAreaRect(xy)
        if min(sides) < 0.018 or max(sides) > 0.051:
            continue
        hull = cv2.convexHull(xy)
        if cv2.contourArea(hull) < 0.65 * sides[0] * sides[1]:
            continue
        yield np.array([center[0], center[1], np.median(roof[:, 2]) - CUBE_SIDE / 2.0]), math.radians(angle)


def face_patches(gray, center, yaw, camera, rotation, focal, cx, cy, patch_size=PATCH_SIZE):
    a = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    b = np.array([-a[1], a[0], 0.0])
    vertical = np.array([0.0, 0.0, 1.0])
    end = patch_size - 1
    rect = np.float32([[0, 0], [end, 0], [end, end], [0, end]])
    half = CUBE_SIDE / 2.0
    for outward, horizontal, upward in ((vertical, a, b), (a, b, vertical), (-a, b, vertical),
                                       (b, a, vertical), (-b, a, vertical)):
        face = center + half * outward
        view = camera - face
        if np.dot(view, outward) / np.linalg.norm(view) < 0.19:
            continue
        corners = face + half * np.array([-horizontal + upward, horizontal + upward,
                                          horizontal - upward, -horizontal - upward])
        optical = (corners - camera) @ rotation
        if np.min(optical[:, 2]) <= 0.10:
            continue
        pixels = (optical[:, :2] * focal / optical[:, 2:3] + [cx, cy]).astype(np.float32)
        if (np.any(pixels < 0) or np.any(pixels >= [gray.shape[1], gray.shape[0]]) or
            cv2.contourArea(pixels) < 27):
            continue
        to_face = cv2.getPerspectiveTransform(pixels, rect)
        yield cv2.warpPerspective(gray, to_face, (patch_size, patch_size)), pixels


class PickupVision:
    def __init__(self):
        cv2.setNumThreads(1)
        self.camera = rospy.get_param("~camera_namespace", "/pickup_camera").rstrip("/")
        self.frame = rospy.get_param("~map_frame", "map")
        self.horizontal_fov = rospy.get_param("~horizontal_fov", 1.36)
        self.max_pair_skew = rospy.get_param("~max_pair_skew", 0.045)
        self.min_match = rospy.get_param("~min_match", 0.37)
        self.min_margin = rospy.get_param("~min_margin", 0.06)
        self.backend = rospy.get_param("~backend", "template")
        if self.backend == "ocr":
            self.label_ocr = PrintedLabelOcr()
            self.patch_size = PrintedLabelOcr.patch_size
        elif self.backend == "template":
            directory = Path(rospkg.RosPack().get_path("car3")) / "models" / "cube" / "meshes"
            self.matcher = TextureMatcher(directory)
            self.patch_size = PATCH_SIZE
        else:
            raise ValueError(f"Unknown pickup vision backend: {self.backend}")
        self.bridge = CvBridge()
        self.tf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf)
        self.request_lock = threading.Lock()
        self.debug_image = rospy.Publisher("~recognized_image", Image, queue_size=1, latch=True)
        self.debug_patch = rospy.Publisher("~recognized_patch", Image, queue_size=1, latch=True)
        self.service = rospy.Service(rospy.get_param("~service_name", "/sim_collab/detect_pickup"),
                                     DetectWarehouse, self.detect)
        rospy.loginfo("Pickup vision ready: backend=%s with RGB-D %s", self.backend, self.camera)

    def detect(self, request):
        if request.category not in CATEGORIES:
            return DetectWarehouseResponse(detail="unknown pickup category")
        if not self.request_lock.acquire(blocking=False):
            return DetectWarehouseResponse(detail="pickup vision already in progress")
        received = threading.Event()
        frame = []
        start = rospy.Time.now()

        def capture(rgb, depth):
            if (rgb.header.stamp > start and depth.header.stamp > start
                    and rgb.header.frame_id == depth.header.frame_id
                    and abs((rgb.header.stamp - depth.header.stamp).to_sec()) <= self.max_pair_skew
                    and not received.is_set()):
                frame[:] = [rgb, depth]
                received.set()

        subs = [message_filters.Subscriber(self.camera + topic, Image, queue_size=2,
                                           buff_size=12 * 1024 * 1024)
                for topic in ("/rgb/image_raw", "/depth/image_raw")]
        try:
            sync = message_filters.ApproximateTimeSynchronizer(subs, 5, self.max_pair_skew)
            sync.registerCallback(capture)
            if not received.wait(timeout=4.0):
                return DetectWarehouseResponse(detail="no fresh synchronized pickup RGB-D frame")
            return self.read_frame(request.category, *frame)
        finally:
            for sub in subs:
                sub.unregister()
            self.request_lock.release()

    def read_frame(self, wanted, rgb, depth):
        try:
            transform = self.tf.lookup_transform(self.frame, rgb.header.frame_id, rgb.header.stamp,
                                                 rospy.Duration(0.4)).transform
            image = self.bridge.imgmsg_to_cv2(rgb, "bgr8")
            depth_image = self.bridge.imgmsg_to_cv2(depth, "32FC1")
        except (CvBridgeError, tf2_ros.TransformException) as exc:
            return DetectWarehouseResponse(detail=str(exc))
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        if gray.shape != depth_image.shape:
            return DetectWarehouseResponse(detail="pickup RGB and depth dimensions differ")
        h, w = gray.shape
        focal = w / (2 * math.tan(self.horizontal_fov / 2))
        cx, cy = (w + 1) / 2.0, (h + 1) / 2.0
        vv, uu, world, rotation, camera = world_points(depth_image, transform, focal, cx, cy)
        index = CATEGORIES.index(wanted)
        evidence = []
        best = None
        for center, yaw in cube_tops(vv, uu, world, gray.shape):
            for patch, face in face_patches(gray, center, yaw, camera, rotation, focal, cx, cy,
                                            self.patch_size):
                if self.backend == "ocr":
                    read = self.label_ocr.read(patch)
                    if read is None:
                        continue
                    category, text, score, patch = read
                    evidence.append(f"{text} ({score:.3f})")
                    if category != wanted:
                        continue
                    rank = score
                else:
                    scores = self.matcher.scores(patch)
                    if scores is None:
                        continue
                    evidence.append(f"({center[0]:.2f},{center[1]:.2f}) "
                                    + "/".join(f"{s:.2f}" for s in scores))
                    score = float(scores[index])
                    margin = score - np.delete(scores, index).max()
                    if score < self.min_match or margin < self.min_margin:
                        continue
                    rank = score + 0.3 * margin
                    text = LABELS[wanted]
                if best is None or rank > best[0]:
                    best = (rank, score, center, yaw, face, patch, text)
                if self.backend == "ocr":
                    # All faces belong to this depth cluster. One complete
                    # label is enough for this candidate.
                    break
        if best is None:
            detail = f"pickup {self.backend}: " + ("; ".join(evidence) or "no confirmed cube label")
            rospy.loginfo("%s", detail)
            return DetectWarehouseResponse(detail=detail)
        _, score, center, yaw, face, patch, text = best
        result = DetectWarehouseResponse(found=True, text=text, confidence=score,
                                          detail=f"{self.backend}: printed label and RGB-D cube measured")
        result.marker.header.stamp = rgb.header.stamp
        result.marker.header.frame_id = self.frame
        p = result.marker.pose.position
        p.x, p.y, p.z = center
        result.marker.pose.orientation.z = math.sin(yaw / 2)
        result.marker.pose.orientation.w = math.cos(yaw / 2)
        annotated = image.copy()
        cv2.polylines(annotated, [np.int32(np.rint(face))], True, (10, 230, 20), 2)
        result_image = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
        result_image.header = rgb.header
        self.debug_image.publish(result_image)
        result_patch = self.bridge.cv2_to_imgmsg(patch, encoding="mono8")
        result_patch.header = rgb.header
        self.debug_patch.publish(result_patch)
        rospy.loginfo("Pickup visual %s (%s), match %.3f, RGB-D pose (%.4f, %.4f, %.4f), yaw %.3f",
                      wanted, text, score, p.x, p.y, p.z, yaw)
        return result


if __name__ == "__main__":
    rospy.init_node("pickup_vision")
    PickupVision()
    rospy.spin()
