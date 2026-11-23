#!/usr/bin/env python3
"""Remove collision-mesh self echoes without clearing occluded space."""

import struct
import threading
from collections import deque
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import rospkg
import rospy
from sensor_msgs.msg import LaserScan
from gazebo_msgs.msg import LinkStates
from tf.transformations import euler_matrix, quaternion_matrix, translation_matrix


def plane_segments(triangles):
    """Intersect collision triangles with the laser z=0 plane."""
    z = triangles[:, :, 2]
    triangles = triangles[(z.min(axis=1) <= 0) & (z.max(axis=1) >= 0)]
    start, end = triangles, triangles[:, [1, 2, 0], :]
    cross = ((start[:, :, 2] <= 0) & (end[:, :, 2] > 0)) | ((end[:, :, 2] <= 0) & (start[:, :, 2] > 0))
    valid = cross.sum(axis=1) == 2
    start, end = start[valid][cross[valid]], end[valid][cross[valid]]
    if not len(start):
        return np.empty((0, 2, 2))
    fraction = -start[:, 2] / (end[:, 2] - start[:, 2])
    return (start + fraction[:, None] * (end - start))[:, :2].reshape(-1, 2, 2)


def self_ranges(directions, segments):
    """Return the nearest collision cross-section hit on each laser ray."""
    if not len(segments):
        return np.full(len(directions), np.inf)
    origin, edge = segments[:, 0], segments[:, 1] - segments[:, 0]
    den = directions[:, 0, None] * edge[None, :, 1] - directions[:, 1, None] * edge[None, :, 0]
    with np.errstate(divide='ignore', invalid='ignore'):
        distance = (origin[:, 0] * edge[:, 1] - origin[:, 1] * edge[:, 0])[None, :] / den
        along = (origin[None, :, 0] * directions[:, 1, None] - origin[None, :, 1] * directions[:, 0, None]) / den
    valid = (np.abs(den) > 1e-10) & (distance >= 0) & (along >= 0) & (along <= 1)
    return np.where(valid, distance, np.inf).min(axis=1)


class RobotSelfFilter:
    def __init__(self):
        self.publisher = rospy.Publisher('/scan_nav', LaserScan, queue_size=2)
        self.meshes = []
        self.pose_lock = threading.Lock()
        self.link_poses = {}
        self.pose_history = deque(maxlen=24)
        self.section_cache = {}
        self.external_history = deque(maxlen=2)
        self.scan_signature = None
        self.pose_stamp = rospy.Time()
        self.last_pose_update = rospy.Time()
        self.robot_name = rospy.get_param('~robot_model', 'car3')
        self.links_subscriber = rospy.Subscriber('/gazebo/link_states', LinkStates,
                                                self.update_links, queue_size=1)
        packages = rospkg.RosPack()
        robot = ET.fromstring(rospy.get_param('/robot_description'))
        fixed = {}
        for joint in robot.findall('joint'):
            if joint.get('type') != 'fixed':
                continue
            origin = joint.find('origin')
            xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()] if origin is not None else [0]*3
            rpy = [float(v) for v in origin.get('rpy', '0 0 0').split()] if origin is not None else [0]*3
            fixed[joint.find('child').get('link')] = (joint.find('parent').get('link'),
                                                     translation_matrix(xyz) @ euler_matrix(*rpy))
        def owner_of(name):
            offset = np.eye(4)
            while name in fixed:
                name, transform = fixed[name]
                offset = transform @ offset
            return name, offset
        self.laser_owner, self.laser_offset = owner_of('laser_link')
        for link in robot.findall('link'):
            # Gazebo's ray sensor ignores its own parent collision body.
            if link.get('name') == 'laser_link':
                continue
            for collision in link.findall('collision'):
                mesh = collision.find('geometry/mesh')
                if mesh is None:
                    continue
                uri = mesh.get('filename')
                if not uri.startswith('package://'):
                    raise ValueError('Expected package collision mesh: ' + uri)
                package, relative = uri[len('package://'):].split('/', 1)
                data = (Path(packages.get_path(package)) / relative).read_bytes()
                count = struct.unpack_from('<I', data, 80)[0]
                if len(data) != 84 + 50 * count:
                    raise ValueError('Expected binary STL collision mesh: ' + uri)
                dtype = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])
                triangles = np.ndarray(count, dtype=dtype, buffer=data, offset=84)['vertices']
                vertices, indices = np.unique(triangles.reshape(-1, 3), axis=0, return_inverse=True)
                vertices = vertices.astype(float) * np.array([float(v) for v in mesh.get('scale', '1 1 1').split()])
                origin = collision.find('origin')
                matrix = np.eye(4)
                if origin is not None:
                    xyz = [float(v) for v in origin.get('xyz', '0 0 0').split()]
                    rpy = [float(v) for v in origin.get('rpy', '0 0 0').split()]
                    matrix = translation_matrix(xyz) @ euler_matrix(*rpy)
                vertices = (matrix[:3, :3] @ vertices.T).T + matrix[:3, 3]
                low, high = vertices.min(axis=0), vertices.max(axis=0)
                corners = np.array([[x, y, z] for x in (low[0], high[0])
                                    for y in (low[1], high[1]) for z in (low[2], high[2])])
                owner, relative = owner_of(link.get('name'))
                self.meshes.append((owner, relative, vertices, indices.reshape(-1, 3), corners))
        rospy.loginfo('Navigation self filter loaded %d collision meshes', len(self.meshes))
        self.subscriber = rospy.Subscriber('/scan', LaserScan, self.filter, queue_size=1)

    def update_links(self, msg):
        now = rospy.Time.now()
        if (now - self.last_pose_update).to_sec() < 0.025:
            return
        self.last_pose_update = now
        prefix = self.robot_name + '::'
        poses = {}
        # Use only this robot's links. Never inspect obstacle or cube poses.
        for name, pose in zip(msg.name, msg.pose):
            if name.startswith(prefix):
                q, p = pose.orientation, pose.position
                poses[name[len(prefix):]] = translation_matrix([p.x, p.y, p.z]) @ quaternion_matrix([q.x, q.y, q.z, q.w])
        with self.pose_lock:
            self.link_poses, self.pose_stamp = poses, now
            self.pose_history.append((now, poses))

    def filter(self, scan):
        if scan.header.frame_id.lstrip('/') != 'laser_link':
            rospy.logerr_throttle(2, 'Navigation self filter requires laser_link scans')
            return
        ranges = np.array(scan.ranges, dtype=float)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
        directions = np.column_stack((np.cos(angles), np.sin(angles)))
        points = ranges[:, None] * directions
        # Match the 1 cm padding of the local navigation footprint.
        chassis = ((points[:, 0] + 0.14621 >= -0.175) &
                   (points[:, 0] + 0.14621 <= 0.20) & (np.abs(points[:, 1]) <= 0.143))
        candidates = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges < 0.85) & ~chassis
        sections = []
        with self.pose_lock:
            history = [(stamp, poses) for stamp, poses in self.pose_history
                       if abs((scan.header.stamp - stamp).to_sec()) <= 0.22]
        if not history:
            rospy.logwarn_throttle(2, 'Navigation self filter awaiting current robot link poses')
            return
        for stamp, poses in history:
            key = stamp.to_nsec()
            if key not in self.section_cache:
                cross_sections = self.cross_sections(poses)
                if cross_sections is None:
                    return
                self.section_cache[key] = cross_sections
            if self.section_cache[key]:
                sections.append(np.concatenate(self.section_cache[key]))
        cutoff = scan.header.stamp.to_nsec() - int(1e9)
        self.section_cache = {key: value for key, value in self.section_cache.items() if key >= cutoff}
        own = np.zeros(len(ranges), dtype=bool)
        if sections and candidates.any():
            measured = ranges[candidates]
            errors = np.full_like(measured, np.inf)
            # Compare the nearest hit at each sampled instant. Combining the
            # meshes first lets a nearer link from another instant hide a
            # valid, farther self hit at the time of acquisition.
            ray_angles = angles[candidates, None] + np.array([-0.025, -0.0125, 0.0, 0.0125, 0.025])
            rays = np.stack((np.cos(ray_angles), np.sin(ray_angles)), axis=-1).reshape(-1, 2)
            for shape in sections:
                predicted = self_ranges(rays, shape).reshape(-1, 5)
                errors = np.minimum(errors, np.abs(measured[:, None] - predicted).min(axis=1))
            # Match the surface within five standard deviations of the 1 cm
            # range noise. Rays occluded by the robot never clear behind it.
            own[candidates] = errors <= 0.050
        ranges[chassis | own] = np.nan
        signature = (scan.angle_min, scan.angle_increment, len(ranges))
        if signature != self.scan_signature:
            self.external_history.clear()
            self.scan_signature = signature
        external = ranges.copy()
        # Reject short, isolated echoes during arm motion. Real obstacles are
        # already observed at longer range; a new short return must also appear
        # in the preceding two scans. Invalid rays never clear hidden space.
        short = np.isfinite(ranges) & (ranges < 0.30)
        for previous in self.external_history:
            matches = np.zeros(len(ranges), dtype=bool)
            for shift in range(-12, 13):
                source = np.roll(previous, shift)
                if shift > 0:
                    source[:shift] = np.nan
                elif shift < 0:
                    source[shift:] = np.nan
                matches |= np.isfinite(source) & (np.abs(source - ranges) <= 0.08)
            ranges[short & ~matches] = np.nan
        if len(self.external_history) < 2:
            ranges[short] = np.nan
        self.external_history.append(external)
        scan.ranges = ranges.tolist()
        self.publisher.publish(scan)

    def cross_sections(self, poses):
        sections = []
        if self.laser_owner not in poses:
            return None
        world_laser = poses[self.laser_owner] @ self.laser_offset
        laser_world = np.eye(4)
        laser_world[:3, :3] = world_laser[:3, :3].T
        laser_world[:3, 3] = -world_laser[:3, :3].T @ world_laser[:3, 3]
        for owner, relative, vertices, indices, corners in self.meshes:
            if owner not in poses:
                rospy.logwarn_throttle(2, 'Navigation self filter missing robot link %s', owner)
                return None
            transform = laser_world @ poses[owner] @ relative
            rotation, offset = transform[:3, :3], transform[:3, 3]
            bounds = (rotation @ corners.T).T + offset
            if bounds[:, 2].min() > 0 or bounds[:, 2].max() < 0:
                continue
            transformed = np.einsum("ij,kj->ki", rotation, vertices) + offset
            section = plane_segments(transformed[indices])
            if len(section):
                sections.append(section)
        return sections


if __name__ == '__main__':
    rospy.init_node('nav_scan')
    node = RobotSelfFilter()
    rospy.spin()
