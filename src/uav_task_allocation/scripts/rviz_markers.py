#!/usr/bin/env python3
import math
import os
from copy import deepcopy

import rospy
import rospkg
import yaml
from geometry_msgs.msg import Point, PoseStamped
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from uav_task_allocation.msg import RegionStateArray, TaskAssignment


def load_yaml(path, fallback):
    if not path or not os.path.exists(path):
        return deepcopy(fallback)
    with open(path, "r") as stream:
        return yaml.safe_load(stream) or {}


def default_uavs():
    return {
        "safety_distance": 5.0,
        "uavs": [
            {"id": "uav1", "namespace": "/uav1"},
            {"id": "uav2", "namespace": "/uav2"},
            {"id": "uav3", "namespace": "/uav3"},
        ]
    }


def point_xyz(x, y, z):
    p = Point()
    p.x = x
    p.y = y
    p.z = z
    return p


def color(r, g, b, a=1.0):
    c = ColorRGBA()
    c.r = r
    c.g = g
    c.b = b
    c.a = a
    return c


def yaw_from_pose(pose):
    q = pose.orientation
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def offset_point(pose, dx, dy, dz):
    yaw = yaw_from_pose(pose)
    c = math.cos(yaw)
    s = math.sin(yaw)
    return point_xyz(
        pose.position.x + dx * c - dy * s,
        pose.position.y + dx * s + dy * c,
        pose.position.z + dz,
    )


class RvizMarkers:
    def __init__(self):
        rospy.init_node("rviz_markers")
        rospack = rospkg.RosPack()
        package_path = rospack.get_path("uav_task_allocation")
        uavs_path = rospy.get_param("~uavs_config", os.path.join(package_path, "config", "uavs.yaml"))

        self.uav_config = load_yaml(uavs_path, default_uavs())
        self.frame_id = rospy.get_param("~frame_id", "map")
        self.q_max = float(rospy.get_param("~q_max", 10.0))
        self.publish_rate = float(rospy.get_param("~publish_rate", 5.0))
        self.max_traj_points = int(rospy.get_param("~max_traj_points", 800))
        self.safety_distance = float(self.uav_config.get("safety_distance", 5.0))

        self.regions = {}
        self.uav_status = {}
        self.uav_poses = {}
        self.uav_traces = {}
        self.last_region = {}
        self.switch_arrows = []
        self.uav_colors = {
            "uav1": color(0.10, 0.35, 1.00, 1.0),
            "uav2": color(1.00, 0.45, 0.08, 1.0),
            "uav3": color(0.55, 0.12, 0.90, 1.0),
        }

        rospy.Subscriber("/region_states", RegionStateArray, self.region_cb, queue_size=10)
        for cfg in self.uav_config.get("uavs", []):
            uav_id = cfg.get("id")
            namespace = cfg.get("namespace", "/" + uav_id).rstrip("/")
            rospy.Subscriber("%s/current_task" % namespace, TaskAssignment, self.status_cb, callback_args=uav_id, queue_size=20)
            rospy.Subscriber("%s/pose" % namespace, PoseStamped, self.pose_cb, callback_args=uav_id, queue_size=50)

        self.marker_pub = rospy.Publisher("/visualization_marker_array", MarkerArray, queue_size=5)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.publish_rate), self.publish_markers)
        rospy.loginfo("rviz_markers started")

    def region_cb(self, msg):
        self.frame_id = msg.header.frame_id or self.frame_id
        self.regions = {int(region.id): region for region in msg.regions}

    def pose_cb(self, msg, uav_id):
        self.uav_poses[uav_id] = msg.pose
        trace = self.uav_traces.setdefault(uav_id, [])
        trace.append(point_xyz(msg.pose.position.x, msg.pose.position.y, msg.pose.position.z))
        if len(trace) > self.max_traj_points:
            del trace[: len(trace) - self.max_traj_points]

    def status_cb(self, msg, uav_id):
        old_region = self.last_region.get(uav_id, -1)
        new_region = int(msg.current_region)
        if old_region > 0 and new_region > 0 and old_region != new_region:
            self.add_switch_arrow(uav_id, old_region, new_region)
        if new_region > 0:
            self.last_region[uav_id] = new_region
        self.uav_status[uav_id] = msg

    def add_switch_arrow(self, uav_id, old_region, new_region):
        if old_region not in self.regions or new_region not in self.regions:
            return
        self.switch_arrows.append(
            {
                "uav_id": uav_id,
                "from": self.regions[old_region].center,
                "to": self.regions[new_region].center,
                "expires": rospy.Time.now() + rospy.Duration(18.0),
            }
        )

    def make_marker(self, marker_id, namespace, marker_type):
        marker = Marker()
        marker.header.stamp = rospy.Time.now()
        marker.header.frame_id = self.frame_id
        marker.ns = namespace
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        return marker

    def region_size(self, region):
        if len(region.corners) < 4:
            return 1.0, 1.0
        xs = [p.x for p in region.corners]
        ys = [p.y for p in region.corners]
        return max(xs) - min(xs), max(ys) - min(ys)

    def add_region_markers(self, markers, next_id):
        for region_id in sorted(self.regions):
            region = self.regions[region_id]
            ratio = max(0.0, min(1.0, float(region.q) / max(self.q_max, 1e-6)))
            fill = self.make_marker(next_id, "region_fill", Marker.CUBE)
            next_id += 1
            sx, sy = self.region_size(region)
            fill.pose.position.x = region.center.x
            fill.pose.position.y = region.center.y
            fill.pose.position.z = 0.03
            fill.scale.x = sx
            fill.scale.y = sy
            fill.scale.z = 0.05
            fill.color = color(ratio, 1.0 - ratio, 0.05, 0.35)
            markers.append(fill)

            boundary = self.make_marker(next_id, "region_boundary", Marker.LINE_STRIP)
            next_id += 1
            boundary.scale.x = 0.25
            boundary.color = color(0.05, 0.05, 0.05, 1.0)
            boundary.points = list(region.corners) + ([region.corners[0]] if region.corners else [])
            markers.append(boundary)

            text = self.make_marker(next_id, "region_text", Marker.TEXT_VIEW_FACING)
            next_id += 1
            text.pose.position.x = region.center.x
            text.pose.position.y = region.center.y
            text.pose.position.z = 13.5
            text.scale.z = 2.0
            text.color = color(1.0, 1.0, 1.0, 1.0)
            text.text = "Region %d | q=%.2f | n=%d" % (region.id, region.q, region.assigned_count)
            markers.append(text)
        return next_id

    def add_uav_model(self, markers, next_id, uav_id, pose):
        uav_color = self.uav_colors.get(uav_id, color(0.2, 0.7, 1.0, 1.0))

        body = self.make_marker(next_id, "uav_body", Marker.CUBE)
        next_id += 1
        body.pose = pose
        body.scale.x = 1.7
        body.scale.y = 0.62
        body.scale.z = 0.35
        body.color = uav_color
        markers.append(body)

        arms = self.make_marker(next_id, "uav_arms", Marker.LINE_LIST)
        next_id += 1
        arms.scale.x = 0.16
        arms.color = uav_color
        arms.points = [
            offset_point(pose, -1.45, -1.45, 0.0),
            offset_point(pose, 1.45, 1.45, 0.0),
            offset_point(pose, -1.45, 1.45, 0.0),
            offset_point(pose, 1.45, -1.45, 0.0),
        ]
        markers.append(arms)

        for dx, dy in [(-1.55, -1.55), (1.55, 1.55), (-1.55, 1.55), (1.55, -1.55)]:
            rotor = self.make_marker(next_id, "uav_rotor", Marker.CYLINDER)
            next_id += 1
            rotor.pose.position = offset_point(pose, dx, dy, 0.02)
            rotor.pose.orientation.w = 1.0
            rotor.scale.x = 0.9
            rotor.scale.y = 0.9
            rotor.scale.z = 0.08
            rotor.color = color(0.03, 0.03, 0.04, 0.88)
            markers.append(rotor)

            hub = self.make_marker(next_id, "uav_rotor_hub", Marker.SPHERE)
            next_id += 1
            hub.pose.position = offset_point(pose, dx, dy, 0.10)
            hub.pose.orientation.w = 1.0
            hub.scale.x = 0.22
            hub.scale.y = 0.22
            hub.scale.z = 0.16
            hub.color = uav_color
            markers.append(hub)

        nose = self.make_marker(next_id, "uav_nose", Marker.ARROW)
        next_id += 1
        nose.points = [
            offset_point(pose, 0.65, 0.0, 0.18),
            offset_point(pose, 2.25, 0.0, 0.18),
        ]
        nose.scale.x = 0.16
        nose.scale.y = 0.35
        nose.scale.z = 0.35
        nose.color = color(1.0, 0.95, 0.25, 1.0)
        markers.append(nose)

        safety = self.make_marker(next_id, "uav_safety_distance", Marker.LINE_STRIP)
        next_id += 1
        safety.scale.x = 0.08
        safety.color = color(0.35, 0.95, 1.0, 0.55)
        safety.points = []
        for step in range(49):
            angle = 2.0 * math.pi * float(step) / 48.0
            safety.points.append(
                point_xyz(
                    pose.position.x + self.safety_distance * math.cos(angle),
                    pose.position.y + self.safety_distance * math.sin(angle),
                    pose.position.z - 0.45,
                )
            )
        markers.append(safety)

        label = self.make_marker(next_id, "uav_label", Marker.TEXT_VIEW_FACING)
        next_id += 1
        label.pose.position.x = pose.position.x
        label.pose.position.y = pose.position.y
        label.pose.position.z = pose.position.z + 2.0
        label.scale.z = 1.2
        label.color = color(1.0, 1.0, 1.0, 1.0)
        status = self.uav_status.get(uav_id)
        label.text = "%s | %s | R%d" % (uav_id, status.state if status else "WAIT", status.current_region if status else -1)
        markers.append(label)
        return next_id

    def add_uav_markers(self, markers, next_id):
        for uav_id, pose in sorted(self.uav_poses.items()):
            next_id = self.add_uav_model(markers, next_id, uav_id, pose)
            trace = self.uav_traces.get(uav_id, [])
            if len(trace) >= 2:
                line = self.make_marker(next_id, "uav_trace", Marker.LINE_STRIP)
                next_id += 1
                line.scale.x = 0.18
                line.color = self.uav_colors.get(uav_id, color(0.2, 0.7, 1.0, 1.0))
                line.points = trace
                markers.append(line)
        return next_id

    def add_switch_markers(self, markers, next_id):
        now = rospy.Time.now()
        self.switch_arrows = [arrow for arrow in self.switch_arrows if arrow["expires"] > now]
        for arrow_info in self.switch_arrows:
            arrow = self.make_marker(next_id, "task_switch_arrow", Marker.ARROW)
            next_id += 1
            start = arrow_info["from"]
            end = arrow_info["to"]
            arrow.points = [
                point_xyz(start.x, start.y, 11.0),
                point_xyz(end.x, end.y, 11.0),
            ]
            arrow.scale.x = 0.35
            arrow.scale.y = 1.0
            arrow.scale.z = 1.0
            arrow.color = self.uav_colors.get(arrow_info["uav_id"], color(1.0, 1.0, 1.0, 1.0))
            markers.append(arrow)
        return next_id

    def publish_markers(self, _event):
        if rospy.is_shutdown():
            return
        array = MarkerArray()
        delete_all = Marker()
        delete_all.action = Marker.DELETEALL
        array.markers.append(delete_all)

        markers = []
        next_id = 1
        next_id = self.add_region_markers(markers, next_id)
        next_id = self.add_uav_markers(markers, next_id)
        self.add_switch_markers(markers, next_id)
        array.markers.extend(markers)
        try:
            self.marker_pub.publish(array)
        except rospy.ROSException:
            pass


if __name__ == "__main__":
    RvizMarkers()
    rospy.spin()
