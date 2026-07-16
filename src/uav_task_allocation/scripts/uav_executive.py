#!/usr/bin/env python3
import math
import os
from copy import deepcopy

import rospy
import rospkg
import yaml
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

from uav_task_allocation.msg import TaskAssignment


def load_yaml(path, fallback):
    if not path or not os.path.exists(path):
        return deepcopy(fallback)
    with open(path, "r") as stream:
        return yaml.safe_load(stream) or {}


def clamp(value, low, high):
    return max(low, min(high, value))


def norm3(vector):
    return math.sqrt(vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2])


def norm2(vector):
    return math.sqrt(vector[0] * vector[0] + vector[1] * vector[1])


def default_regions():
    return {
        "frame_id": "map",
        "altitude": 10.0,
        "coverage_spacing": 8.0,
        "regions": [
            {"id": 1, "center": [20.0, 20.0], "size": [30.0, 24.0]},
            {"id": 2, "center": [70.0, 20.0], "size": [30.0, 24.0]},
            {"id": 3, "center": [20.0, 65.0], "size": [30.0, 24.0]},
            {"id": 4, "center": [70.0, 65.0], "size": [30.0, 24.0]},
        ],
    }


def default_uavs():
    return {
        "frame_id": "map",
        "altitude": 10.0,
        "cruise_speed": 3.0,
        "update_rate": 20.0,
        "low_battery_threshold": 0.30,
        "waypoint_tolerance": 1.2,
        "safety_distance": 5.0,
        "separation_gain": 2.0,
        "pose_timeout": 1.0,
        "battery_drain_per_meter": 0.00012,
        "battery_drain_per_second": 0.000015,
        "uavs": [
            {"id": "uav1", "namespace": "/uav1", "home": [0.0, 0.0, 0.0], "start_delay": 0.0},
            {"id": "uav2", "namespace": "/uav2", "home": [0.0, 7.0, 0.0], "start_delay": 2.0},
            {"id": "uav3", "namespace": "/uav3", "home": [0.0, 14.0, 0.0], "start_delay": 4.0},
        ],
    }


def default_allocator():
    return {"min_dwell_time": 30.0, "switch_cooldown": 20.0}


class UavExecutive:
    def __init__(self):
        rospy.init_node("uav_executive", anonymous=True)
        rospack = rospkg.RosPack()
        package_path = rospack.get_path("uav_task_allocation")

        self.uav_id = rospy.get_param("~uav_id", "uav1")
        regions_path = rospy.get_param("~regions_config", os.path.join(package_path, "config", "regions.yaml"))
        uavs_path = rospy.get_param("~uavs_config", os.path.join(package_path, "config", "uavs.yaml"))
        allocator_path = rospy.get_param("~allocator_config", os.path.join(package_path, "config", "allocator.yaml"))

        self.region_config = load_yaml(regions_path, default_regions())
        self.uav_config = load_yaml(uavs_path, default_uavs())
        allocator_config = default_allocator()
        allocator_config.update(load_yaml(allocator_path, {}))

        self.frame_id = self.region_config.get("frame_id", self.uav_config.get("frame_id", "map"))
        self.altitude = float(self.uav_config.get("altitude", self.region_config.get("altitude", 10.0)))
        self.cruise_speed = float(self.uav_config.get("cruise_speed", 3.0))
        self.update_rate = float(self.uav_config.get("update_rate", self.uav_config.get("setpoint_rate", 20.0)))
        self.low_battery_threshold = float(self.uav_config.get("low_battery_threshold", 0.30))
        self.waypoint_tolerance = float(self.uav_config.get("waypoint_tolerance", 1.2))
        self.safety_distance = float(self.uav_config.get("safety_distance", 5.0))
        self.separation_gain = float(self.uav_config.get("separation_gain", 2.0))
        self.pose_timeout = float(self.uav_config.get("pose_timeout", 1.0))
        self.coverage_spacing = float(self.region_config.get("coverage_spacing", 8.0))
        self.battery_drain_per_meter = float(self.uav_config.get("battery_drain_per_meter", 0.00012))
        self.battery_drain_per_second = float(self.uav_config.get("battery_drain_per_second", 0.000015))
        self.min_dwell_time = float(allocator_config.get("min_dwell_time", 30.0))
        self.switch_cooldown = float(allocator_config.get("switch_cooldown", 20.0))

        self.regions = {int(cfg["id"]): cfg for cfg in self.region_config.get("regions", [])}
        self.uav_cfg = self.find_uav_config()
        self.namespace = self.uav_cfg.get("namespace", "/" + self.uav_id).rstrip("/")
        self.home = [float(v) for v in self.uav_cfg.get("home", [0.0, 0.0, 0.0])]
        self.start_delay = float(self.uav_cfg.get("start_delay", 0.0))

        self.state = "WAIT"
        self.position = [self.home[0], self.home[1], self.home[2]]
        self.goal = [self.home[0], self.home[1], self.altitude]
        self.heading = 0.0
        self.other_poses = {}
        self.battery = 1.0
        self.current_region = -1
        self.target_region = -1
        self.pending_region = -1
        self.switch_count = 0
        self.coverage_waypoints = []
        self.coverage_index = 0
        self.region_enter_time = rospy.Time.now()
        self.last_switch_time = rospy.Time(0)
        self.last_update = rospy.Time.now()
        self.start_time = rospy.Time.now()
        self.failed = False
        self.forced_return = False

        self.pose_pub = rospy.Publisher("%s/pose" % self.namespace, PoseStamped, queue_size=20)
        self.battery_pub = rospy.Publisher("%s/battery" % self.namespace, BatteryState, queue_size=10)
        self.status_pub = rospy.Publisher("%s/current_task" % self.namespace, TaskAssignment, queue_size=10)
        self.coverage_path_pub = rospy.Publisher("%s/coverage_path" % self.namespace, Path, queue_size=5, latch=True)

        rospy.Subscriber("%s/task_assignment" % self.namespace, TaskAssignment, self.command_cb, queue_size=20)
        rospy.Subscriber("/experiment/event", String, self.event_cb, queue_size=10)
        for cfg in self.uav_config.get("uavs", []):
            other_id = cfg.get("id")
            if other_id == self.uav_id:
                continue
            other_ns = cfg.get("namespace", "/" + other_id).rstrip("/")
            rospy.Subscriber("%s/pose" % other_ns, PoseStamped, self.other_pose_cb, callback_args=other_id, queue_size=20)

        self.timer = rospy.Timer(rospy.Duration(1.0 / self.update_rate), self.step)
        rospy.loginfo("%s pure RViz executive started", self.uav_id)

    def find_uav_config(self):
        for cfg in self.uav_config.get("uavs", []):
            if cfg.get("id") == self.uav_id:
                return cfg
        rospy.logwarn("No config found for %s, using default home", self.uav_id)
        return {"id": self.uav_id, "namespace": "/" + self.uav_id, "home": [0.0, 0.0, 0.0], "start_delay": 0.0}

    def event_cb(self, msg):
        if ":" not in msg.data:
            return
        uav_id, action = msg.data.split(":", 1)
        if uav_id != self.uav_id:
            return
        if action == "fail":
            self.failed = True
            self.set_state("LAND")
            rospy.logwarn("%s received failure event", self.uav_id)
        elif action == "return":
            self.forced_return = True
            self.set_state("RETURN")
            rospy.logwarn("%s received return event", self.uav_id)

    def other_pose_cb(self, msg, uav_id):
        self.other_poses[uav_id] = {
            "stamp": msg.header.stamp if msg.header.stamp != rospy.Time(0) else rospy.Time.now(),
            "position": [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z],
        }

    def command_cb(self, msg):
        if msg.uav_id and msg.uav_id != self.uav_id:
            return
        if msg.state == "FAIL":
            self.failed = True
            self.target_region = -1
            self.pending_region = -1
            self.set_state("LAND")
            return
        if msg.state == "RETURN":
            self.forced_return = True
            self.target_region = -1
            self.pending_region = -1
            self.set_state("RETURN")
            return
        if msg.state not in ("ASSIGN", "HOLD"):
            return

        self.switch_count = max(self.switch_count, int(msg.switch_count))
        if msg.pending_region > 0:
            self.pending_region = int(msg.pending_region)
            return
        if msg.target_region <= 0:
            return

        target = int(msg.target_region)
        if target == self.current_region or target == self.target_region:
            return
        if self.state == "TRANSIT":
            self.pending_region = target
            return
        if self.state == "COVER" and not self.can_leave_region():
            self.pending_region = target
            return
        self.target_region = target
        if self.state in ("TAKEOFF", "WAIT"):
            return
        self.start_transit(target)

    def set_state(self, state):
        if self.state != state:
            rospy.loginfo("%s: %s -> %s", self.uav_id, self.state, state)
            self.state = state

    def can_leave_region(self):
        now = rospy.Time.now()
        dwell = (now - self.region_enter_time).to_sec()
        cooldown = (now - self.last_switch_time).to_sec()
        return dwell >= self.min_dwell_time and cooldown >= self.switch_cooldown

    def region_center(self, region_id):
        cfg = self.regions.get(region_id)
        if not cfg:
            return None
        return [float(cfg["center"][0]), float(cfg["center"][1]), self.altitude]

    def make_pose(self, xyz):
        msg = PoseStamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.frame_id
        msg.pose.position.x = xyz[0]
        msg.pose.position.y = xyz[1]
        msg.pose.position.z = xyz[2]
        half_yaw = 0.5 * self.heading
        msg.pose.orientation.z = math.sin(half_yaw)
        msg.pose.orientation.w = math.cos(half_yaw)
        return msg

    def reached(self, target, tolerance=None):
        tolerance = self.waypoint_tolerance if tolerance is None else tolerance
        return norm3([self.position[0] - target[0], self.position[1] - target[1], self.position[2] - target[2]]) <= tolerance

    def fallback_separation_unit(self, other_id):
        seed = sum(ord(char) for char in (self.uav_id + other_id))
        angle = (seed % 360) * math.pi / 180.0
        return math.cos(angle), math.sin(angle)

    def fresh_neighbors(self):
        now = rospy.Time.now()
        neighbors = []
        for other_id, data in self.other_poses.items():
            if (now - data["stamp"]).to_sec() <= self.pose_timeout:
                neighbors.append((other_id, data["position"]))
        return neighbors

    def desired_velocity(self, dt):
        delta = [self.goal[0] - self.position[0], self.goal[1] - self.position[1], self.goal[2] - self.position[2]]
        distance = norm3(delta)
        if distance < 1e-6:
            return [0.0, 0.0, 0.0]
        speed = min(self.cruise_speed, distance / max(dt, 1e-3))
        return [delta[0] / distance * speed, delta[1] / distance * speed, delta[2] / distance * speed]

    def apply_soft_separation(self, velocity):
        vx, vy, vz = velocity
        for other_id, other in self.fresh_neighbors():
            away = [self.position[0] - other[0], self.position[1] - other[1]]
            distance = norm2(away)
            if distance >= self.safety_distance:
                continue

            if distance < 1e-6:
                ux, uy = self.fallback_separation_unit(other_id)
                distance = 1e-6
            else:
                ux, uy = away[0] / distance, away[1] / distance

            inward = vx * ux + vy * uy
            if inward < 0.0:
                vx -= inward * ux
                vy -= inward * uy

            strength = (self.safety_distance - distance) / max(self.safety_distance, 1e-6)
            repulse = self.cruise_speed * self.separation_gain * (0.25 + strength)
            vx += repulse * ux
            vy += repulse * uy

        horizontal_speed = norm2([vx, vy])
        max_speed = self.cruise_speed * max(1.0, self.separation_gain)
        if horizontal_speed > max_speed:
            scale = max_speed / horizontal_speed
            vx *= scale
            vy *= scale
        return [vx, vy, vz]

    def enforce_hard_separation(self):
        for other_id, other in self.fresh_neighbors():
            away = [self.position[0] - other[0], self.position[1] - other[1]]
            distance = norm2(away)
            if distance >= self.safety_distance:
                continue
            if distance < 1e-6:
                ux, uy = self.fallback_separation_unit(other_id)
            else:
                ux, uy = away[0] / distance, away[1] / distance
            target_distance = self.safety_distance + 0.05
            self.position[0] = other[0] + ux * target_distance
            self.position[1] = other[1] + uy * target_distance

    def move_toward_goal(self, dt):
        previous = list(self.position)
        velocity = self.apply_soft_separation(self.desired_velocity(dt))
        self.position[0] += velocity[0] * dt
        self.position[1] += velocity[1] * dt
        self.position[2] += velocity[2] * dt
        self.enforce_hard_separation()
        horizontal_speed = norm2([velocity[0], velocity[1]])
        if horizontal_speed > 0.05:
            self.heading = math.atan2(velocity[1], velocity[0])
        return norm3([self.position[0] - previous[0], self.position[1] - previous[1], self.position[2] - previous[2]])

    def start_transit(self, region_id):
        center = self.region_center(region_id)
        if center is None:
            return
        self.target_region = region_id
        self.current_region = region_id
        self.coverage_waypoints = []
        self.coverage_index = 0
        self.goal = center
        self.last_switch_time = rospy.Time.now()
        self.set_state("TRANSIT")

    def generate_lawnmower(self, region_id):
        cfg = self.regions.get(region_id)
        if not cfg:
            return []
        cx, cy = float(cfg["center"][0]), float(cfg["center"][1])
        sx, sy = float(cfg["size"][0]), float(cfg["size"][1])
        x_min, x_max = cx - sx * 0.5, cx + sx * 0.5
        y_min, y_max = cy - sy * 0.5, cy + sy * 0.5
        waypoints = []
        y = y_min
        direction = 1
        while y <= y_max + 1e-6:
            if direction > 0:
                waypoints.append([x_min, y, self.altitude])
                waypoints.append([x_max, y, self.altitude])
            else:
                waypoints.append([x_max, y, self.altitude])
                waypoints.append([x_min, y, self.altitude])
            y += self.coverage_spacing
            direction *= -1
        if not waypoints:
            waypoints.append([cx, cy, self.altitude])
        closest = min(
            range(len(waypoints)),
            key=lambda i: norm3([waypoints[i][0] - self.position[0], waypoints[i][1] - self.position[1], 0.0]),
        )
        return waypoints[closest:] + waypoints[:closest]

    def publish_coverage_path(self):
        path = Path()
        path.header.stamp = rospy.Time.now()
        path.header.frame_id = self.frame_id
        for waypoint in self.coverage_waypoints:
            path.poses.append(self.make_pose(waypoint))
        try:
            self.coverage_path_pub.publish(path)
        except rospy.ROSException:
            pass

    def apply_pending_after_segment(self):
        if self.pending_region <= 0:
            return False
        if self.state == "COVER" and not self.can_leave_region():
            return False
        target = self.pending_region
        self.pending_region = -1
        self.switch_count += 1
        self.start_transit(target)
        return True

    def step_wait(self):
        self.goal = [self.home[0], self.home[1], self.altitude]
        if (rospy.Time.now() - self.start_time).to_sec() >= self.start_delay:
            self.set_state("TAKEOFF")

    def step_takeoff(self):
        self.goal = [self.home[0], self.home[1], self.altitude]
        if self.reached(self.goal):
            if self.target_region > 0:
                self.start_transit(self.target_region)
            else:
                self.set_state("DECIDE")

    def step_decide(self):
        if self.target_region > 0:
            self.start_transit(self.target_region)
        else:
            self.goal = [self.position[0], self.position[1], self.altitude]

    def step_transit(self):
        if self.target_region <= 0:
            self.set_state("DECIDE")
            return
        center = self.region_center(self.target_region)
        if center is None:
            self.set_state("DECIDE")
            return
        self.goal = center
        if self.reached(center):
            if self.pending_region > 0:
                target = self.pending_region
                self.pending_region = -1
                self.start_transit(target)
                return
            self.region_enter_time = rospy.Time.now()
            self.coverage_waypoints = self.generate_lawnmower(self.target_region)
            self.coverage_index = 0
            self.publish_coverage_path()
            if self.coverage_waypoints:
                self.goal = self.coverage_waypoints[0]
            self.set_state("COVER")

    def step_cover(self):
        if not self.coverage_waypoints:
            self.coverage_waypoints = self.generate_lawnmower(self.current_region)
            self.coverage_index = 0
            self.publish_coverage_path()
        if not self.coverage_waypoints:
            self.set_state("DECIDE")
            return

        self.goal = self.coverage_waypoints[self.coverage_index]
        if self.reached(self.goal):
            self.coverage_index = (self.coverage_index + 1) % len(self.coverage_waypoints)
            if self.apply_pending_after_segment():
                return
            self.goal = self.coverage_waypoints[self.coverage_index]

    def step_return(self):
        self.current_region = -1
        self.target_region = -1
        self.pending_region = -1
        home_high = [self.home[0], self.home[1], self.altitude]
        if not self.reached(home_high):
            self.goal = home_high
            return
        self.set_state("LAND")

    def step_land(self):
        self.current_region = -1
        self.target_region = -1
        self.pending_region = -1
        self.goal = [self.home[0], self.home[1], 0.0]

    def update_state_machine(self):
        if self.battery < self.low_battery_threshold and self.state not in ("RETURN", "LAND"):
            self.forced_return = True
            self.set_state("RETURN")

        if self.state == "WAIT":
            self.step_wait()
        elif self.state == "TAKEOFF":
            self.step_takeoff()
        elif self.state == "TRANSIT":
            self.step_transit()
        elif self.state == "COVER":
            self.step_cover()
        elif self.state == "DECIDE":
            self.step_decide()
        elif self.state == "RETURN":
            self.step_return()
        elif self.state == "LAND":
            self.step_land()

    def publish_feedback(self):
        if rospy.is_shutdown():
            return
        pose = self.make_pose(self.position)
        battery_msg = BatteryState()
        battery_msg.header.stamp = pose.header.stamp
        battery_msg.header.frame_id = self.frame_id
        battery_msg.percentage = self.battery
        try:
            self.pose_pub.publish(pose)
            self.battery_pub.publish(battery_msg)
        except rospy.ROSException:
            pass

    def publish_status(self):
        msg = TaskAssignment()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.frame_id
        msg.uav_id = self.uav_id
        msg.current_region = int(self.current_region)
        msg.target_region = int(self.target_region)
        msg.pending_region = int(self.pending_region)
        msg.state = self.state
        msg.returning = self.state in ("RETURN", "LAND") or self.forced_return
        msg.available = bool(not self.failed and not msg.returning and self.battery >= self.low_battery_threshold)
        msg.battery = float(self.battery)
        msg.switch_count = int(self.switch_count)
        try:
            self.status_pub.publish(msg)
        except rospy.ROSException:
            pass

    def step(self, _event):
        if rospy.is_shutdown():
            return
        now = rospy.Time.now()
        dt = max((now - self.last_update).to_sec(), 0.0)
        self.last_update = now

        self.update_state_machine()
        moved = self.move_toward_goal(dt)
        if self.state not in ("WAIT", "LAND"):
            self.battery = clamp(
                self.battery - dt * self.battery_drain_per_second - moved * self.battery_drain_per_meter,
                0.0,
                1.0,
            )
        self.publish_feedback()
        self.publish_status()


if __name__ == "__main__":
    UavExecutive()
    rospy.spin()
