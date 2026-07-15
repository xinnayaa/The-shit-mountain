#!/usr/bin/env python3
import math
import os
import random
from copy import deepcopy

import rospy
import rospkg
import yaml
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

from uav_task_allocation.msg import RegionStateArray, TaskAssignment


def load_yaml(path, fallback):
    if not path or not os.path.exists(path):
        return deepcopy(fallback)
    with open(path, "r") as stream:
        return yaml.safe_load(stream) or {}


def default_regions():
    return {
        "coverage_fraction_for_full_rate": 0.34,
        "default_coverage_gain": 0.22,
        "regions": [],
        "no_fly_zones": [],
    }


def default_uavs():
    return {
        "uavs": [
            {"id": "uav1", "namespace": "/uav1", "home": [0.0, 0.0, 0.0]},
            {"id": "uav2", "namespace": "/uav2", "home": [0.0, 7.0, 0.0]},
            {"id": "uav3", "namespace": "/uav3", "home": [0.0, 14.0, 0.0]},
        ]
    }


def default_allocator():
    return {
        "random_seed": 7,
        "decision_period_min": 8.0,
        "decision_period_max": 15.0,
        "min_dwell_time": 30.0,
        "switch_cooldown": 20.0,
        "low_battery_threshold": 0.30,
        "rho": 0.22,
        "nu": 1.0,
        "alpha": 0.02,
        "beta": 0.70,
        "eta": 1.0,
        "gamma_star": 0.50,
        "energy_full_range_m": 650.0,
        "capacity_penalty": 6.0,
        "conflict_penalty": 2.5,
        "no_fly_penalty": 8.0,
        "same_region_bonus": 0.15,
        "publish_rate": 2.0,
    }


def clamp(value, low, high):
    return max(low, min(high, value))


def distance_xy(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def point_in_rect(point, center, size):
    return abs(point[0] - center[0]) <= size[0] * 0.5 and abs(point[1] - center[1]) <= size[1] * 0.5


def ccw(a, b, c):
    return (c[1] - a[1]) * (b[0] - a[0]) > (b[1] - a[1]) * (c[0] - a[0])


def segments_intersect(a, b, c, d):
    return ccw(a, c, d) != ccw(b, c, d) and ccw(a, b, c) != ccw(a, b, d)


def segment_intersects_rect(a, b, center, size):
    if point_in_rect(a, center, size) or point_in_rect(b, center, size):
        return True
    cx, cy = center
    sx, sy = size[0] * 0.5, size[1] * 0.5
    corners = [
        (cx - sx, cy - sy),
        (cx + sx, cy - sy),
        (cx + sx, cy + sy),
        (cx - sx, cy + sy),
    ]
    edges = list(zip(corners, corners[1:] + corners[:1]))
    return any(segments_intersect(a, b, edge[0], edge[1]) for edge in edges)


class UavState:
    def __init__(self, cfg):
        self.uav_id = cfg["id"]
        self.namespace = cfg.get("namespace", "/" + self.uav_id).rstrip("/")
        self.home = [float(v) for v in cfg.get("home", [0.0, 0.0, 0.0])]
        self.position = list(self.home)
        self.battery = 1.0
        self.current_region = -1
        self.target_region = -1
        self.pending_region = -1
        self.state = "WAIT"
        self.available = True
        self.returning = False
        self.failed = False
        self.forced_return = False
        self.switch_count = 0
        self.assigned_since = rospy.Time.now()
        self.last_switch_time = rospy.Time(0)
        self.next_decision = rospy.Time(0)
        self.last_status_time = rospy.Time(0)

    def low_battery(self, threshold):
        return self.battery >= 0.0 and self.battery < threshold


class PopulationGameAllocator:
    def __init__(self):
        rospy.init_node("task_allocator")
        rospack = rospkg.RosPack()
        package_path = rospack.get_path("uav_task_allocation")

        regions_path = rospy.get_param("~regions_config", os.path.join(package_path, "config", "regions.yaml"))
        uavs_path = rospy.get_param("~uavs_config", os.path.join(package_path, "config", "uavs.yaml"))
        allocator_path = rospy.get_param("~allocator_config", os.path.join(package_path, "config", "allocator.yaml"))

        self.region_config = load_yaml(regions_path, default_regions())
        self.uav_config = load_yaml(uavs_path, default_uavs())
        self.params = default_allocator()
        self.params.update(load_yaml(allocator_path, {}))
        self.rng = random.Random(int(self.params.get("random_seed", 7)))

        self.x_ref = float(self.region_config.get("coverage_fraction_for_full_rate", 0.34))
        self.default_gain = float(self.region_config.get("default_coverage_gain", 0.22))
        self.coverage_gain_by_region = {}
        for region_cfg in self.region_config.get("regions", []):
            self.coverage_gain_by_region[int(region_cfg["id"])] = float(region_cfg.get("coverage_gain", self.default_gain))
        self.no_fly_zones = self.region_config.get("no_fly_zones", [])

        self.regions = {}
        self.uavs = {cfg["id"]: UavState(cfg) for cfg in self.uav_config.get("uavs", [])}
        self.assignment_pub = rospy.Publisher("/task_assignment", TaskAssignment, queue_size=50)
        self.command_pubs = {}

        rospy.Subscriber("/region_states", RegionStateArray, self.regions_cb, queue_size=10)
        rospy.Subscriber("/experiment/event", String, self.event_cb, queue_size=20)

        for uav in self.uavs.values():
            self.command_pubs[uav.uav_id] = rospy.Publisher("%s/task_assignment" % uav.namespace, TaskAssignment, queue_size=10)
            rospy.Subscriber("%s/current_task" % uav.namespace, TaskAssignment, self.status_cb, callback_args=uav.uav_id, queue_size=20)
            rospy.Subscriber("%s/pose" % uav.namespace, PoseStamped, self.pose_cb, callback_args=uav.uav_id, queue_size=20)
            rospy.Subscriber("%s/battery" % uav.namespace, BatteryState, self.battery_cb, callback_args=uav.uav_id, queue_size=20)

        self.timer = rospy.Timer(rospy.Duration(1.0 / float(self.params.get("publish_rate", 2.0))), self.step)
        rospy.loginfo("task_allocator ready for %d UAVs", len(self.uavs))

    def regions_cb(self, msg):
        self.regions = {int(region.id): region for region in msg.regions}

    def pose_cb(self, msg, uav_id):
        uav = self.uavs.get(uav_id)
        if not uav:
            return
        uav.position = [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]

    def battery_cb(self, msg, uav_id):
        uav = self.uavs.get(uav_id)
        if not uav:
            return
        if math.isfinite(msg.percentage) and msg.percentage >= 0.0:
            uav.battery = clamp(msg.percentage, 0.0, 1.0)

    def status_cb(self, msg, uav_id):
        uav = self.uavs.get(uav_id)
        if not uav:
            return
        previous_region = uav.current_region
        uav.current_region = int(msg.current_region)
        uav.target_region = int(msg.target_region)
        uav.pending_region = int(msg.pending_region)
        uav.state = msg.state
        uav.available = bool(msg.available)
        uav.returning = bool(msg.returning)
        uav.battery = clamp(float(msg.battery), 0.0, 1.0)
        uav.switch_count = int(msg.switch_count)
        uav.last_status_time = rospy.Time.now()
        if previous_region != uav.current_region and uav.current_region > 0:
            uav.assigned_since = rospy.Time.now()

    def event_cb(self, msg):
        if ":" not in msg.data:
            return
        uav_id, action = msg.data.split(":", 1)
        uav = self.uavs.get(uav_id)
        if not uav:
            return
        if action == "fail":
            uav.failed = True
            uav.forced_return = True
            rospy.logwarn("task_allocator marked %s failed", uav_id)
        elif action == "return":
            uav.forced_return = True
            rospy.logwarn("task_allocator forced %s to return", uav_id)

    def active_uavs(self):
        threshold = float(self.params.get("low_battery_threshold", 0.30))
        return [
            uav for uav in self.uavs.values()
            if not uav.failed and not uav.returning and not uav.low_battery(threshold)
        ]

    def schedule_next(self, uav, now):
        low = float(self.params.get("decision_period_min", 8.0))
        high = float(self.params.get("decision_period_max", 15.0))
        uav.next_decision = now + rospy.Duration(self.rng.uniform(low, high))

    def candidate_x(self, uav, region_id):
        active_count = max(len(self.active_uavs()), 1)
        delta = 1.0 / float(active_count)
        region = self.regions[region_id]
        x_value = float(region.x)
        if uav.current_region != region_id:
            x_value += delta
        return clamp(x_value, 0.0, 1.0)

    def coverage_term(self, region_id, x_value):
        gain = self.coverage_gain_by_region.get(region_id, self.default_gain)
        gamma_star = float(self.params.get("gamma_star", 0.50))
        return gain * gamma_star * clamp(x_value / max(self.x_ref, 1e-6), 0.0, 1.0)

    def constraint_penalty(self, uav, region):
        region_id = int(region.id)
        penalty = 0.0
        if uav.current_region != region_id and int(region.assigned_count) >= int(region.capacity):
            overflow = int(region.assigned_count) - int(region.capacity) + 1
            penalty += float(self.params.get("capacity_penalty", 6.0)) * max(overflow, 1)

        if uav.current_region != region_id and int(region.assigned_count) > 0:
            penalty += float(self.params.get("conflict_penalty", 2.5)) * int(region.assigned_count)

        start = (uav.position[0], uav.position[1])
        end = (region.center.x, region.center.y)
        for zone in self.no_fly_zones:
            center = zone.get("center", [0.0, 0.0])
            size = zone.get("size", [0.0, 0.0])
            if segment_intersects_rect(start, end, center, size):
                penalty += float(self.params.get("no_fly_penalty", 8.0))
        return penalty

    def payoff(self, uav, region_id):
        region = self.regions[region_id]
        x_value = self.candidate_x(uav, region_id)
        d = distance_xy((uav.position[0], uav.position[1]), (region.center.x, region.center.y))
        energy_range = max(float(self.params.get("energy_full_range_m", 650.0)), 1.0)
        energy = d / energy_range + max(0.0, 0.5 - uav.battery)
        penalty = self.constraint_penalty(uav, region)
        p = (
            float(region.q)
            + float(self.params.get("nu", 1.0)) * (-self.coverage_term(region_id, x_value) + float(region.w))
            - float(self.params.get("alpha", 0.02)) * d
            - float(self.params.get("beta", 0.70)) * energy
            - float(self.params.get("eta", 1.0)) * penalty
        )
        if uav.current_region == region_id:
            p += float(self.params.get("same_region_bonus", 0.15))
        return p

    def can_switch_now(self, uav, now):
        if uav.current_region <= 0:
            return True
        dwell = (now - uav.assigned_since).to_sec()
        cooldown = (now - uav.last_switch_time).to_sec()
        return dwell >= float(self.params.get("min_dwell_time", 30.0)) and cooldown >= float(self.params.get("switch_cooldown", 20.0))

    def select_region(self, uav):
        if not self.regions:
            return uav.current_region

        region_ids = sorted(self.regions.keys())
        payoffs = {rid: self.payoff(uav, rid) for rid in region_ids}
        if uav.current_region not in payoffs:
            return max(region_ids, key=lambda rid: payoffs[rid])

        current_payoff = payoffs[uav.current_region]
        probabilities = []
        rho = float(self.params.get("rho", 0.22))
        for rid in region_ids:
            if rid == uav.current_region:
                continue
            probabilities.append((rid, clamp(rho * max(payoffs[rid] - current_payoff, 0.0), 0.0, 1.0)))

        total = min(sum(prob for _, prob in probabilities), 1.0)
        if self.rng.random() >= total:
            return uav.current_region
        draw = self.rng.random() * max(sum(prob for _, prob in probabilities), 1e-9)
        acc = 0.0
        for rid, prob in probabilities:
            acc += prob
            if draw <= acc:
                return rid
        return max(region_ids, key=lambda rid: payoffs[rid])

    def publish_command(self, uav, target_region, pending_region=-1, state="ASSIGN"):
        msg = TaskAssignment()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "map"
        msg.uav_id = uav.uav_id
        msg.current_region = int(uav.current_region)
        msg.target_region = int(target_region)
        msg.pending_region = int(pending_region)
        msg.state = state
        msg.available = bool(not uav.failed and not uav.low_battery(float(self.params.get("low_battery_threshold", 0.30))))
        msg.returning = bool(uav.forced_return or uav.returning or state in ("RETURN", "FAIL"))
        msg.battery = float(uav.battery)
        msg.switch_count = int(uav.switch_count)
        self.assignment_pub.publish(msg)
        pub = self.command_pubs.get(uav.uav_id)
        if pub:
            pub.publish(msg)

    def force_return_if_needed(self, uav):
        threshold = float(self.params.get("low_battery_threshold", 0.30))
        if uav.failed:
            self.publish_command(uav, -1, -1, "FAIL")
            return True
        if uav.forced_return or uav.low_battery(threshold):
            self.publish_command(uav, -1, -1, "RETURN")
            return True
        return False

    def step(self, _event):
        now = rospy.Time.now()
        if not self.regions:
            return

        for uav in self.uavs.values():
            if self.force_return_if_needed(uav):
                continue

            if uav.next_decision == rospy.Time(0):
                self.schedule_next(uav, now)
                selected = self.select_region(uav)
                uav.last_switch_time = now
                self.publish_command(uav, selected, -1, "ASSIGN")
                continue

            if now < uav.next_decision:
                continue

            self.schedule_next(uav, now)
            if not self.can_switch_now(uav, now):
                self.publish_command(uav, uav.current_region, uav.pending_region, "HOLD")
                continue

            selected = self.select_region(uav)
            if selected == uav.current_region:
                self.publish_command(uav, uav.current_region, -1, "HOLD")
                continue

            uav.switch_count += 1
            uav.last_switch_time = now
            if uav.state == "TRANSIT":
                self.publish_command(uav, uav.current_region, selected, "ASSIGN")
            else:
                self.publish_command(uav, selected, -1, "ASSIGN")
            rospy.loginfo("%s selected region %s", uav.uav_id, selected)


if __name__ == "__main__":
    allocator = PopulationGameAllocator()
    rospy.spin()
