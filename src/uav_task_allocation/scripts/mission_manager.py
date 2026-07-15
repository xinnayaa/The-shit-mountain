#!/usr/bin/env python3
import csv
import math
import os
from copy import deepcopy

import rospy
import rospkg
import yaml
from geometry_msgs.msg import Point
from std_msgs.msg import String

from uav_task_allocation.msg import RegionState, RegionStateArray, TaskAssignment


def clamp(value, low, high):
    return max(low, min(high, value))


def load_yaml(path, fallback):
    if not path or not os.path.exists(path):
        return deepcopy(fallback)
    with open(path, "r") as stream:
        data = yaml.safe_load(stream) or {}
    return data


def default_regions():
    return {
        "frame_id": "map",
        "altitude": 10.0,
        "q_max": 10.0,
        "coverage_fraction_for_full_rate": 0.34,
        "default_coverage_gain": 0.22,
        "regions": [
            {"id": 1, "name": "Region 1", "center": [20.0, 20.0], "size": [30.0, 24.0], "w": 0.07, "q0": 2.0, "capacity": 2},
            {"id": 2, "name": "Region 2", "center": [70.0, 20.0], "size": [30.0, 24.0], "w": 0.07, "q0": 2.0, "capacity": 2},
            {"id": 3, "name": "Region 3", "center": [20.0, 65.0], "size": [30.0, 24.0], "w": 0.07, "q0": 2.0, "capacity": 2},
            {"id": 4, "name": "Region 4", "center": [70.0, 65.0], "size": [30.0, 24.0], "w": 0.07, "q0": 2.0, "capacity": 2},
        ],
    }


def default_experiments():
    return {"experiments": {"uniform": {"duration": 420.0, "log_prefix": "uniform", "events": []}}}


def default_uavs():
    return {
        "uavs": [
            {"id": "uav1", "namespace": "/uav1"},
            {"id": "uav2", "namespace": "/uav2"},
            {"id": "uav3", "namespace": "/uav3"},
        ]
    }


class RegionModel:
    def __init__(self, config, frame_id, q_max, default_gain, x_ref):
        self.id = int(config["id"])
        self.name = config.get("name", "Region %d" % self.id)
        self.center_xy = [float(config["center"][0]), float(config["center"][1])]
        self.size_xy = [float(config["size"][0]), float(config["size"][1])]
        self.base_w = float(config.get("w", 0.07))
        self.w = self.base_w
        self.q = float(config.get("q0", 1.0))
        self.capacity = int(config.get("capacity", 2))
        self.coverage_gain = float(config.get("coverage_gain", default_gain))
        self.x_ref = float(x_ref)
        self.q_max = float(q_max)
        self.frame_id = frame_id
        self.x = 0.0
        self.assigned_count = 0
        self.event_active = False

    def corners(self):
        cx, cy = self.center_xy
        sx, sy = self.size_xy
        half_x = sx * 0.5
        half_y = sy * 0.5
        return [
            Point(cx - half_x, cy - half_y, 0.0),
            Point(cx + half_x, cy - half_y, 0.0),
            Point(cx + half_x, cy + half_y, 0.0),
            Point(cx - half_x, cy + half_y, 0.0),
        ]

    def center_point(self):
        return Point(self.center_xy[0], self.center_xy[1], 0.0)

    def coverage_rate(self):
        saturation = clamp(self.x / max(self.x_ref, 1e-6), 0.0, 1.0)
        return self.coverage_gain * self.q * saturation

    def integrate(self, dt):
        dq = self.w - self.coverage_rate()
        self.q = clamp(self.q + dq * dt, 0.0, self.q_max)

    def to_msg(self, stamp):
        msg = RegionState()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.id = self.id
        msg.name = self.name
        msg.center = self.center_point()
        msg.corners = self.corners()
        msg.q = self.q
        msg.w = self.w
        msg.x = self.x
        msg.assigned_count = self.assigned_count
        msg.capacity = self.capacity
        msg.event_active = self.event_active
        return msg


class MissionManager:
    def __init__(self):
        rospy.init_node("mission_manager")
        rospack = rospkg.RosPack()
        package_path = rospack.get_path("uav_task_allocation")

        regions_path = rospy.get_param("~regions_config", os.path.join(package_path, "config", "regions.yaml"))
        uavs_path = rospy.get_param("~uavs_config", os.path.join(package_path, "config", "uavs.yaml"))
        experiments_path = rospy.get_param("~experiments_config", os.path.join(package_path, "config", "experiments.yaml"))
        self.experiment_name = rospy.get_param("~experiment", "uniform")
        self.publish_rate = float(rospy.get_param("~publish_rate", 10.0))
        self.log_rate = float(rospy.get_param("~log_rate", 2.0))
        self.enable_logging = bool(rospy.get_param("~enable_logging", True))

        self.region_config = load_yaml(regions_path, default_regions())
        self.uav_config = load_yaml(uavs_path, default_uavs())
        self.experiment_config = load_yaml(experiments_path, default_experiments())
        self.frame_id = self.region_config.get("frame_id", "map")
        self.q_max = float(self.region_config.get("q_max", 10.0))
        self.x_ref = float(self.region_config.get("coverage_fraction_for_full_rate", 0.34))
        default_gain = float(self.region_config.get("default_coverage_gain", 0.22))

        self.regions = {}
        for region_cfg in self.region_config.get("regions", []):
            region = RegionModel(region_cfg, self.frame_id, self.q_max, default_gain, self.x_ref)
            self.regions[region.id] = region

        all_experiments = self.experiment_config.get("experiments", {})
        self.experiment = all_experiments.get(self.experiment_name, all_experiments.get("uniform", {}))
        self.events = sorted(deepcopy(self.experiment.get("events", [])), key=lambda item: float(item.get("time", 0.0)))
        for event in self.events:
            event["_done"] = False
        duration_override = float(rospy.get_param("~duration", 0.0))
        self.duration = duration_override if duration_override > 0.0 else float(self.experiment.get("duration", 0.0))

        self.assignments = {}
        self.event_pub = rospy.Publisher("/experiment/event", String, queue_size=10, latch=False)
        self.regions_pub = rospy.Publisher("/region_states", RegionStateArray, queue_size=10)
        self.status_subs = []
        for cfg in self.uav_config.get("uavs", []):
            namespace = cfg.get("namespace", "/" + cfg.get("id", "uav")).rstrip("/")
            self.status_subs.append(rospy.Subscriber("%s/current_task" % namespace, TaskAssignment, self.assignment_cb, queue_size=20))

        self.start_time = rospy.Time.now()
        self.last_update = self.start_time
        self.last_log = self.start_time
        self.log_file = None
        self.log_writer = None
        if self.enable_logging:
            self.open_log(package_path)

        self.timer = rospy.Timer(rospy.Duration(1.0 / self.publish_rate), self.step)
        rospy.loginfo("mission_manager running experiment '%s' with %d regions", self.experiment_name, len(self.regions))

    def open_log(self, package_path):
        log_dir = rospy.get_param("~log_dir", os.path.join(package_path, "results"))
        os.makedirs(log_dir, exist_ok=True)
        prefix = self.experiment.get("log_prefix", self.experiment_name)
        path = os.path.join(log_dir, "%s_region_states.csv" % prefix)
        self.log_file = open(path, "w", newline="")
        fieldnames = ["time"]
        for rid in sorted(self.regions):
            fieldnames += ["q_%d" % rid, "w_%d" % rid, "x_%d" % rid, "n_%d" % rid]
        self.log_writer = csv.DictWriter(self.log_file, fieldnames=fieldnames)
        self.log_writer.writeheader()
        rospy.loginfo("mission_manager logging region states to %s", path)

    def assignment_cb(self, msg):
        self.assignments[msg.uav_id] = {
            "region": int(msg.current_region),
            "state": msg.state,
            "available": bool(msg.available),
            "returning": bool(msg.returning),
        }

    def elapsed(self, stamp=None):
        stamp = stamp or rospy.Time.now()
        return (stamp - self.start_time).to_sec()

    def apply_events(self, elapsed):
        for event in self.events:
            event_time = float(event.get("time", 0.0))
            if event.get("_done") or elapsed < event_time:
                continue

            event_type = event.get("type", "")
            if event_type == "risk_spike":
                rid = int(event.get("region", -1))
                if rid in self.regions:
                    self.regions[rid].q = clamp(self.regions[rid].q + float(event.get("delta_q", 0.0)), 0.0, self.q_max)
                    self.regions[rid].event_active = True
                    rospy.loginfo("Injected risk spike on region %d", rid)
            elif event_type in ("uav_return", "uav_failure"):
                uav_id = event.get("uav_id", "")
                self.event_pub.publish(String("%s:%s" % (uav_id, "fail" if event_type == "uav_failure" else "return")))
                rospy.logwarn("Injected %s for %s", event_type, uav_id)
            elif event_type == "w_multiplier":
                rid = int(event.get("region", -1))
                if rid in self.regions:
                    rospy.loginfo("Activated w multiplier %.2f on region %d", float(event.get("multiplier", 1.0)), rid)
            event["_done"] = True

        for region in self.regions.values():
            multiplier = 1.0
            region.event_active = False
            for event in self.events:
                if event.get("type") != "w_multiplier":
                    continue
                if int(event.get("region", -1)) != region.id:
                    continue
                start = float(event.get("time", 0.0))
                duration = event.get("duration", None)
                active = elapsed >= start and (duration is None or elapsed <= start + float(duration))
                if active:
                    multiplier *= float(event.get("multiplier", 1.0))
                    region.event_active = True
            region.w = region.base_w * multiplier

    def update_allocation_fractions(self):
        counts = {rid: 0 for rid in self.regions}
        active_total = 0
        for assignment in self.assignments.values():
            state = assignment.get("state", "")
            available = assignment.get("available", False)
            returning = assignment.get("returning", False)
            region_id = int(assignment.get("region", -1))
            covering = state in ("COVER", "DECIDE")
            if available and not returning:
                active_total += 1
            if available and not returning and covering and region_id in counts:
                counts[region_id] += 1

        for rid, region in self.regions.items():
            region.assigned_count = counts.get(rid, 0)
            region.x = float(region.assigned_count) / float(active_total) if active_total > 0 else 0.0

    def step(self, _event):
        now = rospy.Time.now()
        dt = max((now - self.last_update).to_sec(), 0.0)
        self.last_update = now
        elapsed = self.elapsed(now)

        self.apply_events(elapsed)
        self.update_allocation_fractions()
        for region in self.regions.values():
            region.integrate(dt)

        self.publish_regions(now)
        if self.enable_logging and (now - self.last_log).to_sec() >= 1.0 / self.log_rate:
            self.write_log(elapsed)
            self.last_log = now

        if self.duration > 0.0 and elapsed >= self.duration:
            rospy.loginfo("Experiment '%s' reached %.1f s, shutting down mission_manager", self.experiment_name, self.duration)
            rospy.signal_shutdown("experiment complete")

    def publish_regions(self, stamp):
        msg = RegionStateArray()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.regions = [self.regions[rid].to_msg(stamp) for rid in sorted(self.regions)]
        self.regions_pub.publish(msg)

    def write_log(self, elapsed):
        if not self.log_writer:
            return
        row = {"time": "%.3f" % elapsed}
        for rid in sorted(self.regions):
            region = self.regions[rid]
            row["q_%d" % rid] = "%.5f" % region.q
            row["w_%d" % rid] = "%.5f" % region.w
            row["x_%d" % rid] = "%.5f" % region.x
            row["n_%d" % rid] = region.assigned_count
        self.log_writer.writerow(row)
        self.log_file.flush()

    def close(self):
        if self.log_file:
            self.log_file.close()


if __name__ == "__main__":
    manager = MissionManager()
    try:
        rospy.spin()
    finally:
        manager.close()
