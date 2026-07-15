#!/usr/bin/env python3
import csv
import math
import os
from copy import deepcopy

import rospy
import rospkg
import yaml
from geometry_msgs.msg import PoseStamped

from uav_task_allocation.msg import RegionStateArray, TaskAssignment


def load_yaml(path, fallback):
    if not path or not os.path.exists(path):
        return deepcopy(fallback)
    with open(path, "r") as stream:
        return yaml.safe_load(stream) or {}


def default_uavs():
    return {
        "uavs": [
            {"id": "uav1", "namespace": "/uav1"},
            {"id": "uav2", "namespace": "/uav2"},
            {"id": "uav3", "namespace": "/uav3"},
        ]
    }


def default_regions():
    return {"regions": [{"id": 1}, {"id": 2}, {"id": 3}, {"id": 4}]}


def default_experiments():
    return {"experiments": {"uniform": {"duration": 420.0, "log_prefix": "uniform"}}}


def distance(a, b):
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


class ExperimentRecorder:
    def __init__(self):
        rospy.init_node("experiment_recorder")
        rospack = rospkg.RosPack()
        package_path = rospack.get_path("uav_task_allocation")

        self.experiment_name = rospy.get_param("~experiment", "uniform")
        uavs_path = rospy.get_param("~uavs_config", os.path.join(package_path, "config", "uavs.yaml"))
        regions_path = rospy.get_param("~regions_config", os.path.join(package_path, "config", "regions.yaml"))
        experiments_path = rospy.get_param("~experiments_config", os.path.join(package_path, "config", "experiments.yaml"))
        self.uav_config = load_yaml(uavs_path, default_uavs())
        self.region_config = load_yaml(regions_path, default_regions())
        self.experiment_config = load_yaml(experiments_path, default_experiments())
        self.experiment = self.experiment_config.get("experiments", {}).get(self.experiment_name, {})

        self.region_ids = [int(cfg["id"]) for cfg in self.region_config.get("regions", [])]
        self.uav_ids = [cfg["id"] for cfg in self.uav_config.get("uavs", [])]
        self.namespaces = {cfg["id"]: cfg.get("namespace", "/" + cfg["id"]).rstrip("/") for cfg in self.uav_config.get("uavs", [])}
        duration_override = float(rospy.get_param("~duration", 0.0))
        self.duration = duration_override if duration_override > 0.0 else float(self.experiment.get("duration", 0.0))
        self.sample_rate = float(rospy.get_param("~sample_rate", 2.0))
        self.log_dir = rospy.get_param("~log_dir", os.path.join(package_path, "results"))
        os.makedirs(self.log_dir, exist_ok=True)
        self.prefix = rospy.get_param("~log_prefix", self.experiment.get("log_prefix", self.experiment_name))

        self.start_time = rospy.Time.now()
        self.regions = {}
        self.status = {}
        self.poses = {}
        self.previous_poses = {}
        self.total_distance = {uav_id: 0.0 for uav_id in self.uav_ids}
        self.switch_counts = {uav_id: 0 for uav_id in self.uav_ids}

        rospy.Subscriber("/region_states", RegionStateArray, self.region_cb, queue_size=20)
        for uav_id in self.uav_ids:
            namespace = self.namespaces[uav_id]
            rospy.Subscriber("%s/current_task" % namespace, TaskAssignment, self.status_cb, callback_args=uav_id, queue_size=50)
            rospy.Subscriber("%s/pose" % namespace, PoseStamped, self.pose_cb, callback_args=uav_id, queue_size=100)

        self.csv_file = open(os.path.join(self.log_dir, "%s_timeseries.csv" % self.prefix), "w", newline="")
        self.writer = csv.DictWriter(self.csv_file, fieldnames=self.fieldnames())
        self.writer.writeheader()
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.sample_rate), self.sample)
        rospy.loginfo("experiment_recorder writing %s_timeseries.csv", self.prefix)

    def fieldnames(self):
        fields = ["time", "min_inter_uav_distance"]
        for rid in self.region_ids:
            fields += ["q_%d" % rid, "w_%d" % rid, "x_%d" % rid, "n_%d" % rid]
        for uav_id in self.uav_ids:
            fields += [
                "%s_x" % uav_id,
                "%s_y" % uav_id,
                "%s_z" % uav_id,
                "%s_state" % uav_id,
                "%s_region" % uav_id,
                "%s_battery" % uav_id,
                "%s_switch_count" % uav_id,
                "%s_total_distance" % uav_id,
            ]
        return fields

    def region_cb(self, msg):
        self.regions = {int(region.id): region for region in msg.regions}

    def status_cb(self, msg, uav_id):
        self.status[uav_id] = msg
        self.switch_counts[uav_id] = int(msg.switch_count)

    def pose_cb(self, msg, uav_id):
        pose = [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z]
        old = self.previous_poses.get(uav_id)
        if old is not None:
            step = distance(old, pose)
            if step < 30.0:
                self.total_distance[uav_id] += step
        self.previous_poses[uav_id] = pose
        self.poses[uav_id] = pose

    def elapsed(self):
        return (rospy.Time.now() - self.start_time).to_sec()

    def min_inter_uav_distance(self):
        values = []
        for i, uav_a in enumerate(self.uav_ids):
            for uav_b in self.uav_ids[i + 1:]:
                if uav_a in self.poses and uav_b in self.poses:
                    values.append(distance(self.poses[uav_a], self.poses[uav_b]))
        return min(values) if values else None

    def sample(self, _event):
        elapsed = self.elapsed()
        row = {"time": "%.3f" % elapsed}
        min_distance = self.min_inter_uav_distance()
        row["min_inter_uav_distance"] = "" if min_distance is None else "%.4f" % min_distance

        for rid in self.region_ids:
            region = self.regions.get(rid)
            row["q_%d" % rid] = "" if region is None else "%.5f" % region.q
            row["w_%d" % rid] = "" if region is None else "%.5f" % region.w
            row["x_%d" % rid] = "" if region is None else "%.5f" % region.x
            row["n_%d" % rid] = "" if region is None else int(region.assigned_count)

        for uav_id in self.uav_ids:
            pose = self.poses.get(uav_id, ["", "", ""])
            status = self.status.get(uav_id)
            row["%s_x" % uav_id] = "" if pose[0] == "" else "%.4f" % pose[0]
            row["%s_y" % uav_id] = "" if pose[1] == "" else "%.4f" % pose[1]
            row["%s_z" % uav_id] = "" if pose[2] == "" else "%.4f" % pose[2]
            row["%s_state" % uav_id] = "" if status is None else status.state
            row["%s_region" % uav_id] = "" if status is None else int(status.current_region)
            row["%s_battery" % uav_id] = "" if status is None else "%.4f" % status.battery
            row["%s_switch_count" % uav_id] = self.switch_counts.get(uav_id, 0)
            row["%s_total_distance" % uav_id] = "%.4f" % self.total_distance.get(uav_id, 0.0)

        self.writer.writerow(row)
        self.csv_file.flush()

        if self.duration > 0.0 and elapsed >= self.duration:
            rospy.signal_shutdown("experiment recorder complete")

    def close(self):
        self.csv_file.close()


if __name__ == "__main__":
    recorder = ExperimentRecorder()
    try:
        rospy.spin()
    finally:
        recorder.close()
