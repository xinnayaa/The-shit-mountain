#!/usr/bin/env python3
import math
import os

import numpy as np
import rospy
import rospkg
import yaml
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


def load_yaml(path):
    with open(path, "r") as stream:
        return yaml.safe_load(stream) or {}


def color(r, g, b, a=1.0):
    msg = ColorRGBA()
    msg.r = r
    msg.g = g
    msg.b = b
    msg.a = a
    return msg


def point_xyz(x, y, z=0.0):
    msg = Point()
    msg.x = float(x)
    msg.y = float(y)
    msg.z = float(z)
    return msg


def norm2(vec):
    return math.sqrt(vec[0] * vec[0] + vec[1] * vec[1])


def positive_part(value):
    return max(0.0, value)


class Park2021RvizSim:
    def __init__(self):
        rospy.init_node("park2021_rviz_sim")
        rospack = rospkg.RosPack()
        package_path = rospack.get_path("uav_task_allocation")
        config_path = rospy.get_param("~config", os.path.join(package_path, "config", "park2021.yaml"))

        self.config = load_yaml(config_path)
        self.model = self.config["model"]
        self.experiment_name = rospy.get_param("~experiment", "fig4a_transient_growth")
        self.experiment = self.config["experiments"][self.experiment_name]
        self.frame_id = rospy.get_param("~frame_id", "map")
        self.update_rate = float(rospy.get_param("~update_rate", 20.0))
        self.time_scale = float(rospy.get_param("~time_scale", 20.0))
        self.auto_shutdown = bool(rospy.get_param("~auto_shutdown", False))

        self.n_robots = int(self.model["robot_count"])
        self.m_tasks = int(self.model["task_count"])
        self.r_values = np.asarray(self.model["R"], dtype=float)
        self.alpha_values = np.asarray(self.model["alpha"], dtype=float)
        self.beta_values = np.asarray(self.model["beta"], dtype=float)
        self.clock_mean = float(self.model["poisson_clock_mean"])
        self.rho = float(self.model["rho"])
        self.dt = float(self.model["dt"])
        self.arrival_mode = self.model.get("arrival_mode", "poisson")
        self.max_q = float(self.model.get("max_q", 1000.0))
        self.duration = float(self.experiment["duration"])
        self.nu = float(self.experiment["nu"])
        self.base_w = np.asarray(self.experiment["w"], dtype=float)
        self.q = np.asarray(self.experiment["q0"], dtype=float)

        seed = int(self.model.get("random_seed", 21)) + list(self.config["experiments"]).index(self.experiment_name) + 1000
        self.rng = np.random.default_rng(seed)
        self.tasks = self.initial_robot_tasks(np.asarray(self.experiment["x0"], dtype=float))
        self.next_ticks = self.rng.exponential(self.clock_mean, size=self.n_robots)
        self.failed = np.zeros(self.n_robots, dtype=bool)
        self.gamma_star = self.solve_gamma_star(self.base_w) if self.nu > 0.0 else 0.0

        self.patch_centers = np.asarray(rospy.get_param("~patch_centers", [[0, 22], [0, -22], [38, -22], [38, 22]]), dtype=float)
        self.patch_size = np.asarray(rospy.get_param("~patch_size", [26.0, 18.0]), dtype=float)
        self.dumpsters = np.asarray(rospy.get_param("~dumpsters", [[-20, 37], [-20, -37], [58, -37], [58, 37]]), dtype=float)
        self.robot_speed = float(rospy.get_param("~robot_speed", 2.0))
        self.robot_safe_distance = float(rospy.get_param("~robot_safe_distance", 0.9))
        self.trash_volume_per_marker = float(rospy.get_param("~trash_volume_per_marker", 4.0))
        self.max_trash_markers_per_patch = int(rospy.get_param("~max_trash_markers_per_patch", 90))

        self.sim_time = 0.0
        self.last_wall_time = rospy.Time.now()
        self.robot_positions = self.initial_robot_positions()
        self.robot_targets = np.array([self.random_point_in_patch(task) for task in self.tasks], dtype=float)
        self.robot_baskets = np.zeros(self.n_robots, dtype=int)
        self.trash_points = [[] for _ in range(self.m_tasks)]

        self.patch_colors = [
            color(0.85, 0.15, 0.12, 1.0),
            color(0.10, 0.45, 0.95, 1.0),
            color(0.12, 0.70, 0.28, 1.0),
            color(0.75, 0.25, 0.95, 1.0),
        ]
        self.marker_pub = rospy.Publisher("/visualization_marker_array", MarkerArray, queue_size=5)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.update_rate), self.timer_cb)
        rospy.loginfo("park2021_rviz_sim started experiment %s", self.experiment_name)

    def initial_robot_tasks(self, x0):
        counts = np.floor(x0 * self.n_robots).astype(int)
        while counts.sum() < self.n_robots:
            counts[np.argmax(x0 * self.n_robots - counts)] += 1
        tasks = []
        for task, count in enumerate(counts):
            tasks.extend([task] * int(count))
        return np.asarray(tasks, dtype=int)

    def initial_robot_positions(self):
        positions = []
        for task in self.tasks:
            positions.append(self.random_point_in_patch(task))
        return np.asarray(positions, dtype=float)

    def random_point_in_patch(self, task):
        cx, cy = self.patch_centers[int(task)]
        sx, sy = self.patch_size
        return np.asarray([
            self.rng.uniform(cx - 0.42 * sx, cx + 0.42 * sx),
            self.rng.uniform(cy - 0.42 * sy, cy + 0.42 * sy),
        ])

    def active_mask_at(self, t):
        failed = np.zeros(self.n_robots, dtype=bool)
        for event in self.experiment.get("failures", []):
            start = float(event["start"])
            end = float(event.get("end", self.duration + self.dt))
            count = int(event["robot_count"])
            if start <= t < end:
                failed[:count] = True
        return ~failed

    def w_at(self, t):
        w = np.array(self.base_w, copy=True)
        for event in self.experiment.get("growth_events", []):
            start = float(event["start"])
            end = event.get("end", None)
            if t >= start and (end is None or t < float(end)):
                w[int(event["patch"]) - 1] = float(event["value"])
        return w

    def population_state(self):
        counts = np.zeros(self.m_tasks, dtype=float)
        for task in self.tasks[~self.failed]:
            counts[int(task)] += 1.0
        return counts / float(self.n_robots)

    def consumption(self, q, x):
        q = np.maximum(np.asarray(q, dtype=float), 0.0)
        x = np.maximum(np.asarray(x, dtype=float), 0.0)
        return self.r_values * np.tanh(0.5 * self.alpha_values * q) * np.power(x, self.beta_values)

    def solve_gamma_star(self, w):
        w = np.asarray(w, dtype=float)

        def x_sum(gamma):
            capacity = self.r_values * np.tanh(0.5 * self.alpha_values * gamma)
            capacity = np.maximum(capacity, 1e-12)
            return np.power(w / capacity, 1.0 / self.beta_values).sum()

        low, high = 0.0, 1.0
        while x_sum(high) > 1.0:
            high *= 2.0
        for _ in range(100):
            mid = 0.5 * (low + high)
            if x_sum(mid) > 1.0:
                low = mid
            else:
                high = mid
        return 0.5 * (low + high)

    def payoff(self, w, x):
        if self.nu <= 0.0:
            return np.array(self.q, copy=True)
        return self.q + self.nu * (-self.consumption(np.full(self.m_tasks, self.gamma_star), x) + w)

    def revise_robot(self, robot_index, payoffs):
        current = int(self.tasks[robot_index])
        probs = np.zeros(self.m_tasks, dtype=float)
        for task in range(self.m_tasks):
            if task != current:
                probs[task] = self.rho * positive_part(payoffs[task] - payoffs[current])
        total = probs.sum()
        if total > 1.0:
            probs /= total
            total = 1.0
        draw = self.rng.random()
        if draw >= total:
            return
        threshold = 0.0
        for task, probability in enumerate(probs):
            threshold += probability
            if draw <= threshold:
                self.tasks[robot_index] = task
                self.robot_targets[robot_index] = self.random_point_in_patch(task)
                return

    def step_revision_protocol(self, t, w, x):
        payoffs = self.payoff(w, x)
        for robot in range(self.n_robots):
            while t >= self.next_ticks[robot]:
                if not self.failed[robot]:
                    self.revise_robot(robot, payoffs)
                self.next_ticks[robot] += self.rng.exponential(self.clock_mean)

    def step_resource_dynamics(self, w, x):
        arrivals = self.rng.poisson(w * self.dt).astype(float) if self.arrival_mode == "poisson" else w * self.dt
        self.q += arrivals
        self.q -= self.consumption(self.q, x) * self.dt
        self.q = np.clip(self.q, 0.0, self.max_q)

    def step_robot_motion(self, dt):
        for i in range(self.n_robots):
            if self.failed[i]:
                continue
            target = self.robot_targets[i]
            delta = target - self.robot_positions[i]
            distance = norm2(delta)
            if distance < 0.5:
                if self.robot_baskets[i] >= 10:
                    nearest = np.argmin(np.linalg.norm(self.dumpsters - self.robot_positions[i], axis=1))
                    self.robot_targets[i] = self.dumpsters[nearest]
                    self.robot_baskets[i] = 0
                else:
                    self.robot_baskets[i] = min(10, self.robot_baskets[i] + 1)
                    self.robot_targets[i] = self.random_point_in_patch(self.tasks[i])
                continue

            velocity = delta / max(distance, 1e-9) * self.robot_speed
            for j in range(self.n_robots):
                if i == j or self.failed[j]:
                    continue
                away = self.robot_positions[i] - self.robot_positions[j]
                separation = norm2(away)
                if 1e-6 < separation < self.robot_safe_distance:
                    velocity += away / separation * self.robot_speed * (self.robot_safe_distance - separation)
            speed = norm2(velocity)
            if speed > self.robot_speed:
                velocity = velocity / speed * self.robot_speed
            self.robot_positions[i] += velocity * dt

    def sync_trash_markers(self):
        for task in range(self.m_tasks):
            wanted = min(self.max_trash_markers_per_patch, int(round(self.q[task] / self.trash_volume_per_marker)))
            points = self.trash_points[task]
            while len(points) < wanted:
                points.append(self.random_point_in_patch(task))
            if len(points) > wanted:
                del points[wanted:]

    def step_model(self):
        self.failed = ~self.active_mask_at(self.sim_time)
        w = self.w_at(self.sim_time)
        x = self.population_state()
        self.step_revision_protocol(self.sim_time, w, x)
        x = self.population_state()
        self.step_resource_dynamics(w, x)
        self.step_robot_motion(self.dt)
        self.sync_trash_markers()
        self.sim_time += self.dt

    def timer_cb(self, _event):
        if rospy.is_shutdown():
            return
        now = rospy.Time.now()
        wall_dt = max((now - self.last_wall_time).to_sec(), 0.0)
        self.last_wall_time = now
        target_advance = max(wall_dt * self.time_scale, self.dt)
        steps = max(1, int(target_advance / self.dt))
        for _ in range(steps):
            if self.sim_time >= self.duration:
                if self.auto_shutdown:
                    rospy.signal_shutdown("park2021 experiment complete")
                break
            self.step_model()
        self.publish_markers()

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

    def add_patch_markers(self, markers, next_id):
        x = self.population_state()
        w = self.w_at(self.sim_time)
        for i in range(self.m_tasks):
            center = self.patch_centers[i]
            ratio = min(1.0, self.q[i] / 120.0)
            fill = self.make_marker(next_id, "park_patch_fill", Marker.CUBE)
            next_id += 1
            fill.pose.position = point_xyz(center[0], center[1], -0.03)
            fill.scale.x = self.patch_size[0]
            fill.scale.y = self.patch_size[1]
            fill.scale.z = 0.04
            fill.color = color(0.20 + 0.75 * ratio, 0.85 * (1.0 - ratio), 0.12, 0.25)
            markers.append(fill)

            boundary = self.make_marker(next_id, "park_patch_boundary", Marker.LINE_STRIP)
            next_id += 1
            sx, sy = 0.5 * self.patch_size[0], 0.5 * self.patch_size[1]
            corners = [
                point_xyz(center[0] - sx, center[1] - sy, 0.05),
                point_xyz(center[0] + sx, center[1] - sy, 0.05),
                point_xyz(center[0] + sx, center[1] + sy, 0.05),
                point_xyz(center[0] - sx, center[1] + sy, 0.05),
                point_xyz(center[0] - sx, center[1] - sy, 0.05),
            ]
            boundary.points = corners
            boundary.scale.x = 0.20
            boundary.color = self.patch_colors[i]
            markers.append(boundary)

            text = self.make_marker(next_id, "park_patch_text", Marker.TEXT_VIEW_FACING)
            next_id += 1
            text.pose.position = point_xyz(center[0], center[1], 3.0)
            text.scale.z = 1.7
            text.color = color(1.0, 1.0, 1.0, 1.0)
            text.text = "Patch %d | q=%.1f | x=%.2f | w=%.2f" % (i + 1, self.q[i], x[i], w[i])
            markers.append(text)
        return next_id

    def add_dumpster_markers(self, markers, next_id):
        for i, pos in enumerate(self.dumpsters):
            marker = self.make_marker(next_id, "park_dumpster", Marker.CUBE)
            next_id += 1
            marker.pose.position = point_xyz(pos[0], pos[1], 0.6)
            marker.scale.x = 4.0
            marker.scale.y = 3.0
            marker.scale.z = 1.2
            marker.color = color(0.05, 0.25, 0.95, 0.85)
            markers.append(marker)

            text = self.make_marker(next_id, "park_dumpster_text", Marker.TEXT_VIEW_FACING)
            next_id += 1
            text.pose.position = point_xyz(pos[0], pos[1], 2.0)
            text.scale.z = 1.0
            text.color = color(0.7, 0.85, 1.0, 1.0)
            text.text = "Dumpster"
            markers.append(text)
        return next_id

    def add_trash_markers(self, markers, next_id):
        for i, points in enumerate(self.trash_points):
            marker = self.make_marker(next_id, "park_trash", Marker.CUBE_LIST)
            next_id += 1
            marker.scale.x = 0.55
            marker.scale.y = 0.55
            marker.scale.z = 0.28
            marker.color = color(0.95, 0.05, 0.04, 0.85)
            marker.points = [point_xyz(p[0], p[1], 0.18) for p in points]
            markers.append(marker)
        return next_id

    def add_robot_markers(self, markers, next_id):
        for i in range(self.n_robots):
            pos = self.robot_positions[i]
            task = int(self.tasks[i])
            failed = bool(self.failed[i])
            robot_color = color(0.28, 0.28, 0.28, 0.70) if failed else self.patch_colors[task]

            body = self.make_marker(next_id, "park_robot_body", Marker.CYLINDER)
            next_id += 1
            body.pose.position = point_xyz(pos[0], pos[1], 0.35)
            body.scale.x = 1.0
            body.scale.y = 1.0
            body.scale.z = 0.7
            body.color = robot_color
            markers.append(body)

            target = self.robot_targets[i]
            yaw = math.atan2(target[1] - pos[1], target[0] - pos[0])
            arrow = self.make_marker(next_id, "park_robot_heading", Marker.ARROW)
            next_id += 1
            arrow.points = [
                point_xyz(pos[0], pos[1], 0.75),
                point_xyz(pos[0] + 0.85 * math.cos(yaw), pos[1] + 0.85 * math.sin(yaw), 0.75),
            ]
            arrow.scale.x = 0.09
            arrow.scale.y = 0.22
            arrow.scale.z = 0.22
            arrow.color = color(1.0, 1.0, 1.0, 0.95)
            markers.append(arrow)

            if failed:
                cross = self.make_marker(next_id, "park_robot_failed", Marker.LINE_LIST)
                next_id += 1
                cross.scale.x = 0.10
                cross.color = color(1.0, 0.0, 0.0, 1.0)
                cross.points = [
                    point_xyz(pos[0] - 0.65, pos[1] - 0.65, 1.0),
                    point_xyz(pos[0] + 0.65, pos[1] + 0.65, 1.0),
                    point_xyz(pos[0] - 0.65, pos[1] + 0.65, 1.0),
                    point_xyz(pos[0] + 0.65, pos[1] - 0.65, 1.0),
                ]
                markers.append(cross)
        return next_id

    def add_title_marker(self, markers, next_id):
        title = self.make_marker(next_id, "park_title", Marker.TEXT_VIEW_FACING)
        next_id += 1
        title.pose.position = point_xyz(19.0, 0.0, 8.0)
        title.scale.z = 2.0
        title.color = color(1.0, 1.0, 1.0, 1.0)
        title.text = "%s | t=%.1f s | active=%d/%d | nu=%.0f" % (
            self.experiment_name,
            self.sim_time,
            int((~self.failed).sum()),
            self.n_robots,
            self.nu,
        )
        markers.append(title)
        return next_id

    def publish_markers(self):
        array = MarkerArray()
        delete_all = Marker()
        delete_all.action = Marker.DELETEALL
        array.markers.append(delete_all)
        markers = []
        next_id = 1
        next_id = self.add_patch_markers(markers, next_id)
        next_id = self.add_dumpster_markers(markers, next_id)
        next_id = self.add_trash_markers(markers, next_id)
        next_id = self.add_robot_markers(markers, next_id)
        self.add_title_marker(markers, next_id)
        array.markers.extend(markers)
        self.marker_pub.publish(array)


if __name__ == "__main__":
    Park2021RvizSim()
    rospy.spin()
