#!/usr/bin/env python3
import argparse
import csv
import math
import os

import numpy as np
import yaml


PATCH_LABELS = ["patch 1", "patch 2", "patch 3", "patch 4"]


def package_path():
    return os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def load_yaml(path):
    with open(path, "r") as stream:
        return yaml.safe_load(stream) or {}


def ensure_dir(path):
    os.makedirs(path, exist_ok=True)
    return path


def positive_part(value):
    return max(0.0, value)


class Park2021Simulator:
    """Finite-robot implementation of Park/Zhong/Leonard ICRA 2021.

    The simulator keeps the paper's task-level model:
      qdot_i = -F_i(q_i, x_i) + w_i
      F_i(q_i, x_i) = R_i tanh(alpha_i q_i / 2) x_i^beta_i

    Robots revise tasks using independent exponential clocks with mean lambda
    and the pairwise revision protocol rho [p_j - p_i]^+.
    """

    def __init__(self, config, experiment_name):
        self.config = config
        self.model = config["model"]
        self.experiment_name = experiment_name
        self.experiment = config["experiments"][experiment_name]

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
        seed = int(self.model.get("random_seed", 0)) + list(config["experiments"]).index(experiment_name)
        self.rng = np.random.default_rng(seed)

        self.duration = float(self.experiment["duration"])
        self.nu = float(self.experiment["nu"])
        self.q = np.asarray(self.experiment["q0"], dtype=float)
        self.base_w = np.asarray(self.experiment["w"], dtype=float)
        self.tasks = self.initial_robot_tasks(np.asarray(self.experiment["x0"], dtype=float))
        self.next_ticks = self.rng.exponential(self.clock_mean, size=self.n_robots)
        self.failed = np.zeros(self.n_robots, dtype=bool)
        self.gamma_star = self.solve_gamma_star(self.base_w) if self.nu > 0.0 else 0.0
        self.rows = []

    def initial_robot_tasks(self, x0):
        counts = np.floor(x0 * self.n_robots).astype(int)
        while counts.sum() < self.n_robots:
            counts[np.argmax(x0 * self.n_robots - counts)] += 1
        while counts.sum() > self.n_robots:
            counts[np.argmax(counts)] -= 1
        tasks = []
        for task, count in enumerate(counts):
            tasks.extend([task] * int(count))
        return np.asarray(tasks, dtype=int)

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
        active_tasks = self.tasks[~self.failed]
        for task in active_tasks:
            counts[task] += 1.0
        # Eq. (1) in the paper normalizes by total number of robots N.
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

        low = 0.0
        high = 1.0
        while x_sum(high) > 1.0:
            high *= 2.0
            if high > 1e6:
                raise RuntimeError("Unable to bracket gamma* for %s" % self.experiment_name)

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
        gamma_vec = np.full(self.m_tasks, self.gamma_star)
        return self.q + self.nu * (-self.consumption(gamma_vec, x) + w)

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
                return

    def step_revision_protocol(self, t, w, x):
        payoffs = self.payoff(w, x)
        for robot in range(self.n_robots):
            while t >= self.next_ticks[robot]:
                if not self.failed[robot]:
                    self.revise_robot(robot, payoffs)
                self.next_ticks[robot] += self.rng.exponential(self.clock_mean)

    def step_resource_dynamics(self, w, x):
        if self.arrival_mode == "poisson":
            arrivals = self.rng.poisson(w * self.dt).astype(float)
        else:
            arrivals = w * self.dt
        self.q += arrivals
        self.q -= self.consumption(self.q, x) * self.dt
        self.q = np.clip(self.q, 0.0, self.max_q)

    def record(self, t, w, x):
        row = {"time": t, "active_robots": int((~self.failed).sum()), "gamma_star": self.gamma_star}
        for i in range(self.m_tasks):
            row["q_%d" % (i + 1)] = float(self.q[i])
            row["x_%d" % (i + 1)] = float(x[i])
            row["w_%d" % (i + 1)] = float(w[i])
        self.rows.append(row)

    def run(self):
        t = 0.0
        sample_period = 1.0
        next_sample = 0.0
        steps = int(math.ceil(self.duration / self.dt))
        for step in range(steps + 1):
            t = min(step * self.dt, self.duration)
            self.failed = ~self.active_mask_at(t)
            w = self.w_at(t)
            x = self.population_state()
            if t >= next_sample - 1e-9:
                self.record(t, w, x)
                next_sample += sample_period
            if t >= self.duration:
                break
            self.step_revision_protocol(t, w, x)
            x = self.population_state()
            self.step_resource_dynamics(w, x)
        return self.rows


def write_csv(path, rows):
    if not rows:
        return
    with open(path, "w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def plot_experiment(path, rows, title):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    times = np.asarray([row["time"] for row in rows])
    fig, axes = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    for i, label in enumerate(PATCH_LABELS):
        axes[0].plot(times, [row["q_%d" % (i + 1)] for row in rows], label=label)
        axes[1].plot(times, [row["x_%d" % (i + 1)] for row in rows], label=label)
    axes[0].set_ylabel("trash volume q(t)")
    axes[1].set_ylabel("population state x(t)")
    axes[1].set_xlabel("time instant t")
    axes[0].set_title(title)
    for ax in axes:
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right", ncol=2)
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def plot_grid(path, experiment_rows, title):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    names = list(experiment_rows)
    fig, axes = plt.subplots(len(names), 2, figsize=(12, 3.3 * len(names)), sharex=False)
    if len(names) == 1:
        axes = np.asarray([axes])
    for row_index, name in enumerate(names):
        rows = experiment_rows[name]
        times = np.asarray([row["time"] for row in rows])
        for i, label in enumerate(PATCH_LABELS):
            axes[row_index, 0].plot(times, [row["q_%d" % (i + 1)] for row in rows], label=label)
            axes[row_index, 1].plot(times, [row["x_%d" % (i + 1)] for row in rows], label=label)
        axes[row_index, 0].set_ylabel("trash volume q(t)")
        axes[row_index, 1].set_ylabel("population state x(t)")
        axes[row_index, 0].set_title(name)
        axes[row_index, 1].set_title(name)
        for ax in axes[row_index]:
            ax.grid(True, alpha=0.3)
            ax.legend(loc="upper right", ncol=2, fontsize=8)
    axes[-1, 0].set_xlabel("time instant t")
    axes[-1, 1].set_xlabel("time instant t")
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path, dpi=160)
    plt.close(fig)


def run_experiment(config, name, results_dir):
    simulator = Park2021Simulator(config, name)
    rows = simulator.run()
    csv_path = os.path.join(results_dir, "%s.csv" % name)
    png_path = os.path.join(results_dir, "%s.png" % name)
    write_csv(csv_path, rows)
    plot_experiment(png_path, rows, name)
    return rows


def main():
    pkg = package_path()
    parser = argparse.ArgumentParser(description="Reproduce Park/Zhong/Leonard ICRA 2021 task allocation experiments.")
    parser.add_argument("--config", default=os.path.join(pkg, "config", "park2021.yaml"))
    parser.add_argument("--experiment", default="all", help="Experiment key from park2021.yaml, or all.")
    parser.add_argument("--results-dir", default=os.path.join(pkg, "results", "park2021"))
    args = parser.parse_args()

    config = load_yaml(args.config)
    results_dir = ensure_dir(args.results_dir)
    experiments = list(config["experiments"].keys()) if args.experiment == "all" else [args.experiment]

    all_rows = {}
    for name in experiments:
        print("Running %s" % name)
        all_rows[name] = run_experiment(config, name, results_dir)

    fig4 = {name: all_rows[name] for name in all_rows if name.startswith("fig4")}
    fig5 = {name: all_rows[name] for name in all_rows if name.startswith("fig5")}
    if fig4:
        plot_grid(os.path.join(results_dir, "park2021_fig4_reproduction.png"), fig4, "Park/Zhong/Leonard ICRA 2021 Fig. 4 reproduction")
    if fig5:
        plot_grid(os.path.join(results_dir, "park2021_fig5_reproduction.png"), fig5, "Park/Zhong/Leonard ICRA 2021 Fig. 5 reproduction")
    print("Saved Park 2021 reproduction results to %s" % results_dir)


if __name__ == "__main__":
    main()
