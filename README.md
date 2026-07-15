# game-uvs 多无人机动态区域任务分配 RViz 仿真

该工作空间实现了一个基于人口博弈思想的多无人机动态区域巡逻任务分配系统，面向 Ubuntu 20.04 + ROS Noetic + RViz。系统不依赖 Gazebo、PX4 或 MAVROS，三架无人机由 `uav_executive.py` 使用简化运动学模型在 RViz 中仿真。

## 构建

```bash
cd /home/lily_he/game-uvs
catkin_make
source devel/setup.bash
```

## 启动 RViz 仿真

```bash
roslaunch uav_task_allocation rviz_sim.launch experiment:=uniform rviz:=true
```

可选实验名：

```text
uniform
transient_spike_region1
permanent_growth_region1
two_uav_return
```

例如：

```bash
roslaunch uav_task_allocation rviz_sim.launch experiment:=transient_spike_region1 rviz:=true
```

兼容旧入口：

```bash
roslaunch uav_task_allocation allocation_sim.launch experiment:=uniform rviz:=true
```

## 生成曲线

实验结果默认写入：

```text
src/uav_task_allocation/results/
```

生成图表：

```bash
rosrun uav_task_allocation plot_results.py \
  --results-dir /home/lily_he/game-uvs/src/uav_task_allocation/results \
  --prefix transient_spike_region1 \
  --experiment transient_spike_region1 \
  --experiments-config /home/lily_he/game-uvs/src/uav_task_allocation/config/experiments.yaml
```

输出：

```text
*_region_risk.png
*_population_fraction.png
*_distance_metrics.png
*_switch_counts.png
*_summary.txt
```

## 主要话题

全局话题：

```text
/region_states
/task_assignment
/experiment/event
/visualization_marker_array
```

每架无人机：

```text
/uav1/pose
/uav1/battery
/uav1/current_task
/uav1/coverage_path
/uav1/task_assignment
```

`uav2`、`uav3` 同理。

## 节点

```text
mission_manager.py  区域风险动力学、区域状态发布、实验事件注入
task_allocator.py   人口博弈收益函数、随机任务切换、工程约束
uav_executive.py    纯 RViz 运动学无人机、状态机、割草机覆盖航线
rviz_markers.py     区域颜色、文本、无人机模型、轨迹和切换箭头
run_experiment.py   实验时序数据记录
plot_results.py     曲线和摘要生成
```

## 仿真模型

无人机固定巡航高度 10 m，巡航速度 3 m/s，按 20 Hz 更新：

```text
position = position + direction * cruise_speed * dt
```

区域风险演化：

```text
dq_i/dt = w_i - F_i(q_i, x_i)
```

任务切换遵循：

```text
P(i -> j) = rho * max(p_j - p_i, 0)
```

同时保留最短驻留 30 秒、切换冷却 20 秒、低于 30% 电量返航、飞行中保存 pending task 等工程约束。
