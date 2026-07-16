# game-uvs 多无人机动态区域任务分配 RViz 仿真

该工作空间包含两套入口：

```text
1. Park/Zhong/Leonard ICRA 2021 严格复现实验
2. 多无人机区域巡逻 RViz 迁移仿真
```

严格复现实验不引入 UAV 距离、电量、安全距离等工程项，而是按论文的 40 机器人、4 个 trash patches、Poisson clock 和原始消费函数运行。RViz 迁移仿真用于展示三架无人机区域巡逻任务分配。

## 构建

```bash
cd /home/lily_he/game-uvs
catkin_make
source devel/setup.bash
```

## 启动 RViz 仿真

```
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

RViz 中的无人机使用组合四旋翼模型显示：机身、X 型机臂、四个旋翼、朝向箭头和安全距离圈。默认机间安全距离为 5 m，可在 `src/uav_task_allocation/config/uavs.yaml` 中调整：

```yaml
safety_distance: 5.0
separation_gain: 2.0
pose_timeout: 1.0
```

## Park/Zhong/Leonard 2021 严格复现

配置文件：

```text
src/uav_task_allocation/config/park2021.yaml
```

运行全部 Fig.4 和 Fig.5 实验：

```bash
rosrun uav_task_allocation park2021_reproduction.py --experiment all
```

只运行单个实验：

```bash
rosrun uav_task_allocation park2021_reproduction.py --experiment fig4a_transient_growth
```

输出目录：

```text
src/uav_task_allocation/results/park2021/
```

严格复现模式使用论文中的模型：

```text
qdot_i(t) = -F_i(q_i(t), x_i(t)) + w_i
F_i(q_i, x_i) = R_i * tanh(alpha_i*q_i/2) * x_i^beta_i
p_i(t) = q_i(t) + nu * (-F_i(gamma*, x_i(t)) + w_i)
P(i -> j) = rho * [p_j - p_i]^+
```

默认论文参数：

```text
N = 40
M = 4
R_i = 3.44
alpha_i = 0.036
beta_i = 0.91
lambda = 8 s
rho = 1/600
```

实验对应关系：

```text
fig4a_transient_growth   w1 在 500-600 s 从 0.5 突增到 5.0
fig4b_permanent_growth   w1 在 500 s 后从 0.5 变为 1.0
fig4c_robot_failure      15/40 个机器人在 500-1500 s 失效
fig5a_nu_0               nu = 0
fig5b_nu_40              nu = 40
fig5c_nu_800             nu = 800
```

### 文献原场景 RViz 仿真

启动 40 个地面机器人垃圾收集场景的 RViz 可视化：

```bash
roslaunch uav_task_allocation park2021_rviz.launch experiment:=fig4a_transient_growth
```

可视化内容：

```text
4 个 trash patches
4 个 dumpster areas
40 个地面机器人
trash cubes
patch q_i、x_i、w_i 文本
机器人任务分配颜色
失效机器人红色叉号
```

可切换论文实验：

```bash
roslaunch uav_task_allocation park2021_rviz.launch experiment:=fig4b_permanent_growth
roslaunch uav_task_allocation park2021_rviz.launch experiment:=fig4c_robot_failure
roslaunch uav_task_allocation park2021_rviz.launch experiment:=fig5b_nu_40
```

默认 `time_scale:=20.0`，即论文时间加速 20 倍播放；例如 2000 s 实验大约 100 s 看完。算法内部仍按论文模型、Poisson clock 和修正协议推进。
