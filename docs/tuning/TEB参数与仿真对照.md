# TEB 参数与仿真对照

> 状态：**现行参数版本**。本文合并 2026-10-22 参数版本/速度测试与 2026-11-16
> 仿真调参/比赛场地对照四份记录。
> 事实来源：`src/maze_bridge/launch/teb_local_planner_params_*.yaml`、
> `navigation_stack.launch`、`navigation_visual_handoff.launch`、
> `src/competition_sim/launch/navigation.launch`。

## 1. 参数文件矩阵

| 文件 | 使用方 | 状态 |
| :--- | :--- | :--- |
| `teb_local_planner_params_v1.yaml` | 无 | **归档**，逐字保留分支基线 `7ad6750`，不加载 |
| `teb_local_planner_params_v2.yaml` | `navigation_stack.launch` 默认 | **基础参数**，单一事实源 |
| `teb_local_planner_params_v2_p08.yaml` | 主赛 0.8 档 | 实机默认档（与 v2 基础等价） |
| `teb_local_planner_params_v2_p09.yaml` | 主赛 0.9 档 | 实机中高速档 |
| `teb_local_planner_params_v2_p10.yaml` | 主赛 1.0 档 | 实机高速档 |
| `teb_local_planner_params_v2_p11.yaml` | 主赛 1.1 档 | 实机高速冲刺档 |
| `teb_local_planner_params_v2_p12.yaml` | 主赛 1.2 档 | 实机最高速度档 |
| `teb_local_planner_params_v2_fast135.yaml` | 无 | **仅仿真高速档保留**，默认不加载 |
| `teb_local_planner_params_v3_sim.yaml` | `competition_sim` | **仅仿真**覆盖，`optimize_teb:=false` 可关 |
| `smooth_teb_params.yaml` | 兼容占位 | 已废弃，内容为空 `{}` |

`speed_profile`（`0.8/0.9/1.0/1.1/1.2`）由 `navigation_visual_handoff.launch` 映射到
`p08/p09/p10/p11/p12`，并由 `tools/competition_terminal.sh --speed` 传入。每次切换速度档都必须
完整重启导航；YAML 在启动时读取，运行中改文件不生效。

> 注意：`p08`–`p12` YAML 内的 `footprint_model` 仍是旧的 4 点矩形，
> 但 `navigation_stack.launch` 在节点参数之后用
> `src/maze_bridge/config/footprint_stl.yaml` 覆盖为 **24 顶点 STL 轮廓**。
> 判断实际车体形状应以 launch 展开结果为准，不要只看 TEB YAML。

## 2. 基础参数（v1 → 当前 v2）

| 参数 | v1（归档） | v2（当前） | 说明 |
| :--- | ---: | ---: | :--- |
| `max_vel_x` | 0.50 | 0.80 | 基础值；启动时又被 `max_nav_v/max_v` 覆盖 |
| `max_vel_theta` | 0.75 | 1.00 | 同上 |
| `max_vel_x_backwards` | 0.01 | 0.15 | 仅受控倒车放行时生效 |
| `min_obstacle_dist` | 0.05 | 0.05 | 软优化偏好，不是硬间隙保证 |
| `inflation_dist` | 0.10 | 0.24 | 与 24 点轮廓配合 |
| `weight_obstacle` | 70.0 | 50.0 | 障碍代价权重 |
| `weight_kinematics_forward_drive` | 1000.0 | 60.0 | 仍显著偏好前进；禁倒车时另设 1000 |
| `dt_ref` / `dt_hysteresis` | 0.20 / 0.05 | 0.18 / 0.04 | 低速下减少轨迹状态数 |
| `weight_optimaltime` | 1.0 | 3.5 | 更强的时间偏好 |

> 单独启动 `navigation_stack.launch` 时，`max_v/max_w` 默认仍是 `0.50/0.75`，
> 会在 YAML 之后覆盖 TEB 速度上限；主赛入口 `navigation_visual_handoff.launch`
> 才把 0.8/0.9/1.0/1.1/1.2 档位传入。因此“v2 文件里是 0.80/1.00”不等于单独启动已按该速度运行。
> v2 在 2026-10-25 版本化之后又经过多轮实车整改，当前值以文件为准；
> `changelog` 中 10 月 25 日条目记录的 v1→v2 差异是当时快照，不是今天的最终值。

### 实机五档（YAML + launch 覆盖后）

| 档位 | `max_vel_x` | `max_vel_theta` | `acc_lim_x` | `acc_lim_theta` | 前进权重 | `weight_optimaltime` |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| `p08` / 0.8 | 0.80 m/s | 1.00 rad/s | 1.10 | 2.20 | 60 | 3.5 |
| `p09` / 0.9 | 0.90 m/s | 1.10 rad/s | 1.30 | 2.50 | 80 | 4.0 |
| `p10` / 1.0 | 1.00 m/s | 1.20 rad/s | 1.50 | 2.80 | 100 | 4.5 |
| `p11` / 1.1 | 1.10 m/s | 1.30 rad/s | 1.70 | 3.10 | 115 | 5.0 |
| `p12` / 1.2 | 1.20 m/s | 1.40 rad/s | 1.90 | 3.40 | 130 | 5.5 |

五档的 `min_obstacle_dist=0.05`、`inflation_dist=0.24`、
`xy_goal_tolerance=0.15`、`yaw_goal_tolerance=0.20`、`allow_init_with_backwards_motion=false`
保持一致。档位越高，前进权重与时间权重越大，抑制高速下的摆动与倒车倾向。

## 3. 仿真覆盖（v3_sim）

`competition_sim/launch/navigation.launch` 依次加载 v2、v3_sim，再用
`max_nav_v=3.0`、`max_nav_w=1.0` 覆盖速度上限。v3_sim 只改以下 8 项；表中的
“v2 有效值”是 **2026-11-16 测试基线 `4fa30b3`** 当时的取值。

> 当前 `teb_local_planner_params_v2.yaml` 已在 2026-11-30 之后重新调为
> `max_global_plan_lookahead_dist=2.10`、`global_plan_viapoint_sep=0.45`、
> `weight_viapoint=0.45`、`weight_optimaltime=3.5`、`weight_max_vel_theta=2.0`、
> `weight_acc_lim_theta=1.8`。因此今天复跑“v2 vs v3”时，对照基线已不是当时那一版；
> 六场景数字只对应 `4fa30b3` + v3_sim，不能直接当成当前 v2 的性能。

| 参数 | 2026-11-16 v2 有效值 | v3_sim |
| :--- | ---: | ---: |
| `control_look_ahead_poses` | 插件默认 1 | 2 |
| `weight_optimaltime` | 1.0 | 2.0 |
| `weight_acc_lim_x` | 1.0 | 2.0 |
| `weight_acc_lim_theta` | 5.0 | 10.0 |
| `weight_max_vel_theta` | 5.0 | 8.0 |
| `max_global_plan_lookahead_dist` | 1.6 m | 1.8 m |
| `global_plan_viapoint_sep` | 0.40 m | 0.30 m |
| `weight_viapoint` | 0.5 | 1.0 |

这些是优化代价权重，不是硬加速度/jerk 限制。回退：启动命令追加
`optimize_teb:=false`，无需改文件。

## 4. 比赛场地六场景对照（v2 vs v3_sim）

场地底图 `src/competition_sim/maps/final_competition.yaml`；对照组代码基线
`4fa30b3` 加本地 v3_sim 覆盖。墙体、起终点和四个原有箱体相同，六组只改变两个
建图后新增固定箱体的位置。每种箱位各跑一次，共 12 次；同机、同起终点、同车体与
安全链，上限 3 m/s、1 rad/s。

| 场景 | v2 用时 | v3 用时 | 用时变化 | 规划角速度总变差变化 | 结果 |
| :--- | ---: | ---: | ---: | ---: | :--- |
| 开阔区新增箱体 | 15.11 s | 14.62 s | -3.3% | -34.6% | 均到达并停车 |
| 上半场改道 | 16.20 s | 15.44 s | -4.7% | -27.5% | 均到达并停车 |
| 下方横向通道改道 | 15.28 s | 14.78 s | -3.2% | -25.2% | 均到达并停车 |
| 中间隔板出口绕行 | 18.05 s | 17.95 s | -0.5% | -23.5% | 均到达并停车 |
| 终点前绕行 | 15.71 s | 15.97 s | +1.7% | -22.7% | 均到达并停车 |
| 出口封堵安全停车 | 31.22 s | 31.22 s | 不比较 | 不比较 | 两版均安全拒绝，未移动 |

五组可达场景总用时下降 **2.0%**，规划角速度总变差合计下降 **26.5%**。主要收益是转向
指令变化减少，提速幅度较小；终点前绕行组慢约 0.26 s，不能宣称每种箱位都更快。

- “规划角速度总变差”= `/simulation/nav_cmd_vel.angular.z` 相邻样本差值绝对值之和，
  只反映指令变化，不等于机械摆动或硬 jerk 限制。
- 时间为发布 RUNNING 到结果发布，含约 1 s 最终停车观察。
- 12 次均通过底图逐格一致性、两箱激光/致命代价观测、完整 STL 车体碰撞审计与禁倒车
  检查；碰撞/倒车采样为 0。封堵组 FAILED 符合预期。
- 机器可读摘要（逐组指标、实际 v3 参数、输入 SHA-256）：
  [teb_competition_20261116.json](../validation/teb_competition_20261116.json)。

## 5. 复跑方法

Docker 环境正常时，在 `xiaoche` 仓库根目录：

```bash
# 默认 v3_sim，3 m/s / 1 rad/s 上限
./start-competition-sim.sh \
  scenario:=01_open demo:=false show_rviz:=true \
  max_nav_v:=3 max_nav_w:=1

# 回到 v2 对照
./start-competition-sim.sh \
  scenario:=01_open demo:=false show_rviz:=true \
  max_nav_v:=3 max_nav_w:=1 optimize_teb:=false
```

可选场景：`01_open`、`02_upper_reroute`、`03_lower_reroute`、`04_divider_detour`、
`05_finish_approach`、`06_blocked_exit`。仿真使用独立 master `11329`，不启动实车串口、
MCU 或硬件雷达。核对参数与速度：

```bash
R1=../xiaoche-ros1.sh
"$R1" env ROS_MASTER_URI=http://127.0.0.1:11329 \
  rosparam get /move_base/base_local_planner
"$R1" env ROS_MASTER_URI=http://127.0.0.1:11329 \
  rosparam get /move_base/TebLocalPlannerROS/max_vel_x
"$R1" env ROS_MASTER_URI=http://127.0.0.1:11329 \
  rosparam get /move_base/TebLocalPlannerROS/max_vel_theta
"$R1" env ROS_MASTER_URI=http://127.0.0.1:11329 \
  rostopic echo /odom/twist/twist
```

前三项预期为 `maze_smooth_planner/ForwardTebLocalPlanner`、`3`、`1`。
`/simulation/nav_cmd_vel` 是规划输出，`/simulation/cmd_vel` 是安全门输出，
二者都不等于实际里程计速度。

## 6. 证据与边界

- 原始数据：`outputs/teb_tuning_20261116/`（每次参数、`result.json`、`metrics.json`、
  速度采样、`comparison.json`、`preserved_sources.json`）；
  `outputs/teb_competition_20261116/`（12 组结果、`summary.md`、`trajectories.png`）；
  `outputs/teb_versions_20261022/`（版本 SHA-256 与解析参数）。
- v1/v2、实车入口、安全/几何文件在测试前后 SHA-256 未变；实车仍按 v2 档位启动。
- 每种箱位仅一轮新测试，存在定位/调度随机性，0.1–0.3 s 差异不具统计确定性。
- 结论仅适用于该比赛场地的静态新增箱体摆放，不覆盖搬移旧箱位后的地图更新、
  持续运动障碍物或真实机械表现；Stage 瞬时速度不能证明底盘加速度、制动距离或稳定性。
- 参数语义参考 TEB 0.9.1 头文件与
  [TEB 配置定义](https://github.com/rst-tu-dortmund/teb_local_planner/blob/noetic-devel/cfg/TebLocalPlannerReconfigure.cfg)。
