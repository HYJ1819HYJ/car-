# 早期 gmapping 方案说明（已废弃）

> 状态：**已废弃，仅作历史参考**。本文合并早期 `快速启动指南.txt`、`文件导航.txt`、
> `重要修正-必读.txt`、`SLAM建图导航-快速测试.txt`、`建图测试方案-详细版.md`、
> `建图问题诊断和解决.md`、`真实比赛策略-SLAM建图版.md` 七份说明。
>
> 当前比赛流程是 **slam_toolbox 建图 + 在线探索/动态绕障 + 蓝色终点视觉交接**，
> 入口为 `tools/competition_terminal.sh`，详见
> [实车比赛启动命令](../operations/实车比赛启动命令.md) 与
> [实车比赛完整操作与自检手册](../operations/实车比赛完整操作与自检手册.md)。

## 1. 旧方案是什么

| 环节 | 旧方案 | 现状 |
| :--- | :--- | :--- |
| 建图 | `roslaunch maze_bridge gmapping_build_map.launch`（Gmapping 粒子滤波） | 改用 `slam_toolbox`（位姿图 + 回环），入口 `build_map.sh` 或 `competition_terminal.sh map` |
| 地图保存 | 旧版默认写 `.ros/maze_map.yaml`，或 `map_saver` 手动指定 | `outputs/competition-fields/$FIELD/{map.yaml,map.pgm,start_pose.json}`，含起点位姿 |
| 比赛路线 | 第一圈手柄“教学记录”写 `.ros/maze_teach.csv`，第二圈按 CSV 复现 | 无前置点在线探索；地图只提供静态墙体，路线由规划器在线生成 |
| 终点 | 在 RViz 用 2D Nav Goal 手动点目标 | 蓝色 A4 视觉识别 + 雷达通道确认后自动交接，不需要人工点目标 |
| 动态障碍 | 依赖教学轨迹的激光急停 | `/scan_obstacles` 实时障碍层 + `move_base` 绕行 + 安全层扫掠 |
| 一键测试 | `现在就测试.sh`（教学记录/复现交互测试） | 仅保留为旧流程自测；比赛使用 `competition_terminal.sh check/map/ready/go` |
| 建图算法入口 | `gmapping_build_map.launch` | 文件保留但不再作为比赛路径；导航默认 `slam_toolbox_build_map.launch` |

旧文档的核心判断是“终点随机、障碍随机，固定教学轨迹不可用，必须 SLAM + 自主导航”。
这个判断仍然成立；被淘汰的是 Gmapping、固定途经点/教学轨迹和 RViz 手点目标这几项实现。

## 2. 为什么废弃

- **规则适配**：终点在黑色直线上随机变化、动态障碍在建图后加入，固定 CSV 轨迹会直接
  失效；在线探索 + 视觉终点识别才能覆盖随机性。
- **地图质量**：Gmapping 在长走廊/转弯处粒子退化和墙体重影更难控制；`slam_toolbox`
  配合里程计锚定参数与回环，重影排查和复现更稳定。
- **流程一致性**：比赛需要分轮录包、场次隔离、起点复位、云台门禁与速度档切换；
  `competition_terminal.sh` 把这些收敛到一个入口，旧脚本无法复用。
- **安全链**：当前 24 点 STL 轮廓、`serial_bridge` 扫掠、拐角/墙端保护与受控倒车
  都挂在 `navigation_stack.launch` 上；Gmapping 入口不参与这条链。

## 3. 仍然有参考价值的排障提示

这些问题与算法无关，换到当前流程仍适用：

1. **地图保存失败/权限**：确认 `map_saver` 的输出目录存在且可写；容器内统一用
   `competition_terminal.sh` 设置的 `ROS_HOME`（场次目录下的 `.ros/`），不要依赖
   宿主机用户目录下的绝对路径。
2. **RViz 黑屏/无地图**：先 `rostopic hz /map` 与 `rostopic hz /scan`，确认是建图节点
   没发布还是 RViz 订阅错；再查 `rosnode list` 与 `rosrun tf view_frames`。
3. **串口打不开**：`ls -l /dev/ttyUSB*`，确认用户组（`dialout`）与设备映射；两个相同
   CH341 转串口不能按编号猜底盘/云台，应按 USB revision `8132/8134` 识别。
4. **建图拖影/墙线分叉**：放慢到 `0.10–0.20 m/s`，避免急转；转弯后回看同一面墙；
   仍有重影时查里程计、时间戳与雷达外参，不要只改粒子数。
5. **起点定位错**：先用 2D Pose Estimate 对齐再发目标；起点周围 `0.25 m` 必须是
   已建图自由空间，否则 `save` 会拒绝。
6. **`use_sim_time`**：实车必须为 false 或未设置；架空转轮不能用来评价 SLAM 几何。

## 4. 相关文件

仍在仓库中、但**不属于比赛主流程**：

- `src/maze_bridge/launch/gmapping_build_map.launch`
- `src/maze_bridge/launch/teach_record.launch`、`teach_replay.launch`、
  `teach_teleop*.launch`、`maze_replay.launch`
- `现在就测试.sh`（教学记录/复现的交互测试）
- `maps/` 下的历史地图

这些文件可用于回溯早期实验，不应作为比赛发车入口。需要比赛流程时统一使用
`tools/competition_terminal.sh`。
