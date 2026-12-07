# 迷宫小车竞速导航系统（ROS1 Noetic 上位机工程）

> **项目状态：已结档（Archived）** — 2026-12-06 院赛最终成绩 **11.755 s（第一名）**，2026-12-07 归档至 `main` 分支，后续不再继续迭代。

本仓库保存迷宫小车自主竞速项目的 **ROS Noetic 上位机软件**，涵盖 STM32 底盘与云台串口桥、编码器轮式里程计、LakiBeam 激光雷达自反射过滤、SLAM 建图、AMCL 定位、24 顶点完整车体轮廓防撞、`SmoothGlobalPlanner` + `ForwardTebLocalPlanner` 在线避障规划、蓝色 A4 目标视觉识别、激光-视觉交接调度与赛程自动录包工具。

- **项目状态与归档分支**：已结档，`main`（[版本记录](changelog)）
- **最终比赛成绩**：**11.755 s，第一名**（2026-12-06 实车赛程；赛前新增 `1.1` / `1.2` 实机速度档已同步归档）
- **工程边界**：本仓库仅包含车载端 ROS1 上位机源码、配置与运维脚本，**不包含** STM32 下位机固件；LakiBeam 厂商雷达驱动（`lakibeam1`）需单独置于 `LakiBeam_ws`（或 `outputs/competition-lidar-ws`）。
- **版本控制约定**：编译缓存、现场地图录包及调测产物位于 `outputs/`，不纳入 Git 跟踪。

---

## 1. 项目目的

围绕室内迷宫自主竞速赛题，实现从**赛前单次建图 → 赛前热机待命 → 多轮动态换障自主完赛**的全链路本地闭环：

1. **真实轮廓与硬安全约束**：基于实车 STL 提取 24 顶点真实车体轮廓，在底盘串口桥、全局重规划与局部规划各层执行扫掠碰撞检测，保持前向急停 `0.12 m` 与 `0.03 m` 安全膨胀余量。
2. **无前置点在线探索与动态绕障**：发车前无需人工标定中途折返点，小车在局部盲区及静态地图外新增障碍环境下实时重规划，遇到局部规划卡死时触发几何校验后的可控脱困（禁止无保护倒车）。
3. **行进间视觉-激光交接与整车入框**：行驶过程中由相机与云台联合雷达在静止墙面上稳定估计蓝色 A4 靶纸三维位置；满足距离、横偏、航向及连续 3 帧激光通道净空校验后交接至末端视觉控制器，控制车身以 ≥ 75% 覆盖率停入 `0.8 × 0.8 m` 终点框并静止读秒完赛。
4. **标准化实车运维**：通过 Docker 隔离 ROS1 Noetic 环境运行，一键完成编译、硬件自检、地图复用、发车门禁、多档速度切换与每轮独立 `rosbag` 录制。

---

## 2. 比赛规则与流程约束

比赛以现场裁判规则为准，当前系统设计与默认门禁参数遵循以下约束：

1. **先建图后摆障（起点固定、终点未知）**
   - 赛前场地仅包含固定静态结构（未摆放后续换位障碍，终点位置未知）。
   - 拨起车体物理使能开关 **`PE14`**（灯亮 = 自由推车模式），通过手推或手柄慢速建图；建图完成后**必须推回起点框摆正停稳**再保存地图，系统会自动校验起点周围 `0.25 m` 内均为已建图的自由空间。
2. **动态障碍摆放与终点规则**
   - 裁判在**距离终点 ≥ 2 m 外**摆放/更换新增障碍物，且保证留出合法可通行通道（不将路径完全堵死）。
   - 裁判在终点墙随机张贴竖直放置的**蓝色 A4 标志**（高 `0.297 m`），其前方 `0.8 × 0.8 m` 区域为终点框。
   - **禁止使用 RViz 手动发送终点（2D Nav Goal）**，比赛运行阶段 **不使用大语言模型（LLM）或外部远程人工遥控**，全部感知、规划与停车决策均由车载主机本地实时完成。
3. **发车门禁、运行与多轮复跑**
   - 按下车体 **`PE14`**（灯灭 = 竞速使能），通过终端脚本复位起点定位、清扫动态代价地图并自动开启本轮 `rosbag` 录制，等待绿灯 `[READY]` 后敲击一次 **Enter** 或 **空格**发车。
   - 运行阶段状态自动流转：`EXPLORE` → `TARGET_APPROACH` → `TERMINAL_PARK` → `COMPLETE`。
   - 整车停入终点框且静止计时满 **3 秒**后，在终端按 `Ctrl+C` 结束本轮并封口 `.bag` 录包；常驻导航容器保持热机不退出，推回起点重新按下 `PE14` 后即可直接发车下一轮（`attempt-01`、`attempt-02`……）。

---

## 3. 目录结构

```text
xiaoche/
├── README.md                         # 本说明文档
├── LICENSE                           # MIT 开源协议
├── changelog                         # 历史版本迭代记录
├── setup_ros_noetic.sh               # Ubuntu 20.04 原生 ROS Noetic 一键安装与编译脚本
├── setup_ros_noetic.bat              # Windows WSL2 环境辅助安装入口
├── 队友环境安装说明.md               # 新机器安装与 LakiBeam 驱动准备说明
├── build_map.sh                      # 原生 ROS1 环境 slam_toolbox 建图脚本
├── start-competition.sh              # 原生/单次调试版导航视觉交接入口（含 --check）
├── start-competition-sim.sh          # Stage 2D 仿真启动脚本（独立 master 端口 11329）
├── start-blue-direct.sh              # 无地图/无 AMCL 独立蓝纸追踪与近场避障测试脚本
├── capture-blue-target.sh            # 在线相机蓝纸截图采样脚本
├── 现在就测试.sh                     # 早期分步硬件联调向导脚本
│
├── src/                              # Catkin ROS1 核心源码包
│   ├── stm32_bridge/                 # 底盘/云台串口桥、里程计、24 顶点防撞(safety_geometry.hpp)、雷达过滤与蓝纸 HSV 检测
│   ├── maze_bridge/                  # 建图/导航 launch、global/local 代价地图参数、TEB 多档速度 YAML、RViz 与硬件接线指南(HARDWARE_SETUP.md)
│   ├── maze_planner/                 # 探索与目标搜索(blue_goal_navigator)、交接管理(visual_handoff_manager)、末端视觉入库(direct_visual_controller)、手柄控制
│   ├── maze_smooth_planner/          # 足迹扫掠安全检查与同伦滞回全局规划(SmoothGlobalPlanner) + 窄门限速/脱困局部规划(ForwardTebLocalPlanner)
│   └── competition_sim/              # Stage 2D 比赛场地仿真世界、6 组固定加障场景与批量测试入口
│
├── tools/                            # 比赛控制台与标定/评测工具
│   ├── competition_terminal.sh       # 实车比赛主控脚本（Docker 隔离：编译/自检/建图/备赛/发车/录包/停机）
│   ├── trigger_race_go.py            # 赛前门禁校验、起点复位、按 Enter/空格发车与 3s 静止计时器
│   ├── save_competition_course.py    # 建图保存与起点 0.25m 自由空间校验
│   ├── record_navigation_session.py  # 分轮 rosbag 自动录制器
│   ├── check_gimbal_ready.py         # 云台连接与使能状态检查
│   ├── check_ros_launch_conflicts.py # ROS launch 节点/端口冲突排查
│   ├── fit_odom_calibration.py / record_odom_calibration.py # 里程计标定采样与拟合
│   ├── stl_to_footprint.py           # 从 STL 模型提取 24 顶点车体轮廓
│   └── generate_* / test_*           # 拐角保护、加障场景生成与批量回归测试脚本
│
├── maps/                             # 历史保存的比赛场地地图与拐角/末端保护缓存
├── models/                           # 车体 STL 模型（wheel_hub_car_mm.stl）
├── docs/                             # 文档总览（docs/README.md）：operations/ 实车操作、design/ 设计与标定、tuning/ 仿真调参、archive/ 历史归档
└── outputs/                          # [Git 忽略] 本地运行目录：Docker 编译产物(competition-noetic)、雷达驱动(competition-lidar-ws)、场次地图与录包(competition-fields)
```

---

## 4. 快速部署指令

根据使用场景二选一（**实车上场主推方案 A**）：

### 方案 A：Docker 隔离部署（实车比赛主用）

适用前提：宿主机已安装 Docker 与镜像 `xiaoche/ros1-noetic:latest`，且具备 LakiBeam 厂商雷达驱动工作空间（脚本按顺序自动查找 `$LAKIBEAM_WS` → `~/LakiBeam_ws` → `outputs/competition-lidar-ws` → `../LakiBeam_ws`）。

```bash
git clone https://github.com/HYJ1819HYJ/car-.git xiaoche
cd xiaoche

# 若雷达驱动放在工程目录下 outputs/competition-lidar-ws，请显式导出：
export LAKIBEAM_WS="$PWD/outputs/competition-lidar-ws"

# 1. 在无网隔离的 Noetic 容器内执行 Release 编译（产物输出到 outputs/competition-noetic/）
bash tools/competition_terminal.sh prepare

# 2. 接好硬件后一键自检（雷达网口 192.168.198.x、底盘 8132 / 云台 8134 串口、USB 相机、手柄、残留容器）
bash tools/competition_terminal.sh check
```

> 仅在修改 C++/CMake/消息等需编译文件时才需重跑 `prepare`；修改 YAML / `.launch` 等配置会通过只读挂载实时生效。

### 方案 B：原生 Ubuntu 20.04 + ROS Noetic 部署（队友新机/离线开发）

仅支持 **Ubuntu 20.04 (Focal)**（详细说明见 [队友环境安装说明.md](队友环境安装说明.md)）：

```bash
sudo apt update && sudo apt install -y git
git clone https://github.com/HYJ1819HYJ/car-.git ~/xiaoche
cd ~/xiaoche
chmod +x setup_ros_noetic.sh
./setup_ros_noetic.sh
```

若需手动分步编译，须先编译雷达驱动并 `source ~/LakiBeam_ws/devel/setup.bash`，再在仓库根目录执行：

```bash
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y --skip-keys="lakibeam1"
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

### 单元测试运行（Docker 隔离示例）

```bash
docker run --rm --network none --user "$(id -u):$(id -g)" \
  --mount "type=bind,src=$PWD,dst=/workspace/xiaoche,readonly" \
  --mount "type=bind,src=${LAKIBEAM_WS:-$PWD/outputs/competition-lidar-ws},dst=/workspace/LakiBeam_ws,readonly" \
  --mount "type=bind,src=$PWD/outputs/competition-noetic,dst=/workspace/compiled" \
  -e ROS_HOME=/tmp/ros_test xiaoche/ros1-noetic:latest bash -c '
    source /opt/ros/noetic/setup.bash &&
    source /workspace/LakiBeam_ws/devel/setup.bash &&
    source /workspace/compiled/devel/setup.bash &&
    cd /workspace/compiled && catkin_make run_tests && catkin_test_results
  '
```

---

## 5. 启动脚本说明

### 5.1 实车比赛主脚本：`tools/competition_terminal.sh`

完整操作步骤与现场报错排障请直接查阅 [实车比赛启动命令](docs/operations/实车比赛启动命令.md) 与 [实车比赛完整操作与自检手册](docs/operations/实车比赛完整操作与自检手册.md)，文档总览见 [docs/README.md](docs/README.md)。

#### 常用子命令总览

| 命令 | 作用 | 说明 |
| :--- | :--- | :--- |
| `prepare` | 编译工程 | 在 Noetic Docker 内编译到 `outputs/competition-noetic` |
| `check` | 硬件自检 | 尝试拉起 `LakiBeam-RJ45`，校验雷达链路/IP、8132 底盘、8134 云台、相机、手柄与残留容器 |
| `maps` | 列出地图 | 按保存时间倒序显示 `outputs/competition-fields/` 下可用地图、起点及录包轮数 |
| `map [场次名]` | 启动建图 | 启动底盘里程计、雷达过滤、`slam_toolbox` 与 RViz；省略场次名将交互提示输入 |
| `rviz [场次名]` | 补开视图 | 建图阶段误关 RViz 时单独重新拉起 |
| `save [场次名]` | 保存地图 | 校验起点周围 `0.25 m` 自由空间并保存 `map.yaml`、`map.pgm`、`start_pose.json` |
| `ready [场次名] [选项]` | 常驻备赛 | 预热感知/定位/导航栈；支持 `--map <源场次>` 与 `--speed 0.8\|0.9\|1.0\|1.1\|1.2` |
| `status [场次名]` | 待命巡检 | 查看状态机、云台就绪、AMCL 位姿与雷达实时帧 |
| `go [场次名]` | 发车录包 | 自动复位起点、清动态图、启动本轮 `rosbag`，绿灯后按 **Enter/空格** 发车，按 **r** 可重复位 |
| `record [场次名]` | 独立录包 | 仅在非 `go` 流程下单独开启 `rosbag`（`go` 已内置自动录包，勿同时运行） |
| `stop [场次名]` | 关闭清理 | 停止常驻容器与录包容器并封口 `.bag`（省略场次名时自动匹配当前运行场次） |

#### 实机五档速度模式（`ready --speed` / `COMPETITION_SPEED_PROFILE`）

由 [navigation_visual_handoff.launch](src/maze_bridge/launch/navigation_visual_handoff.launch) 与 `teb_local_planner_params_v2_*.yaml` 联动生效：

| 档位 | TEB 配置 | 巡航上限 (`v` / `ω`) | 加速度 (`ax` / `aω`) | 末端视觉 (`v` / `ω`) | 视觉交接距离 | 说明 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **`0.8`（默认）** | `..._p08.yaml` | `0.80 m/s` / `1.00 rad/s` | `1.10` / `2.20` | `0.60 m/s` / `0.75 rad/s` | `1.80 m` | 默认推荐档，实机稳健性最佳 |
| **`0.9`** | `..._p09.yaml` | `0.90 m/s` / `1.10 rad/s` | `1.30` / `2.50` | `0.65 m/s` / `0.80 rad/s` | `1.85 m` | 中高速实机档 |
| **`1.0`** | `..._p10.yaml` | `1.00 m/s` / `1.20 rad/s` | `1.50` / `2.80` | `0.70 m/s` / `0.90 rad/s` | `1.95 m` | 高速实机档 |
| **`1.1`** | `..._p11.yaml` | `1.10 m/s` / `1.30 rad/s` | `1.70` / `3.10` | `0.75 m/s` / `0.95 rad/s` | `2.00 m` | 高速冲刺实机档 |
| **`1.2`** | `..._p12.yaml` | `1.20 m/s` / `1.40 rad/s` | `1.90` / `3.40` | `0.80 m/s` / `1.00 rad/s` | `2.05 m` | 实机最高速度档 |

> 注：`teb_local_planner_params_v2_fast135.yaml`（`1.35 m/s` / `1.85 rad/s`）仅保留作离线仿真调参归档，实机启动流程默认不调用；如确需环境变量覆盖，亦支持 `COMPETITION_SPEED_PROFILE=0.8|0.9|1.0|1.1|1.2`。

#### 标准赛程快速命令串

```bash
export FIELD=match-01

# 1. 赛前自检
bash tools/competition_terminal.sh check

# 2. 建图（PE14 弹起推车建图 -> 回起点摆正停稳 -> save）
bash tools/competition_terminal.sh map "$FIELD"
bash tools/competition_terminal.sh save

# 3. 常驻备赛（按下 PE14，选定速度档，默认 0.8）
bash tools/competition_terminal.sh ready "$FIELD" --speed 0.8
bash tools/competition_terminal.sh status

# 4. 第一/二/三轮发车（等待 [READY] 按 Enter/空格，静止满 3s 后按 Ctrl+C 封口本轮录包）
bash tools/competition_terminal.sh go

# 5. 全场结束关闭容器
bash tools/competition_terminal.sh stop
```

---

### 5.2 其他专项启动与调试脚本

| 脚本 | 运行环境 | 用途与常用参数 |
| :--- | :--- | :--- |
| `./start-blue-direct.sh` | ROS Docker (`rosctl`) | 无地图、无 AMCL/`move_base` 单独测试云台扫寻、蓝纸视觉追踪与近场雷达避障；支持 `--check` 巡检、`--stop` 仅停底盘 |
| `./start-competition-sim.sh` | `../xiaoche-ros1.sh` | 启动 Stage 2D 仿真（端口 `11329`，默认场景 `01_open`），可传 `scenario:=03_lower_reroute`、`demo:=false`，详见 [competition_sim 说明](src/competition_sim/README.md) |
| `./build_map.sh` | 原生 Ubuntu ROS1 | 原生环境下启动 `slam_toolbox` 建图，支持 `port:=/dev/serial/by-path/...` |
| `./start-competition.sh` | ROS Docker (`rosctl`) | 早期单次导航视觉自动起跑调试脚本（支持 `--check`，`COMPETITION_MAP_FILE` / `COMPETITION_START_POSE`），正式分轮比赛请用 `tools/competition_terminal.sh` |
| `./capture-blue-target.sh` | ROS Docker (`rosctl`) | 在相机运行期间按回车采集蓝纸样本图到 `outputs/blue-target-captures/` |
| `./现在就测试.sh` | 原生 Ubuntu ROS1 | 早期分步串口/手柄/建图交互引导测试脚本 |

---

## 6. 关键硬件标定与安全默认参数

- **设备识别与外设接口**：`competition_terminal.sh` 通过 USB revision 自动区分底盘（`ID_REVISION=8132`）与云台（`ID_REVISION=8134`），相机默认挂载 `/dev/v4l/by-id/usb-HRY_USB_Camera_20191109-video-index0`，LakiBeam 雷达网卡默认 `enp0s31f6`（上位机 `192.168.198.1/24`、雷达 `192.168.198.2`）。换车体硬件或接口后，请同步核对 [HARDWARE_SETUP.md](src/maze_bridge/HARDWARE_SETUP.md) 与 [navigation_visual_handoff.launch](src/maze_bridge/launch/navigation_visual_handoff.launch)。
- **雷达自反射点过滤**：可在 `outputs/competition-fields/<场次名>/lidar_self_echo.yaml` 写入车体固定遮挡点（角度以车头向前为 0°、向左为正，距离自雷达中心起算；本车历史实测固定线缆位置为 `126.25° / 0.357 m`），`ready` 启动时会自动加载并过滤。
- **蓝色目标检测与云台方向**：比赛入口针对竖置 A4 蓝纸（高 `0.297 m`）配置 HSV 检测与 ROI/尺寸过滤，并通过 `gimbal_pan_to_ros_sign:=-1.0` 将云台向右正角转换为 ROS 右转负角；云台俯仰限位在 `[-25°, 0°]`（默认俯角 `-10°`）以避免被上方场馆蓝色杂物干扰。
- **核心防撞默认值**：比赛入口前向雷达急停阈值默认为 `0.12 m`（可通过 `safety_stop_distance:=0.15` 放宽），辅以 `0.45 m` 减速带、`0.40 s` 预测时域与 `0.03 m` 24 顶点轮廓膨胀余量；自主规划默认禁止盲目倒车，仅在连续失败/卡死且经过 24 顶点净空检查后允许受限速度（`<= 0.15 m/s`）短距脱困。
