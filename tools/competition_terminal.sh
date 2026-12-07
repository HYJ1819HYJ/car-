#!/usr/bin/env bash
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
image=xiaoche/ros1-noetic:latest

resolve_lidar_ws() {
  if [[ -n "${LAKIBEAM_WS:-}" ]]; then
    printf '%s\n' "$LAKIBEAM_WS"
    return 0
  fi
  local candidate
  for candidate in "$HOME/LakiBeam_ws" "$root/outputs/competition-lidar-ws" "$root/../LakiBeam_ws"; do
    if [[ -f "$candidate/devel/setup.bash" ]]; then
      printf '%s\n' "$candidate"
      return 0
    fi
  done
  printf '%s\n' "$HOME/LakiBeam_ws"
}

lidar_ws="$(resolve_lidar_ws)"
build_dir="$root/outputs/competition-noetic"
container=car-competition
rviz_container=car-competition-rviz
bag_container=car-competition-bag
action="${1:-help}"
field="${2:-}"
fields_root="$root/outputs/competition-fields"

require_lidar_ws() {
  if [[ ! -f "$lidar_ws/devel/setup.bash" ]]; then
    printf '未找到雷达工作空间（%s/devel/setup.bash）。请设置 LAKIBEAM_WS 或恢复 outputs/competition-lidar-ws。\n' "$lidar_ws" >&2
    exit 1
  fi
}

compiled_workspace_dirty() {
  [[ -e "$build_dir/src" ]] && return 0
  if [[ -f "$build_dir/devel/.catkin" ]]; then
    local catkin_srcs
    catkin_srcs="$(tr -d '\r\n' < "$build_dir/devel/.catkin")"
    [[ "$catkin_srcs" != "/workspace/xiaoche/src" ]] && return 0
  fi
  if [[ -f "$build_dir/build/CMakeCache.txt" ]] &&
     ! grep -Fxq 'CMAKE_HOME_DIRECTORY:INTERNAL=/workspace/xiaoche/src' "$build_dir/build/CMakeCache.txt"; then
    return 0
  fi
  return 1
}

container_running() {
  local target="${1:-$container}"
  [[ "$(docker inspect --format '{{.State.Running}}' "$target" 2>/dev/null || true)" == true ]]
}

if [[ "$action" == help || "$action" == --help ]]; then
  printf '用法：bash tools/competition_terminal.sh prepare\n'
  printf '      bash tools/competition_terminal.sh check\n'
  printf '      bash tools/competition_terminal.sh maps\n'
  printf '      bash tools/competition_terminal.sh map [场次名]\n'
  printf '      bash tools/competition_terminal.sh ready [场次名] [--map 源地图场次] [--speed 0.8|0.9|1.0|1.1|1.2]\n'
  printf '      bash tools/competition_terminal.sh {rviz|save|status|go|record|stop} [场次名]\n'
  printf '\n提示：check 检查雷达网口/IP、底盘与云台串口、USB 相机、手柄及残留容器；\n'
  printf '      map 不传场次名或场次已存在时，会在交互终端提示输入新的场次名；\n'
  printf '      ready 不传场次名或目标场次缺地图时，会在交互终端弹出已有地图选择菜单；\n'
  printf '      ready 速度档默认 0.8，可用 --speed 0.8|0.9|1.0|1.1|1.2 或 COMPETITION_SPEED_PROFILE 切换；\n'
  printf '      rviz/save/status/go/record/stop 省略场次名时会自动匹配当前运行中的场次。\n'
  exit 0
fi

if [[ "$action" == check ]]; then
  lidar_iface="${ROBOT_LIDAR_IFACE:-enp0s31f6}"
  lidar_ip="${ROBOT_LIDAR_IP:-192.168.198.2}"
  cam="${ROBOT_CAMERA_DEVICE:-/dev/v4l/by-id/usb-HRY_USB_Camera_20191109-video-index0}"
  check_rc=0

  if command -v nmcli >/dev/null 2>&1; then
    nmcli connection up 'LakiBeam-RJ45' ifname "$lidar_iface" >/dev/null 2>&1 || true
  fi
  printf '=== 1. 雷达网口与物理链路 ===\n'
  ip -br addr show "$lidar_iface" 2>/dev/null || printf '⚠️ 未找到网卡 %s\n' "$lidar_iface"
  if ip -br link show "$lidar_iface" 2>/dev/null | grep -q ' UP '; then
    printf '✅ 雷达网口物理链路 UP\n'
    if ip -br addr show "$lidar_iface" 2>/dev/null | grep -q '192\.168\.198\.'; then
      printf '✅ 雷达网口已配置 192.168.198.x 网段\n'
    else
      printf '❌ 雷达网口缺少 192.168.198.1/24 地址\n'
      check_rc=1
    fi
    if ping -c 1 -W 1 "$lidar_ip" >/dev/null 2>&1; then
      printf '✅ 雷达 IP (%s) 可达\n' "$lidar_ip"
    else
      printf '⚠️ ping %s 未回应（部分固件禁 ping，进 map/ready 后以 /scan 为准）\n' "$lidar_ip"
    fi
  else
    printf '❌ 雷达网口仍为 DOWN：请检查雷达电源开关与网线是否插紧！\n'
    check_rc=1
  fi

  printf '=== 2. 串口设备 ===\n'
  for rev in 8132 8134; do
    name="底盘"
    [[ "$rev" == "8134" ]] && name="云台"
    found=""
    for d in /dev/ttyUSB*; do
      [[ -c "$d" ]] || continue
      if udevadm info -q property -n "$d" 2>/dev/null | grep -Fxq "ID_REVISION=$rev"; then
        found="$d"
        break
      fi
    done
    if [[ -n "$found" ]]; then
      printf '✅ %s串口 (%s) -> %s\n' "$name" "$rev" "$found"
    else
      printf '❌ 未检测到%s串口 (%s)\n' "$name" "$rev"
      check_rc=1
    fi
  done

  printf '=== 3. 相机与手柄 ===\n'
  if [[ -c "$cam" ]]; then
    printf '✅ USB 相机 -> %s\n' "$(readlink -f "$cam")"
  else
    printf '❌ 未检测到 USB 相机 (%s)\n' "$cam"
    check_rc=1
  fi
  if [[ -c /dev/input/js0 ]]; then
    printf '✅ 手柄 -> /dev/input/js0\n'
  else
    printf 'ℹ️ 未连接手柄（手推建图无需手柄）\n'
  fi

  printf '=== 4. 残留容器检查 ===\n'
  docker ps --filter "name=car-competition" --format 'table {{.Names}}\t{{.Status}}\t{{.Label "competition.field"}}\t{{.Label "competition.phase"}}'
  if [[ -n "$(docker ps -q --filter "name=car-competition")" ]]; then
    printf '⚠️ 检测到运行中的比赛容器；如需清理请执行：bash tools/competition_terminal.sh stop\n'
  fi
  exit "$check_rc"
fi

if [[ "$action" == prepare ]]; then
  require_lidar_ws
  mounts=(
    --mount "type=bind,src=$root,dst=/workspace/xiaoche,readonly"
    --mount "type=bind,src=$lidar_ws,dst=/workspace/LakiBeam_ws,readonly"
  )
  mkdir -p "$build_dir"
  if compiled_workspace_dirty; then
    printf '检测到 %s 存在重复或非标准源目录配置，正在清理 src/build/devel 后重编...\n' "$build_dir"
    rm -rf "$build_dir/src" "$build_dir/build" "$build_dir/devel"
  fi
  docker run --rm --network none --user "$(id -u):$(id -g)" \
    -e ROS_HOME=/workspace/compiled/.ros "${mounts[@]}" \
    --mount "type=bind,src=$build_dir,dst=/workspace/compiled" "$image" bash -c '
      set -e
      source /opt/ros/noetic/setup.bash
      test "$ROS_DISTRO" = noetic
      source /workspace/LakiBeam_ws/devel/setup.bash
      rospack find lakibeam1
      cd /workspace/compiled
      catkin_make --source /workspace/xiaoche/src --build build -DCMAKE_BUILD_TYPE=Release -j4
    '
  if compiled_workspace_dirty; then
    printf '警告：%s 重编后仍检测到异常源目录配置，请检查目录状态。\n' "$build_dir" >&2
    exit 1
  fi
  exit 0
fi

mounts=(
  --mount "type=bind,src=$root,dst=/workspace/xiaoche,readonly"
  --mount "type=bind,src=$lidar_ws,dst=/workspace/LakiBeam_ws,readonly"
)

valid_field_name() {
  [[ -n "${1:-}" && "$1" =~ ^[[:alnum:]_][[:alnum:]_.-]*$ ]]
}

field_has_map() {
  local dir="$1" name
  for name in map.yaml map.pgm start_pose.json; do
    [[ -s "$dir/$name" ]] || return 1
  done
}

scan_available_maps() {
  local mode="${1:-table}"
  python3 - "$fields_root" "$mode" <<'PY'
import json
import os
import sys
from datetime import datetime
from pathlib import Path

root = Path(sys.argv[1])
mode = sys.argv[2]
required = ("map.yaml", "map.pgm", "start_pose.json")

entries = []
if root.is_dir():
    for child in root.iterdir():
        if not child.is_dir():
            continue
        if not all((child / f).is_file() and (child / f).stat().st_size > 0 for f in required):
            continue
        mtime = (child / "map.yaml").stat().st_mtime
        pose_text = "起点未知"
        try:
            pose = json.loads((child / "start_pose.json").read_text(encoding="utf-8"))
            pose_text = f"起点({pose['x']:+.2f}, {pose['y']:+.2f}, {pose['yaw']:+.2f}rad)"
        except Exception:
            pass
        bags_dir = child / "bags"
        attempts = 0
        if bags_dir.is_dir():
            attempts = sum(1 for p in bags_dir.iterdir() if p.is_dir() and p.name.startswith("attempt-"))
        source = ""
        source_file = child / "map_source.txt"
        if source_file.is_file():
            try:
                first_line = source_file.read_text(encoding="utf-8").splitlines()[0].strip()
                if first_line:
                    source = f"  [复用:{first_line}]"
            except Exception:
                pass
        entries.append((mtime, child.name, pose_text, attempts, source))

entries.sort(key=lambda item: (-item[0], item[1]))
if mode == "names":
    for _, name, _, _, _ in entries:
        print(name)
else:
    if not entries:
        sys.exit(0)
    width = max(len(item[1]) for item in entries)
    for idx, (mtime, name, pose_text, attempts, source) in enumerate(entries, start=1):
        ts = datetime.fromtimestamp(mtime).strftime("%Y-%m-%d %H:%M")
        print(f"  [{idx}] {name:<{width}}  保存:{ts}  {pose_text}  录包:{attempts}轮{source}")
PY
}

selected_map_field=""
select_existing_map() {
  local prompt_header="$1"
  local -a available=()
  local line choice idx
  while IFS= read -r line; do
    [[ -n "$line" ]] && available+=("$line")
  done < <(scan_available_maps names)
  if [[ ${#available[@]} -eq 0 ]]; then
    return 1
  fi
  printf '%s\n' "$prompt_header" >&2
  scan_available_maps table >&2
  while true; do
    printf '请输入地图编号 [1-%d]（直接回车默认选 1，输入 q 取消）：' "${#available[@]}" >&2
    if ! IFS= read -r choice; then
      printf '\n已取消选择。\n' >&2
      return 2
    fi
    choice="${choice//[[:space:]]/}"
    if [[ -z "$choice" ]]; then
      selected_map_field="${available[0]}"
      return 0
    fi
    if [[ "$choice" == q || "$choice" == Q ]]; then
      printf '已取消。\n' >&2
      return 2
    fi
    if [[ "$choice" =~ ^[0-9]+$ ]] && (( 10#$choice >= 1 && 10#$choice <= ${#available[@]} )); then
      idx=$((10#$choice - 1))
      selected_map_field="${available[$idx]}"
      return 0
    fi
    printf '无效输入：%s，请输入 1-%d 之间的数字或 q。\n' "$choice" "${#available[@]}" >&2
  done
}

copy_field_map() {
  local src_field="$1" dst_field="$2"
  local src_dir="$fields_root/$src_field"
  local dst_dir="$fields_root/$dst_field"
  local name
  valid_field_name "$src_field" || { printf '源地图场次名无效：%s\n' "$src_field" >&2; return 1; }
  field_has_map "$src_dir" || { printf '源场次 %s 缺少完整地图文件（map.yaml / map.pgm / start_pose.json）。\n' "$src_field" >&2; return 1; }
  for name in map.yaml map.pgm start_pose.json; do
    if [[ -e "$dst_dir/$name" ]]; then
      printf '目标场次 %s 已存在 %s，为避免覆盖原地图已中止；请换一个新场次名或直接启动该场次。\n' "$dst_field" "$name" >&2
      return 1
    fi
  done
  mkdir -p "$dst_dir"
  for name in map.yaml map.pgm start_pose.json; do
    cp -- "$src_dir/$name" "$dst_dir/$name"
  done
  if [[ -s "$src_dir/lidar_self_echo.yaml" && ! -e "$dst_dir/lidar_self_echo.yaml" ]]; then
    cp -- "$src_dir/lidar_self_echo.yaml" "$dst_dir/lidar_self_echo.yaml"
  fi
  printf '%s\n# copied at %s\n' "$src_field" "$(date '+%Y-%m-%d %H:%M:%S')" > "$dst_dir/map_source.txt"
  printf '已将地图与起点从 %s 复制到 %s（本场录包将独立保存在 %s/bags/）。\n' "$src_field" "$dst_field" "$dst_dir"
}

suggest_new_field_name() {
  local base="match-$(date +%m%d-%H%M)"
  local candidate="$base" suffix=2
  while [[ -e "$fields_root/$candidate" ]]; do
    candidate="${base}-${suffix}"
    suffix=$((suffix + 1))
  done
  printf '%s\n' "$candidate"
}

prompt_new_map_field() {
  local prompt_header="$1"
  local default_name candidate
  printf '%s\n' "$prompt_header" >&2
  while true; do
    default_name="$(suggest_new_field_name)"
    printf '请输入新的地图/场次名（字母/数字/_/-/.，直接回车用 %s，输入 q 取消）：' "$default_name" >&2
    if ! IFS= read -r candidate; then
      printf '\n已取消。\n' >&2
      return 2
    fi
    candidate="${candidate#"${candidate%%[![:space:]]*}"}"
    candidate="${candidate%"${candidate##*[![:space:]]}"}"
    if [[ -z "$candidate" ]]; then
      candidate="$default_name"
    elif [[ "$candidate" == q || "$candidate" == Q ]]; then
      printf '已取消。\n' >&2
      return 2
    fi
    if ! valid_field_name "$candidate"; then
      printf '场次名无效：%s（请以字母/数字/下划线开头，仅含字母、数字、_、-、.）。\n' "$candidate" >&2
      continue
    fi
    if [[ -e "$fields_root/$candidate" ]]; then
      printf '场次 %s 已存在，请换一个名称。\n' "$candidate" >&2
      continue
    fi
    field="$candidate"
    field_dir="$fields_root/$field"
    printf '已选择新建图场次名：%s\n' "$field" >&2
    return 0
  done
}

detect_running_field() {
  local mode="${1:-container_only}" allow_exited="${2:-false}" live=""
  if container_running "$container" || [[ "$allow_exited" == allow_exited ]]; then
    live="$(docker inspect --format '{{ index .Config.Labels "competition.field" }}' "$container" 2>/dev/null || true)"
  fi
  if [[ -z "$live" && "$mode" == allow_bag ]]; then
    if container_running "$bag_container" || [[ "$allow_exited" == allow_exited ]]; then
      live="$(docker inspect --format '{{ index .Config.Labels "competition.field" }}' "$bag_container" 2>/dev/null || true)"
    fi
  fi
  printf '%s\n' "$live"
}

if [[ "$action" == maps ]]; then
  table="$(scan_available_maps table)"
  if [[ -z "$table" ]]; then
    printf '当前没有已保存的可用地图（目录：%s）。请先运行 map 和 save。\n' "$fields_root"
  else
    printf '可用地图列表（按保存时间倒序）：\n%s\n' "$table"
  fi
  exit 0
fi

map_source=""
speed_profile="${COMPETITION_SPEED_PROFILE:-0.8}"
case "$action" in
  map)
    if [[ $# -eq 1 ]]; then
      field=""
    elif [[ $# -eq 2 ]] && valid_field_name "$field"; then
      :
    else
      printf '用法：bash tools/competition_terminal.sh map [场次名]\n' >&2
      exit 2
    fi
    ;;
  turn)
    [[ $# -eq 2 ]] && valid_field_name "$field" || {
      printf '请提供场次名，例如 retest-01。\n' >&2
      exit 2
    }
    ;;
  ready)
    shift
    field=""
    while [[ $# -gt 0 ]]; do
      case "$1" in
        --map)
          [[ $# -ge 2 ]] || { printf '--map 需要指定源地图场次名。\n' >&2; exit 2; }
          map_source="$2"
          shift 2
          ;;
        --speed)
          [[ $# -ge 2 ]] || { printf '--speed 需要指定速度档位（0.8 / 0.9 / 1.0 / 1.1 / 1.2）。\n' >&2; exit 2; }
          speed_profile="$2"
          shift 2
          ;;
        --speed=*)
          speed_profile="${1#*=}"
          shift
          ;;
        --select)
          shift
          ;;
        -*)
          printf '未知参数：%s\n' "$1" >&2
          exit 2
          ;;
        *)
          if [[ -n "$field" ]]; then
            printf 'ready 最多只能指定一个场次名。\n' >&2
            exit 2
          fi
          field="$1"
          shift
          ;;
      esac
    done
    case "$speed_profile" in
      0.8|0.80|p08) speed_profile="0.8" ;;
      0.9|0.90|p09) speed_profile="0.9" ;;
      1|1.0|1.00|p10) speed_profile="1.0" ;;
      1.1|1.10|p11) speed_profile="1.1" ;;
      1.2|1.20|p12) speed_profile="1.2" ;;
      *)
        printf '不支持的速度档位：%s（当前实机启用 0.8 / 0.9 / 1.0 / 1.1 / 1.2，其余速度模式已保留但不调用）。\n' "$speed_profile" >&2
        exit 2
        ;;
    esac
    if [[ -n "$field" ]] && ! valid_field_name "$field"; then
      printf '场次名无效：%s（请使用字母、数字、下划线、点或连字符）。\n' "$field" >&2
      exit 2
    fi
    if [[ -n "$map_source" ]] && ! valid_field_name "$map_source"; then
      printf '源地图场次名无效：%s\n' "$map_source" >&2
      exit 2
    fi
    if [[ -z "$field" && -n "$map_source" ]]; then
      field="$map_source"
      map_source=""
    fi
    ;;
  rviz|save|status|go|record|stop)
    if [[ $# -eq 1 ]]; then
      if [[ "$action" == stop ]]; then
        field="$(detect_running_field allow_bag allow_exited)"
        if [[ -z "$field" ]]; then
          printf '当前没有运行中的比赛任务。\n'
          exit 0
        fi
      else
        field="$(detect_running_field container_only)"
        if [[ -z "$field" ]]; then
          if docker inspect "$container" >/dev/null 2>&1; then
            printf '容器 %s 已退出，请先查看 docker logs %s 或执行 bash tools/competition_terminal.sh stop 清理。\n' \
              "$container" "$container" >&2
          else
            printf '当前没有运行中的比赛任务，请先运行 map 或 ready。\n' >&2
          fi
          exit 1
        fi
      fi
    elif [[ $# -eq 2 ]] && valid_field_name "$field"; then
      :
    else
      printf '用法：bash tools/competition_terminal.sh %s [场次名]\n' "$action" >&2
      exit 2
    fi
    ;;
  *)
    printf '未知命令：%s\n' "$action" >&2
    exit 2
    ;;
esac
field_dir="$fields_root/$field"

serial_device() {
  local expected="$1" node
  local -a matches=()
  for node in /dev/ttyUSB*; do
    [[ -c "$node" ]] || continue
    if udevadm info -q property -n "$node" | grep -Fxq "ID_REVISION=$expected"; then
      matches+=("$node")
    fi
  done
  if [[ ${#matches[@]} -ne 1 ]]; then
    printf '无法唯一识别串口 revision %s，请核对设备。\n' "$expected" >&2
    return 1
  fi
  printf '%s\n' "${matches[0]}"
}

ros() {
  docker exec "$container" bash -c '
    source /opt/ros/noetic/setup.bash && test "$ROS_DISTRO" = noetic &&
    source /workspace/LakiBeam_ws/devel/setup.bash &&
    source /workspace/compiled/devel/setup.bash &&
    exec "$@"
  ' _ "$@"
}

require_phase() {
  local phase="$1" live live_field live_phase exit_code
  if ! container_running "$container"; then
    if docker inspect "$container" >/dev/null 2>&1; then
      live="$(docker inspect --format '{{ index .Config.Labels "competition.field" }} {{ index .Config.Labels "competition.phase" }} {{.State.ExitCode}}' "$container" 2>/dev/null || true)"
      read -r live_field live_phase exit_code <<< "$live"
      printf '容器 %s 已退出（场次:%s, 阶段:%s, exit=%s），请查看 docker logs %s 或执行 bash tools/competition_terminal.sh stop。\n' \
        "$container" "${live_field:-unknown}" "${live_phase:-unknown}" "${exit_code:-unknown}" "$container" >&2
    else
      printf '场次 %s 的 %s 进程未启动。\n' "$field" "$phase" >&2
    fi
    exit 1
  fi
  live="$(docker inspect --format '{{ index .Config.Labels "competition.field" }} {{ index .Config.Labels "competition.phase" }}' "$container" 2>/dev/null || true)"
  if [[ "$live" != "$field $phase" ]]; then
    read -r live_field live_phase <<< "$live"
    if [[ -n "$live_field" && "$live_field" != "$field" ]]; then
      printf '场次 %s 的 %s 进程未启动（当前正在运行的场次为 %s [%s]，可直接省略场次名或执行 export FIELD=%s）。\n' \
        "$field" "$phase" "$live_field" "${live_phase:-unknown}" "$live_field" >&2
    else
      printf '场次 %s 的 %s 进程未启动。\n' "$field" "$phase" >&2
    fi
    exit 1
  fi
}

rviz_display_options() {
  local authority="${XAUTHORITY:-$HOME/.Xauthority}"
  if [[ -z "${DISPLAY:-}" || ! -d /tmp/.X11-unix || ! -r "$authority" ]]; then
    printf '无法连接桌面显示，请从本机图形终端运行。\n' >&2
    return 1
  fi
  gui=(--uts host -e "DISPLAY=$DISPLAY" -e XAUTHORITY=/tmp/competition.Xauthority
       -e QT_X11_NO_MITSHM=1
       --tmpfs "/.rviz:uid=$(id -u),gid=$(id -g),mode=0700"
       --mount "type=bind,src=/tmp/.X11-unix,dst=/tmp/.X11-unix,readonly"
       --mount "type=bind,src=$(realpath "$authority"),dst=/tmp/competition.Xauthority,readonly")
}

close_mapping_viewer() {
  docker stop --signal INT --timeout 5 "$rviz_container" >/dev/null 2>&1 || true
}

check_navigation_scan() {
  if ! ros timeout 4 rostopic echo -n 1 /scan/header >/dev/null; then
    printf '雷达没有实时输出，请检查雷达电源和网线。\n' >&2
    return 1
  fi
}

start_navigation_recording() {
  local running bag_field bag_name bag_dir requested="${1:-}"
  running="$(docker inspect --format '{{ index .Config.Labels "competition.field" }} {{ index .Config.Labels "competition.bag" }}' "$bag_container" 2>/dev/null || true)"
  if [[ -n "$running" ]]; then
    read -r bag_field bag_name <<< "$running"
    if [[ "$bag_field" != "$field" || -n "$requested" ]]; then
      printf '场次 %s 正在录包，请先结束该场次。\n' "$bag_field" >&2
      return 1
    fi
    bag_dir="$field_dir/bags/$bag_name"
  else
    mkdir -p "$field_dir/bags"
    bag_dir="${requested:-$(mktemp -d "$field_dir/bags/navigation-$(date +%Y%m%d-%H%M%S)-XXXXXX")}"
    docker run --detach --rm --init --name "$bag_container" --network host \
      --label "competition.field=$field" --label "competition.bag=${bag_dir##*/}" \
      --user "$(id -u):$(id -g)" \
      --mount "type=bind,src=$bag_dir,dst=/workspace/recording" \
      --mount "type=bind,src=$root/tools/record_navigation_session.py,dst=/workspace/record_navigation_session.py,readonly" \
      -e ROS_HOME=/workspace/recording/.ros -e ROS_MASTER_URI=http://127.0.0.1:11311 -e ROS_IP=127.0.0.1 \
      "$image" bash -c '
        source /opt/ros/noetic/setup.bash && test "$ROS_DISTRO" = noetic &&
        exec python3 /workspace/record_navigation_session.py --worker /workspace/recording --minutes 0
      ' >/dev/null
  fi
  if ! timeout 12 bash -c 'until compgen -G "$1/*.bag.active" >/dev/null; do sleep 0.2; done' _ "$bag_dir"; then
    printf '录包没有开始，请查看 %s 中的日志。\n' "$bag_dir" >&2
    docker stop --signal INT --timeout 35 "$bag_container" >/dev/null 2>&1 || true
    return 1
  fi
  printf 'rosbag 录制目录：%s\n' "$bag_dir"
}

case "$action" in
  map|ready)
    require_lidar_ws
    [[ -f "$build_dir/devel/setup.bash" ]] || {
      printf '请先运行 prepare。\n' >&2; exit 1
    }
    if compiled_workspace_dirty; then
      printf '检测到 %s 存在重复或非标准源目录配置（会导致 roslaunch 报 multiple files named 错误），请先运行：\n  bash tools/competition_terminal.sh prepare\n' "$build_dir" >&2
      exit 1
    fi
    if container_running "$container" || [[ -n "$(ss -Hlt 'sport = :11311')" ]]; then
      printf '已有 ROS 任务运行，请先停止。\n' >&2; exit 1
    fi
    if docker inspect "$container" >/dev/null 2>&1; then
      docker rm -f "$container" >/dev/null 2>&1 || true
    fi
    if [[ "$action" == map ]]; then
      if [[ -z "$field" ]]; then
        if [[ -t 0 ]]; then
          prompt_new_map_field '请输入本次建图的新场次名：' || exit 1
        else
          printf '未指定场次名，且当前不是交互终端；请提供场次名，例如 retest-01。\n' >&2
          exit 2
        fi
      elif [[ -e "$field_dir" ]]; then
        if [[ -t 0 ]]; then
          prompt_new_map_field "场次 ${field} 已存在，请输入新的场次名：" || exit 1
        else
          printf '场次已存在，请使用新的场次名。\n' >&2
          exit 1
        fi
      fi
    fi
    if [[ "$action" == ready ]]; then
      if [[ -z "$field" ]]; then
        [[ -t 0 ]] || { printf '未指定场次名，且当前不是交互终端；请提供场次名或执行 maps 查看可用地图。\n' >&2; exit 2; }
        if ! select_existing_map '请选择要启动的已有地图（按保存时间倒序）：'; then
          rc=$?
          if [[ $rc -eq 1 ]]; then
            printf '未找到任何已保存的地图，请先执行 map 和 save 建图。\n' >&2
          fi
          exit 1
        fi
        field="$selected_map_field"
        field_dir="$fields_root/$field"
        printf '已选择地图场次：%s\n' "$field"
      elif [[ -n "$map_source" && "$map_source" != "$field" ]]; then
        copy_field_map "$map_source" "$field"
      elif ! field_has_map "$field_dir"; then
        if [[ -t 0 ]] && [[ -n "$(scan_available_maps names)" ]]; then
          if ! select_existing_map "场次 ${field} 缺少地图文件。可选择已有地图复制到该场次继续启动（本场录包独立保存在 ${field}/bags/）："; then
            exit 1
          fi
          copy_field_map "$selected_map_field" "$field"
        else
          for name in map.yaml map.pgm start_pose.json; do
            [[ -s "$field_dir/$name" ]] || { printf '缺少 %s，请完成 save，或运行 bash tools/competition_terminal.sh ready 选择已有地图。\n' "$name" >&2; exit 1; }
          done
        fi
      fi
      for name in map.yaml map.pgm start_pose.json; do
        [[ -s "$field_dir/$name" ]] || { printf '缺少 %s，请完成 save。\n' "$name" >&2; exit 1; }
      done
    fi
    base="${ROBOT_BASE_DEVICE:-$(serial_device 8132)}"
    [[ -c "$base" ]] || { printf '底盘设备不存在：%s\n' "$base" >&2; exit 1; }
    devices=(--device "$base:/dev/ttyUSB0" --group-add "$(stat -Lc %g "$base")")
    gui=()
    created_map_dir=false
    cleanup_failed_map_dir() {
      if [[ "$created_map_dir" == true && -d "$field_dir" && ! -e "$field_dir/map.yaml" && ! -d "$field_dir/bags" ]]; then
        rm -rf "$field_dir"
      fi
    }
    trap cleanup_failed_map_dir ERR
    trap 'cleanup_failed_map_dir; exit 130' INT
    trap 'cleanup_failed_map_dir; exit 143' TERM
    trap 'cleanup_failed_map_dir; exit 129' HUP
    if [[ "$action" == map ]]; then
      if [[ -c /dev/input/js0 ]]; then
        devices+=(--device /dev/input/js0:/dev/input/js0:r --group-add "$(stat -Lc %g /dev/input/js0)")
      fi
      show_rviz="${COMPETITION_SHOW_RVIZ:-true}"
      if [[ "$show_rviz" == true ]]; then rviz_display_options; fi
      mkdir -p "$(dirname "$field_dir")"
      mkdir "$field_dir" || { printf '场次已存在，请使用新的场次名。\n' >&2; exit 1; }
      created_map_dir=true
      phase=mapping
      launch=(roslaunch -p 11311 maze_bridge slam_toolbox_build_map.launch
              port:=/dev/ttyUSB0 show_rviz:="$show_rviz" use_camera:=false)
    else
      gimbal="${ROBOT_GIMBAL_DEVICE:-$(serial_device 8134)}"
      camera="${ROBOT_CAMERA_DEVICE:-/dev/v4l/by-id/usb-HRY_USB_Camera_20191109-video-index0}"
      [[ -c "$gimbal" && -c "$camera" && "$(stat -Lc %t:%T "$base")" != "$(stat -Lc %t:%T "$gimbal")" ]] || {
        printf '请检查底盘、云台和相机的设备映射。\n' >&2; exit 1
      }
      devices+=(--device "$gimbal:/dev/ttyUSB1" --group-add "$(stat -Lc %g "$gimbal")"
                --device "$(readlink -f "$camera"):/dev/video4" --group-add "$(stat -Lc %g "$camera")")
      pose="$(python3 -c 'import json,sys; p=json.load(open(sys.argv[1])); print(p["x"],p["y"],p["yaw"])' "$field_dir/start_pose.json")"
      read -r x y yaw <<< "$pose"
      phase=navigation
      launch=(roslaunch -p 11311 maze_bridge navigation_visual_handoff.launch
              map_file:=/workspace/field/map.yaml
              initial_pose_x:="$x" initial_pose_y:="$y" initial_pose_a:="$yaw"
              speed_profile:="$speed_profile"
              auto_start:=false show_rviz:=false base_port:=/dev/ttyUSB0
              gimbal_port:=/dev/ttyUSB1 camera_device:=/dev/video4)
      if [[ -n "${COMPETITION_MAX_SPEED:-}" ]]; then
        launch+=(max_speed:="$COMPETITION_MAX_SPEED")
      fi
      if [[ -n "${COMPETITION_MAX_TURN:-}" ]]; then
        launch+=(max_turn:="$COMPETITION_MAX_TURN")
      fi
      if [[ -n "${COMPETITION_VISUAL_MAX_SPEED:-}" ]]; then
        launch+=(visual_max_speed:="$COMPETITION_VISUAL_MAX_SPEED")
      fi
      if [[ -n "${COMPETITION_VISUAL_MAX_TURN:-}" ]]; then
        launch+=(visual_max_turn:="$COMPETITION_VISUAL_MAX_TURN")
      fi
      if [[ -s "$field_dir/lidar_self_echo.yaml" ]]; then
        launch+=(lidar_self_echo_config:=/workspace/field/lidar_self_echo.yaml)
      fi
    fi
    docker run --detach --init --name "$container" --network host \
      --label "competition.field=$field" --label "competition.phase=$phase" \
      --user "$(id -u):$(id -g)" "${devices[@]}" "${mounts[@]}" "${gui[@]}" \
      --mount "type=bind,src=$build_dir,dst=/workspace/compiled,readonly" \
      --mount "type=bind,src=$field_dir,dst=/workspace/field" \
      -e ROS_HOME=/workspace/field/.ros -e ROS_MASTER_URI=http://127.0.0.1:11311 -e ROS_IP=127.0.0.1 \
      "$image" bash -c '
        source /opt/ros/noetic/setup.bash && test "$ROS_DISTRO" = noetic &&
        source /workspace/LakiBeam_ws/devel/setup.bash &&
        source /workspace/compiled/devel/setup.bash &&
        exec "$@"
      ' _ "${launch[@]}" >/dev/null
    master_ready=false
    for ((i = 0; i < 48; ++i)); do
      if ! container_running "$container"; then
        break
      fi
      if ros timeout 2 rosparam get /rosdistro >/dev/null 2>&1; then
        master_ready=true
        break
      fi
      sleep 0.25
    done
    if [[ "$master_ready" != true ]]; then
      exit_code="$(docker inspect --format '{{.State.ExitCode}}' "$container" 2>/dev/null || true)"
      if container_running "$container"; then
        printf 'ROS master 未在 12 秒内就绪（容器 %s 仍在运行），最近日志：\n' "$container" >&2
      else
        printf '容器 %s 在 ROS master 就绪前已退出（exit=%s），启动日志：\n' "$container" "${exit_code:-unknown}" >&2
      fi
      docker logs --tail 60 "$container" >&2 || true
      cleanup_failed_map_dir
      exit 1
    fi
    trap - ERR INT TERM HUP
    created_map_dir=false
    if [[ "$phase" == navigation ]]; then
      printf '%s 已启动（场次：%s，速度档：%s）。实时日志：docker logs -f %s\n' "$phase" "$field" "$speed_profile" "$container"
    else
      printf '%s 已启动（场次：%s）。实时日志：docker logs -f %s\n' "$phase" "$field" "$container"
    fi
    if [[ "$phase" == navigation ]]; then
      newest_map="$(scan_available_maps names | head -n 1 || true)"
      if [[ -n "$newest_map" && "$newest_map" != "$field" && -z "$map_source" ]]; then
        printf 'ℹ️ 提示：本次使用的是 %s 的地图，仓库内另有更新的地图 %s（如需切换请先 stop 后运行 ready 省略场次名）。\n' "$field" "$newest_map"
      fi
      printf '后续执行 status / go / stop 可直接省略场次名（或先 export FIELD=%s）。\n' "$field"
    elif [[ "$phase" == mapping ]]; then
      printf '后续执行 rviz / status / save / stop 可直接省略场次名（或先 export FIELD=%s）。\n' "$field"
    fi
    ;;
  rviz)
    require_phase mapping
    if [[ "$(docker inspect --format '{{.State.Running}}' "$rviz_container" 2>/dev/null || true)" == true ]] ||
       ros timeout 2 rosnode ping -c 1 /rviz 2>/dev/null | grep -Fq 'xmlrpc reply from'; then
      printf '本轮的 RViz 已经在运行。\n'
      exit 0
    fi
    rviz_display_options
    docker run --detach --rm --init --name "$rviz_container" --network host \
      --user "$(id -u):$(id -g)" "${gui[@]}" \
      --mount "type=bind,src=$root,dst=/workspace/xiaoche,readonly" \
      -e ROS_HOME=/tmp/competition-rviz -e ROS_MASTER_URI=http://127.0.0.1:11311 -e ROS_IP=127.0.0.1 \
      "$image" bash -c '
        source /opt/ros/noetic/setup.bash &&
        exec rviz -d /workspace/xiaoche/src/maze_bridge/rviz/slam_toolbox_mapping.rviz __name:=rviz
      ' >/dev/null
    printf '正在为当前建图打开 RViz。\n'
    ;;
  turn)
    printf '无前置点架构已无需手动标记折返点，推回起点后直接执行 save 即可。\n'
    ;;
  save)
    require_phase mapping
    ros timeout 32 python3 /workspace/xiaoche/tools/save_competition_course.py save /workspace/field
    docker stop --signal INT --timeout 15 "$container" >/dev/null
    docker rm -f "$container" >/dev/null 2>&1 || true
    close_mapping_viewer
    printf '地图和起点已保存到 %s（备赛请先 export FIELD=%s，或运行 ready 省略场次名选最新地图）。\n' "$field_dir" "$field"
    ;;
  status)
    require_phase_kind=""
    if container_running "$container"; then
      require_phase_kind="$(docker inspect --format '{{ index .Config.Labels "competition.phase" }}' "$container" 2>/dev/null || true)"
    fi
    if [[ "$require_phase_kind" == mapping ]]; then
      require_phase mapping
      ros timeout 8 rostopic echo -n 1 /map/info
    else
      require_phase navigation
      ros timeout 4 rostopic echo -n 1 /blue_autonomy/state/data
      ros timeout 4 rostopic echo -n 1 /gimbal/servo_ready/data
      ros timeout 4 rostopic echo -n 1 /amcl_pose/pose/pose
      check_navigation_scan
      printf '雷达数据正常。\n'
    fi
    ;;
  go)
    require_phase navigation
    [[ -t 0 ]] || { printf 'go 需要交互终端。\n' >&2; exit 1; }
    mkdir -p "$field_dir/bags"
    exec 9>"$field_dir/.attempt.lock"
    flock -n 9 || { printf '该场次已有 go 终端。\n' >&2; exit 1; }
    if docker inspect "$bag_container" >/dev/null 2>&1; then
      printf '已有录包容器在运行。\n' >&2
      exit 1
    fi
    attempt=1
    for previous in "$field_dir"/bags/attempt-[0-9]*; do
      [[ -d "$previous" ]] || continue
      index="${previous##*/attempt-}"
      index="${index%%-*}"
      [[ "$index" =~ ^[0-9]+$ ]] || continue
      if ((10#$index >= attempt)); then attempt=$((10#$index + 1)); fi
    done
    bag_dir="$(mktemp -d "$field_dir/bags/$(printf 'attempt-%02d' "$attempt")-$(date +%Y%m%d-%H%M%S)-XXXXXX")"
    bag_name="${bag_dir##*/}"
    (
      timeout 20 bash -c 'until [[ -f "$1/.start-recording" ]]; do sleep 0.05; done' _ "$bag_dir" &&
        start_navigation_recording "$bag_dir"
    ) >"$bag_dir/record-start.log" 2>&1 9>&- &
    bag_starter=$!
    finish_attempt() {
      touch "$bag_dir/.stop-attempt"
      # If the recorder is starting, wait for its bounded Docker/rosbag
      # readiness check before collecting it so a late launch cannot escape.
      if [[ -f "$bag_dir/.start-recording" ]]; then
        wait "$bag_starter" || true
      else
        kill "$bag_starter" 2>/dev/null || true
        wait "$bag_starter" 2>/dev/null || true
        return 0
      fi
      bag_live="$(docker inspect --format '{{ index .Config.Labels "competition.bag" }}' "$bag_container" 2>/dev/null || true)"
      if [[ "$bag_live" == "$bag_name" ]]; then
        docker stop --signal INT --timeout 35 "$bag_container" >/dev/null
      fi
      if compgen -G "$bag_dir/*.bag" >/dev/null; then
        printf '本轮录包已保存到 %s。\n' "$bag_dir"
      else
        printf '未生成完整录包，请查看 %s。\n' "$bag_dir" >&2
        return 1
      fi
    }
    trap 'finish_attempt' EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    trap 'exit 129' HUP
    docker exec -it "$container" bash -c '
      source /opt/ros/noetic/setup.bash && test "$ROS_DISTRO" = noetic &&
      source /workspace/LakiBeam_ws/devel/setup.bash &&
      source /workspace/compiled/devel/setup.bash &&
      exec python3 /workspace/xiaoche/tools/trigger_race_go.py /workspace/field "$1"
    ' _ "/workspace/field/bags/$bag_name"
    ;;
  record)
    require_phase navigation
    exec 9>"$field_dir/.attempt.lock"
    flock -n 9 || { printf '本轮 go 已管理录包。\n' >&2; exit 1; }
    start_navigation_recording
    ;;
  stop)
    live="$(docker inspect --format '{{ index .Config.Labels "competition.field" }}' "$container" 2>/dev/null || true)"
    bag_field="$(docker inspect --format '{{ index .Config.Labels "competition.field" }}' "$bag_container" 2>/dev/null || true)"
    if [[ "$live" != "$field" && "$bag_field" != "$field" ]]; then
      printf '该场次没有需要停止的任务。\n'
      exit 0
    fi
    if [[ "$live" == "$field" ]]; then
      if container_running "$container"; then
        docker stop --signal INT --timeout 15 "$container"
      else
        printf '已清理已退出容器 %s。\n' "$container"
      fi
      docker rm -f "$container" >/dev/null 2>&1 || true
      close_mapping_viewer
    fi
    if [[ "$bag_field" == "$field" ]]; then
      docker stop --signal INT --timeout 35 "$bag_container" >/dev/null
      printf 'rosbag 录制已结束，文件在 %s/bags/。\n' "$field_dir"
    fi
    ;;
esac
