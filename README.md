# SSVEP-Roarm 脑控机械臂

基于 SSVEP 脑机接口的 6+1 自由度机械臂控制系统。从臂为 Starai Cello，软件栈为 **ROS 2 Humble + MoveIt 2**；SSVEP 解码由同级仓库 `../ssvep-bci` 提供，本仓库负责机械臂执行、任务编排、视觉抓取、标定与离线回归验证。

> **设计取向**：ROS 2 负责实时运动执行，`app/` 负责业务感知/控制/服务，`tools/` 负责启停与标定；物理参数与标定产物严格分离（`config/static/` vs `config/calibrated/`）；关键逻辑均提供离线回归。分层与接口契约见 [`ARCHITECTURE.md`](ARCHITECTURE.md)。

## 快速开始

```
# 1) 构建 ROS 2 工作区（本机 /tmp 仅 10 MB，必须指定 TMPDIR）
source /opt/ros/humble/setup.bash
mkdir -p "$HOME/cctmp"
cd star-arm-moveit2
TMPDIR="$HOME/cctmp" colcon build --symlink-install
cd ..
source star-arm-moveit2/install/setup.bash

# 2) 启动真机（推荐 2.5 倍速；上电前把夹爪两指手动拨至合拢作为 0° 基准）
VELOCITY=0.25 ACCELERATION=0.30 bash tools/bringup/robot_up.sh
# 仿真模式（与真机二选一）：
# bash tools/bringup/sim_up.sh

# 3) 视觉自动抓放（核心仅需 --pick / --place 两个参数，默认全自动识别物料与动态托盘）
python3 app/control/pick_vision.py --pick red --place blue   # 抓红物料放到蓝托盘
python3 app/control/pick_vision.py --pick red                # 仅抓红物料并举着
python3 app/control/pick_vision.py --place blue              # 仅放到蓝托盘
python3 app/control/pick_vision.py --pick red --dry-run      # 空跑看识别与坐标

# 4) 启动给 ssvep-bci 的 8 指令服务（默认监听 runtime/arm.sock）
python3 app/service/arm_service.py
# 固定点位模式（不连相机，读 config/calibrated/arm/positions_6.yaml）：
# ROARM_FIXED=1 python3 app/service/arm_service.py

# 5) 离线全量自检（无需 ROS、相机或真机）
bash tests/check_all.sh

# 6) 安全停机：先收节点，再用一条 3 s 命令回折叠收纳位并解锁力矩（⚠️ 解锁前先托住机械臂）
bash tools/bringup/robot_up.sh --stop

```

## 1. 系统架构

```
../ssvep-bci (ARM_MODE="colors_service")
        │  Unix Socket (runtime/arm.sock，8 指令 JSON / 纯文本)
        ▼
app/service/arm_service.py     ← 忙时丢弃、断连 0.3s 自停、视觉/固定模式切换
        │
        ├── 视觉模式：app/control/pick_vision.py (--pick / --place 动态识别)
        ├── 固定模式：app/control/pick_fixed.py  (positions_6.yaml)
        └── 任务模式：ros2 run roarm_task task   (scene → sequence → primitives)
        │
        ▼
app/control/roarm_cli.py       ← 唯一的到位判据（TF 实测 + 退出码 0/1/2）
        │  ROS 2 topics / actions
        ▼
arm_moveit_write → move_group → cello_controller → robo_driver → 7× 舵机 (1 Mbaud)

```

* `ssvep-bci` 统一通过 **`arm_service`** 接入，仓库根目录的 `scripts/{arm_service,arm_client,roarm_cli}.py` 保留为薄兼容 shim，外部调用零破坏。

* 所有控制路径共用 `roarm_cli.py`，只保留一份 TF 到位判据。

## 2. 当前状态（2026-11-25）

| 模块 | 状态 | 实测证据 / 说明 | 
| ----- | ----- | ----- | 
| 目录重构与离线回归 | 已验证 | 三层结构 `app/{core,perception,control,service}`；`bash tests/check_all.sh` 8/8 全绿 | 
| 仿真全链路 & 任务层 | 已验证 | 场景矩阵 16/16；`roarm_task` 26 项单元测试全部通过 | 
| 真机零点 & 重复精度 | 已验证 | 六轴残差 ≤ 0.6°；末端重复定位精度 3σ = 2.2 mm；绝对定位偏差 10\~11 mm | 
| 夹爪 68 mm 相对基准口径 | 已验证 | `0°` 合拢 1.6 mm / `-100°` 全开 68.0 mm（`k=0.724861`，`open_target=66.0 mm`，抓取默认柔和闭合 `30.0 mm`） | 
| 驱动防抖与 2.5× 提速 | 已验证 | 25% 梯形加减速 + `VELOCITY=0.25 ACCELERATION=0.30`；全自动抓+抬压至 \~22 s | 
| 相机手眼与全自动抓放 | 已验证 | 2D 射线重投影 9-DoF 手眼横向 RMS = 3.54 mm；支持动态移动托盘实时识别与跨色抓放（`--pick / --place`） | 
| 8 指令服务 & 断连保护 | 已验证 | 0\~7 协议（取/放三色、收纳、停止）、客户端断开 0.3 s 自动 `SIGINT` + 收爪原地保持 | 
| 检测框即刺激 | **已否决** | 与申报书创新点②冲突；视觉仅负责识别与点亮固定五边形 5 槽位，刺激位置/尺寸/频率固定不动 | 

## 3. 硬件与关键参数

| 项 | 参数 | 
| ----- | ----- | 
| 机械臂与自由度 | Starai Cello，6 轴 + 1 平行夹爪 | 
| 臂展 / 额定负载 | 650 mm（全展 1340 mm）/ 750 g（70% 臂展内） | 
| 舵机与总线 | `RX8-U50H-M` ×2 · `RA8-U25H-M` ×4 · `RA8-U26H-M` ×1；`/dev/ttyUSB0` @ 1 Mbaud（ID 0\~6） | 
| 实测重复 / 绝对精度 | 重复定位 3σ = 2.2 mm；开环绝对偏差 10\~11 mm（任务层 `move_precise` / 视觉 `z_cmd_offset_m` 补偿） | 
| 底座与桌面基准 | 机械臂垫高 35 mm 底座 → 桌面 `z_drop = -0.035 m`，70 mm 物料质心 `z_g = 0.000 m`，`z` 工作区下限 `0.045 m` | 

### 3.1 夹爪口径（`config/static/robot.json` 唯一真源）

| 档位 | 相对起栈基准角 | `joint7_left` | 理论两指间距 | 说明 | 
| ----- | ----- | ----- | ----- | ----- | 
| `close`（闭合） | `0.0°`（目标 `-4.9°`） | `-0.025 m` | `1.6 mm`（目标 `4.0 mm`） | 起栈时必须手动拨至合拢作为 `0°` 基准 | 
| 抓取默认闭合 | `-49.7°` | `-0.0143 m` | `30.0 mm` | 柔和夹持 50 mm 物料，避免过度堵转（`--grasp-mm` 可调） | 
| `open`（日常张开） | `-97.6°` | `-0.0008 m` | `66.0 mm` | 留限位余量，兼顾 50 mm 物料套入容错 | 
| 机械全开极限 | `-100.0°` | `0.000 m` | `68.0 mm` | 二次曲线 `k = 0.724861`，单次开合 `move_ms = 3000`（3D 打印件**禁止低于 2000**） | 

厂商节点（`robo_driver.py`、`cello_controller.py`、`arm_moveit_write.cpp`）保留源码常量，由 `tests/grip_check.py` 与 `tests/grip_math_check.py` 强制与 `config/static/robot.json` 对齐。

## 4. 工程目录结构

```
ssvep-Roarm/
├── config/
│   ├── static/                     # 静态物理参数与 HSV 阈值（robot.json, vision.json）
│   └── calibrated/                 # 标定与示教真值
│       ├── arm/                    # zero_calib/joint_limits/repeatability.csv, scene_real.yaml, positions_6.yaml
│       └── camera/                 # cam_intrinsics.npz, T_base_cam.npz, grasp_offset.json, xy_correction.json
├── app/                            # 上位机运行时代码（3 层架构）
│   ├── core/                       # paths.py, params.py, fk.py（路径与物理口径唯一来源）
│   ├── perception/                 # camera.py, color_detect.py, project.py, aruco.py, calib_io.py
│   ├── control/                    # roarm_cli.py, pick_vision.py, pick_fixed.py, sim_gripper_bridge.py
│   └── service/                    # arm_service.py, arm_client.py, kb_arm.py, intent_bridge.py
├── tools/                          # 运维、标定与诊断工具（与运行时解耦）
│   ├── bringup/                    # robot_up.sh, sim_up.sh, run_task.sh
│   ├── calib/arm/                  # zero_calib.py, go_zero.py, limit_probe.py, repeatability.py, teach.py
│   ├── calib/camera/               # calib_intrinsic.py, handeye.py, calib_xy.py, fix_extrinsics.py
│   ├── diag/                       # servo_check.py, detect_color.py, tune_colors.py, live_view.py, snap_color.py
│   └── setup/                      # install_moveit.sh, fix_moveit_install.sh
├── tests/                          # 8 项离线回归测试（check_all.sh）
├── scripts/                        # 仅保留 3 个给外部 ssvep-bci 的兼容 shim
├── runtime/                        # 运行期产物（已 gitignore，仅保留 runs/summary.csv）
├── star-arm-moveit2/               # ROS 2 Humble + MoveIt 2 工作区（上游代码 + 本项目补丁）
└── docs/                           # 技术文档、接口说明与申报素材

```

## 5. 常用命令速查

### 5.1 视觉抓取与 HSV 调参

```
# 一趟自动抓放（支持同色/跨色，动态实时识别移动托盘）
python3 app/control/pick_vision.py --pick red --place blue

# 两段式调用（与 arm_service 行为一致）
python3 app/control/pick_vision.py --pick green             # 抓起举着
python3 app/control/pick_vision.py --place green            # 现场识别绿托盘投放并回 home

# 调试与标定工具
python3 app/control/pick_vision.py --probe                  # 点选悬停体检（不下降）
python3 app/control/pick_vision.py --measure-offset --save-offset
python3 tools/diag/detect_color.py --color red --pads       # 颜色检测诊断
python3 tools/diag/tune_colors.py --color green             # 6 滑块调物料 HSV，按 s 直接写入 vision.json
python3 tools/diag/tune_colors.py --color green --kind tray # 6 滑块调托盘 HSV，按 s 直接写入 vision.json

```

### 5.2 硬件诊断与 8 指令服务

```
# 7 舵机串口/电压/温度/丢包只读体检（需先停 ROS 栈释放串口）
python3 tools/diag/servo_check.py

# 启动 8 指令服务 & 键盘模拟 SSVEP 联调
python3 app/service/arm_service.py
python3 app/service/kb_arm.py

# 单条客户端测试（0/1/2=取红绿蓝, 3/4/5=放红绿蓝, 6=收纳, 7=停止）
python3 scripts/arm_client.py 0
python3 scripts/arm_client.py place blue
python3 scripts/arm_client.py stop

```

## 6. 离线回归与真机验收

```
bash tests/check_all.sh

```

包含 8 项免硬件检查：配置与标定布局（`data_check`）、全仓编译（`compileall`）、参数派生自测（`params`）、`roarm_task` 26 项单元测试、跨语言夹爪口径与数学核对（`grip_check` + `grip_math_check`）、视觉与轨迹回归（`pick_check` + `traj_check`）、8 指令服务契约（`arm_service_check`）、断连自停保护（`check_disconnect`）。

## 7. 已知限制与安全提示

* **停止不是硬件急停**：`arm_service` 的 `stop`（`k=7`）和断连 `abort` 会发 `SIGINT` 并保持当前角度/收爪，真正断电急停仍依赖物理电源开关。

* **视觉标定与安装强绑定**：相机支架或桌台移动后 `T_base_cam.npz` 与 `xy_correction.json` 会失效，需重跑 `tools/calib/camera/handeye.py`（使用 `SOLVEPNP_IPPE_SQUARE` + 2D 射线重投影）。

* **深度流未接入**：当前抓取基于彩色流 + 平面反投影；更换不同高度物料需同步更新 `config/calibrated/arm/scene_real.yaml` 的 `object_height` 与 `grasp_offset.json`。

* **上游授权限制**：`star-arm-moveit2/` 上游仓库无 LICENSE（详见 [star-arm-moveit2/NOTICE.md](https://www.google.com/search?q=star-arm-moveit2/NOTICE.md)），本仓库仅用于课题组内部复现与技术验证。

## 8. 文档入口

| 文档 | 内容 | 
| ----- | ----- | 
| [`ARCHITECTURE.md`](ARCHITECTURE.md) | 目录分层、接口契约、参数归属、第三方边界 | 
| [docs/接口.md](https://www.google.com/search?q=docs/%E6%8E%A5%E5%8F%A3.md) | 面向 `ssvep-bci` 的统一 `arm_service` 8 指令接口协议 | 
| [scripts/README.md](https://www.google.com/search?q=scripts/README.md) | 外部兼容 shim 映射说明 | 
| [docs/00-索引.md](https://www.google.com/search?q=docs/00-%E7%B4%A2%E5%BC%95.md) | 全部技术文档与申报素材索引 | 
| [docs/视觉.md](https://www.google.com/search?q=docs/%E8%A7%86%E8%A7%89.md) / [docs/视觉使用说明.md](https://www.google.com/search?q=docs/%E8%A7%86%E8%A7%89%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E.md) | 视觉链路标定与使用说明 | 
| [docs/任务层.md](https://www.google.com/search?q=docs/%E4%BB%BB%E5%8A%A1%E5%B1%82.md) / [docs/零位标定.md](https://www.google.com/search?q=docs/%E9%9B%B6%E4%BD%8D%E6%A0%87%E5%AE%9A.md) | 任务层编排与机械臂零位标定 | 
