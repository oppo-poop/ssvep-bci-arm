# 架构与分层

> 一句话：ROS 2 负责实时运动执行，`app/` 负责上位机业务与服务，`tools/` 负责运维标定，`config/` 严格拆分静态口径与标定产物。

## 一、系统分层

```text
┌────────────────────────────────────────────────────────────────┐
│ 外部意图与服务层（app/service/，兼容入口 scripts/）             │
│   arm_service.py   8 指令 Unix Socket 服务（runtime/arm.sock）  │
│   arm_client.py    单指令客户端                                 │
│   kb_arm.py        键盘模拟 SSVEP 联调                          │
└───────────────────────────────┬────────────────────────────────┘
                                │ 子进程 / 统一 CLI 契约
┌───────────────────────────────▼────────────────────────────────┐
│ 感知与控制层（app/perception/ + app/control/ + roarm_task）     │
│   pick_vision.py   --pick <色> --place <色> 全自动动态抓放      │
│   pick_fixed.py    固定示教点抓放（ROARM_FIXED=1）              │
│   roarm_task       ROS 2 任务编排（scene → sequence → primitives）│
│   roarm_cli.py     唯一 TF 到位判据 + 退出码 0/1/2              │
└───────────────────────────────┬────────────────────────────────┘
                                │ 唯一路径与参数库
┌───────────────────────────────▼────────────────────────────────┐
│ 公共核心与配置（app/core/ + config/）                           │
│   app/core/{paths,params,fk}.py   路径/物理口径/夹爪曲线/FK     │
│   config/static/{robot,vision}.json        静态物理与 HSV 口径  │
│   config/calibrated/{arm,camera}/*         标定与示教真值       │
└───────────────────────────────┬────────────────────────────────┘
                                │ ROS 2 Topics / Actions
┌───────────────────────────────▼────────────────────────────────┐
│ ROS 2 执行运行时（star-arm-moveit2，上游代码 + 本项目补丁）     │
│   arm_moveit_write → move_group → cello_controller             │
│   → robo_driver → 7× 舵机（1 Mbaud UART 总线）                  │
└────────────────────────────────────────────────────────────────┘
```

## 二、目录职责

| 目录 | 职责 | 不要放什么 |
|---|---|---|
| `config/static/` | 跨文件共享的静态物理口径与 HSV 阈值（`robot.json`, `vision.json`） | 标定结果、运行日志 |
| `config/calibrated/arm/` | 机械臂零位、行程、重复精度、示教场景（`scene_real.yaml`, `positions_6.yaml`） | 运行期临时日志 |
| `config/calibrated/camera/` | 相机内参、手眼外参、TCP 偏移、XY 修正、手眼位姿表 | 预览图、原始采集图、中间样本 |
| `app/core/` | 全局路径（`paths.py`）、物理参数派生（`params.py`）、URDF 正解（`fk.py`） | ROS 节点、视觉业务逻辑 |
| `app/perception/` | 相机采集、颜色检测、射线反投影、ArUco PnP、标定 I/O | 控臂动作 |
| `app/control/` | 统一控臂 CLI（`roarm_cli.py`）、视觉抓取（`pick_vision.py`）、固定点抓取（`pick_fixed.py`） | 一次性标定脚本 |
| `app/service/` | 面向 `ssvep-bci` 的 8 指令 Unix Socket 服务与客户端 | 视觉算法实现 |
| `tools/` | 启停（`bringup/`）、机械臂/相机标定（`calib/`）、硬件/视觉诊断（`diag/`）、环境安装（`setup/`） | 运行期被业务 import 的模块 |
| `tests/` | 8 项免硬件离线回归测试（`check_all.sh`） | 依赖真机上电的脚本 |
| `scripts/` | 仅保留 3 个给外部 `ssvep-bci` 的兼容 shim（`arm_service.py`, `arm_client.py`, `roarm_cli.py`） | 新业务代码 |
| `runtime/` | 运行期产物（`arm.sock`, `timing.jsonl`, `pick_log.csv`, `preview/`, `runs/*.log`），已整体 gitignore | 需要入库的标定真值 |
| `star-arm-moveit2/` | ROS 2 Humble + MoveIt 2 工作区（上游代码 + 本项目补丁，详见 `NOTICE.md`） | 上位机脚本、视觉代码 |

## 三、核心对外契约

1. **`app/service/arm_service.py`（兼容 `scripts/arm_service.py`）**：
   - `ssvep-bci` 统一通过 Unix Socket（默认 `runtime/arm.sock`）发送 8 类指令 `k=0..7`（详见 [`docs/接口.md`](docs/接口.md)）。
   - 支持忙时丢弃、断连 0.3 s 自动 `SIGINT` 打断 + 收爪原地保持、`ROARM_FIXED=1` 无相机模式切换。
2. **`app/control/pick_vision.py`**：
   - 精简双参数入口：`--pick <色> --place <色>`（支持单传 `--pick` 仅抓举、单传 `--place` 现场动态识别移动托盘投放）。
   - 默认全自动识别、关闭冗余补偿、30 mm 柔和夹持。
3. **`app/control/roarm_cli.py`（兼容 `scripts/roarm_cli.py`）**：
   - 唯一 TF 到位判据与三档退出码：`0` 到位、`1` 未到位/超时、`2` 输入越界被拒。
4. **厂商 ROS 节点参数对齐**：
   - `robo_driver.py`、`cello_controller.py`、`arm_moveit_write.cpp` 保留源码常量，由 `tests/grip_check.py` 与 `tests/grip_math_check.py` 强制与 `config/static/robot.json` 对齐。

## 四、离线回归

```bash
bash tests/check_all.sh
```

所有目录与参数改动必须保证 8 项离线检查全绿后再上电真机。
