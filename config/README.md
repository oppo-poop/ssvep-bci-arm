# config/ —— 静态口径与标定产物

本目录严格拆分为两层：

- **`config/static/`**：不随搬动相机/桌面变化的物理口径与 HSV 阈值
  - `robot.json`：夹爪 68 mm 二次曲线、起栈原地基准、零位偏移、home/park、工作区边界（`z ≥ 0.045 m`）、串口参数
  - `vision.json`：三色物料（`material`）与动态托盘（`tray`）HSV 阈值、检测过滤与可达包络
- **`config/calibrated/`**：与硬件安装强绑定的实测标定/示教真值
  - `arm/`：`zero_calib.csv`, `joint_limits.csv`, `repeatability.csv`, `scene_real.yaml`（`z_g = 0.000 m`, `object_height = 0.070 m` → 桌面 `z_drop = -0.035 m`）, `positions_6.yaml`, `teach_points.json`
  - `camera/`：`cam_intrinsics.npz`, `T_base_cam.npz`, `grasp_offset.json`, `xy_correction.json`, `camera_baseline.json`, `handeye_poses.txt`, `handeye_poses_left.txt`

## 当前关键口径（2026-11-25）

| 参数 | 当前值 | 说明 |
|---|---|---|
| 夹爪端点与曲线 | `0°` = 1.6 mm / `-100°` = 68.0 mm，`k = 0.724861` | 相对起栈基准；上电前手动拨至合拢；`move_ms = 3000`（打印件禁止 < 2000） |
| 夹爪日常开合 | `open_target_mm = 66.0` / 抓取默认 `30.0 mm` | 张开留足 50 mm 物料余量，抓取柔和夹持防堵转 |
| 六轴零位偏移 | `[0.4, -0.2, -0.1, 1.3, -0.3, 0.8]` | 与 `robo_driver.py` 由 `tests/grip_check.py` 强制对齐 |
| 底座垫高与桌面 | 机械臂下垫 35 mm → `z_drop = -0.035 m` | 70 mm 物料质心 `z_g = 0.000 m`，`bounds.z[0] = 0.045 m` |
| 视觉 z 命令补偿 | `z_cmd_offset_m = 0.014 m` | 补偿重力下垂 |

## 参数更新流程

1. 修改 `config/static/*.json`（HSV 可直接用 `python3 tools/diag/tune_colors.py` 滑块调完按 `s` 写入）；
2. 若修改了夹爪端点/零位/时长，同步更新 `robo_driver.py`、`cello_controller.py`、`arm_moveit_write.cpp` 并增量编译；
3. 运行 `bash tests/check_all.sh` 确认 8 项回归全部通过。
