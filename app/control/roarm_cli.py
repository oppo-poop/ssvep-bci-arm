#!/usr/bin/env python3
"""roarm_cli —— 终端指令控制 Cello 机械臂（带到位校验）

和仿真、真机走同一套话题接口（不依赖 RViz）：
    position_orientation_topic  (robo_interfaces/PositionOrientation)  位姿目标
    gripper_command_topic       (robo_interfaces/GripperCommand)       夹爪 open/close

执行端由 arm_moveit_write 节点负责（MoveGroupInterface："arm" 组）。

输入输出契约（重要）：
    * 输入：命名路点 / 位姿（世界系，米）/ 夹爪命令
    * 输出：--wait 时**用 TF 实测末端位置并对比目标**，打印误差与耗时
    * 退出码：0 = 到位；1 = 未到位/超时；2 = 输入被拒绝（越界、非法四元数等）

用法：
    source /opt/ros/humble/setup.bash && source <ws>/install/setup.bash

    python3 scripts/roarm_cli.py list
    python3 scripts/roarm_cli.py home --wait 15
    python3 scripts/roarm_cli.py pose 0.40 0.00 0.40 --wait 15
    python3 scripts/roarm_cli.py pose 0.40 0 0.40 0.5 -0.5 0.5 -0.5 --tol 3
    python3 scripts/roarm_cli.py grip open
    python3 scripts/roarm_cli.py            # 交互模式

注意：
    * 默认姿态四元数 (0.5, -0.5, 0.5, -0.5) 是零位实测的末端姿态（world->link6，RPY −90/0/−90）
    * home 是**笛卡尔点**不是关节零位：IK 会解出 j4≈5.9°/j6≈−5.9°
    * 仿真里夹爪要能动，必须先起 sim_gripper_bridge（sim_up.sh 会自动起）。
      open/close 为自然语义：open=两指张开，close=两指合拢。
"""
from pathlib import Path
import argparse
import math
import shlex
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from robo_interfaces.msg import PositionOrientation, GripperCommand, SetAngle
from sensor_msgs.msg import JointState

_ROOT = next(p for p in Path(__file__).resolve().parents if (p / "app" / "core" / "paths.py").is_file())
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))
from app.core import params

# 路点、默认姿态、工作区、夹爪口径全部来自 config/robot.json。
# 本文件不再保存第二份数值；要改去 config/。
WAYPOINTS = params.WAYPOINTS
DEFAULT_QUAT = params.DEFAULT_QUAT

# 任务工作区（README §七 的"推荐工作区"）。**这不是机械极限**：
# y 方向左 -0.324 / 右 +0.113 左右不对称，真实机械不可能这样，
# 说明它只是上位机作者划的建议作业区。越界默认拒绝，--force 可越过；
# 示教（teach.py --force）时应该越过，自动执行时保持保守。
BOUNDS = params.BOUNDS

# 夹爪：arm_moveit_write / robo_driver 都按**相对起栈基准**的角度算，不是绝对舵机角。
# **2026-11-07 队友标定（夹爪修复后换了几何）**：
#   0°    -> joint7_left = -0.025 m   两指合拢 1.6 mm   ← CLI "close"
#   -100° -> joint7_left =  0.000 m   两指张开 50.9 mm  ← CLI "open"（机械极限）
# 角度→间距是二次曲线（前 40° 基本空程），换算统一走 roarm_lib.params。
GRIP_EXPECT = params.GRIP_EXPECT_CLI

#: 夹爪舵机角度可用区间（相对基准，含方向）。超出区间顶死或撑坏爪。
GRIP_DEG_MIN, GRIP_DEG_MAX = params.GRIP_DEG_MIN, params.GRIP_DEG_MAX

JOINT_NAMES = [f"joint{i}" for i in range(1, 7)]
BASE_FRAME = "world"
EE_FRAME = "link6"

EXIT_OK, EXIT_FAIL, EXIT_REJECT = 0, 1, 2


class RoArmCli(Node):
    def __init__(self):
        super().__init__("roarm_cli")
        self.pose_pub = self.create_publisher(PositionOrientation, "position_orientation_topic", 10)
        self.grip_pub = self.create_publisher(GripperCommand, "gripper_command_topic", 10)
        # 直接发舵机角度。GripperCommand 只有一个字符串，做不到"半开"。
        self.set_angle_pub = self.create_publisher(SetAngle, "set_angle_topic", 10)
        self.joint_positions = None
        self.gripper_pos = None
        self.create_subscription(JointState, "joint_states", self._on_joint_state, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _on_joint_state(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in JOINT_NAMES):
            self.joint_positions = [pos[n] for n in JOINT_NAMES]
        if "joint7_left" in pos:
            self.gripper_pos = pos["joint7_left"]

    # ---------- 通信 ----------
    def wait_for_subscribers(self, timeout=5.0):
        """等三条话题的订阅者都出现。

        为什么必须全等：pose 的订阅者（arm_moveit_write）长期在线，
        只等它的话会立刻返回；而 set_angle（robo_driver 订阅）的 DDS 发现可能
        还没完成，此时发的 grip_deg 会**静默丢失**——夹爪不动，joint7_left 不变，
        表现为"张开马上 OK、合爪超时"。2026-10-19 实际踩到。
        """
        deadline = time.time() + timeout
        pubs = (("pose", self.pose_pub),
                ("set_angle", self.set_angle_pub),
                ("gripper", self.grip_pub))
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if all(p.get_subscription_count() > 0 for _, p in pubs):
                return True
        # 超时：说清哪个话题没人听，别让人去猜
        missing = [n for n, p in pubs if p.get_subscription_count() == 0]
        if missing:
            print("⚠ 这些话题没有订阅者：%s" % "、".join(missing))
        return False

    def send_pose(self, xyz, quat):
        msg = PositionOrientation()
        msg.position_x, msg.position_y, msg.position_z = xyz
        msg.orientation_x, msg.orientation_y, msg.orientation_z, msg.orientation_w = quat
        self.pose_pub.publish(msg)

    def send_grip(self, cmd):
        msg = GripperCommand()
        msg.command = cmd
        self.grip_pub.publish(msg)

    def send_grip_deg(self, deg):
        """直接发夹爪舵机角度，绕过 GripperCommand 的二值限制。

        robo_driver 订阅 set_angle_topic 后直接驱动舵机，joint_states 会跟着更新，
        所以 MoveIt 仍能看到合法状态。示教时用它做连续开度。

        时长用 config 的 `move_ms`（默认 3000）：夹爪打印件脆，1000 ms 走完
        100° 会把它打崩；驱动层还会再加 400 ms 缓冲。
        """
        msg = SetAngle()
        msg.servo_id = [6]
        msg.target_angle = [float(deg)]
        msg.time = [params.MOVE_MS]
        self.set_angle_pub.publish(msg)

    def send_arm_deg(self, degs, time_ms=3000):
        """直接发 6 个臂关节的舵机角度（URDF 度，驱动会补零位偏移）。

        用途：收纳姿态。走 set_angle 而不是 MoveIt，避免为了一个固定安全姿态
        再起一次规划；舵机自带梯形速度规划，time_ms 控制整段时长。
        """
        if len(degs) != 6:
            raise ValueError("send_arm_deg 需要 6 个臂关节角度")
        msg = SetAngle()
        msg.servo_id = list(range(6))
        msg.target_angle = [float(v) for v in degs]
        msg.time = [int(time_ms)] * 6
        self.set_angle_pub.publish(msg)

    # ---------- 观测 ----------
    def ee_position(self):
        """世界系末端位置；TF 还没就绪时返回 None。"""
        try:
            t = self.tf_buffer.lookup_transform(BASE_FRAME, EE_FRAME, Time())
        except Exception:
            return None
        p = t.transform.translation
        return (p.x, p.y, p.z)

    def ee_pose(self):
        """世界系末端位姿 (x, y, z, qx, qy, qz, qw)；TF 未就绪返回 None。"""
        try:
            t = self.tf_buffer.lookup_transform(BASE_FRAME, EE_FRAME, Time())
        except Exception:
            return None
        p, r = t.transform.translation, t.transform.rotation
        return (p.x, p.y, p.z, r.x, r.y, r.z, r.w)

    def joint_angles_deg(self):
        if self.joint_positions is None:
            return None
        return [p * 180.0 / math.pi for p in self.joint_positions]

    # ---------- 到位校验 ----------
    def wait_for_gripper(self, target, timeout, tol_mm, settle=3):
        """等 joint7_left 进入容差并稳定 settle 次。返回 (ok, err_mm, elapsed)。"""
        t0 = time.time()
        hit = 0
        err = None
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.gripper_pos is not None:
                err = abs(self.gripper_pos - target) * 1000.0
                if err <= tol_mm:
                    hit += 1
                    if hit >= settle:
                        return True, err, time.time() - t0
                else:
                    hit = 0
        return False, err, time.time() - t0

    def wait_until_reached(self, target, timeout, tol_mm, settle=3):
        """等末端进入目标容差并稳定 settle 次。返回 (ok, err_mm, elapsed, final_pos)。"""
        t0 = time.time()
        hit = 0
        err_mm = None
        pos = None
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
            pos = self.ee_position()
            if pos is not None:
                err_mm = math.dist(pos, target) * 1000.0
                if err_mm <= tol_mm:
                    hit += 1
                    if hit >= settle:
                        return True, err_mm, time.time() - t0, pos
                else:
                    hit = 0
        return False, err_mm, time.time() - t0, pos


def in_bounds(xyz):
    bad = []
    for name, v in zip(("x", "y", "z"), xyz):
        lo, hi = BOUNDS[name]
        if not (lo <= v <= hi):
            bad.append("%s=%.3f 不在 [%.3f, %.3f]" % (name, v, lo, hi))
    return bad


def parse_quat(args):
    if not args:
        return DEFAULT_QUAT
    if len(args) != 4:
        raise ValueError("四元数要 4 个数：qx qy qz qw")
    q = tuple(float(a) for a in args)
    n = math.sqrt(sum(v * v for v in q))
    if n < 1e-6:
        raise ValueError("四元数范数接近 0（全零），非法")
    return tuple(v / n for v in q)


def cmd_list():
    print("命名路点（位置，米，世界系）：")
    for name, (x, y, z) in WAYPOINTS.items():
        print("  %-6s x=%.3f  y=%+.3f  z=%.3f" % (name, x, y, z))
    print("\n任务工作区：x[%.3f, %.3f]  y[%.3f, %.3f]  z[%.3f, %.3f]"
          % (BOUNDS["x"] + BOUNDS["y"] + BOUNDS["z"]))
    print("默认姿态四元数：", DEFAULT_QUAT)
    print("校验坐标系：%s -> %s" % (BASE_FRAME, EE_FRAME))
    print("  park   ：收纳姿态（6 轴，3 s，走 set_angle）")


def report(node, xyz, quat, timeout, tol_mm):
    """发目标 + 校验到位，返回退出码。"""
    node.send_pose(xyz, quat)
    print("→ 目标 x=%.3f y=%.3f z=%.3f  q=(%.3f, %.3f, %.3f, %.3f)"
          % (*xyz, *quat))

    if timeout <= 0:
        return EXIT_OK

    ok, err_mm, elapsed, pos = node.wait_until_reached(xyz, timeout, tol_mm)
    ang = node.joint_angles_deg()
    if ang:
        print("  关节角(度): " + "  ".join("j%d=%7.2f" % (i + 1, d) for i, d in enumerate(ang)))
    if ok:
        print("  ✅ 到位  误差 %.2f mm  用时 %.1f s" % (err_mm, elapsed))
        # 到位也打印实测位置：重复定位精度要的是"落在哪"，不是"差多少"。
        # 只增一行、不动既有字段，sim_test.py / link.py 仍只认退出码。
        if pos:
            print("     实际 x=%.4f y=%.4f z=%.4f" % pos)
        return EXIT_OK
    if err_mm is None:
        print("  ❌ 未拿到末端位姿（TF %s->%s 不可用），无法校验" % (BASE_FRAME, EE_FRAME))
    else:
        print("  ❌ 未到位  误差 %.2f mm（容忍 %.1f）用时 %.1f s"
              % (err_mm, tol_mm, elapsed))
        if pos:
            print("     实际 x=%.3f y=%.3f z=%.3f" % pos)
    return EXIT_FAIL


def handle(node, argv, force, timeout, tol_mm):
    """执行一条指令，返回退出码（None 表示继续交互）。"""
    if not argv:
        return None
    op = argv[0].lower()

    if op in ("quit", "exit", "q"):
        return "quit"

    if op == "list":
        cmd_list()
        return None

    if op == "where":
        # 需要同时拿到 TF 和 joint_states。新起的进程要重新建立 DDS 连接，
        # 固定 spin 1 秒经常不够 → 用「两者都到齐就退出，最多等 6 秒」。
        pose = None
        deadline = time.time() + 6.0
        while time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            pose = node.ee_pose()
            if pose is not None and node.gripper_pos is not None:
                break
        if pose is None:
            print("❌ 拿不到 %s->%s，TF 不可用（执行节点没起？）" % (BASE_FRAME, EE_FRAME))
            return EXIT_FAIL
        print("当前位置 x=%.4f y=%.4f z=%.4f" % pose[:3])
        print("            q=(%.3f, %.3f, %.3f, %.3f)" % pose[3:])
        if node.gripper_pos is not None:
            print("夹爪 joint7_left=%.4f m" % node.gripper_pos)
        ang = node.joint_angles_deg()
        if ang:
            print("  关节角(度): " + "  ".join("j%d=%7.2f" % (i + 1, d)
                                               for i, d in enumerate(ang)))
        return EXIT_OK

    if op in ("park", "storage"):
        # 收纳姿态：直接走 set_angle_topic（robo_driver 会补零位偏移），
        # 不经过 MoveIt —— 固定安全姿态，没必要再规划一次。
        park = [p - o for p, o in zip(params.PARK_POSE_DEG,
                                     params.ZERO_OFFSET_DEG)]
        node.send_arm_deg(park, 3000)
        print("→ 收纳姿态（6 轴，3 s；set_angle 直发）")
        time.sleep(3.6)
        return EXIT_OK

    if op in ("grip", "gripper"):
        if len(argv) < 2 or argv[1] not in GRIP_EXPECT:
            print("用法：grip open|close   （要半开用 grip_deg <角度>）")
            return EXIT_REJECT
        cmd = argv[1]
        # 目标开度来自 config（open_target_mm / close_target_mm），不是写死端点：
        # 端点就是机械极限，天天顶在上面舵机会发烫。
        mm = params.OPEN_TARGET_MM if cmd == "open" else params.CLOSE_TARGET_MM
        deg = params.deg_of_gap(mm)
        node.send_grip_deg(deg)
        target = params.servo_to_joint(deg)
        print("→ 夹爪 %s（%.1f°，相对基准；目标 joint7_left = %.4f m，两指约 %.1f mm）"
              % (cmd, deg, target, mm))

    elif op in ("grip_deg", "gripdeg"):
        if len(argv) < 2:
            print("用法：grip_deg <舵机角度>   可用 %.1f ~ %.1f°"
                  % (GRIP_DEG_MIN, GRIP_DEG_MAX))
            return EXIT_REJECT
        try:
            deg = float(argv[1])
        except ValueError:
            print("不是数值：%s" % argv[1])
            return EXIT_REJECT
        if not (GRIP_DEG_MIN <= deg <= GRIP_DEG_MAX):
            print("拒绝：%.1f° 超出可用范围 [%.1f, %.1f]"
                  % (deg, GRIP_DEG_MIN, GRIP_DEG_MAX))
            print("  这里是**相对起栈基准**的偏移角：0 = 合拢位、%.0f = 全开（机械极限）。"
                  % GRIP_DEG_MIN)
            print("  超限会让 MoveIt 把整机状态判为非法，之后所有规划都会失败")
            return EXIT_REJECT
        node.send_grip_deg(deg)
        target = params.servo_to_joint(deg)
        gap = params.gap_mm_from_servo(deg)
        print("→ 夹爪 %.1f°（目标 joint7_left = %.4f m，两指间距约 %.0f mm）"
              % (deg, target, gap))

    else:
        target = None

    if target is not None:
        # 夹爪命令（grip / grip_deg）共用这段等待逻辑
        if timeout <= 0:
            return EXIT_OK
        ok, err, elapsed = node.wait_for_gripper(target, timeout, tol_mm)
        if ok:
            print("  ✅ 到位  误差 %.2f mm  用时 %.1f s" % (err, elapsed))
            return EXIT_OK
        if err is None:
            print("  ❌ 没收到 joint7_left（仿真里需要 sim_gripper_bridge 在跑）")
        else:
            print("  ❌ 未到位  误差 %.2f mm（容忍 %.1f）" % (err, tol_mm))
        return EXIT_FAIL

    if op in WAYPOINTS:
        xyz, quat = WAYPOINTS[op], DEFAULT_QUAT
    elif op == "pose":
        if len(argv) < 4:
            print("用法：pose x y z [qx qy qz qw]")
            return EXIT_REJECT
        try:
            xyz = tuple(float(a) for a in argv[1:4])
            quat = parse_quat(argv[4:])
        except ValueError as e:
            print("拒绝：%s" % e)
            return EXIT_REJECT
    else:
        print("未知指令：%s（list 看可用指令）" % op)
        return EXIT_REJECT

    bad = in_bounds(xyz)
    if bad and not force:
        print("拒绝：目标超出任务工作区")
        for b in bad:
            print("  " + b)
        print("（确实要发就加 --force）")
        return EXIT_REJECT

    return report(node, xyz, quat, timeout, tol_mm)


def main():
    ap = argparse.ArgumentParser(description="终端指令控制 Cello 机械臂（带到位校验）")
    ap.add_argument("command", nargs="*", help="指令（不给则进交互模式）")
    ap.add_argument("--wait", type=float, default=0.0,
                    help="等待到达的最长秒数；给了就用 TF 校验并返回退出码")
    ap.add_argument("--tol", type=float, default=5.0, help="到位容差（毫米），默认 5")
    ap.add_argument("--force", action="store_true", help="跳过任务工作区检查")
    ap.add_argument("--pipe", action="store_true",
                    help="常驻管道模式：只初始化一次 ROS 节点，从 stdin 逐行接收指令并输出 @@DONE <rc>")
    ap.add_argument("--timeout", type=float, default=2.0,
                    help="等待订阅者连接的秒数。原来是 5 秒，但 task 每步新建一次 CLI，"
                         "11 步光等发现就烧掉 55 秒。2 秒够用；若出现丢命令再加回去")
    args = ap.parse_args()

    rclpy.init()
    node = RoArmCli()
    try:
        if not node.wait_for_subscribers(args.timeout):
            print("⚠ 没有发现订阅者：arm_moveit_write 没在跑？")
            print("  先起：bash scripts/sim_up.sh")
            return EXIT_FAIL

        if args.pipe:
            # 常驻管道模式：供 pick_vision.py 复用，彻底消除每步重复 source/rclpy/DDS 冷启动
            print("@@READY", flush=True)
            while True:
                raw = sys.stdin.readline()
                if not raw:
                    break
                line = raw.strip()
                if not line:
                    continue
                if line in ("quit", "exit"):
                    print("@@DONE 0", flush=True)
                    break
                toks = shlex.split(line)
                l_wait, l_tol, l_force = 0.0, 5.0, False
                cmd_toks = []
                i = 0
                while i < len(toks):
                    t = toks[i]
                    if t == "--wait" and i + 1 < len(toks):
                        l_wait = float(toks[i + 1]); i += 2
                    elif t == "--tol" and i + 1 < len(toks):
                        l_tol = float(toks[i + 1]); i += 2
                    elif t == "--timeout" and i + 1 < len(toks):
                        i += 2  # 节点已就绪，忽略单条 timeout
                    elif t == "--force":
                        l_force = True; i += 1
                    else:
                        cmd_toks.append(t); i += 1
                try:
                    rc = handle(node, cmd_toks, l_force, l_wait, l_tol)
                    rc_int = EXIT_OK if rc is None or rc == "quit" else int(rc)
                except Exception as exc:  # noqa: BLE001
                    print("❌ 执行异常：%s" % exc)
                    rc_int = EXIT_FAIL
                print("@@DONE %d" % rc_int, flush=True)
            return EXIT_OK

        if args.command:
            rc = handle(node, args.command, args.force, args.wait, args.tol)
            return EXIT_OK if rc is None else rc

        print("交互模式。list / home / start / right / up / pose x y z / grip open|close / quit")
        print("（交互模式下不做到位校验；要校验请用单条命令加 --wait）")
        while True:
            try:
                line = input("roarm> ").strip()
            except (EOFError, KeyboardInterrupt):
                print()
                break
            if not line:
                continue
            r = handle(node, shlex.split(line), args.force, 0.0, args.tol)
            if r == "quit":
                break
        return EXIT_OK
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
