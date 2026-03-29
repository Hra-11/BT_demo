import os
import signal
import sys
import time

import cv2
import mujoco
import mujoco.viewer
import numpy as np
import pygame

# ================= 配置区域 =================
XML_PATH = "models/mjcf/scene_costume_R2.xml"
WHEEL_RADIUS = 0.03

# 速度配置
NORMAL_SPEED = 80.0
TURBO_SPEED = 200.0
ROTATION_SPEED = 5.0
RAIL_MIN = 0.00
RAIL_MAX = 0.25

# 新增：升降平滑度配置
RAIL_LIFT_SPEED = 0.5  # 升降速度 (m/s)
RAIL_LOWER_SPEED = 0.5  # 下降速度 (m/s)
RAIL_SMOOTH_FACTOR = 0.3  # 平滑因子 (0-1，越大越平滑)

OFFSETS = {
    "front_left": -np.pi / 4,
    "front_right": +np.pi / 4,
    "rear_left": -3 * np.pi / 4,
    "rear_right": +3 * np.pi / 4,
}

WHEEL_MAP_CONFIG = {
    "front_left": "RR",
    "front_right": "LR",
    "rear_left": "RF",
    "rear_right": "LF",
}

WHEEL_GEOMETRY = {
    "front_left": (-1.0, 1.0),
    "front_right": (1.0, 1.0),
    "rear_left": (-1.0, -1.0),
    "rear_right": (1.0, -1.0),
}

# 摄像头名称
CAMERA_NAME = "rgb_camera"


# ================= 滤波器类 (DLPF) =================
class ImuProcessor:
    def __init__(self, sample_rate=500.0, cutoff_freq=10.0):
        dt = 1.0 / sample_rate
        rc = 1.0 / (2 * np.pi * cutoff_freq)
        self.alpha = dt / (dt + rc)

        self.last_acc = None
        self.last_gyro = None

        # 模拟零偏 (Bias)
        self.acc_bias = np.array([0.02, -0.02, 0.05])
        self.gyro_bias = np.array([0.001, 0.001, -0.001])

    def process(self, raw_acc, raw_gyro):
        # 1. 加 Bias
        curr_acc = raw_acc + self.acc_bias
        curr_gyro = raw_gyro + self.gyro_bias

        # 2. 初始化
        if self.last_acc is None:
            self.last_acc = curr_acc
            self.last_gyro = curr_gyro
            return curr_acc, curr_gyro

        # 3. 滤波
        filt_acc = self.alpha * curr_acc + (1.0 - self.alpha) * self.last_acc
        filt_gyro = self.alpha * curr_gyro + (1.0 - self.alpha) * self.last_gyro

        # 更新
        self.last_acc = filt_acc
        self.last_gyro = filt_gyro

        return filt_acc, filt_gyro


# ================= 控制器类 (已修改) =================
class ChassisController:
    def __init__(self, model, data):
        self.model = model
        self.data = data
        self.init_joystick()

        self.vx, self.vy, self.w = 0.0, 0.0, 0.0

        # 修改：不再使用按钮状态记忆，改为持续检测
        self._btn_prev = {
            "Back": False,  # 新增：Back按钮
            "Start": False,
        }

        # 修改：使用当前值代替目标值
        self.rail_current = {
            "front_left": 0.0,
            "front_right": 0.0,
            "rear_left": 0.0,
            "rear_right": 0.0,
        }

        self.current_max_speed = NORMAL_SPEED
        self.last_update_time = time.time()

        # 新增：重置相关变量
        self.reset_requested = False
        self.initial_qpos = None
        self.initial_qvel = None

        self.actuators = {}
        self.wheels = {}

        for name in ["LF", "RF", "LR", "RR"]:
            s_n, d_n, r_n = f"{name}_steer", f"{name}_drive", f"{name}_rail"
            s_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, s_n)
            d_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, d_n)
            r_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, r_n)

            j_id = mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_JOINT, f"{name}_yaw_joint"
            )
            if j_id == -1:
                j_id = mujoco.mj_name2id(
                    model, mujoco.mjtObj.mjOBJ_JOINT, f"{name}_steer_joint"
                )

            q_adr = model.jnt_qposadr[j_id] if j_id != -1 else None
            self.actuators[f"{name}_data"] = {
                "s": s_id,
                "d": d_id,
                "r": r_id,
                "q": q_adr,
            }

        for logic, prefix in WHEEL_MAP_CONFIG.items():
            d = self.actuators[f"{prefix}_data"]
            self.wheels[logic] = {
                "steer": d["s"],
                "drive": d["d"],
                "rail": d["r"],
                "q": d["q"],
                "pos": WHEEL_GEOMETRY[logic],
            }

    def save_initial_state(self, qpos, qvel):
        """保存初始状态"""
        self.initial_qpos = qpos.copy()
        self.initial_qvel = qvel.copy()

    def request_reset(self):
        """请求重置机器人"""
        self.reset_requested = True
        print("[系统] 重置请求已发送...")

    def reset_robot(self, data):
        """重置机器人到初始状态"""
        if self.initial_qpos is not None and self.initial_qvel is not None:
            # 重置位置和速度
            data.qpos[:] = self.initial_qpos
            data.qvel[:] = self.initial_qvel

            # 重置控制状态
            for i in range(len(data.ctrl)):
                data.ctrl[i] = 0.0

            # 重置升降状态
            for name in self.rail_current.keys():
                self.rail_current[name] = 0.125

            # 重置运动状态
            self.vx, self.vy, self.w = 0.0, 0.0, 0.0
            self.current_max_speed = NORMAL_SPEED

            print("[系统] 机器人已重置到初始位置和姿态")

        # 重置请求标志
        self.reset_requested = False

    def init_joystick(self):
        pygame.init()
        pygame.joystick.init()
        self.joystick = None
        if pygame.joystick.get_count() > 0:
            self.joystick = pygame.joystick.Joystick(0)
            self.joystick.init()
            print(f"✅ 手柄已连接: {self.joystick.get_name()}")

            # 打印手柄信息（调试用）
            print(f"  按钮数量: {self.joystick.get_numbuttons()}")
            print(f"  轴数量: {self.joystick.get_numaxes()}")
            print(f"  Hat数量: {self.joystick.get_numhats()}")
            print("  手柄控制说明:")
            print("  - 左摇杆: 前后左右移动")
            print("  - 右摇杆: 旋转")
            print("  - RB(右食指): 前轮上升")
            print("  - LB(左食指): 后轮上升")
            print("  - RT(右中指): 前轮下降")
            print("  - LT(左中指): 后轮下降")
            print("  - B按钮: 涡轮加速")
            print("  - Back按钮: 重置机器人")
            print("  - Start按钮: 退出程序")
        else:
            print("❌ 未检测到手柄，请检查连接")

    def process_input(self):
        events = pygame.event.get()
        self.vx, self.vy, self.w = 0.0, 0.0, 0.0

        for ev in events:
            if ev.type == pygame.KEYDOWN:
                if ev.key == pygame.K_r:  # 键盘R键重置
                    self.request_reset()

        if self.joystick:
            # 获取摇杆输入
            val_lx = self.joystick.get_axis(0)
            val_ly = self.joystick.get_axis(1)
            val_rx = self.joystick.get_axis(3)

            if abs(val_lx) < 0.1:
                val_lx = 0
            if abs(val_ly) < 0.1:
                val_ly = 0
            if abs(val_rx) < 0.1:
                val_rx = 0

            self.vx = val_lx
            self.vy = -val_ly
            self.w = -val_rx

            # 检测B按钮（通常是按钮1）用于涡轮加速
            if self.joystick.get_button(1):  # B按钮
                self.current_max_speed = TURBO_SPEED
            else:
                self.current_max_speed = NORMAL_SPEED

            # 获取当前时间，用于计算dt
            current_time = time.time()
            dt = current_time - self.last_update_time
            dt = min(dt, 0.1)  # 限制dt

            # 手柄按钮映射（Xbox/PS4手柄）：
            # 按钮0: A
            # 按钮1: B（涡轮加速）
            # 按钮2: X
            # 按钮3: Y
            # 按钮4: LB（左食指）- 后轮上升
            # 按钮5: RB（右食指）- 前轮上升
            # 按钮6: Back
            # 按钮7: Start
            # 按钮8: 左摇杆按下
            # 按钮9: 右摇杆按下

            # 获取扳机键（LT和RT）的值（轴2和5）
            # 注意：有些手柄的扳机键初始值可能是-1，按下时变为1
            # 有些手柄是0到1，我们需要处理这两种情况
            lt_value = self.joystick.get_axis(2)  # LT (左中指)
            rt_value = self.joystick.get_axis(5)  # RT (右中指)

            # 标准化扳机键值到0-1范围
            def normalize_trigger(value):
                # 如果手柄扳机键范围是-1到1
                if value < 0:
                    return (value + 1.0) / 2.0
                # 如果手柄扳机键范围是0到1
                else:
                    return value

            lt_normalized = normalize_trigger(lt_value)
            rt_normalized = normalize_trigger(rt_value)

            # 检测扳机键是否按下（阈值0.3）
            lt_pressed = lt_normalized > 0.3
            rt_pressed = rt_normalized > 0.3

            # 获取扳机键的力度（用于控制升降速度）
            lt_intensity = lt_normalized if lt_pressed else 0.0
            rt_intensity = rt_normalized if rt_pressed else 0.0

            # 控制前轮升降
            rb_pressed = self.joystick.get_button(5)  # RB (右食指) - 前轮上升

            # 计算前轮目标变化量
            front_speed = 0.0
            if rb_pressed:  # RB按下，前轮上升
                front_speed = RAIL_LIFT_SPEED * dt
            elif rt_pressed:  # RT按下，前轮下降
                front_speed = -RAIL_LOWER_SPEED * dt * rt_intensity

            # 应用前轮变化
            if front_speed != 0:
                self.rail_current["front_left"] += front_speed
                self.rail_current["front_right"] += front_speed
                # 钳制到合法范围
                self.rail_current["front_left"] = np.clip(
                    self.rail_current["front_left"], RAIL_MIN, RAIL_MAX
                )
                self.rail_current["front_right"] = np.clip(
                    self.rail_current["front_right"], RAIL_MIN, RAIL_MAX
                )

            # 控制后轮升降
            lb_pressed = self.joystick.get_button(4)  # LB (左食指) - 后轮上升

            # 计算后轮目标变化量
            rear_speed = 0.0
            if lb_pressed:  # LB按下，后轮上升
                rear_speed = RAIL_LIFT_SPEED * dt
            elif lt_pressed:  # LT按下，后轮下降
                rear_speed = -RAIL_LOWER_SPEED * dt * lt_intensity

            # 应用后轮变化
            if rear_speed != 0:
                self.rail_current["rear_left"] += rear_speed
                self.rail_current["rear_right"] += rear_speed
                # 钳制到合法范围
                self.rail_current["rear_left"] = np.clip(
                    self.rail_current["rear_left"], RAIL_MIN, RAIL_MAX
                )
                self.rail_current["rear_right"] = np.clip(
                    self.rail_current["rear_right"], RAIL_MIN, RAIL_MAX
                )

            # 检测Back按钮（通常是索引6）用于重置
            back_now = bool(self.joystick.get_button(6))
            if back_now and not self._btn_prev["Back"]:
                self.request_reset()
            self._btn_prev["Back"] = back_now

            # 检测Start按钮（通常是索引7）用于退出
            start_now = bool(self.joystick.get_button(7))
            if start_now and not self._btn_prev["Start"]:
                print("\n检测到 Start 键，准备退出...")
            self._btn_prev["Start"] = start_now

            # 更新最后更新时间
            self.last_update_time = current_time

    def update_rail_positions(self):
        """平滑更新rail位置到目标位置（现在由process_input直接控制）"""
        # 由于现在process_input直接控制rail_current，这里可以保留为空
        # 或者可以添加额外的平滑处理
        pass

    def optimize_module(self, current_angle, target_angle, target_speed):
        error = target_angle - current_angle
        error = np.arctan2(np.sin(error), np.cos(error))

        if abs(error) > (np.pi / 2):
            target_angle += np.pi
            target_speed = -target_speed
            error = target_angle - current_angle
            error = np.arctan2(np.sin(error), np.cos(error))

        scale_factor = np.cos(error)
        if scale_factor < 0.1:
            scale_factor = 0.0

        return np.arctan2(
            np.sin(target_angle), np.cos(target_angle)
        ), target_speed * scale_factor

    def update(self):
        self.process_input()

        # 更新rail位置（现在由process_input直接控制）
        # self.update_rail_positions()

        for name, wheel in self.wheels.items():
            if wheel["rail"] != -1:
                # 直接应用当前rail位置
                self.data.ctrl[wheel["rail"]] = self.rail_current[name]

            rx, ry = wheel["pos"]
            wheel_vx = self.vx - (self.w * ROTATION_SPEED) * ry
            wheel_vy = self.vy + (self.w * ROTATION_SPEED) * rx

            raw_target_speed = np.sqrt(wheel_vx**2 + wheel_vy**2)

            if raw_target_speed < 0.05:
                self.data.ctrl[wheel["drive"]] = 0.0
                continue

            raw_target_angle = np.arctan2(wheel_vy, wheel_vx) + OFFSETS[name]

            current_angle = 0.0
            if wheel["q"] is not None:
                raw_q = self.data.qpos[wheel["q"]]
                current_angle = np.arctan2(np.sin(raw_q), np.cos(raw_q))

            opt_angle, opt_speed_factor = self.optimize_module(
                current_angle, raw_target_angle, raw_target_speed
            )

            self.data.ctrl[wheel["steer"]] = opt_angle
            self.data.ctrl[wheel["drive"]] = opt_speed_factor * self.current_max_speed


# ================= 详细诊断函数 (保留但不再每次调用) =================
def detailed_step_diagnosis(model, data, controller, step_count, squeeze_records):
    """每一步的详细诊断"""
    if step_count <= 0:
        return

    print(f"\n{'=' * 70}")
    print(f"第 {step_count} 步 详细诊断")
    print(f"{'=' * 70}")

    # 1. 底盘状态
    print("1. 底盘状态:")
    print(
        f"   位置: X={data.qpos[0]:.4f}, Y={data.qpos[1]:.4f}, Z={data.qpos[2]:.4f} m"
    )
    print(
        f"   速度: X={data.qvel[0]:.4f}, Y={data.qvel[1]:.4f}, Z={data.qvel[2]:.4f} m/s"
    )
    print(
        f"   姿态: roll={data.qpos[3]:.4f}, pitch={data.qpos[4]:.4f}, yaw={data.qpos[5]:.4f} rad"
    )
    print(
        f"   角速度: X={data.qvel[3]:.4f}, Y={data.qvel[4]:.4f}, Z={data.qvel[5]:.4f} rad/s"
    )

    # 2. Rail关节状态
    print("\n2. Rail关节状态:")
    rail_joints = ["LF_rail_joint", "RF_rail_joint", "LR_rail_joint", "RR_rail_joint"]
    rail_positions = []
    for joint_name in rail_joints:
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
        if joint_id != -1:
            qpos_adr = model.jnt_qposadr[joint_id]
            position = data.qpos[qpos_adr]
            velocity = data.qvel[qpos_adr]
            rail_positions.append(position)
            print(f"   {joint_name}: 位置={position:.6f}m, 速度={velocity:.6f}m/s")
import os
import signal
import sys
import time

import cv2
import mujoco
import mujoco.viewer
import numpy as np
import pygame

# ================= 配置区域 =================
XML_PATH = "models/mjcf/scene_costume_R2.xml"
WHEEL_RADIUS = 0.03

# 速度配置
NORMAL_SPEED = 80.0
TURBO_SPEED = 200.0
ROTATION_SPEED = 5.0
RAIL_MIN = 0.00
RAIL_MAX = 0.25

# 新增：升降平滑度配置
RAIL_LIFT_SPEED = 0.5  # 升降速度 (m/s)
RAIL_LOWER_SPEED = 0.5  # 下降速度 (m/s)
RAIL_SMOOTH_FACTOR = 0.3  # 平滑因子 (0-1，越大越平滑)

OFFSETS = {
    "front_left": -np.pi / 4,
    "front_right": +np.pi / 4,
    "rear_left": -3 * np.pi / 4,
    "rear_right": +3 * np.pi / 4,
}

WHEEL_MAP_CONFIG = {
    "front_left": "RR",
    "front_right": "LR",
    "rear_left": "RF",
    "rear_right": "LF",
}

WHEEL_GEOMETRY = {
    "front_left": (-1.0, 1.0),
    "front_right": (1.0, 1.0),
    "rear_left": (-1.0, -1.0),
    "rear_right": (1.0, -1.0),
}

# 摄像头名称
CAMERA_NAME = "rgb_camera"


# ================= 滤波器类 (DLPF) =================
class ImuProcessor:
    def __init__(self, sample_rate=500.0, cutoff_freq=10.0):
        dt = 1.0 / sample_rate
        rc = 1.0 / (2 * np.pi * cutoff_freq)
        self.alpha = dt / (dt + rc)

        self.last_acc = None
        self.last_gyro = None

        # 模拟零偏 (Bias)
        self.acc_bias = np.array([0.02, -0.02, 0.05])
        self.gyro_bias = np.array([0.001, 0.001, -0.001])

    def process(self, raw_acc, raw_gyro):
        # 1. 加 Bias
        curr_acc = raw_acc + self.acc_bias
        curr_gyro = raw_gyro + self.gyro_bias

        # 2. 初始化
        if self.last_acc is None:
            self.last_acc = curr_acc
            self.last_gyro = curr_gyro
            return curr_acc, curr_gyro

        # 3. 滤波
        filt_acc = self.alpha * curr_acc + (1.0 - self.alpha) * self.last_acc
        filt_gyro = self.alpha * curr_gyro + (1.0 - self.alpha) * self.last_gyro

        # 更新
        self.last_acc = filt_acc
        self.last_gyro = filt_gyro

        return filt_acc, filt_gyro


# ================= 控制器类 (已修改) =================
class ChassisController:
    def __init__(self, model, data):
        self.model = model
        self.data = data
        self.init_joystick()

        self.vx, self.vy, self.w = 0.0, 0.0, 0.0

        # 修改：不再使用按钮状态记忆，改为持续检测
        self._btn_prev = {
            "Back": False,  # 新增：Back按钮
            "Start": False,
        }

        # 修改：使用当前值代替目标值
        self.rail_current = {
            "front_left": 0.0,
            "front_right": 0.0,
            "rear_left": 0.0,
            "rear_right": 0.0,
        }

        self.current_max_speed = NORMAL_SPEED
        self.last_update_time = time.time()

        # 新增：重置相关变量
        self.reset_requested = False
        self.initial_qpos = None
        self.initial_qvel = None

        self.actuators = {}
        self.wheels = {}

        for name in ["LF", "RF", "LR", "RR"]:
            s_n, d_n, r_n = f"{name}_steer", f"{name}_drive", f"{name}_rail"
            s_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, s_n)
            d_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, d_n)
            r_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, r_n)

            j_id = mujoco.mj_name2id(
                model, mujoco.mjtObj.mjOBJ_JOINT, f"{name}_yaw_joint"
            )
            if j_id == -1:
                j_id = mujoco.mj_name2id(
                    model, mujoco.mjtObj.mjOBJ_JOINT, f"{name}_steer_joint"
                )

            q_adr = model.jnt_qposadr[j_id] if j_id != -1 else None
            self.actuators[f"{name}_data"] = {
                "s": s_id,
                "d": d_id,
                "r": r_id,
                "q": q_adr,
            }

        for logic, prefix in WHEEL_MAP_CONFIG.items():
            d = self.actuators[f"{prefix}_data"]
            self.wheels[logic] = {
                "steer": d["s"],
                "drive": d["d"],
                "rail": d["r"],
                "q": d["q"],
                "pos": WHEEL_GEOMETRY[logic],
            }

    def save_initial_state(self, qpos, qvel):
        """保存初始状态"""
        self.initial_qpos = qpos.copy()
        self.initial_qvel = qvel.copy()

    def request_reset(self):
        """请求重置机器人"""
        self.reset_requested = True
        print("[系统] 重置请求已发送...")

    def reset_robot(self, data):
        """重置机器人到初始状态"""
        if self.initial_qpos is not None and self.initial_qvel is not None:
            # 重置位置和速度
            data.qpos[:] = self.initial_qpos
            data.qvel[:] = self.initial_qvel

            # 重置控制状态
            for i in range(len(data.ctrl)):
                data.ctrl[i] = 0.0

            # 重置升降状态
            for name in self.rail_current.keys():
                self.rail_current[name] = 0.125

            # 重置运动状态
            self.vx, self.vy, self.w = 0.0, 0.0, 0.0
            self.current_max_speed = NORMAL_SPEED

            print("[系统] 机器人已重置到初始位置和姿态")

        # 重置请求标志
        self.reset_requested = False

    def init_joystick(self):
        pygame.init()
        pygame.joystick.init()
        self.joystick = None
        if pygame.joystick.get_count() > 0:
            self.joystick = pygame.joystick.Joystick(0)
            self.joystick.init()
            print(f"✅ 手柄已连接: {self.joystick.get_name()}")

            # 打印手柄信息（调试用）
            print(f"  按钮数量: {self.joystick.get_numbuttons()}")
            print(f"  轴数量: {self.joystick.get_numaxes()}")
            print(f"  Hat数量: {self.joystick.get_numhats()}")
            print("  手柄控制说明:")
            print("  - 左摇杆: 前后左右移动")
            print("  - 右摇杆: 旋转")
            print("  - RB(右食指): 前轮上升")
            print("  - LB(左食指): 后轮上升")
            print("  - RT(右中指): 前轮下降")
            print("  - LT(左中指): 后轮下降")
            print("  - B按钮: 涡轮加速")
            print("  - Back按钮: 重置机器人")
            print("  - Start按钮: 退出程序")
        else:
            print("❌ 未检测到手柄，请检查连接")

    def process_input(self):
        events = pygame.event.get()
        self.vx, self.vy, self.w = 0.0, 0.0, 0.0

        for ev in events:
            if ev.type == pygame.KEYDOWN:
                if ev.key == pygame.K_r:  # 键盘R键重置
                    self.request_reset()

        if self.joystick:
            # 获取摇杆输入
            val_lx = self.joystick.get_axis(0)
            val_ly = self.joystick.get_axis(1)
            val_rx = self.joystick.get_axis(3)

            if abs(val_lx) < 0.1:
                val_lx = 0
            if abs(val_ly) < 0.1:
                val_ly = 0
            if abs(val_rx) < 0.1:
                val_rx = 0

            self.vx = val_lx
            self.vy = -val_ly
            self.w = -val_rx

            # 检测B按钮（通常是按钮1）用于涡轮加速
            if self.joystick.get_button(1):  # B按钮
                self.current_max_speed = TURBO_SPEED
            else:
                self.current_max_speed = NORMAL_SPEED

            # 获取当前时间，用于计算dt
            current_time = time.time()
            dt = current_time - self.last_update_time
            dt = min(dt, 0.1)  # 限制dt

            # 手柄按钮映射（Xbox/PS4手柄）：
            # 按钮0: A
            # 按钮1: B（涡轮加速）
            # 按钮2: X
            # 按钮3: Y
            # 按钮4: LB（左食指）- 后轮上升
            # 按钮5: RB（右食指）- 前轮上升
            # 按钮6: Back
            # 按钮7: Start
            # 按钮8: 左摇杆按下
            # 按钮9: 右摇杆按下

            # 获取扳机键（LT和RT）的值（轴2和5）
            # 注意：有些手柄的扳机键初始值可能是-1，按下时变为1
            # 有些手柄是0到1，我们需要处理这两种情况
            lt_value = self.joystick.get_axis(2)  # LT (左中指)
            rt_value = self.joystick.get_axis(5)  # RT (右中指)

            # 标准化扳机键值到0-1范围
            def normalize_trigger(value):
                # 如果手柄扳机键范围是-1到1
                if value < 0:
                    return (value + 1.0) / 2.0
                # 如果手柄扳机键范围是0到1
                else:
                    return value

            lt_normalized = normalize_trigger(lt_value)
            rt_normalized = normalize_trigger(rt_value)

            # 检测扳机键是否按下（阈值0.3）
            lt_pressed = lt_normalized > 0.3
            rt_pressed = rt_normalized > 0.3

            # 获取扳机键的力度（用于控制升降速度）
            lt_intensity = lt_normalized if lt_pressed else 0.0
            rt_intensity = rt_normalized if rt_pressed else 0.0

            # 控制前轮升降
            rb_pressed = self.joystick.get_button(5)  # RB (右食指) - 前轮上升

            # 计算前轮目标变化量
            front_speed = 0.0
            if rb_pressed:  # RB按下，前轮上升
                front_speed = RAIL_LIFT_SPEED * dt
            elif rt_pressed:  # RT按下，前轮下降
                front_speed = -RAIL_LOWER_SPEED * dt * rt_intensity

            # 应用前轮变化
            if front_speed != 0:
                self.rail_current["front_left"] += front_speed
                self.rail_current["front_right"] += front_speed
                # 钳制到合法范围
                self.rail_current["front_left"] = np.clip(
                    self.rail_current["front_left"], RAIL_MIN, RAIL_MAX
                )
                self.rail_current["front_right"] = np.clip(
                    self.rail_current["front_right"], RAIL_MIN, RAIL_MAX
                )

            # 控制后轮升降
            lb_pressed = self.joystick.get_button(4)  # LB (左食指) - 后轮上升

            # 计算后轮目标变化量
            rear_speed = 0.0
            if lb_pressed:  # LB按下，后轮上升
                rear_speed = RAIL_LIFT_SPEED * dt
            elif lt_pressed:  # LT按下，后轮下降
                rear_speed = -RAIL_LOWER_SPEED * dt * lt_intensity

            # 应用后轮变化
            if rear_speed != 0:
                self.rail_current["rear_left"] += rear_speed
                self.rail_current["rear_right"] += rear_speed
                # 钳制到合法范围
                self.rail_current["rear_left"] = np.clip(
                    self.rail_current["rear_left"], RAIL_MIN, RAIL_MAX
                )
                self.rail_current["rear_right"] = np.clip(
                    self.rail_current["rear_right"], RAIL_MIN, RAIL_MAX
                )

            # 检测Back按钮（通常是索引6）用于重置
            back_now = bool(self.joystick.get_button(6))
            if back_now and not self._btn_prev["Back"]:
                self.request_reset()
            self._btn_prev["Back"] = back_now

            # 检测Start按钮（通常是索引7）用于退出
            start_now = bool(self.joystick.get_button(7))
            if start_now and not self._btn_prev["Start"]:
                print("\n检测到 Start 键，准备退出...")
            self._btn_prev["Start"] = start_now

            # 更新最后更新时间
            self.last_update_time = current_time

    def update_rail_positions(self):
        """平滑更新rail位置到目标位置（现在由process_input直接控制）"""
        # 由于现在process_input直接控制rail_current，这里可以保留为空
        # 或者可以添加额外的平滑处理
        pass

    def optimize_module(self, current_angle, target_angle, target_speed):
        error = target_angle - current_angle
        error = np.arctan2(np.sin(error), np.cos(error))

        if abs(error) > (np.pi / 2):
            target_angle += np.pi
            target_speed = -target_speed
            error = target_angle - current_angle
            error = np.arctan2(np.sin(error), np.cos(error))

        scale_factor = np.cos(error)
        if scale_factor < 0.1:
            scale_factor = 0.0

        return np.arctan2(
            np.sin(target_angle), np.cos(target_angle)
        ), target_speed * scale_factor

    def update(self):
        self.process_input()

        # 更新rail位置（现在由process_input直接控制）
        # self.update_rail_positions()

        for name, wheel in self.wheels.items():
            if wheel["rail"] != -1:
                # 直接应用当前rail位置
                self.data.ctrl[wheel["rail"]] = self.rail_current[name]

            rx, ry = wheel["pos"]
            wheel_vx = self.vx - (self.w * ROTATION_SPEED) * ry
            wheel_vy = self.vy + (self.w * ROTATION_SPEED) * rx

            raw_target_speed = np.sqrt(wheel_vx**2 + wheel_vy**2)

            if raw_target_speed < 0.05:
                self.data.ctrl[wheel["drive"]] = 0.0
                continue

            raw_target_angle = np.arctan2(wheel_vy, wheel_vx) + OFFSETS[name]

            current_angle = 0.0
            if wheel["q"] is not None:
                raw_q = self.data.qpos[wheel["q"]]
                current_angle = np.arctan2(np.sin(raw_q), np.cos(raw_q))

            opt_angle, opt_speed_factor = self.optimize_module(
                current_angle, raw_target_angle, raw_target_speed
            )

            self.data.ctrl[wheel["steer"]] = opt_angle
            self.data.ctrl[wheel["drive"]] = opt_speed_factor * self.current_max_speed


# ================= 详细诊断函数 (保留但不再每次调用) =================
def detailed_step_diagnosis(model, data, controller, step_count, squeeze_records):
    """每一步的详细诊断"""
    if step_count <= 0:
        return

    print(f"\n{'=' * 70}")
    print(f"第 {step_count} 步 详细诊断")
    print(f"{'=' * 70}")

    # 1. 底盘状态
    print("1. 底盘状态:")
    print(
        f"   位置: X={data.qpos[0]:.4f}, Y={data.qpos[1]:.4f}, Z={data.qpos[2]:.4f} m"
    )
    print(
        f"   速度: X={data.qvel[0]:.4f}, Y={data.qvel[1]:.4f}, Z={data.qvel[2]:.4f} m/s"
    )
    print(
        f"   姿态: roll={data.qpos[3]:.4f}, pitch={data.qpos[4]:.4f}, yaw={data.qpos[5]:.4f} rad"
    )
    print(
        f"   角速度: X={data.qvel[3]:.4f}, Y={data.qvel[4]:.4f}, Z={data.qvel[5]:.4f} rad/s"
    )

    # 2. Rail关节状态
    print("\n2. Rail关节状态:")
    rail_joints = ["LF_rail_joint", "RF_rail_joint", "LR_rail_joint", "RR_rail_joint"]
    rail_positions = []
    for joint_name in rail_joints:
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
        if joint_id != -1:
            qpos_adr = model.jnt_qposadr[joint_id]
            position = data.qpos[qpos_adr]
            velocity = data.qvel[qpos_adr]
            rail_positions.append(position)
            print(f"   {joint_name}: 位置={position:.6f}m, 速度={velocity:.6f}m/s")

    if rail_positions:
        avg_rail_pos = np.mean(rail_positions)
        min_rail_pos = np.min(rail_positions)
        max_rail_pos = np.max(rail_positions)
        print(
            f"   统计: 平均={avg_rail_pos:.6f}m, 最小={min_rail_pos:.6f}m, 最大={max_rail_pos:.6f}m"
        )

    # 3. 接触状态
    print(f"\n3. 接触状态 (总数: {data.ncon}):")

    # 按几何体统计接触
    contact_stats = {}
    max_penetration = 0
    total_penetration = 0

    for i in range(data.ncon):
        contact = data.contact[i]
        penetration = -contact.dist  # 负值表示穿透

        # 获取接触的几何体
        geom1_id = contact.geom1
        geom2_id = contact.geom2

        geom1_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom1_id)
        geom2_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom2_id)

        geom1_name = geom1_name or f"geom{geom1_id}"
        geom2_name = geom2_name or f"geom{geom2_id}"

        # 创建接触对键
        contact_pair = f"{geom1_name} ↔ {geom2_name}"

        if contact_pair not in contact_stats:
            contact_stats[contact_pair] = {
                "count": 0,
                "max_penetration": 0,
                "total_penetration": 0,
            }

        contact_stats[contact_pair]["count"] += 1
        contact_stats[contact_pair]["total_penetration"] += penetration
        if penetration > contact_stats[contact_pair]["max_penetration"]:
            contact_stats[contact_pair]["max_penetration"] = penetration

        if penetration > max_penetration:
            max_penetration = penetration
        total_penetration += penetration

    # 输出接触统计
    if contact_stats:
        print("   接触对统计:")
        for pair, stats in contact_stats.items():
            avg_pen = stats["total_penetration"] / stats["count"]
            print(f"     {pair}:")
            print(
                f"       数量: {stats['count']}, 平均穿透: {avg_pen:.6f}m, 最大穿透: {stats['max_penetration']:.6f}m"
            )

        print(
            f"   总体统计: 总穿透={total_penetration:.6f}m, 最大穿透={max_penetration:.6f}m"
        )

        # 挤压严重程度评估
        if max_penetration > 0.01:
            print("   ⚠️ 严重挤压警告: 最大穿透超过1cm!")
        elif max_penetration > 0.005:
            print("   ⚠️ 中度挤压警告: 最大穿透超过0.5cm")
        elif max_penetration > 0.001:
            print("   ⚠️ 轻微挤压检测")
        else:
            print("   无显著挤压")
    else:
        print("   无接触")

    # 4. 控制信号
    print("\n4. 控制信号:")
    actuator_names = [
        ("LF_rail", "前左升降"),
        ("RF_rail", "前右升降"),
        ("LR_rail", "后左升降"),
        ("RR_rail", "后右升降"),
        ("LF_steer", "前左转向"),
        ("RF_steer", "前右转向"),
        ("LR_steer", "后左转向"),
        ("RR_steer", "后右转向"),
        ("LF_drive", "前左驱动"),
        ("RF_drive", "前右驱动"),
        ("LR_drive", "后左驱动"),
        ("RR_drive", "后右驱动"),
    ]

    for i, (act_name, desc) in enumerate(actuator_names):
        if i < len(data.ctrl):
            act_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, act_name)
            if act_id != -1:
                print(f"   {desc}({act_name}): {data.ctrl[act_id]:.6f}")

    # 5. 控制器状态
    print("\n5. 控制器状态:")
    print(
        f"   前轮高度: 左={controller.rail_current['front_left']:.4f}m, 右={controller.rail_current['front_right']:.4f}m"
    )
    print(
        f"   后轮高度: 左={controller.rail_current['rear_left']:.4f}m, 右={controller.rail_current['rear_right']:.4f}m"
    )
    print(
        f"   运动指令: vx={controller.vx:.3f}, vy={controller.vy:.3f}, w={controller.w:.3f}"
    )
    print(f"   最大速度: {controller.current_max_speed}")

    # 记录挤压数据
    if step_count <= 10:
        squeeze_records[step_count] = {
            "step": step_count,
            "max_penetration": max_penetration,
            "total_contacts": data.ncon,
            "base_height": data.qpos[2],
            "base_velocity": data.qvel[2],
            "avg_rail_pos": avg_rail_pos if "avg_rail_pos" in locals() else 0,
        }

    # 如果是第10步，输出总结
    if step_count == 10:
        print_summary(squeeze_records)

    print(f"{'=' * 70}\n")


def print_summary(squeeze_records):
    """输出前10步总结"""
    print(f"\n{'=' * 70}")
    print("前10步挤压检测总结")
    print(f"{'=' * 70}")

    if not squeeze_records:
        print("无挤压记录")
        return

    # 找出最严重的挤压步骤
    worst_step = 0
    worst_penetration = 0

    for step, record in squeeze_records.items():
        if record["max_penetration"] > worst_penetration:
            worst_penetration = record["max_penetration"]
            worst_step = step

    print(f"最严重挤压发生在第 {worst_step} 步:")
    print(f"  最大穿透: {worst_penetration:.6f}m")
    print(f"  底盘高度: {squeeze_records[worst_step]['base_height']:.6f}m")
    print(f"  底盘速度: {squeeze_records[worst_step]['base_velocity']:.6f}m/s")
    if "avg_rail_pos" in squeeze_records[worst_step]:
        print(f"  Rail平均位置: {squeeze_records[worst_step]['avg_rail_pos']:.6f}m")

    # 输出前5个最严重的挤压步骤
    print("\n前5个最严重的挤压步骤:")
    sorted_records = sorted(
        squeeze_records.items(), key=lambda x: x[1]["max_penetration"], reverse=True
    )[:5]

    for step, record in sorted_records:
        if record["max_penetration"] > 0.001:
            print(
                f"  第 {step} 步: 最大穿透={record['max_penetration']:.6f}m, "
                f"接触数={record['total_contacts']}, "
                f"底盘高度={record['base_height']:.6f}m"
            )

    # 分析趋势
    if worst_penetration > 0.01:
        print("\n⚠️ 严重挤压检测: 建议检查以下问题:")
        print("  1. 初始位置设置是否正确")
        print("  2. 碰撞排除规则是否完整")
        print("  3. 几何体位置是否有重叠")
    elif worst_penetration > 0.001:
        print("\n⚠️ 轻微挤压检测: 可能需要调整")

    # 挤压趋势分析
    penetration_trend = []
    for step in range(1, 11):
        if step in squeeze_records:
            penetration_trend.append(squeeze_records[step]["max_penetration"])

    if len(penetration_trend) > 1:
        if penetration_trend[-1] < penetration_trend[0] * 0.5:
            print("挤压趋势: 正在减小")
        elif penetration_trend[-1] > penetration_trend[0] * 1.5:
            print("挤压趋势: 正在增大")
        else:
            print("挤压趋势: 基本稳定")

    print(f"{'=' * 70}")


# ================= 主程序 =================
def main():
    stop_requested = False
    viewer_ref = {"viewer": None}

    def _request_stop(_signum=None, _frame=None):
        nonlocal stop_requested
        stop_requested = True
        print("\n[Ctrl+C] 收到停止信号，正在退出...", flush=True)

        v = viewer_ref.get("viewer")
        if v is not None:
            try:
                v.close()
            except Exception:
                pass

        try:
            cv2.destroyAllWindows()
        except Exception:
            pass

        try:
            pygame.quit()
        except Exception:
            pass

        # 让退出尽可能确定（即使部分 GUI 调用正在阻塞）
        raise SystemExit(0)

    # 让 Ctrl+C/SIGTERM 更稳定地触发退出（部分 GUI 循环会让 KeyboardInterrupt 不及时）
    signal.signal(signal.SIGINT, _request_stop)
    signal.signal(signal.SIGTERM, _request_stop)

    # 尝试中断阻塞系统调用（sleep / I/O 等）
    try:
        signal.siginterrupt(signal.SIGINT, True)
        signal.siginterrupt(signal.SIGTERM, True)
    except Exception:
        pass

    model = mujoco.MjModel.from_xml_path(XML_PATH)
    data = mujoco.MjData(model)
    controller = ChassisController(model, data)

    # --- 摄像头设置 ---
    renderer = None
    cam_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, CAMERA_NAME)
    if cam_id != -1:
        renderer = mujoco.Renderer(model, height=480, width=640)
        print(f"[-] 摄像头 '{CAMERA_NAME}' 就绪")
    else:
        print(f"[提示] 未找到摄像头 '{CAMERA_NAME}'，仅显示主窗口")

    # 滤波器 (10Hz)
    imu_filter = ImuProcessor(sample_rate=500.0, cutoff_freq=10.0)

    # 获取传感器地址
    try:
        acc_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_acc")
        gyro_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_gyro")
        acc_adr = model.sensor_adr[acc_id]
        gyro_adr = model.sensor_adr[gyro_id]
    except:
        print("错误: XML 中找不到 imu_acc 或 imu_gyro")
        return

    # 数据记录
    history = {
        "time": [],
        "acc_x": [],
        "acc_y": [],
        "acc_z": [],
        "gyro_x": [],
        "gyro_y": [],
        "gyro_z": [],  # 记录三轴陀螺仪
        "truth_w_z": [],  # 记录真值 Z轴角速度
    }

    print("\n" + "=" * 70)
    print("=== 开始仿真：请使用手柄控制 ===")
    print("=" * 70)
    print("👉 左摇杆: 前后左右移动")
    print("👉 右摇杆: 旋转")
    print("👉 RB(右食指): 前轮上升")
    print("👉 LB(左食指): 后轮上升")
    print("👉 RT(右中指): 前轮下降")
    print("👉 LT(左中指): 后轮下降")
    print("👉 B按钮: 涡轮加速")
    print("👉 Back按钮: 重置机器人")
    print("👉 Start按钮: 退出程序")
    print("👉 键盘R键: 重置机器人")
    print("👉 键盘ESC键: 退出程序")

    try:
        with mujoco.viewer.launch_passive(model, data) as viewer:
            viewer_ref["viewer"] = viewer

            # 初始化机器人位置
            mujoco.mj_resetData(model, data)
            data.qpos[2] = 0.17  # 设置初始高度
            data.qpos[0] = 0.0  # 设置初始X位置
            data.qpos[1] = -0.1  # 设置初始Y位置
            mujoco.mj_forward(model, data)

            # 保存初始状态
            controller.save_initial_state(data.qpos, data.qvel)
            print("[系统] 初始状态已保存")

            # 设置时间冻结
            freeze_start_time = time.time()
            freeze_duration = 10.0  # 冻结10秒
            is_frozen = True
            print(f"[系统] 进入时间冻结状态，持续{freeze_duration}秒...")

            start_time = time.time()
            last_cam_time = 0.0
            step_count = 0
            last_status_time = time.time()
            last_freeze_check_time = time.time()

            # 初始化挤压记录
            squeeze_records = {}

            while viewer.is_running():
                if stop_requested:
                    print("收到停止信号，结束记录...")
                    break

                step_start = time.time()
                sim_time = step_start - start_time
                current_time = time.time()

                # 检查冻结状态
                if is_frozen and (current_time - last_freeze_check_time > 0.5):
                    elapsed = current_time - freeze_start_time
                    remaining = max(0, freeze_duration - elapsed)
                    print(f"[时间冻结] 剩余时间: {remaining:.1f}秒", end="\r")
                    last_freeze_check_time = current_time

                # 检查是否应该结束冻结
                if is_frozen:
                    elapsed = current_time - freeze_start_time
                    if elapsed >= freeze_duration:
                        is_frozen = False
                        print(
                            f"\n[系统] 时间冻结结束，开始正常仿真 (冻结了{elapsed:.1f}秒)"
                        )

                # 检查重置请求
                if controller.reset_requested:
                    print(f"[系统] 重置机器人 (第{step_count}步)...")
                    controller.reset_robot(data)
                    mujoco.mj_forward(model, data)
                    viewer.sync()
                    print("[系统] 重置完成")

                # 1. 控制更新
                controller.update()

                # 只有在非冻结状态下才执行仿真步进
                if not is_frozen:
                    # 自动步进
                    mujoco.mj_step(model, data)
                    viewer.sync()
                    step_count += 1

                    # 只在前10步输出详细诊断
                    if step_count <= 10:
                        detailed_step_diagnosis(
                            model, data, controller, step_count, squeeze_records
                        )

                # 定期显示状态信息
                if current_time - last_status_time > 1.0:  # 每1秒显示一次
                    status_msg = "[冻结] " if is_frozen else "[正常] "
                    status_msg += (
                        f"前轮: {controller.rail_current['front_left']:.3f}m, "
                    )
                    status_msg += f"后轮: {controller.rail_current['rear_left']:.3f}m"
                    if not is_frozen:
                        status_msg += f", 步数: {step_count}"
                    print(status_msg, end="\r")
                    last_status_time = current_time

                # OpenCV 渲染 (如果摄像头存在)
                if renderer and viewer.is_running():
                    wall_time = time.time()
                    if wall_time - last_cam_time > 0.05:
                        renderer.update_scene(data, camera=CAMERA_NAME)
                        img = renderer.render()
                        img_bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
                        img_bgr = cv2.resize(img_bgr, (1280, 960))

                        # 添加状态文本
                        if is_frozen:
                            status_text = "TIME FROZEN"
                            color = (0, 0, 255)
                        else:
                            status_text = f"NORMAL (Step: {step_count})"
                            color = (0, 255, 0)

                        cv2.putText(
                            img_bgr,
                            f"状态: {status_text}",
                            (20, 30),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            1.0,
                            color,
                            2,
                        )

                        if is_frozen:
                            elapsed = current_time - freeze_start_time
                            remaining = max(0, freeze_duration - elapsed)
                            cv2.putText(
                                img_bgr,
                                f"剩余冻结时间: {remaining:.1f}s",
                                (20, 70),
                                cv2.FONT_HERSHEY_SIMPLEX,
                                0.8,
                                (0, 0, 255),
                                2,
                            )
                        else:
                            cv2.putText(
                                img_bgr,
                                f"当前步数: {step_count}",
                                (20, 70),
                                cv2.FONT_HERSHEY_SIMPLEX,
                                0.8,
                                (0, 255, 0),
                                2,
                            )

                        cv2.imshow("Robot Cam", img_bgr)
                        if cv2.waitKey(1) == 27:
                            print("\nESC 退出")
                            break
                        last_cam_time = wall_time

                # 2. 数据采集（只在非冻结状态下采集）
                if not is_frozen:
                    raw_acc = data.sensordata[acc_adr : acc_adr + 3].copy()
                    raw_gyro = data.sensordata[gyro_adr : gyro_adr + 3].copy()

                    filt_acc, filt_gyro = imu_filter.process(raw_acc, raw_gyro)
                    truth_w_z = data.qvel[5]

                    history["time"].append(sim_time)
                    history["acc_x"].append(filt_acc[0])
                    history["acc_y"].append(filt_acc[1])
                    history["acc_z"].append(filt_acc[2])

                    history["gyro_x"].append(filt_gyro[0])
                    history["gyro_y"].append(filt_gyro[1])
                    history["gyro_z"].append(filt_gyro[2])
                    history["truth_w_z"].append(truth_w_z)

                # 退出检测
                if controller.joystick and controller.joystick.get_button(7):
                    print("\n检测到 Start 键，结束记录...")
                    break

                time_until_next = model.opt.timestep - (time.time() - step_start)
                if stop_requested:
                    break
                if time_until_next > 0:
                    time.sleep(time_until_next)
    finally:
        viewer_ref["viewer"] = None
        cv2.destroyAllWindows()
        try:
            pygame.quit()
        except Exception:
            pass


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nKeyboardInterrupt 退出", flush=True)
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass
        try:
            pygame.quit()
        except Exception:
            pass
        sys.exit(0)

    if rail_positions:
        avg_rail_pos = np.mean(rail_positions)
        min_rail_pos = np.min(rail_positions)
        max_rail_pos = np.max(rail_positions)
        print(
            f"   统计: 平均={avg_rail_pos:.6f}m, 最小={min_rail_pos:.6f}m, 最大={max_rail_pos:.6f}m"
        )

    # 3. 接触状态
    print(f"\n3. 接触状态 (总数: {data.ncon}):")

    # 按几何体统计接触
    contact_stats = {}
    max_penetration = 0
    total_penetration = 0

    for i in range(data.ncon):
        contact = data.contact[i]
        penetration = -contact.dist  # 负值表示穿透

        # 获取接触的几何体
        geom1_id = contact.geom1
        geom2_id = contact.geom2

        geom1_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom1_id)
        geom2_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom2_id)

        geom1_name = geom1_name or f"geom{geom1_id}"
        geom2_name = geom2_name or f"geom{geom2_id}"

        # 创建接触对键
        contact_pair = f"{geom1_name} ↔ {geom2_name}"

        if contact_pair not in contact_stats:
            contact_stats[contact_pair] = {
                "count": 0,
                "max_penetration": 0,
                "total_penetration": 0,
            }

        contact_stats[contact_pair]["count"] += 1
        contact_stats[contact_pair]["total_penetration"] += penetration
        if penetration > contact_stats[contact_pair]["max_penetration"]:
            contact_stats[contact_pair]["max_penetration"] = penetration

        if penetration > max_penetration:
            max_penetration = penetration
        total_penetration += penetration

    # 输出接触统计
    if contact_stats:
        print("   接触对统计:")
        for pair, stats in contact_stats.items():
            avg_pen = stats["total_penetration"] / stats["count"]
            print(f"     {pair}:")
            print(
                f"       数量: {stats['count']}, 平均穿透: {avg_pen:.6f}m, 最大穿透: {stats['max_penetration']:.6f}m"
            )

        print(
            f"   总体统计: 总穿透={total_penetration:.6f}m, 最大穿透={max_penetration:.6f}m"
        )

        # 挤压严重程度评估
        if max_penetration > 0.01:
            print("   ⚠️ 严重挤压警告: 最大穿透超过1cm!")
        elif max_penetration > 0.005:
            print("   ⚠️ 中度挤压警告: 最大穿透超过0.5cm")
        elif max_penetration > 0.001:
            print("   ⚠️ 轻微挤压检测")
        else:
            print("   无显著挤压")
    else:
        print("   无接触")

    # 4. 控制信号
    print("\n4. 控制信号:")
    actuator_names = [
        ("LF_rail", "前左升降"),
        ("RF_rail", "前右升降"),
        ("LR_rail", "后左升降"),
        ("RR_rail", "后右升降"),
        ("LF_steer", "前左转向"),
        ("RF_steer", "前右转向"),
        ("LR_steer", "后左转向"),
        ("RR_steer", "后右转向"),
        ("LF_drive", "前左驱动"),
        ("RF_drive", "前右驱动"),
        ("LR_drive", "后左驱动"),
        ("RR_drive", "后右驱动"),
    ]

    for i, (act_name, desc) in enumerate(actuator_names):
        if i < len(data.ctrl):
            act_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, act_name)
            if act_id != -1:
                print(f"   {desc}({act_name}): {data.ctrl[act_id]:.6f}")

    # 5. 控制器状态
    print("\n5. 控制器状态:")
    print(
        f"   前轮高度: 左={controller.rail_current['front_left']:.4f}m, 右={controller.rail_current['front_right']:.4f}m"
    )
    print(
        f"   后轮高度: 左={controller.rail_current['rear_left']:.4f}m, 右={controller.rail_current['rear_right']:.4f}m"
    )
    print(
        f"   运动指令: vx={controller.vx:.3f}, vy={controller.vy:.3f}, w={controller.w:.3f}"
    )
    print(f"   最大速度: {controller.current_max_speed}")

    # 记录挤压数据
    if step_count <= 10:
        squeeze_records[step_count] = {
            "step": step_count,
            "max_penetration": max_penetration,
            "total_contacts": data.ncon,
            "base_height": data.qpos[2],
            "base_velocity": data.qvel[2],
            "avg_rail_pos": avg_rail_pos if "avg_rail_pos" in locals() else 0,
        }

    # 如果是第10步，输出总结
    if step_count == 10:
        print_summary(squeeze_records)

    print(f"{'=' * 70}\n")


def print_summary(squeeze_records):
    """输出前10步总结"""
    print(f"\n{'=' * 70}")
    print("前10步挤压检测总结")
    print(f"{'=' * 70}")

    if not squeeze_records:
        print("无挤压记录")
        return

    # 找出最严重的挤压步骤
    worst_step = 0
    worst_penetration = 0

    for step, record in squeeze_records.items():
        if record["max_penetration"] > worst_penetration:
            worst_penetration = record["max_penetration"]
            worst_step = step

    print(f"最严重挤压发生在第 {worst_step} 步:")
    print(f"  最大穿透: {worst_penetration:.6f}m")
    print(f"  底盘高度: {squeeze_records[worst_step]['base_height']:.6f}m")
    print(f"  底盘速度: {squeeze_records[worst_step]['base_velocity']:.6f}m/s")
    if "avg_rail_pos" in squeeze_records[worst_step]:
        print(f"  Rail平均位置: {squeeze_records[worst_step]['avg_rail_pos']:.6f}m")

    # 输出前5个最严重的挤压步骤
    print("\n前5个最严重的挤压步骤:")
    sorted_records = sorted(
        squeeze_records.items(), key=lambda x: x[1]["max_penetration"], reverse=True
    )[:5]

    for step, record in sorted_records:
        if record["max_penetration"] > 0.001:
            print(
                f"  第 {step} 步: 最大穿透={record['max_penetration']:.6f}m, "
                f"接触数={record['total_contacts']}, "
                f"底盘高度={record['base_height']:.6f}m"
            )

    # 分析趋势
    if worst_penetration > 0.01:
        print("\n⚠️ 严重挤压检测: 建议检查以下问题:")
        print("  1. 初始位置设置是否正确")
        print("  2. 碰撞排除规则是否完整")
        print("  3. 几何体位置是否有重叠")
    elif worst_penetration > 0.001:
        print("\n⚠️ 轻微挤压检测: 可能需要调整")

    # 挤压趋势分析
    penetration_trend = []
    for step in range(1, 11):
        if step in squeeze_records:
            penetration_trend.append(squeeze_records[step]["max_penetration"])

    if len(penetration_trend) > 1:
        if penetration_trend[-1] < penetration_trend[0] * 0.5:
            print("挤压趋势: 正在减小")
        elif penetration_trend[-1] > penetration_trend[0] * 1.5:
            print("挤压趋势: 正在增大")
        else:
            print("挤压趋势: 基本稳定")

    print(f"{'=' * 70}")


# ================= 主程序 =================
def main():
    stop_requested = False
    viewer_ref = {"viewer": None}

    def _request_stop(_signum=None, _frame=None):
        nonlocal stop_requested
        stop_requested = True
        print("\n[Ctrl+C] 收到停止信号，正在退出...", flush=True)

        v = viewer_ref.get("viewer")
        if v is not None:
            try:
                v.close()
            except Exception:
                pass

        try:
            cv2.destroyAllWindows()
        except Exception:
            pass

        try:
            pygame.quit()
        except Exception:
            pass

        # 让退出尽可能确定（即使部分 GUI 调用正在阻塞）
        raise SystemExit(0)

    # 让 Ctrl+C/SIGTERM 更稳定地触发退出（部分 GUI 循环会让 KeyboardInterrupt 不及时）
    signal.signal(signal.SIGINT, _request_stop)
    signal.signal(signal.SIGTERM, _request_stop)

    # 尝试中断阻塞系统调用（sleep / I/O 等）
    try:
        signal.siginterrupt(signal.SIGINT, True)
        signal.siginterrupt(signal.SIGTERM, True)
    except Exception:
        pass

    model = mujoco.MjModel.from_xml_path(XML_PATH)
    data = mujoco.MjData(model)
    controller = ChassisController(model, data)

    # --- 摄像头设置 ---
    renderer = None
    cam_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, CAMERA_NAME)
    if cam_id != -1:
        renderer = mujoco.Renderer(model, height=480, width=640)
        print(f"[-] 摄像头 '{CAMERA_NAME}' 就绪")
    else:
        print(f"[提示] 未找到摄像头 '{CAMERA_NAME}'，仅显示主窗口")

    # 滤波器 (10Hz)
    imu_filter = ImuProcessor(sample_rate=500.0, cutoff_freq=10.0)

    # 获取传感器地址
    try:
        acc_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_acc")
        gyro_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_gyro")
        acc_adr = model.sensor_adr[acc_id]
        gyro_adr = model.sensor_adr[gyro_id]
    except:
        print("错误: XML 中找不到 imu_acc 或 imu_gyro")
        return

    # 数据记录
    history = {
        "time": [],
        "acc_x": [],
        "acc_y": [],
        "acc_z": [],
        "gyro_x": [],
        "gyro_y": [],
        "gyro_z": [],  # 记录三轴陀螺仪
        "truth_w_z": [],  # 记录真值 Z轴角速度
    }

    print("\n" + "=" * 70)
    print("=== 开始仿真：请使用手柄控制 ===")
    print("=" * 70)
    print("👉 左摇杆: 前后左右移动")
    print("👉 右摇杆: 旋转")
    print("👉 RB(右食指): 前轮上升")
    print("👉 LB(左食指): 后轮上升")
    print("👉 RT(右中指): 前轮下降")
    print("👉 LT(左中指): 后轮下降")
    print("👉 B按钮: 涡轮加速")
    print("👉 Back按钮: 重置机器人")
    print("👉 Start按钮: 退出程序")
    print("👉 键盘R键: 重置机器人")
    print("👉 键盘ESC键: 退出程序")

    try:
        with mujoco.viewer.launch_passive(model, data) as viewer:
            viewer_ref["viewer"] = viewer

            # 初始化机器人位置
            mujoco.mj_resetData(model, data)
            data.qpos[2] = 0.17  # 设置初始高度
            data.qpos[0] = 0.0  # 设置初始X位置
            data.qpos[1] = -0.1  # 设置初始Y位置
            mujoco.mj_forward(model, data)

            # 保存初始状态
            controller.save_initial_state(data.qpos, data.qvel)
            print("[系统] 初始状态已保存")

            # 设置时间冻结
            freeze_start_time = time.time()
            freeze_duration = 10.0  # 冻结10秒
            is_frozen = True
            print(f"[系统] 进入时间冻结状态，持续{freeze_duration}秒...")

            start_time = time.time()
            last_cam_time = 0.0
            step_count = 0
            last_status_time = time.time()
            last_freeze_check_time = time.time()

            # 初始化挤压记录
            squeeze_records = {}

            while viewer.is_running():
                if stop_requested:
                    print("收到停止信号，结束记录...")
                    break

                step_start = time.time()
                sim_time = step_start - start_time
                current_time = time.time()

                # 检查冻结状态
                if is_frozen and (current_time - last_freeze_check_time > 0.5):
                    elapsed = current_time - freeze_start_time
                    remaining = max(0, freeze_duration - elapsed)
                    print(f"[时间冻结] 剩余时间: {remaining:.1f}秒", end="\r")
                    last_freeze_check_time = current_time

                # 检查是否应该结束冻结
                if is_frozen:
                    elapsed = current_time - freeze_start_time
                    if elapsed >= freeze_duration:
                        is_frozen = False
                        print(
                            f"\n[系统] 时间冻结结束，开始正常仿真 (冻结了{elapsed:.1f}秒)"
                        )

                # 检查重置请求
                if controller.reset_requested:
                    print(f"[系统] 重置机器人 (第{step_count}步)...")
                    controller.reset_robot(data)
                    mujoco.mj_forward(model, data)
                    viewer.sync()
                    print("[系统] 重置完成")

                # 1. 控制更新
                controller.update()

                # 只有在非冻结状态下才执行仿真步进
                if not is_frozen:
                    # 自动步进
                    mujoco.mj_step(model, data)
                    viewer.sync()
                    step_count += 1

                    # 只在前10步输出详细诊断
                    if step_count <= 10:
                        detailed_step_diagnosis(
                            model, data, controller, step_count, squeeze_records
                        )

                # 定期显示状态信息
                if current_time - last_status_time > 1.0:  # 每1秒显示一次
                    status_msg = "[冻结] " if is_frozen else "[正常] "
                    status_msg += (
                        f"前轮: {controller.rail_current['front_left']:.3f}m, "
                    )
                    status_msg += f"后轮: {controller.rail_current['rear_left']:.3f}m"
                    if not is_frozen:
                        status_msg += f", 步数: {step_count}"
                    print(status_msg, end="\r")
                    last_status_time = current_time

                # OpenCV 渲染 (如果摄像头存在)
                if renderer and viewer.is_running():
                    wall_time = time.time()
                    if wall_time - last_cam_time > 0.05:
                        renderer.update_scene(data, camera=CAMERA_NAME)
                        img = renderer.render()
                        img_bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
                        img_bgr = cv2.resize(img_bgr, (1280, 960))

                        # 添加状态文本
                        if is_frozen:
                            status_text = "TIME FROZEN"
                            color = (0, 0, 255)
                        else:
                            status_text = f"NORMAL (Step: {step_count})"
                            color = (0, 255, 0)

                        cv2.putText(
                            img_bgr,
                            f"状态: {status_text}",
                            (20, 30),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            1.0,
                            color,
                            2,
                        )

                        if is_frozen:
                            elapsed = current_time - freeze_start_time
                            remaining = max(0, freeze_duration - elapsed)
                            cv2.putText(
                                img_bgr,
                                f"剩余冻结时间: {remaining:.1f}s",
                                (20, 70),
                                cv2.FONT_HERSHEY_SIMPLEX,
                                0.8,
                                (0, 0, 255),
                                2,
                            )
                        else:
                            cv2.putText(
                                img_bgr,
                                f"当前步数: {step_count}",
                                (20, 70),
                                cv2.FONT_HERSHEY_SIMPLEX,
                                0.8,
                                (0, 255, 0),
                                2,
                            )

                        cv2.imshow("Robot Cam", img_bgr)
                        if cv2.waitKey(1) == 27:
                            print("\nESC 退出")
                            break
                        last_cam_time = wall_time

                # 2. 数据采集（只在非冻结状态下采集）
                if not is_frozen:
                    raw_acc = data.sensordata[acc_adr : acc_adr + 3].copy()
                    raw_gyro = data.sensordata[gyro_adr : gyro_adr + 3].copy()

                    filt_acc, filt_gyro = imu_filter.process(raw_acc, raw_gyro)
                    truth_w_z = data.qvel[5]

                    history["time"].append(sim_time)
                    history["acc_x"].append(filt_acc[0])
                    history["acc_y"].append(filt_acc[1])
                    history["acc_z"].append(filt_acc[2])

                    history["gyro_x"].append(filt_gyro[0])
                    history["gyro_y"].append(filt_gyro[1])
                    history["gyro_z"].append(filt_gyro[2])
                    history["truth_w_z"].append(truth_w_z)

                # 退出检测
                if controller.joystick and controller.joystick.get_button(7):
                    print("\n检测到 Start 键，结束记录...")
                    break

                time_until_next = model.opt.timestep - (time.time() - step_start)
                if stop_requested:
                    break
                if time_until_next > 0:
                    time.sleep(time_until_next)
    finally:
        viewer_ref["viewer"] = None
        cv2.destroyAllWindows()
        try:
            pygame.quit()
        except Exception:
            pass


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nKeyboardInterrupt 退出", flush=True)
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass
        try:
            pygame.quit()
        except Exception:
            pass
        sys.exit(0)
