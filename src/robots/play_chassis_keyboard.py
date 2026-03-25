#!/usr/bin/env python3
"""
增强版底盘控制 - 支持键盘控制 + 额外插件
"""

import cv2
import mujoco
import mujoco.viewer
import numpy as np
import os
import signal
import sys
import time
import pygame
from enum import Enum

# ================= 配置区域 =================
XML_PATH = "models/mjcf/scene_costume_R2.xml"
WHEEL_RADIUS = 0.03

# 速度配置
NORMAL_SPEED = 80.0    
TURBO_SPEED  = 200.0   
ROTATION_SPEED = 5.0   
RAIL_MIN = 0.00
RAIL_MAX = 0.25        

# 键盘控制配置
KEYBOARD_SPEED = 1.0
KEYBOARD_TURBO = 2.5

OFFSETS = {
    'front_left':   -np.pi/4, 'front_right':  +np.pi/4,
    'rear_left':    -3*np.pi/4, 'rear_right':   +3*np.pi/4
}

WHEEL_MAP_CONFIG = {
    'front_left':   'RR', 'front_right':  'LR',  
    'rear_left':    'RF', 'rear_right':   'LF',  
}

WHEEL_GEOMETRY = {
    'front_left':   (-1.0,  1.0), 'front_right':  ( 1.0,  1.0), 
    'rear_left':    (-1.0, -1.0), 'rear_right':   ( 1.0, -1.0), 
}

# 摄像头名称
CAMERA_NAME = "rgb_camera"

# 控制模式
class ControlMode(Enum):
    KEYBOARD = 1
    JOYSTICK = 2

# ================= IMU滤波器 =================
class ImuProcessor:
    def __init__(self, sample_rate=500.0, cutoff_freq=10.0):
        dt = 1.0 / sample_rate
        rc = 1.0 / (2 * np.pi * cutoff_freq)
        self.alpha = dt / (dt + rc)
        
        self.last_acc = None
        self.last_gyro = None
        self.acc_bias = np.array([0.02, -0.02, 0.05]) 
        self.gyro_bias = np.array([0.001, 0.001, -0.001])

    def process(self, raw_acc, raw_gyro):
        curr_acc = raw_acc + self.acc_bias
        curr_gyro = raw_gyro + self.gyro_bias
        
        if self.last_acc is None:
            self.last_acc = curr_acc
            self.last_gyro = curr_gyro
            return curr_acc, curr_gyro
        
        filt_acc = self.alpha * curr_acc + (1.0 - self.alpha) * self.last_acc
        filt_gyro = self.alpha * curr_gyro + (1.0 - self.alpha) * self.last_gyro
        
        self.last_acc = filt_acc
        self.last_gyro = filt_gyro
        
        return filt_acc, filt_gyro

# ================= 路径记录插件 =================
class PathRecorder:
    """记录机器人运动轨迹"""
    def __init__(self, max_length=1000):
        self.positions = []
        self.timestamps = []
        self.max_length = max_length
        self.start_time = None
        
    def update(self, pos, time):
        if self.start_time is None:
            self.start_time = time
            
        self.positions.append(pos.copy())
        self.timestamps.append(time - self.start_time)
        
        if len(self.positions) > self.max_length:
            self.positions.pop(0)
            self.timestamps.pop(0)
    
    def get_path_length(self):
        """计算路径总长度"""
        if len(self.positions) < 2:
            return 0.0
        return sum(np.linalg.norm(np.diff(self.positions, axis=0), axis=1))
    
    def reset(self):
        self.positions = []
        self.timestamps = []
        self.start_time = None

# ================= 速度仪表插件 =================
class Speedometer:
    """显示实时速度"""
    def __init__(self):
        self.linear_speed = 0.0
        self.angular_speed = 0.0
        self.max_linear = 0.0
        self.max_angular = 0.0
        
    def update(self, vx, vy, wz):
        self.linear_speed = np.sqrt(vx**2 + vy**2)
        self.angular_speed = abs(wz)
        self.max_linear = max(self.max_linear, self.linear_speed)
        self.max_angular = max(self.max_angular, self.angular_speed)
    
    def get_stats(self):
        return {
            'current_linear': self.linear_speed,
            'current_angular': self.angular_speed,
            'max_linear': self.max_linear,
            'max_angular': self.max_angular
        }

# ================= 碰撞检测插件 =================
class CollisionDetector:
    """检测机器人与环境的碰撞"""
    def __init__(self, model):
        self.model = model
        self.collision_count = 0
        self.last_collision_time = 0
        self.collision_cooldown = 0.5  # 秒
        
    def check(self, data, current_time):
        """检查是否有碰撞"""
        for i in range(data.ncon):
            contact = data.contact[i]
            
            # 获取碰撞的两个几何体
            geom1 = self.model.geom(contact.geom1).name
            geom2 = self.model.geom(contact.geom2).name
            
            # 排除地面和自身链接的碰撞
            if 'floor' not in geom1 and 'floor' not in geom2:
                if current_time - self.last_collision_time > self.collision_cooldown:
                    self.collision_count += 1
                    self.last_collision_time = current_time
                    print(f"💥 碰撞检测！({geom1} <-> {geom2})")
                    return True
        return False

# ================= 增强版控制器 =================
class EnhancedChassisController:
    def __init__(self, model, data, mode=ControlMode.KEYBOARD):
        self.model = model
        self.data = data
        self.mode = mode
        self.use_keyboard = (mode == ControlMode.KEYBOARD)
        
        # 初始化输入设备
        self.init_input_devices()
        
        # 控制变量
        self.vx, self.vy, self.w = 0.0, 0.0, 0.0
        self._btn_prev = {'Y': False, 'A': False}
        self.front_raised = False
        self.rear_raised = False
        self.rail_targets = {
            'front_left': 0.0, 'front_right': 0.0,
            'rear_left': 0.0, 'rear_right': 0.0,
        }
        self.current_max_speed = NORMAL_SPEED 
        
        # 键盘状态
        self.keys_pressed = set()
        self.keyboard_speed = KEYBOARD_SPEED

        # 初始化执行器
        self.actuators = {}
        self.wheels = {}
        
        for name in ['LF', 'RF', 'LR', 'RR']:
            s_n, d_n, r_n = f"{name}_steer", f"{name}_drive", f"{name}_rail"
            s_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, s_n)
            d_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, d_n)
            r_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, r_n)
            
            j_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{name}_yaw_joint")
            if j_id == -1: 
                j_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{name}_steer_joint")
            
            q_adr = model.jnt_qposadr[j_id] if j_id != -1 else None
            self.actuators[f"{name}_data"] = {'s': s_id, 'd': d_id, 'r': r_id, 'q': q_adr}

        for logic, prefix in WHEEL_MAP_CONFIG.items():
            d = self.actuators[f"{prefix}_data"]
            self.wheels[logic] = {
                'steer': d['s'], 'drive': d['d'], 
                'rail': d['r'], 'q': d['q'], 
                'pos': WHEEL_GEOMETRY[logic]
            }

    def init_input_devices(self):
        """初始化输入设备"""
        pygame.init()
        pygame.joystick.init()
        pygame.display.set_mode((400, 300))  # 创建一个小窗口接收键盘事件
        pygame.display.set_caption("机器人控制 - 键盘模式")
        
        self.joystick = None
        if pygame.joystick.get_count() > 0:
            self.joystick = pygame.joystick.Joystick(0)
            self.joystick.init()
            print(f"✅ 检测到手柄: {self.joystick.get_name()}")
            if self.mode == ControlMode.JOYSTICK:
                print("🎮 使用手柄控制模式")
            else:
                print("⌨️ 使用键盘控制模式 (手柄仍可用作备用)")
        else:
            print("⌨️ 未检测到手柄，使用键盘控制模式")
            self.mode = ControlMode.KEYBOARD

    def process_keyboard_input(self):
        """处理键盘输入"""
        self.vx, self.vy, self.w = 0.0, 0.0, 0.0
        
        # 获取当前按键状态
        keys = pygame.key.get_pressed()
        
        # 前进/后退 (W/S)
        if keys[pygame.K_w]:
            self.vy = -self.keyboard_speed  # 注意坐标方向
        if keys[pygame.K_s]:
            self.vy = self.keyboard_speed
            
        # 左/右平移 (A/D)
        if keys[pygame.K_a]:
            self.vx = -self.keyboard_speed
        if keys[pygame.K_d]:
            self.vx = self.keyboard_speed
            
        # 旋转 (Q/E)
        if keys[pygame.K_q]:
            self.w = self.keyboard_speed * 0.5
        if keys[pygame.K_e]:
            self.w = -self.keyboard_speed * 0.5
            
        # 涡轮模式 (Left Shift)
        if keys[pygame.K_LSHIFT]:
            self.keyboard_speed = KEYBOARD_TURBO
            self.current_max_speed = TURBO_SPEED
        else:
            self.keyboard_speed = KEYBOARD_SPEED
            self.current_max_speed = NORMAL_SPEED
            
        # 升降控制
        for event in pygame.event.get():
            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_r:  # R键：前轮升降
                    self.front_raised = not self.front_raised
                    target = RAIL_MAX if self.front_raised else RAIL_MIN
                    self.rail_targets['front_left'] = target
                    self.rail_targets['front_right'] = target
                    print(f"[前轮] {'升起' if self.front_raised else '降下'}")
                    
                elif event.key == pygame.K_f:  # F键：后轮升降
                    self.rear_raised = not self.rear_raised
                    target = RAIL_MAX if self.rear_raised else RAIL_MIN
                    self.rail_targets['rear_left'] = target
                    self.rail_targets['rear_right'] = target
                    print(f"[后轮] {'升起' if self.rear_raised else '降下'}")
                    
                elif event.key == pygame.K_t:  # T键：全部升起
                    self.front_raised = self.rear_raised = True
                    for k in self.rail_targets:
                        self.rail_targets[k] = RAIL_MAX
                    print("🆙 全部升起")
                    
                elif event.key == pygame.K_g:  # G键：全部降下
                    self.front_raised = self.rear_raised = False
                    for k in self.rail_targets:
                        self.rail_targets[k] = RAIL_MIN
                    print("⬇️ 全部降下")
                    
                elif event.key == pygame.K_h:  # H键：显示帮助
                    self.show_help()
    
    def show_help(self):
        """显示帮助信息"""
        print("\n" + "="*50)
        print("键盘控制说明：")
        print("  W/S    : 前进/后退")
        print("  A/D    : 左移/右移")
        print("  Q/E    : 左转/右转")
        print("  Shift  : 涡轮加速模式")
        print("  R/F    : 前/后轮升降")
        print("  T/G    : 全部升起/降下")
        print("  H      : 显示帮助")
        print("  ESC    : 退出")
        print("="*50 + "\n")

    def process_joystick_input(self):
        """处理手柄输入"""
        self.vx, self.vy, self.w = 0.0, 0.0, 0.0
        
        def _toggle_front():
            self.front_raised = not self.front_raised
            target = RAIL_MAX if self.front_raised else RAIL_MIN
            self.rail_targets['front_left'] = target
            self.rail_targets['front_right'] = target
            print(f"[前轮] {'升起' if self.front_raised else '降下'}")

        def _toggle_rear():
            self.rear_raised = not self.rear_raised
            target = RAIL_MAX if self.rear_raised else RAIL_MIN
            self.rail_targets['rear_left'] = target
            self.rail_targets['rear_right'] = target
            print(f"[后轮] {'升起' if self.rear_raised else '降下'}")
        
        if self.joystick:
            val_lx = self.joystick.get_axis(0) 
            val_ly = self.joystick.get_axis(1) 
            val_rx = self.joystick.get_axis(3) 

            if abs(val_lx) < 0.1: val_lx = 0
            if abs(val_ly) < 0.1: val_ly = 0
            if abs(val_rx) < 0.1: val_rx = 0
            
            self.vx = val_lx
            self.vy = -val_ly
            self.w  = -val_rx

            if self.joystick.get_button(5):
                self.current_max_speed = TURBO_SPEED
            else:
                self.current_max_speed = NORMAL_SPEED

            y_now = bool(self.joystick.get_button(3))
            a_now = bool(self.joystick.get_button(0))
            
            if y_now and not self._btn_prev['Y']:
                _toggle_front()
            if a_now and not self._btn_prev['A']:
                _toggle_rear()
                
            self._btn_prev['Y'] = y_now
            self._btn_prev['A'] = a_now

    def process_input(self):
        """处理输入（自动选择模式）"""
        if self.mode == ControlMode.KEYBOARD:
            self.process_keyboard_input()
        else:
            self.process_joystick_input()
            
        # 如果手柄存在但当前是键盘模式，也可以处理手柄事件作为备用
        if self.joystick and self.mode == ControlMode.KEYBOARD:
            # 只处理手柄的升降按钮，不处理移动
            y_now = bool(self.joystick.get_button(3))
            a_now = bool(self.joystick.get_button(0))
            
            if y_now and not self._btn_prev['Y']:
                self.front_raised = not self.front_raised
                target = RAIL_MAX if self.front_raised else RAIL_MIN
                self.rail_targets['front_left'] = target
                self.rail_targets['front_right'] = target
            if a_now and not self._btn_prev['A']:
                self.rear_raised = not self.rear_raised
                target = RAIL_MAX if self.rear_raised else RAIL_MIN
                self.rail_targets['rear_left'] = target
                self.rail_targets['rear_right'] = target
                
            self._btn_prev['Y'] = y_now
            self._btn_prev['A'] = a_now

        # 限幅
        for k in self.rail_targets:
            self.rail_targets[k] = float(np.clip(self.rail_targets[k], RAIL_MIN, RAIL_MAX))

    def optimize_module(self, current_angle, target_angle, target_speed):
        error = target_angle - current_angle
        error = np.arctan2(np.sin(error), np.cos(error))
        
        if abs(error) > (np.pi / 2):
            target_angle += np.pi
            target_speed = -target_speed
            error = target_angle - current_angle
            error = np.arctan2(np.sin(error), np.cos(error))

        scale_factor = np.cos(error)
        if scale_factor < 0.1: scale_factor = 0.0
        
        return np.arctan2(np.sin(target_angle), np.cos(target_angle)), target_speed * scale_factor

    def update(self):
        self.process_input()

        for name, wheel in self.wheels.items():
            if wheel['rail'] != -1:
                self.data.ctrl[wheel['rail']] = self.rail_targets[name]

            rx, ry = wheel['pos'] 
            wheel_vx = self.vx - (self.w * ROTATION_SPEED) * ry
            wheel_vy = self.vy + (self.w * ROTATION_SPEED) * rx
            
            raw_target_speed = np.sqrt(wheel_vx**2 + wheel_vy**2)
            
            if raw_target_speed < 0.05:
                self.data.ctrl[wheel['drive']] = 0.0
                continue

            raw_target_angle = np.arctan2(wheel_vy, wheel_vx) + OFFSETS[name]

            current_angle = 0.0
            if wheel['q'] is not None:
                raw_q = self.data.qpos[wheel['q']]
                current_angle = np.arctan2(np.sin(raw_q), np.cos(raw_q))
            
            opt_angle, opt_speed_factor = self.optimize_module(current_angle, raw_target_angle, raw_target_speed)

            self.data.ctrl[wheel['steer']] = opt_angle
            self.data.ctrl[wheel['drive']] = opt_speed_factor * self.current_max_speed

# ================= 主程序 =================
def main():
    # 解析命令行参数
    import argparse
    parser = argparse.ArgumentParser(description='增强版底盘控制')
    parser.add_argument('--joystick', action='store_true', help='使用手柄模式（默认键盘模式）')
    args = parser.parse_args()
    
    mode = ControlMode.JOYSTICK if args.joystick else ControlMode.KEYBOARD
    
    stop_requested = False
    viewer_ref = {'viewer': None}

    def _request_stop(_signum=None, _frame=None):
        nonlocal stop_requested
        stop_requested = True
        print("\n[Ctrl+C] 收到停止信号，正在退出...", flush=True)

        v = viewer_ref.get('viewer')
        if v is not None:
            try:
                v.close()
            except Exception:
                pass

        cv2.destroyAllWindows()
        pygame.quit()
        raise SystemExit(0)

    signal.signal(signal.SIGINT, _request_stop)
    signal.signal(signal.SIGTERM, _request_stop)

    try:
        signal.siginterrupt(signal.SIGINT, True)
        signal.siginterrupt(signal.SIGTERM, True)
    except Exception:
        pass

    # 加载模型
    print(f"加载模型: {XML_PATH}")
    model = mujoco.MjModel.from_xml_path(XML_PATH)
    data = mujoco.MjData(model)
    
    # 创建增强版控制器
    controller = EnhancedChassisController(model, data, mode=mode)
    
    # 显示控制说明
    if mode == ControlMode.KEYBOARD:
        controller.show_help()

    # 初始化插件
    path_recorder = PathRecorder()
    speedometer = Speedometer()
    collision_detector = CollisionDetector(model)

    # 摄像头设置
    renderer = None
    cam_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, CAMERA_NAME)
    if cam_id != -1:
        renderer = mujoco.Renderer(model, height=480, width=640)
        print(f"📷 摄像头 '{CAMERA_NAME}' 就绪")
    else:
        print(f"⚠️ 未找到摄像头 '{CAMERA_NAME}'")
    
    # IMU滤波器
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
        'time': [], 
        'acc_x': [], 'acc_y': [], 'acc_z': [], 
        'gyro_x': [], 'gyro_y': [], 'gyro_z': [],
        'truth_w_z': []
    }

    print("\n=== 开始仿真 ===")
    if mode == ControlMode.KEYBOARD:
        print("使用键盘控制，按 H 显示帮助")
    else:
        print("使用手柄控制")

    try:
        with mujoco.viewer.launch_passive(model, data) as viewer:
            viewer_ref['viewer'] = viewer
            mujoco.mj_resetData(model, data)
            data.qpos[2] = 0.17  # 抬高一点避免穿模
            mujoco.mj_forward(model, data)

            start_time = time.time()
            last_cam_time = 0.0
            last_plugin_time = 0.0
            frame_count = 0

            while viewer.is_running():
                if stop_requested:
                    break

                step_start = time.time()
                sim_time = step_start - start_time

                # 控制更新
                controller.update()
                mujoco.mj_step(model, data)
                viewer.sync()

                # 每10帧更新一次插件信息
                if frame_count % 10 == 0:
                    # 路径记录
                    pos = data.qpos[0:3].copy()
                    path_recorder.update(pos, sim_time)
                    
                    # 速度仪表
                    speedometer.update(controller.vx, controller.vy, controller.w)
                    
                    # 碰撞检测
                    collision_detector.check(data, sim_time)
                    
                    # 显示状态信息
                    stats = speedometer.get_stats()
                    path_len = path_recorder.get_path_length()
                    print(f"\r速度: {stats['current_linear']:.2f} m/s | "
                          f"角速度: {stats['current_angular']:.2f} rad/s | "
                          f"路径: {path_len:.2f} m | "
                          f"碰撞: {collision_detector.collision_count}", end='')

                # 摄像头渲染
                if renderer and viewer.is_running():
                    wall_time = time.time()
                    if wall_time - last_cam_time > 0.05:
                        renderer.update_scene(data, camera=CAMERA_NAME)
                        img = renderer.render()
                        img_bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
                        
                        # 在图像上叠加信息
                        stats = speedometer.get_stats()
                        cv2.putText(img_bgr, f"Speed: {stats['current_linear']:.2f} m/s", 
                                   (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                        cv2.putText(img_bgr, f"Collisions: {collision_detector.collision_count}", 
                                   (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
                        
                        img_bgr = cv2.resize(img_bgr, (1280, 960))
                        cv2.imshow("Robot Cam - 按 ESC 退出", img_bgr)
                        if cv2.waitKey(1) == 27:
                            break
                        last_cam_time = wall_time

                # 数据采集
                raw_acc = data.sensordata[acc_adr:acc_adr+3].copy()
                raw_gyro = data.sensordata[gyro_adr:gyro_adr+3].copy()
                filt_acc, filt_gyro = imu_filter.process(raw_acc, raw_gyro)
                truth_w_z = data.qvel[5]

                history['time'].append(sim_time)
                history['acc_x'].append(filt_acc[0])
                history['acc_y'].append(filt_acc[1])
                history['acc_z'].append(filt_acc[2])
                history['gyro_x'].append(filt_gyro[0])
                history['gyro_y'].append(filt_gyro[1])
                history['gyro_z'].append(filt_gyro[2])
                history['truth_w_z'].append(truth_w_z)

                # 退出检测
                if controller.joystick and controller.joystick.get_button(7):
                    print("\n检测到 Start 键，结束记录...")
                    break

                # 保持实时仿真
                time_until_next = model.opt.timestep - (time.time() - step_start)
                if time_until_next > 0:
                    time.sleep(time_until_next)
                
                frame_count += 1

    finally:
        viewer_ref['viewer'] = None
        cv2.destroyAllWindows()
        pygame.quit()
        
        # 显示最终统计
        print("\n\n=== 仿真结束 ===")
        print(f"总路径长度: {path_recorder.get_path_length():.2f} 米")
        print(f"最大线速度: {speedometer.max_linear:.2f} m/s")
        print(f"最大角速度: {speedometer.max_angular:.2f} rad/s")
        print(f"总碰撞次数: {collision_detector.collision_count}")

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n退出程序")
        cv2.destroyAllWindows()
        pygame.quit()
        sys.exit(0)
