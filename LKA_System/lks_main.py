#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
车道保持系统 — 主程序 (Lane Keeping System - Main)
=====================================================
基于视觉的车道保持系统。

功能:
    1. 通过 USB 摄像头实时采集道路图像
    2. 使用图像处理算法检测车道线
    3. 计算车辆相对于车道中心的偏差
    4. 将偏差转换为舵机 PWM 控制值
    5. 通过串口发送控制指令到底盘控制板
    6. （可选）读取 IMU / 超声波 / GPS 等传感器数据

系统架构:
    ┌─────────────┐     ┌──────────────────┐     ┌─────────────┐
    │  Camera     │────▶│  LaneDetector    │────▶│  Servo Calc │
    │  (USB)      │     │  (图像处理+车道线) │     │  (偏差→舵机)  │
    └─────────────┘     └──────────────────┘     └──────┬──────┘
                                                        │
                                              ┌─────────▼──────────┐
                                              │  ChassisController │
                                              │  (串口→底盘控制板)   │
                                              └────────────────────┘

运行方式:
    python3 lks_main.py

    或使用一键启动脚本:
    bash start.sh

依赖:
    - Python 3.6+
    - numpy, opencv-python, pyserial
    - (可选) Jetson.GPIO (仅超声波传感器需要)

作者: 睿驰科技 (Relaxing Technology) 智能驾驶实验平台
"""

import cv2 as cv
import time
import signal
import sys
import os
import threading

import config
from lane_detector import LaneDetector, error_to_servo_position
from chassis_control import ChassisController


# ============================================================================
# 全局变量
# ============================================================================
running = True          # 程序运行标志
chassis = None          # 底盘控制器实例
detector = None         # 车道检测器实例

# 底盘高频发送线程 — 共享状态
# 原始架构中底盘控制是独立进程以 500Hz 持续发送的，
# 单次发包不足以驱动舵机，必须用独立线程高频发送
_chassis_state = {
    'motor': config.MOTOR_DUTY_DEFAULT,
    'servo': config.SERVO_CENTER,
    'active': True,
}
_chassis_lock = threading.Lock()

# 可选传感器
imu_sensor = None
left_ultra = None
right_ultra = None
gps_sensor = None
laser_sensor = None

# 传感器数据缓存（线程安全）
sensor_data = {
    'imu': None,
    'ultra_left': None,
    'ultra_right': None,
    'gps': None,
    'laser': None,
}
sensor_lock = threading.Lock()


# ============================================================================
# 信号处理
# ============================================================================

def signal_handler(sig, frame):
    """处理 Ctrl+C 中断信号，安全退出"""
    global running
    print("\n[LKS] 收到退出信号，正在关闭...")
    running = False


def cleanup():
    """清理资源"""
    global chassis, imu_sensor, gps_sensor, laser_sensor, _chassis_state

    print("[LKS] 正在清理资源...")

    # 停止底盘发送线程并停车
    _chassis_state['active'] = False
    _chassis_state['motor'] = 0.0
    _chassis_state['servo'] = config.SERVO_CENTER
    time.sleep(0.05)  # 留给线程最后一帧发送

    if chassis:
        chassis.close()

    # 关闭传感器
    if imu_sensor:
        imu_sensor.close()
    if gps_sensor:
        gps_sensor.close()
    if laser_sensor:
        laser_sensor.close()

    # 关闭 OpenCV 窗口
    cv.destroyAllWindows()

    print("[LKS] 系统已安全退出")


# ============================================================================
# 传感器初始化
# ============================================================================

def init_optional_sensors():
    """初始化可选传感器模块"""
    global imu_sensor, left_ultra, right_ultra, gps_sensor, laser_sensor

    # IMU
    if config.ENABLE_IMU:
        try:
            from sensor_utils import IMUSensor
            imu_sensor = IMUSensor()
            if imu_sensor.open():
                print("[LKS] IMU 传感器已启用")
            else:
                imu_sensor = None
        except Exception as e:
            print(f"[LKS] IMU 初始化失败: {e}")
            imu_sensor = None

    # 超声波
    if config.ENABLE_ULTRASONIC:
        try:
            from sensor_utils import UltrasonicSensor
            left_ultra = UltrasonicSensor(
                config.ULTRASONIC_LEFT_TRIG,
                config.ULTRASONIC_LEFT_ECHO,
                unit='cm',
            )
            right_ultra = UltrasonicSensor(
                config.ULTRASONIC_RIGHT_TRIG,
                config.ULTRASONIC_RIGHT_ECHO,
                unit='cm',
            )
            print("[LKS] 超声波传感器已启用")
        except Exception as e:
            print(f"[LKS] 超声波初始化失败: {e}")
            left_ultra = None
            right_ultra = None

    # GPS
    if config.ENABLE_GPS:
        try:
            from sensor_utils import GPSSensor
            gps_sensor = GPSSensor()
            if gps_sensor.open():
                print("[LKS] GPS 传感器已启用")
            else:
                gps_sensor = None
        except Exception as e:
            print(f"[LKS] GPS 初始化失败: {e}")
            gps_sensor = None

    # 激光
    if config.ENABLE_LASER:
        try:
            from sensor_utils import LaserSensor
            laser_sensor = LaserSensor()
            if laser_sensor.open():
                print("[LKS] 激光传感器已启用")
            else:
                laser_sensor = None
        except Exception as e:
            print(f"[LKS] 激光初始化失败: {e}")
            laser_sensor = None


# ============================================================================
# 传感器读取线程
# ============================================================================

def sensor_read_thread():
    """
    后台线程：持续读取可选传感器数据

    运行频率约 10 Hz，避免阻塞图像处理主循环。
    """
    global sensor_data

    while running:
        # IMU
        if imu_sensor:
            data = imu_sensor.read()
            if data:
                with sensor_lock:
                    sensor_data['imu'] = data

        # 超声波
        if left_ultra and right_ultra:
            try:
                l_dist = left_ultra.detect()
                r_dist = right_ultra.detect()
                with sensor_lock:
                    sensor_data['ultra_left'] = l_dist
                    sensor_data['ultra_right'] = r_dist
            except Exception:
                pass

        # GPS
        if gps_sensor:
            data = gps_sensor.read()
            if data:
                with sensor_lock:
                    sensor_data['gps'] = data

        # 激光
        if laser_sensor:
            obj_id, dist, sig = laser_sensor.read()
            if obj_id is not None:
                with sensor_lock:
                    sensor_data['laser'] = {
                        'id': obj_id,
                        'distance': dist,
                        'signal': sig,
                    }

        time.sleep(0.1)  # 10 Hz


# ============================================================================
# 底盘高频发送线程
# ============================================================================

def chassis_sender_thread():
    """
    后台线程：以 ~500Hz 频率持续向底盘板发送控制指令（与原始底盘进程一致）。

    原始架构中底盘控制是独立进程 (Python_Nano_chassis_control_*.py)，
    以 500Hz 频率持续发送。测试表明单次发包不足以驱动舵机 —
    底盘板需要高频连续指令才能维持舵机位置。

    本线程复现了原始架构的高频发送机制。
    """
    global chassis, _chassis_state

    while running and _chassis_state['active']:
        with _chassis_lock:
            motor = _chassis_state['motor']
            servo = _chassis_state['servo']

        if chassis and chassis.uart and chassis.uart.is_open:
            try:
                chassis.send_command(motor_value=motor, servo_value=servo,
                                    scs_mode=bytes([config.DEFAULT_SCS_MODE]))
                # 排空反馈缓冲区（防止积累）
                chassis.receive_data()
            except Exception:
                pass

        time.sleep(0.002)  # 500 Hz（与原始底盘进程频率一致）


# ============================================================================
# 主程序
# ============================================================================

def main():
    global running, chassis, detector
    print("=" * 60)
    print("  车道保持系统 (Lane Keeping System)")
    print("  睿驰科技 智能小车实验平台")
    print("=" * 60)

    # 注册信号处理器
    signal.signal(signal.SIGINT, signal_handler)

    # 确保工作目录存在
    os.makedirs(config.WORK_DIR, exist_ok=True)

    # ---- 初始化底盘控制器 ----
    chassis = ChassisController()
    if not chassis.open():
        print("[LKS] 错误：底盘串口连接失败，程序退出")
        sys.exit(1)

    # ---- 初始化可选传感器 ----
    from sensor_utils import print_sensor_status
    print_sensor_status()
    init_optional_sensors()

    # 启动传感器读取线程
    sensor_thread = threading.Thread(target=sensor_read_thread, daemon=True)
    sensor_thread.start()

    # 启动底盘高频发送线程（复现原始架构的独立底盘进程）
    chassis_thread = threading.Thread(target=chassis_sender_thread, daemon=True)
    chassis_thread.start()
    print("[LKS] 底盘高频发送线程已启动 (500Hz)")

    # ---- 打开摄像头 ----
    cap = cv.VideoCapture(config.CAMERA_INDEX)
    if not cap.isOpened():
        print(f"[LKS] 错误：无法打开摄像头 (index={config.CAMERA_INDEX})")
        chassis.close()
        sys.exit(1)

    # 设置摄像头参数
    cap.set(cv.CAP_PROP_FRAME_WIDTH, config.CAMERA_WIDTH)
    cap.set(cv.CAP_PROP_FRAME_HEIGHT, config.CAMERA_HEIGHT)
    cap.set(cv.CAP_PROP_BUFFERSIZE, 0)
    fps = cap.get(cv.CAP_PROP_FPS)
    if fps <= 0:
        fps = config.CAMERA_FPS

    print(f"[LKS] 摄像头已打开: {config.CAMERA_WIDTH}x{config.CAMERA_HEIGHT}, "
          f"FPS={fps:.1f}")

    # ---- 初始化车道检测器 ----
    detector = LaneDetector(config.CAMERA_WIDTH, config.CAMERA_HEIGHT)

    # ---- 写入初始舵机中位值 ----
    with open(config.SERVO_POSITION_FILE_PATH, 'w') as f:
        f.write(str(config.SERVO_CENTER))
    print(f"[LKS] 舵机中位文件已创建: {config.SERVO_POSITION_FILE_PATH}")

    # ---- 发送初始控制指令（更新共享状态，高频线程立即发送）----
    with _chassis_lock:
        _chassis_state['motor'] = config.MOTOR_DUTY_DEFAULT
        _chassis_state['servo'] = config.SERVO_CENTER
    print(f"[LKS] 初始控制指令已发送 (duty={config.MOTOR_DUTY_DEFAULT}, "
          f"servo={config.SERVO_CENTER})")

    # ---- 主循环 ----
    print("\n[LKS] 系统运行中，按 Ctrl+C 退出...\n")

    frame_count = 0
    start_time = time.time()
    last_servo = config.SERVO_CENTER

    try:
        while running and cap.isOpened():
            loop_start = time.time()

            # 1. 读取摄像头帧
            ret, frame = cap.read()
            if not ret:
                print("[LKS] 警告：无法读取摄像头帧")
                time.sleep(0.01)
                continue

            # 2. 车道线检测
            processed_frame, error = detector.process(frame)
            frame_count += 1

            # 定期保存帧（方便无显示器时调试，每30帧保存一次）
            if frame_count % 30 == 1:
                save_path = os.path.join(config.WORK_DIR,
                                         f"debug_{frame_count:04d}.jpg")
                cv.imwrite(save_path, processed_frame)
                # 同时保存原始帧
                raw_path = os.path.join(config.WORK_DIR,
                                        f"raw_{frame_count:04d}.jpg")
                cv.imwrite(raw_path, frame)

            # 3. 偏差 → 舵机值换算
            servo_position = error_to_servo_position(error)

            # 4. 自适应平滑滤波
            # 车道线清晰 → 快速响应弯道；丢线 → 稳定保持当前转向
            lost = detector._lost_frames
            if lost == 0:
                ALPHA = 0.75   # 双侧/单侧检测正常：快速响应
            elif lost <= 10:
                ALPHA = 0.50   # 短暂丢线：稳定保持当前转向
            else:
                ALPHA = 0.35   # 长期丢线回中阶段：缓慢变化避免抖动
            servo_position = int(ALPHA * servo_position +
                                 (1 - ALPHA) * last_servo)
            last_servo = servo_position

            # 5. 限幅保护
            servo_position = max(config.SERVO_MIN, min(config.SERVO_MAX,
                                                        servo_position))

            # 6. 超声波避障检查
            obstacle_detected = False
            if config.ENABLE_ULTRASONIC:
                with sensor_lock:
                    l_dist = sensor_data.get('ultra_left')
                    r_dist = sensor_data.get('ultra_right')

                if l_dist is not None and l_dist < config.OBSTACLE_THRESHOLD_CM:
                    print(f"[LKS] !! 左侧障碍物: {l_dist:.1f} cm")
                    obstacle_detected = True
                if r_dist is not None and r_dist < config.OBSTACLE_THRESHOLD_CM:
                    print(f"[LKS] !! 右侧障碍物: {r_dist:.1f} cm")
                    obstacle_detected = True

            # 7. 更新控制指令
            if obstacle_detected:
                # 紧急停车 → 更新共享状态，高频线程会立即生效
                with _chassis_lock:
                    _chassis_state['motor'] = 0.0
                    _chassis_state['servo'] = config.SERVO_CENTER
                print("[LKS] !! 紧急停车 !!")
                # 等待障碍物清除
                time.sleep(0.5)
                continue
            else:
                # 写入舵机位置文件（供其他程序读取）
                try:
                    with open(config.SERVO_POSITION_FILE_PATH, 'w') as f:
                        f.write(str(servo_position))
                except IOError:
                    pass

                # 更新共享状态 → 高频发送线程自动以 500Hz 发送
                with _chassis_lock:
                    _chassis_state['motor'] = config.MOTOR_DUTY_DEFAULT
                    _chassis_state['servo'] = servo_position

            # 8. 打印调试信息
            if config.PRINT_SERVO:
                # 检测状态
                lost = detector._lost_frames
                if lost == 0:
                    status = "OK"
                elif lost <= 5:
                    status = f"LOST({lost})"  # 短暂丢失（用持久化误差）
                else:
                    status = f"!!LOST({lost})!!"  # 严重丢失
                current_fps = frame_count / (time.time() - start_time)
                print(f"[LKS] Error={error:+.1f}px  "
                      f"Servo={servo_position}  "
                      f"Status={status}  "
                      f"FPS={current_fps:.1f}")

            # 9. 显示图像
            if config.SHOW_WINDOWS:
                # 绘制 ROI 区域
                cv.polylines(processed_frame, detector.vertices,
                             isClosed=True, color=(255, 0, 0), thickness=2)

                # 显示 FPS
                if config.PRINT_FPS and (time.time() - start_time) > 0:
                    current_fps = frame_count / (time.time() - start_time)
                    cv.putText(processed_frame,
                               f"FPS {current_fps:.1f}",
                               (10, 30),
                               cv.FONT_HERSHEY_SIMPLEX, 1,
                               (0, 255, 0), 2)

                # 显示舵机值
                cv.putText(processed_frame,
                           f"Servo: {servo_position}",
                           (10, 65),
                           cv.FONT_HERSHEY_SIMPLEX, 0.7,
                           (255, 255, 0), 2)

                cv.imshow('Lane Keeping System', processed_frame)
                cv.moveWindow('Lane Keeping System', 720, 300)

            # 10. 帧率控制
            key = cv.waitKey(1) & 0xFF
            if key == 27:  # ESC
                print("[LKS] 用户按下 ESC，退出")
                break
            elif key == ord('s'):
                # 按 's' 键保存当前帧
                filename = os.path.join(config.WORK_DIR,
                                        f"frame_{frame_count:04d}.jpg")
                cv.imwrite(filename, processed_frame)
                print(f"[LKS] 已保存: {filename}")
            elif key == ord(' '):
                # 按空格键紧急停车/恢复
                with _chassis_lock:
                    if _chassis_state['motor'] != 0.0:
                        _chassis_state['motor'] = 0.0
                        _chassis_state['servo'] = config.SERVO_CENTER
                        print("[LKS] 空格键: 紧急停车")
                    else:
                        _chassis_state['motor'] = config.MOTOR_DUTY_DEFAULT
                        print("[LKS] 空格键: 恢复行驶")

            # 维持目标帧率
            elapsed = time.time() - loop_start
            sleep_time = (1.0 / fps) - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"\n[LKS] 运行错误: {e}")
        import traceback
        traceback.print_exc()
    finally:
        # ---- 清理 ----
        running = False
        cap.release()
        cleanup()
        print(f"\n[LKS] 共处理 {frame_count} 帧")
        print("[LKS] 程序已退出")


if __name__ == '__main__':
    main()
