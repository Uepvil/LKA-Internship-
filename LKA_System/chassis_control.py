#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
底盘控制模块 (Chassis Control)
================================
通过串口与底盘控制板通信，控制驱动电机和转向舵机。

通信协议:
    数据包格式:
    [0xFF] [符号位] [电机2字节LE] [舵机2字节LE] [模式1字节] [大灯1字节] [0xFE]

    符号位: 0x00=正转, 0x01=反转
    模式:   0x00=阿克曼, 0x01=四轮异向, 0x02=四轮同向
    大灯:   0x00=关, 0x01=开

反馈数据 (14字节):
    包含轮速、舵机值、转向模式、灯光状态、VESC转速等信息。
"""

import serial
import math
import time
import os

import config


class Motor:
    """
    驱动电机控制类

    支持三种控制方式:
    - writeDuty(duty): 直接设置占空比 (float, 0.0 ~ 0.2)
    - writeRPM(rpm): 设置目标转速 (int, 900 ~ 2500)
    - writeVelocity(velocity): 设置线速度 (float, m/s)，自动换算为占空比

    内置超时保护: 超过 MOTOR_TIMEOUT 秒未更新则自动停止。
    """

    def __init__(self):
        self.motor = 0.0
        self.last_update_time = time.time()

    @staticmethod
    def _vel2duty(vel: float) -> float:
        """线速度 → 占空比转换"""
        rpm = vel * 60.0 * config.TRANS_RATIO / (2.0 * math.pi * config.WHEEL_RADIUS)
        if rpm > 0:
            duty = (abs(rpm) - 100) * 0.11 / 1200.0 + 0.01
        else:
            duty = -((abs(rpm) - 100) * 0.11 / 1200.0 + 0.01)
        return duty

    def writeDuty(self, duty: float):
        """设置占空比"""
        self.motor = duty
        self.last_update_time = time.time()

    def writeRPM(self, rpm: int):
        """设置转速 (RPM)"""
        self.motor = rpm
        self.last_update_time = time.time()

    def writeVelocity(self, velocity: float):
        """设置线速度 (m/s)"""
        self.motor = self._vel2duty(velocity)
        self.last_update_time = time.time()

    def check_timeout(self):
        """超时保护：超时后自动将电机值归零"""
        if time.time() - self.last_update_time > config.MOTOR_TIMEOUT:
            self.motor = 0.0


class Servo:
    """
    转向舵机控制类

    支持两种控制方式:
    - position_write(position): 直接设置 PWM 位置值 (800 ~ 2200)
    - delta_write(delta): 设置转向角度 (弧度制, -20° ~ +20°)
    """

    def __init__(self):
        self.servo = config.SERVO_CENTER
        self._half_position_range = (config.SERVO_MAX_POSITION - config.SERVO_MIN_POSITION) / 2.0
        # 舵机转向角度范围（弧度）
        self._min_delta = math.radians(-20)
        self._max_delta = math.radians(20)
        self._half_delta_range = (self._max_delta - self._min_delta) / 2.0

    def position_write(self, position: int):
        """直接设置舵机 PWM 位置"""
        self.servo = position

    def delta_write(self, delta: float):
        """
        通过转向角度设置舵机

        Args:
            delta: 转向角（弧度），-20° ~ +20°
        """
        delta = max(self._min_delta, min(self._max_delta, delta))
        self.servo = int(
            ((delta - 0) / self._half_delta_range * self._half_position_range)
            + config.SERVO_CENTER
        )


class ChassisController:
    """
    底盘总控制器

    整合 Motor 和 Servo，通过串口与底盘控制板通信。
    同时从 servo_position.txt 文件读取 LKS 程序计算出的舵机值。
    """

    def __init__(self):
        self.motor = Motor()
        self.servo = Servo()
        self.uart = None
        self._running = False

    def open(self):
        """打开串口连接"""
        try:
            # 先通过 stty 配置串口为 raw 模式，禁用硬件流控
            import subprocess
            port = config.CHASSIS_SERIAL_PORT
            baud = config.CHASSIS_BAUD_RATE

            # 尝试修复串口权限（需要 sudo）
            subprocess.run(
                ['sudo', 'chmod', '666', port],
                stderr=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
            )
            subprocess.run(
                ['stty', '-F', port, str(baud), 'raw', '-echo',
                 '-echoe', '-echok', '-crtscts'],
                stderr=subprocess.DEVNULL,
            )

            self.uart = serial.Serial(
                port,
                baud,
                timeout=5,
                rtscts=False,           # 显式禁用硬件流控
                dsrdtr=False,           # 禁用 DSR/DTR
            )
            self._running = True
            print(f"[Chassis] 串口 {port} 打开成功")
            return True
        except PermissionError:
            print(f"[Chassis] 串口权限不足: {config.CHASSIS_SERIAL_PORT}")
            print(f"[Chassis] 请在终端执行: sudo chmod 666 {config.CHASSIS_SERIAL_PORT}")
            print(f"[Chassis] 或永久修复: sudo usermod -a -G dialout $USER (需重新登录)")
            return False
        except Exception as e:
            print(f"[Chassis] 串口打开失败: {e}")
            return False

    def close(self):
        """关闭串口连接"""
        self._running = False
        if self.uart and self.uart.is_open:
            self.uart.close()
            print("[Chassis] 串口已关闭")

    # ------------------------------------------------------------------
    # 数据包发送
    # ------------------------------------------------------------------

    def _motor_data_encode(self, motor_value):
        """
        电机数据编码

        Args:
            motor_value: float=占空比, int=转速(RPM)

        Returns:
            2字节 little-endian 编码
        """
        if isinstance(motor_value, float):
            motor_value = max(config.MIN_DUTY, min(config.MAX_DUTY, motor_value))
            motor_value = int(motor_value * 100)
        elif isinstance(motor_value, int):
            motor_value = max(config.MIN_RPM, min(config.MAX_RPM, motor_value))
        else:
            raise TypeError("电机值必须为 float (占空比) 或 int (转速)")
        return motor_value.to_bytes(2, byteorder='little')

    def _servo_data_encode(self, servo_value: int) -> bytes:
        """
        舵机数据编码

        Args:
            servo_value: 舵机位置值 (800 ~ 2200)

        Returns:
            2字节 little-endian 编码
        """
        servo_value = max(config.SERVO_MIN_POSITION,
                          min(config.SERVO_MAX_POSITION, servo_value))
        return servo_value.to_bytes(2, byteorder='little')

    def send_command(self, motor_value=None, servo_value=None,
                     scs_mode=None, headlight_on=False):
        """
        发送控制指令到底盘控制板

        数据包格式:
            [0xFF] [符号] [电机2B] [舵机2B] [模式] [大灯] [0xFE]

        Args:
            motor_value: 电机值（float占空比 或 int转速），None=使用上次值
            servo_value: 舵机PWM位置值，None=使用上次值
            scs_mode: 转向模式字节，None=默认阿克曼
            headlight_on: 大灯开关
        """
        if self.uart is None or not self.uart.is_open:
            print("[Chassis] 串口未打开，无法发送指令")
            return

        if motor_value is not None:
            self.motor.writeDuty(motor_value) if isinstance(motor_value, float) \
                else self.motor.writeRPM(motor_value)

        if servo_value is not None:
            self.servo.position_write(servo_value)

        # 确定符号位
        motor_val = self.motor.motor
        if isinstance(motor_val, float):
            sign_byte = b'\x01' if motor_val < 0 else b'\x00'
            abs_motor = abs(motor_val)
        else:
            sign_byte = b'\x01' if motor_val < 0 else b'\x00'
            abs_motor = abs(motor_val)

        # 编码
        motor_bytes = self._motor_data_encode(abs_motor)
        servo_bytes = self._servo_data_encode(self.servo.servo)

        # 模式字节
        if scs_mode is None:
            scs_mode = b'\x00'  # 默认阿克曼

        # 大灯字节
        headlight_byte = b'\x01' if headlight_on else b'\x00'

        # 组装数据包
        packet = (b'\xFF' + sign_byte + motor_bytes + servo_bytes +
                  scs_mode + headlight_byte + b'\xFE')

        try:
            self.uart.write(packet)
            # 每 30 帧打印一次实际发送的数据包（调试用）
            if config.PRINT_SERVO:
                self._debug_count = getattr(self, '_debug_count', 0) + 1
                if self._debug_count % 30 == 1:
                    hex_str = ' '.join(f'{b:02X}' for b in packet)
                    print(f"[Chassis] TX ({len(packet)}B): {hex_str}  "
                          f"servo={self.servo.servo}")
        except Exception as e:
            print(f"[Chassis] 发送失败: {e}")

    # ------------------------------------------------------------------
    # 数据接收与解析
    # ------------------------------------------------------------------

    def receive_data(self):
        """
        接收并解析底盘反馈数据（非阻塞）

        解析14字节反馈包，包含轮速、舵机值、灯光状态等。

        Returns:
            dict: 解析后的数据字典，无数据时返回 None
        """
        if self.uart is None or not self.uart.is_open:
            return None

        if self.uart.in_waiting <= 0:
            return None

        try:
            # 查找帧头 0xFF
            header = self.uart.read(1)
            if header != b'\xff':
                return None

            # 读取剩余13字节
            data = self.uart.read(13)
            if len(data) < 13:
                return None

            # 验证帧尾 0xFE（位于13字节中的第12号索引，即最后一个字节）
            if data[12] != 0xFE:
                return None

            # 解析数据
            rpm_raw = data[0] * 256 + data[1]
            scs_raw = data[2] * 256 + data[3]

            # 转速符号
            if data[8] == 1:
                rpm_raw = -rpm_raw

            # 转向模式
            mode_map = {0: '阿克曼转向', 1: '四轮异向', 2: '四轮同向'}
            scs_mode_str = mode_map.get(data[4], '未知')

            # 转向灯
            turn_map = {0: '关闭', 1: '右转', 2: '左转'}
            turn_light = turn_map.get(data[5], '未知')

            # 灯光状态
            headlight = '开启' if data[6] == 1 else '关闭'
            taillight = '开启' if data[7] == 1 else '关闭'

            # VESC 转速
            vesc_rpm = data[9] * 256 + data[10]
            if data[11] == 1:
                vesc_rpm = -vesc_rpm

            # 计算车速
            car_speed = (rpm_raw * 2 * math.pi * config.WHEEL_RADIUS) / \
                        (60 * config.TRANS_RATIO)

            return {
                'rpm': rpm_raw,
                'servo': scs_raw,
                'scs_mode': scs_mode_str,
                'turn_light': turn_light,
                'headlight': headlight,
                'taillight': taillight,
                'vesc_rpm': vesc_rpm,
                'car_speed': car_speed,
            }

        except Exception as e:
            print(f"[Chassis] 接收数据解析错误: {e}")
            return None

    # ------------------------------------------------------------------
    # 便捷控制方法
    # ------------------------------------------------------------------

    def set_speed(self, duty: float):
        """设置行驶速度（占空比）"""
        self.motor.writeDuty(duty)

    def set_steering(self, position: int):
        """设置转向（舵机PWM值）"""
        self.servo.position_write(position)

    def emergency_stop(self):
        """紧急停车：电机占空比置零"""
        self.motor.writeDuty(0.0)
        self.send_command(motor_value=0.0)
        print("[Chassis] !! 紧急停车 !!")

    # ------------------------------------------------------------------
    # 从文件读取舵机值（与LKS程序协作）
    # ------------------------------------------------------------------

    def read_servo_from_file(self) -> int:
        """
        从 servo_position.txt 读取 LKS 程序计算出的舵机值

        Returns:
            舵机位置值，文件不存在或读取失败时返回中位值
        """
        filepath = config.SERVO_POSITION_FILE_PATH

        if not os.path.exists(filepath):
            # 创建默认文件
            os.makedirs(os.path.dirname(filepath), exist_ok=True)
            with open(filepath, 'w') as f:
                f.write(str(config.SERVO_CENTER))
            return config.SERVO_CENTER

        try:
            with open(filepath, 'r') as f:
                value = int(f.read().strip())
                if config.SERVO_MIN_POSITION <= value <= config.SERVO_MAX_POSITION:
                    return value
                else:
                    print(f"[Chassis] 舵机值 {value} 超出范围，使用中位值")
                    return config.SERVO_CENTER
        except (ValueError, IOError) as e:
            print(f"[Chassis] 读取舵机文件失败: {e}")
            return config.SERVO_CENTER


def open_serial(port=None, baud_rate=None):
    """
    打开串口的便捷函数

    Args:
        port: 串口路径，默认使用配置值
        baud_rate: 波特率，默认使用配置值

    Returns:
        serial.Serial 对象，失败返回 None
    """
    if port is None:
        port = config.CHASSIS_SERIAL_PORT
    if baud_rate is None:
        baud_rate = config.CHASSIS_BAUD_RATE

    try:
        uart = serial.Serial(port, baud_rate, timeout=5)
        print(f"[Serial] {port} @ {baud_rate} bps 打开成功")
        return uart
    except Exception as e:
        print(f"[Serial] 打开失败 ({port}): {e}")
        return None
