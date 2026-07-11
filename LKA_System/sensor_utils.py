#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
传感器工具模块 (Sensor Utilities)
====================================
提供 IMU、超声波、GPS、激光测距传感器等外围传感器的数据读取功能。

注意: 这些传感器为可选模块，默认不启用。
      如需启用，请在 config.py 中将对应的 ENABLE_* 设为 True。
"""

import time
import math

import config


# ============================================================================
# IMU 传感器 (JY61 / JY901)
# ============================================================================

class IMUSensor:
    """
    维特智能 JY61/JY901 IMU 传感器读取类

    通过串口读取加速度、角速度、角度数据。

    数据协议:
        每包11字节: [0x55] [指令] [数据8B] [校验和]
        0x55 0x51 → 加速度
        0x55 0x52 → 角速度
        0x55 0x53 → 角度

    Usage:
        imu = IMUSensor('/dev/ttyUSB0', 115200)
        imu.open()
        data = imu.read()  # 返回 {'acc': (x,y,z), 'gyro': (x,y,z), 'angle': (x,y,z)}
        imu.close()
    """

    def __init__(self, port=None, baud_rate=None):
        import serial
        self.serial = serial

        self.port = port or config.IMU_SERIAL_PORT
        self.baud_rate = baud_rate or config.IMU_BAUD_RATE
        self._ser = None
        self._running = False

        # 数据缓存
        self.acc = (0.0, 0.0, 0.0)      # 加速度 (g)
        self.gyro = (0.0, 0.0, 0.0)     # 角速度 (°/s)
        self.angle = (0.0, 0.0, 0.0)    # 角度 (°)

        # 状态机变量
        self._frame_state = 0
        self._byte_num = 0
        self._check_sum = 0
        self._acc_data = [0.0] * 8
        self._gyro_data = [0.0] * 8
        self._angle_data = [0.0] * 8

    def open(self):
        """打开 IMU 串口"""
        try:
            self._ser = self.serial.Serial(self.port, self.baud_rate, timeout=0.5)
            self._running = True
            print(f"[IMU] {self.port} 打开成功")
            return True
        except Exception as e:
            print(f"[IMU] 打开失败: {e}")
            return False

    def close(self):
        """关闭 IMU 串口"""
        self._running = False
        if self._ser and self._ser.is_open:
            self._ser.close()

    def _parse_packet(self, data_bytes):
        """解析一帧 IMU 数据"""
        for data in data_bytes:
            if self._frame_state == 0:
                if data == 0x55 and self._byte_num == 0:
                    self._check_sum = data
                    self._byte_num = 1
                    continue
                elif data == 0x51 and self._byte_num == 1:
                    self._check_sum += data
                    self._frame_state = 1
                    self._byte_num = 2
                elif data == 0x52 and self._byte_num == 1:
                    self._check_sum += data
                    self._frame_state = 2
                    self._byte_num = 2
                elif data == 0x53 and self._byte_num == 1:
                    self._check_sum += data
                    self._frame_state = 3
                    self._byte_num = 2

            elif self._frame_state == 1:  # 加速度
                if self._byte_num < 10:
                    self._acc_data[self._byte_num - 2] = data
                    self._check_sum += data
                    self._byte_num += 1
                else:
                    if data == (self._check_sum & 0xFF):
                        self.acc = self._decode_acc(self._acc_data)
                    self._check_sum = 0
                    self._byte_num = 0
                    self._frame_state = 0

            elif self._frame_state == 2:  # 角速度
                if self._byte_num < 10:
                    self._gyro_data[self._byte_num - 2] = data
                    self._check_sum += data
                    self._byte_num += 1
                else:
                    if data == (self._check_sum & 0xFF):
                        self.gyro = self._decode_gyro(self._gyro_data)
                    self._check_sum = 0
                    self._byte_num = 0
                    self._frame_state = 0

            elif self._frame_state == 3:  # 角度
                if self._byte_num < 10:
                    self._angle_data[self._byte_num - 2] = data
                    self._check_sum += data
                    self._byte_num += 1
                else:
                    if data == (self._check_sum & 0xFF):
                        self.angle = self._decode_angle(self._angle_data)
                    self._check_sum = 0
                    self._byte_num = 0
                    self._frame_state = 0

    @staticmethod
    def _decode_acc(data):
        """解码加速度数据 → g"""
        k = 16.0
        x = (data[1] << 8 | data[0]) / 32768.0 * k
        y = (data[3] << 8 | data[2]) / 32768.0 * k
        z = (data[5] << 8 | data[4]) / 32768.0 * k
        if x >= k: x -= 2 * k
        if y >= k: y -= 2 * k
        if z >= k: z -= 2 * k
        return (x, y, z)

    @staticmethod
    def _decode_gyro(data):
        """解码角速度数据 → °/s"""
        k = 2000.0
        x = (data[1] << 8 | data[0]) / 32768.0 * k
        y = (data[3] << 8 | data[2]) / 32768.0 * k
        z = (data[5] << 8 | data[4]) / 32768.0 * k
        if x >= k: x -= 2 * k
        if y >= k: y -= 2 * k
        if z >= k: z -= 2 * k
        return (x, y, z)

    @staticmethod
    def _decode_angle(data):
        """解码角度数据 → °"""
        k = 180.0
        x = (data[1] << 8 | data[0]) / 32768.0 * k
        y = (data[3] << 8 | data[2]) / 32768.0 * k
        z = (data[5] << 8 | data[4]) / 32768.0 * k
        if x >= k: x -= 2 * k
        if y >= k: y -= 2 * k
        if z >= k: z -= 2 * k
        return (x, y, z)

    def read(self):
        """
        读取一帧 IMU 数据

        Returns:
            dict: {'acc': (x,y,z), 'gyro': (x,y,z), 'angle': (x,y,z)}
                  无数据时返回 None
        """
        if not self._running or self._ser is None:
            return None

        try:
            raw = self._ser.read(33)
            if raw:
                self._parse_packet(raw)
                return {
                    'acc': self.acc,
                    'gyro': self.gyro,
                    'angle': self.angle,
                }
        except Exception:
            pass
        return None


# ============================================================================
# 超声波传感器 (YB-MVU04)
# ============================================================================

class UltrasonicSensor:
    """
    超声波测距传感器 (YB-MVU04)

    通过 GPIO 引脚控制，利用超声波飞行时间计算距离。

    Usage:
        ultra = UltrasonicSensor(trig_pin=37, echo_pin=38, unit='cm')
        distance = ultra.detect()  # 返回距离值
    """

    # 有效引脚列表 (BOARD 编码)
    BOARD_PINS = (7, 11, 12, 13, 15, 16, 18, 19, 21, 22, 23, 24,
                  26, 29, 31, 32, 33, 35, 36, 37, 38, 40)
    BCM_PINS = (4, 17, 18, 27, 22, 23, 24, 10, 25, 9, 11, 8,
                7, 5, 6, 12, 13, 19, 16, 26, 20, 21)

    def __init__(self, trig_pin: int, echo_pin: int, unit: str = "cm"):
        """
        Args:
            trig_pin: 触发引脚编号
            echo_pin: 回响引脚编号
            unit: 距离单位 ("mm", "cm", "m")
        """
        import Jetson.GPIO as GPIO
        self.GPIO = GPIO

        if trig_pin == echo_pin:
            raise ValueError("trig_pin 和 echo_pin 不能相同")

        self.trig_pin = trig_pin
        self.echo_pin = echo_pin
        self.unit = unit

        self.GPIO.setmode(self.GPIO.BOARD)
        self.GPIO.setup(self.trig_pin, self.GPIO.OUT)
        self.GPIO.setup(self.echo_pin, self.GPIO.IN)

    def detect(self) -> float:
        """
        执行一次距离检测

        Returns:
            距离值（单位由 unit 参数决定）
        """
        # 发送 10μs 触发脉冲
        self.GPIO.output(self.trig_pin, self.GPIO.HIGH)
        time.sleep(0.00001)
        self.GPIO.output(self.trig_pin, self.GPIO.LOW)

        # 等待回响起始
        timeout = 1000
        while self.GPIO.input(self.echo_pin) == self.GPIO.LOW and timeout > 0:
            timeout -= 1
        t_rise = time.time()

        # 等待回响结束
        timeout = 1000
        while self.GPIO.input(self.echo_pin) == self.GPIO.HIGH and timeout > 0:
            timeout -= 1
        t_fall = time.time()

        # 距离 = 时间 * 声速 / 2（往返）
        distance_cm = (t_fall - t_rise) * 340.0 / 2.0 * 100.0

        if self.unit == "mm":
            return distance_cm * 10.0
        elif self.unit == "m":
            return distance_cm * 0.01
        else:
            return distance_cm

    def cleanup(self):
        """清理 GPIO"""
        self.GPIO.cleanup()


# ============================================================================
# GPS 传感器
# ============================================================================

class GPSSensor:
    """
    GPS 传感器读取类

    解析 NMEA $GNGGA 语句，输出经纬度、海拔等信息。

    Usage:
        gps = GPSSensor('/dev/ttyUSB0', 9600)
        if gps.open():
            data = gps.read()  # 返回解析后的字典
    """

    def __init__(self, port=None, baud_rate=None):
        import serial
        self.serial = serial

        self.port = port or config.GPS_SERIAL_PORT
        self.baud_rate = baud_rate or config.GPS_BAUD_RATE
        self._ser = None

    def open(self):
        """打开 GPS 串口"""
        try:
            # 尝试匹配 /dev/ttyUSB*
            import glob
            ports = glob.glob('/dev/ttyUSB*')
            if ports:
                self.port = ports[0]
            self._ser = self.serial.Serial(self.port, self.baud_rate, timeout=1)
            print(f"[GPS] {self.port} 打开成功")
            return True
        except Exception as e:
            print(f"[GPS] 打开失败: {e}")
            return False

    def close(self):
        """关闭 GPS 串口"""
        if self._ser and self._ser.is_open:
            self._ser.close()

    def read(self):
        """
        读取并解析一条 $GNGGA 语句

        Returns:
            dict: 包含时间、经纬度、海拔等字段，无数据时返回 None
        """
        if self._ser is None or not self._ser.is_open:
            return None

        try:
            line = str(self._ser.readline())
            if not line.startswith('$GNGGA'):
                return None

            parts = line.split(',')
            if len(parts) < 12:
                return None

            # 时间
            hour = float(parts[1][:2]) + 8  # UTC → 北京时间
            minute = parts[1][2:4]
            second = parts[1][4:6]

            # 经纬度
            lat_deg = float(parts[2][:2])
            lat_min = float(parts[2][2:4])
            latitude = lat_deg + lat_min / 60.0

            lon_deg = float(parts[4][:3])
            lon_min = float(parts[4][3:5])
            longitude = lon_deg + lon_min / 60.0

            return {
                'time': f'{int(hour):02d}:{minute}:{second}',
                'latitude': latitude,
                'lat_dir': parts[3],
                'longitude': longitude,
                'lon_dir': parts[5],
                'altitude': float(parts[9]) if parts[9] else 0.0,
                'state': float(parts[6]) if parts[6] else 0,
                'satellites': float(parts[7]) if parts[7] else 0,
                'hdop': float(parts[8]) if parts[8] else 0,
            }
        except Exception as e:
            print(f"[GPS] 解析错误: {e}")
            return None


# ============================================================================
# 激光测距传感器
# ============================================================================

class LaserSensor:
    """
    TFmini / 类似激光测距传感器

    通过串口读取距离和信号强度。

    Usage:
        laser = LaserSensor()
        if laser.open():
            dist, strength = laser.read()
    """

    def __init__(self, port=None, baud_rate=None):
        import serial
        self.serial = serial

        self.port = port or config.LASER_SERIAL_PORT
        self.baud_rate = baud_rate or config.LASER_BAUD_RATE
        self._ser = None

    def open(self):
        """打开激光传感器串口"""
        try:
            self._ser = self.serial.Serial(self.port, self.baud_rate, timeout=5)
            print(f"[Laser] {self.port} 打开成功")
            return True
        except Exception as e:
            print(f"[Laser] 打开失败: {e}")
            return False

    def close(self):
        """关闭串口"""
        if self._ser and self._ser.is_open:
            self._ser.close()

    def read(self):
        """
        读取一帧激光测距数据

        Returns:
            (id, distance_m, signal_strength): 目标ID、距离(米)、信号强度
            无效数据时返回 (None, None, None)
        """
        if self._ser is None or not self._ser.is_open:
            return None, None, None

        try:
            data = list(self._ser.read(16))
            if len(data) < 16:
                return None, None, None

            # 验证协议头 0x57 0x00
            if data[0] != 0x57 or data[1] != 0x00:
                return None, None, None

            # 校验和
            if sum(data[:-1]) & 0xFF != data[-1]:
                return None, None, None

            obj_id = data[3]
            distance = (data[8] + (data[9] << 8) + (data[10] << 16)) / 1000.0
            signal = data[12] + (data[13] << 8)

            return obj_id, distance, signal

        except Exception as e:
            print(f"[Laser] 读取错误: {e}")
            return None, None, None


# ============================================================================
# 传感器管理工具函数
# ============================================================================

def print_sensor_status():
    """打印当前启用的传感器状态"""
    print("=" * 50)
    print("  传感器状态")
    print("=" * 50)
    sensors = [
        ("摄像头", True),
        ("IMU", config.ENABLE_IMU),
        ("超声波", config.ENABLE_ULTRASONIC),
        ("GPS", config.ENABLE_GPS),
        ("激光测距", config.ENABLE_LASER),
        ("底盘控制", True),
    ]
    for name, enabled in sensors:
        status = "✓ 启用" if enabled else "✗ 禁用"
        print(f"  {name:12s} : {status}")
    print("=" * 50)
