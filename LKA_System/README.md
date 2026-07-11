# 车道保持系统 (Lane Keeping System - LKS)

> **适用平台**：NVIDIA Jetson Nano / Ubuntu 18.04 + ROS Noetic  
> **适用硬件**：睿驰科技 (Relaxing Technology) 智能小车实验平台  
> **开发语言**：Python 3.6+

---

## 目录

1. [系统概述](#系统概述)
2. [文件结构](#文件结构)
3. [硬件连接](#硬件连接)
4. [环境配置](#环境配置)
5. [快速启动](#快速启动)
6. [配置说明](#配置说明)
7. [系统架构](#系统架构)
8. [核心算法](#核心算法)
9. [传感器模块](#传感器模块)
10. [常见问题](#常见问题)

---

## 系统概述

本系统为基于视觉的车道保持辅助系统（Lane Keeping Assist），通过 USB 摄像头实时采集道路图像，利用图像处理算法（灰度化 → 高斯滤波 → Canny 边缘检测 → ROI 截取 → 霍夫变换直线检测 → 角度滤波 → 车道线拟合）识别车道线，计算车辆相对车道中心的横向偏差，并将偏差转换为舵机 PWM 控制信号，通过串口发送到底盘控制板，实现小车的自动车道保持功能。

### 核心功能

- ✅ 实时车道线检测（基于霍夫变换）
- ✅ 转向舵机自动控制
- ✅ PID 式平滑转向控制
- ✅ 超时保护（通信中断自动停车）
- ✅ 可调节参数滑块（OpenCV Trackbar）
- ✅ 可选超声波避障
- ✅ 可选 IMU 姿态感知
- ✅ 可选 GPS 定位记录
- ✅ 可选激光测距

---

## 文件结构

```
LKA_System/
├── README.md              # 本说明文档
├── config.py              # 全局配置文件（所有可调参数）
├── lane_detector.py       # 车道检测模块（图像处理 + 车道线拟合）
├── chassis_control.py     # 底盘控制模块（串口通信 + 电机/舵机控制）
├── sensor_utils.py        # 传感器工具模块（IMU/超声波/GPS/激光）
├── lks_main.py            # 主程序（系统调度与传感器融合）
└── start.sh               # 一键启动脚本
```

### 各模块职责

| 文件 | 职责 |
|------|------|
| `config.py` | 集中管理所有可调参数：图像处理阈值、串口路径、舵机范围、传感器开关等 |
| `lane_detector.py` | `LaneDetector` 类：摄像头图像 → 灰度 → 滤波 → Canny → ROI → 霍夫直线 → 角度滤波 → 左右车道线分离 → 偏差计算 |
| `chassis_control.py` | `Motor` / `Servo` / `ChassisController` 类：串口数据包封装、电机占空比控制、舵机PWM控制、底盘反馈解析 |
| `sensor_utils.py` | `IMUSensor` / `UltrasonicSensor` / `GPSSensor` / `LaserSensor` 类：各传感器的驱动与数据解析 |
| `lks_main.py` | 系统主循环：摄像头采集 → 车道检测 → 舵机换算 → 避障检查 → 串口发送，多线程传感器读取 |
| `start.sh` | Bash 启动脚本：检查依赖、设置权限、启动主程序 |

---

## 硬件连接

| 设备 | 接口类型 | 设备路径/引脚 | 说明 |
|------|---------|-------------|------|
| USB 摄像头 | USB | `/dev/video0` (index=0) | 用于采集道路图像 |
| 底盘控制板 | 串口 (UART) | `/dev/ttyTHS1` | 波特率 115200 |
| **（可选）IMU (JY61)** | USB 串口 | `/dev/ttyUSB0` | 波特率 115200 |
| **（可选）IMU (JY901)** | USB 串口 | `/dev/ttyUSB0` | 波特率 9600 |
| **（可选）超声波×2** | GPIO | 左 Trig=37 Echo=38<br>右 Trig=31 Echo=33 | BOARD 编码 |
| **（可选）GPS** | USB 串口 | `/dev/ttyUSB*` | 波特率 9600 |
| **（可选）激光测距** | USB 串口 | `/dev/ttyACM0` | 波特率 921600 |

> ⚠️ **注意**：如果设备路径与上表不符，请在 `config.py` 中修改对应参数。

---

## 环境配置

### 1. 系统依赖

```bash
# 更新包管理器
sudo apt update

# 安装 Python 依赖
pip3 install numpy opencv-python pyserial

# Jetson Nano GPIO（仅启用超声波时需要）
# Jetson.GPIO 通常在 JetPack 中预装
sudo pip3 install Jetson.GPIO
```

### 2. 串口权限设置

```bash
# 设置底盘控制串口权限
sudo chmod 666 /dev/ttyTHS1

# （可选）设置其他串口权限
sudo chmod 666 /dev/ttyUSB0
sudo chmod 666 /dev/ttyACM0
```

### 3. 部署文件

```bash
# 将整个 LKA_System 文件夹复制到 Jetson Nano
scp -r LKA_System/ rtech@<jetson_nano_ip>:/home/rtech/

# SSH 登录
ssh rtech@<jetson_nano_ip>

# 进入工作目录
cd /home/rtech/LKA_System
```

---

## 快速启动

### 方式一：一键启动（推荐）

```bash
cd ~/LKA_System
bash start.sh
```

### 方式二：手动启动

```bash
cd ~/LKA_System
python3 lks_main.py
```

### 运行时操作

| 按键 | 功能 |
|------|------|
| `ESC` | 退出程序 |
| `空格键` | 紧急停车 / 恢复行驶 |
| `s` | 保存当前帧画面 |
| `Ctrl+C` | 安全退出 |

### 运行时窗口

| 窗口名称 | 位置 | 内容 |
|----------|------|------|
| `adjust` | (0, 0) | 参数调节滑块 |
| `Gray image` | (390, 0) | 灰度图 |
| `Blur image` | (720, 0) | 高斯滤波结果 |
| `Canny image` | (1050, 0) | Canny 边缘检测结果 |
| `ROI image` | (390, 300) | ROI 掩膜区域 |
| `Lane Keeping System` | (720, 300) | 最终处理结果（含车道线标注+FPS+舵机值） |

### 画面元素说明

| 元素 | 颜色 | 含义 |
|------|------|------|
| 红色圆点 🔴 | 红色 | 图像中线的参考点 |
| 黄色圆点 🟡 | 黄色 | 车道线的估算位置 |
| 绿色线段 🟢 | 绿色 | 识别到的车道线 |
| 蓝色梯形 🔵 | 蓝色 | ROI 感兴趣区域边界 |

---

## 配置说明

所有可调参数集中在 `config.py` 中，按功能分为以下部分：

### 摄像头参数

```python
CAMERA_INDEX = 0          # 0=内置摄像头, 1=外接USB摄像头
CAMERA_WIDTH = 320        # 图像宽度
CAMERA_HEIGHT = 240       # 图像高度
```

### 图像处理参数

```python
GAUSSIAN_KERNEL_SIZE = 3  # 高斯核大小（奇数）
CANNY_LOW_THRESHOLD = 68  # Canny 低阈值
HOUGH_THRESHOLD = 40      # 霍夫变换累加阈值
HOUGH_MIN_LINE_LEN = 20   # 最小线段长度
HOUGH_MAX_LINE_GAP = 10   # 最大断裂长度
```

### 舵机控制参数

```python
SERVO_MIN = 1000          # 舵机最小值（左转极限）
SERVO_MAX = 2000          # 舵机最大值（右转极限）
SERVO_CENTER = 1500       # 舵机中位（直行）
```

### 底盘控制参数

```python
MOTOR_DUTY_DEFAULT = 0.09 # 默认占空比（0.0~0.2）
CHASSIS_SERIAL_PORT = "/dev/ttyTHS1"
CHASSIS_BAUD_RATE = 115200
```

### 传感器开关

```python
ENABLE_IMU = False        # 是否启用 IMU
ENABLE_ULTRASONIC = False # 是否启用超声波避障
ENABLE_GPS = False        # 是否启用 GPS
ENABLE_LASER = False      # 是否启用激光测距
```

---

## 系统架构

```
┌───────────────────────────────────────────────────────────────┐
│                        lks_main.py                           │
│                     （系统主循环 + 调度器）                      │
├───────────────────────────────────────────────────────────────┤
│                                                               │
│  ┌──────────┐   ┌─────────────────┐   ┌──────────────────┐   │
│  │ Camera   │   │  LaneDetector   │   │  servo_position  │   │
│  │ (USB)    │──▶│  .process()     │──▶│  error_to_servo  │   │
│  │ BGR 320  │   │  灰度→边缘→ROI  │   │  _position()    │   │
│  │ ×240     │   │  →霍夫→拟合     │   │  偏差→PWM        │   │
│  └──────────┘   └─────────────────┘   └────────┬─────────┘   │
│                                                 │              │
│                                        ┌────────▼──────────┐  │
│                                        │ ChassisController │  │
│                                        │  .send_command()  │  │
│                                        │  串口→底盘控制板    │  │
│                                        └───────────────────┘  │
│                                                               │
│  ┌──────────────────────────────────────────────────────┐     │
│  │  传感器线程 (sensor_read_thread, 10Hz)                │     │
│  │  ┌──────┐ ┌───────────┐ ┌──────┐ ┌────────┐         │     │
│  │  │ IMU  │ │Ultrasonic │ │ GPS  │ │ Laser  │         │     │
│  │  └──────┘ └───────────┘ └──────┘ └────────┘         │     │
│  └──────────────────────────────────────────────────────┘     │
│                                                               │
└───────────────────────────────────────────────────────────────┘
```

### 数据流

```
摄像头帧 → LaneDetector.process()
  ├── grayscale()          → 灰度图
  ├── gaussian_blur()      → 高斯滤波
  ├── canny_edge()         → Canny 边缘检测
  ├── region_of_interest() → ROI 梯形截取
  ├── hough_lines()        → 霍夫变换直线检测
  ├── bypass_angle_filter()→ 角度滤波 (20°~80°)
  └── draw_lines()         → 左右车道线分离 + 偏差计算
        │
        ▼
  error_to_servo_position()  → 偏差(px) → 舵机PWM值
        │
        ▼
  ChassisController.send_command()  → 串口发送
        │
        ▼
  底盘控制板 → 舵机 + 电机
```

---

## 核心算法

### 1. 车道线检测流程

```
┌──────┐    ┌──────┐    ┌──────┐    ┌──────┐    ┌──────┐    ┌──────┐
│ 原始  │───▶│ 灰度  │───▶│ 高斯  │───▶│Canny │───▶│ ROI  │───▶│ 霍夫  │
│ 图像  │    │ 转换  │    │ 滤波  │    │ 边缘  │    │ 截取  │    │ 变换  │
└──────┘    └──────┘    └──────┘    └──────┘    └──────┘    └──────┘
                                                               │
                                                    ┌──────────┘
                                                    ▼
                    ┌──────┐    ┌──────┐    ┌──────┐    ┌──────┐
                    │ 输出  │◀───│ 融合  │◀───│ 车道线 │◀───│ 角度  │
                    │       │    │      │    │ 拟合   │    │ 滤波  │
                    └──────┘    └──────┘    └──────┘    └──────┘
```

### 2. 车道线拟合方法

- **斜率分离**：斜率为正 → 右车道线，斜率为负 → 左车道线
- **中位数拟合**：对左右车道线分别取斜率和截距的中位数，消除离群值
- **单侧推算**：仅检测到一侧车道线时，根据该侧车道线位置推算转向角度

### 3. 偏差计算公式

- 双侧车道线均检测到时：
  ```
  lane_center = (左线交点 + 右线交点) / 2
  error = 图像中线 - lane_center
  ```

- 仅检测到左车道线（需右转）：
  ```
  error = -0.7 × (中线 - 左线交点) + 65
  ```

- 仅检测到右车道线（需左转）：
  ```
  error = 0.7 × (中线 - 右线交点) + 30
  ```

### 4. 舵机 PWM 换算

```
servo_position = K × error + B

其中:
  K = (SERVO_MAX - SERVO_CENTER) / ERROR_RANGE × 1.1
  B = SERVO_MAX - K × ERROR_RANGE
  error ∈ [-40, 40] 像素（限幅后）
  servo_position ∈ [1000, 2000]
```

### 5. 转向平滑滤波

```
output = α × current + (1 - α) × previous
where α = 0.6（可调节）
```

---

## 传感器模块

### IMU (JY61/JY901)

可选模块，启用后可在后台持续读取三轴加速度、角速度和角度数据。

```python
# config.py
ENABLE_IMU = True
IMU_SERIAL_PORT = "/dev/ttyUSB0"
IMU_BAUD_RATE = 115200  # JY61=115200, JY901=9600
```

### 超声波避障 (YB-MVU04)

可选模块，启用后在检测到障碍物距离小于 `OBSTACLE_THRESHOLD_CM`（默认 30cm）时触发紧急停车。

```python
# config.py
ENABLE_ULTRASONIC = True
OBSTACLE_THRESHOLD_CM = 30.0
```

### GPS 定位

可选模块，启用后在后台持续解析 `$GNGGA` 语句，输出经纬度、海拔、卫星数等信息。

```python
# config.py
ENABLE_GPS = True
```

### 激光测距 (TFmini)

可选模块，通过串口读取前向目标距离。

```python
# config.py
ENABLE_LASER = True
```

---

## 常见问题

### Q1: 摄像头无法打开？

```bash
# 查看可用摄像头设备
ls /dev/video*

# 尝试修改 config.py 中的索引
CAMERA_INDEX = 0   # 或 1, 2
```

### Q2: 串口无法打开？

```bash
# 查看可用串口
ls /dev/tty*

# 检查权限
sudo chmod 666 /dev/ttyTHS1
sudo chmod 666 /dev/ttyUSB0

# 检查是否被占用
lsof /dev/ttyTHS1
```

### Q3: 车道线识别效果不好？

- 调节 OpenCV 窗口中的滑块参数（binary_value, canny_low_threshold, hof_threshold 等）
- 修改 `config.py` 中的 ROI 顶点坐标以适配实际道路场景
- 调整角度滤波阈值 `ANGLE_LOW_THRESHOLD` / `ANGLE_HIGH_THRESHOLD`

### Q4: 小车转向过猛或过慢？

- 调整 `config.py` 中的 `MAX_ERROR`（偏差限幅）
- 调整 `lks_main.py` 中的 `ALPHA` 平滑系数
- 调整 `SERVO_K` 换算系数

### Q5: 程序报 ImportError？

```bash
# 安装缺失的依赖
pip3 install numpy opencv-python pyserial

# 超声波需要 Jetson.GPIO
sudo pip3 install Jetson.GPIO
```

### Q6: 如何在 ROS 环境下使用？

本系统为纯 Python 实现，不依赖 ROS 运行时。如需与 ROS 节点通信（如激光雷达 SLAM），可在 `lks_main.py` 中添加 ROS 发布/订阅逻辑。

---

## 技术支持

- **公司**：睿驰科技 (Relaxing Technology Chongqing Co., Ltd.)
- **官网**：http://www.relaxingtechnology.com/
- **邮箱**：relaxingtech@qq.com
