#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
舵机控制 — 独立诊断脚本
=========================
电机能转但舵机不动 → 需要逐一排查可能原因。

测试项目:
    A. 当前协议发包（验证基础通信）
    B. 切换转向模式 (scs_mode: 0/1/2)
    C. 扩展舵机范围 [500, 2500]（排除范围限幅问题）
    D. 阻塞读取反馈数据（确认底盘板是否回复）
    E. 发送"纯舵机包"（motor=0，仅控制舵机）

使用方法:
    sudo python3 servo_test.py
"""

import serial
import time
import sys
import os

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import config


def build_packet(motor_val, servo_val, scs_mode=b'\x00', headlight=b'\x00'):
    """组装数据包 — 与原始 send_data_import 逐字节一致"""
    # 电机符号位 + 取绝对值
    if motor_val < 0:
        sign = b'\x01'
        abs_val = -motor_val
    else:
        sign = b'\x00'
        abs_val = motor_val

    # 电机编码 (与原始 motor_data_deal 一致)
    if isinstance(abs_val, float):
        abs_val = max(config.MIN_DUTY, min(config.MAX_DUTY, abs_val))
        motor_bytes = int(abs_val * 100).to_bytes(2, byteorder='little')
    else:
        abs_val = max(config.MIN_RPM, min(config.MAX_RPM, int(abs_val)))
        motor_bytes = abs_val.to_bytes(2, byteorder='little')

    # 舵机编码 (与原始 scs_data_deal 一致)
    sv = int(servo_val)
    servo_bytes = sv.to_bytes(2, byteorder='little')

    # 组装: [FF] [sign] [motor_2B] [servo_2B] [mode] [headlight] [FE]
    return b'\xFF' + sign + motor_bytes + servo_bytes + scs_mode + headlight + b'\xFE'


def try_read_feedback(uart, timeout=0.5):
    """尝试读取底盘板反馈（阻塞模式，用于诊断）"""
    t0 = time.time()
    while time.time() - t0 < timeout:
        if uart.in_waiting >= 14:
            data = uart.read(14)
            if len(data) == 14 and data[0] == 0xFF and data[13] == 0xFE:
                rpm = data[1] * 256 + data[2]
                servo = data[3] * 256 + data[4]
                mode = data[5]
                if data[9] == 1:
                    rpm = -rpm
                return {'rpm': rpm, 'servo': servo, 'mode': mode, 'raw': data}
        time.sleep(0.001)
    return None


def main():
    print("=" * 60)
    print("  舵机通信 — 深度诊断")
    print("=" * 60)

    port = config.CHASSIS_SERIAL_PORT
    baud = config.CHASSIS_BAUD_RATE

    # 打开串口
    import subprocess
    subprocess.run(['sudo', 'chmod', '666', port],
                   stderr=subprocess.DEVNULL, stdout=subprocess.DEVNULL)
    subprocess.run(['stty', '-F', port, str(baud), 'raw', '-echo',
                    '-crtscts'], stderr=subprocess.DEVNULL)

    try:
        uart = serial.Serial(port, baud, timeout=2, rtscts=False, dsrdtr=False)
    except Exception as e:
        print(f"[FAIL] {e}")
        sys.exit(1)

    print(f"[OK] {port} 打开成功\n")

    # ────────────────────────────────────────────────
    # 测试 A: 基础协议发包
    # ────────────────────────────────────────────────
    print("=" * 60)
    print("  测试 A: 基础发包（当前协议）")
    print("  观察: 轮子转? 舵机动?")
    print("=" * 60)

    for label, duty, servo in [
        ("中位", 0.09, 1500),
        ("左转", 0.09, 1000),
        ("右转", 0.09, 2000),
        ("中位", 0.09, 1500),
    ]:
        pkt = build_packet(duty, servo)
        hex_str = ' '.join(f'{b:02X}' for b in pkt)
        print(f"  {label}: motor={duty}, servo={servo}  →  {hex_str}")
        for _ in range(20):
            uart.write(pkt)
            time.sleep(0.005)
        time.sleep(0.5)

    print("  结果: 轮子__转?  舵机__动?\n")
    input("  按 Enter 继续下一测试...")

    # ────────────────────────────────────────────────
    # 测试 B: 切换转向模式
    # ────────────────────────────────────────────────
    print("\n" + "=" * 60)
    print("  测试 B: 切换转向模式 (scs_mode)")
    print("  0=阿克曼  1=四轮异向  2=四轮同向")
    print("=" * 60)

    for mode, mode_name in [(b'\x00', '阿克曼'), (b'\x01', '四轮异向'), (b'\x02', '四轮同向')]:
        print(f"\n  --- 模式 {mode_name} ---")
        for servo in [1500, 1000, 2000, 1500]:
            pkt = build_packet(0.09, servo, scs_mode=mode)
            hex_str = ' '.join(f'{b:02X}' for b in pkt)
            print(f"    servo={servo}  →  {hex_str}")
            for _ in range(20):
                uart.write(pkt)
                time.sleep(0.005)
            time.sleep(0.3)
        print(f"    舵机动了吗? (y/n)")
        ans = input("    > ")
        if ans.lower() == 'y':
            print(f"    ★ 模式 {mode_name} 有效！")
            break

    input("\n  按 Enter 继续下一测试...")

    # ────────────────────────────────────────────────
    # 测试 C: 扩展舵机范围
    # ────────────────────────────────────────────────
    print("\n" + "=" * 60)
    print("  测试 C: 扩展舵机范围 [500, 2500]")
    print("  排除范围限幅问题")
    print("=" * 60)

    print("  全范围扫描...")
    for servo in range(500, 2501, 200):
        pkt = build_packet(0.09, servo)
        uart.write(pkt)
        print(f"    servo={servo}", end='\r')
        time.sleep(0.03)
    print("\n  舵机有反应吗?")

    input("\n  按 Enter 继续下一测试...")

    # ────────────────────────────────────────────────
    # 测试 D: 阻塞读取反馈
    # ────────────────────────────────────────────────
    print("\n" + "=" * 60)
    print("  测试 D: 阻塞读取底盘板反馈")
    print("=" * 60)

    print("  先发送一帧，然后等待反馈(2秒)...")
    pkt = build_packet(0.09, 1500)
    uart.write(pkt)
    print(f"  TX: {' '.join(f'{b:02X}' for b in pkt)}")

    fb = try_read_feedback(uart, timeout=2.0)
    if fb:
        print(f"  ★ 收到反馈!")
        print(f"    RPM={fb['rpm']}, Servo={fb['servo']}, Mode={fb['mode']}")
        print(f"    Raw: {' '.join(f'{b:02X}' for b in fb['raw'])}")
    else:
        print("  ✗ 无反馈数据 — 底盘板没有回复")

    # 检查缓冲区
    waiting = uart.in_waiting
    print(f"  串口缓冲区待读字节: {waiting}")
    if waiting > 0:
        dump = uart.read(waiting)
        print(f"  缓冲区内容: {' '.join(f'{b:02X}' for b in dump)}")

    input("\n  按 Enter 继续下一测试...")

    # ────────────────────────────────────────────────
    # 测试 E: 纯舵机控制 (motor=0)
    # ────────────────────────────────────────────────
    print("\n" + "=" * 60)
    print("  测试 E: 纯舵机控制 (motor=0，排除电机干扰)")
    print("=" * 60)

    print("  注意: 车轮应该停止，仅舵机扫描...")
    for servo in range(1500, 999, -50):
        pkt = build_packet(0.0, servo)
        uart.write(pkt)
        print(f"    motor=0, servo={servo}", end='\r')
        time.sleep(0.1)
    for servo in range(1000, 2001, 50):
        pkt = build_packet(0.0, servo)
        uart.write(pkt)
        print(f"    motor=0, servo={servo}", end='\r')
        time.sleep(0.1)
    for servo in range(2000, 1499, -50):
        pkt = build_packet(0.0, servo)
        uart.write(pkt)
        print(f"    motor=0, servo={servo}", end='\r')
        time.sleep(0.1)
    print("\n  舵机有反应吗?")

    # ────────────────────────────────────────────────
    # 收尾
    # ────────────────────────────────────────────────
    print("\n" + "=" * 60)
    print("  诊断完成")
    print("=" * 60)
    print("  如果以上所有测试舵机都不动，那代码层面没有问题了。")
    print("  请检查:")
    print("    1. 舵机电源线是否连接? (独立供电?)")
    print("    2. 舵机信号线是否插对底盘板的舵机通道?")
    print("    3. 底盘板上舵机通道的 PWM 输出是否正常? (示波器)")
    print("    4. 换一个舵机试试?")

    # 停止所有
    for _ in range(20):
        uart.write(build_packet(0.0, 1500))
        time.sleep(0.005)
    uart.close()
    print("\n[INFO] 串口已关闭")


if __name__ == '__main__':
    main()
