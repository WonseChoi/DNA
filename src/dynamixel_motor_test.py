#!/usr/bin/env python
# -*- coding: utf-8 -*-

import time
from dynamixel_sdk import PortHandler, PacketHandler, COMM_SUCCESS

# === Dynamixel 설정 ===
DEVICENAME = '/dev/ttyUSB0'
BAUDRATE = 1000000
PROTOCOL_VERSION = 2.0
# DXL_IDS = [1,2,3,4,5,6]
DXL_IDS = [4,5]

ADDR_TORQUE_ENABLE = 64
ADDR_OPERATING_MODE = 11
MODE_CURRENT = 0
ADDR_GOAL_CURRENT = 102
LEN_GOAL_CURRENT = 2
MODE_PWM = 16
ADDR_GOAL_PWM = 100
LEN_GOAL_PWM = 2

# === 초기화 ===
port = PortHandler(DEVICENAME)
if not port.openPort():
    raise RuntimeError("포트를 열 수 없습니다.")
if not port.setBaudRate(BAUDRATE):
    raise RuntimeError("Baudrate를 설정할 수 없습니다.")
ph = PacketHandler(PROTOCOL_VERSION)

# === 각 모터 순차 테스트 ===
try:
    for dxl_id in DXL_IDS:
        print("\n=== Joint %d 테스트 시작 ===" % dxl_id)
        
        # Torque OFF
        ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 0)
        # Current 모드 설정
        ph.write1ByteTxRx(port, dxl_id, ADDR_OPERATING_MODE, MODE_CURRENT) # current mode
        # ph.write1ByteTxRx(port, dxl_id, ADDR_OPERATING_MODE, MODE_PWM) # PWM
        # Torque ON
        ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 1)
        
        # 작은 전류 값 (예: +50mA)
        target_current = 100   # mA
        reg_current = int(target_current)
        ph.write2ByteTxRx(port, dxl_id, ADDR_GOAL_CURRENT, reg_current)
        print("Joint %d에 %d mA 전류를 주입했습니다. 3초 대기..." % (dxl_id, target_current))

        # Send 10% PWM duty cycle forward
        # pwm_value = int(885 * 0.00)  # ≈88
        # ph.write2ByteTxRx(port, dxl_id, ADDR_GOAL_PWM, pwm_value)
        
        time.sleep(3.0)
        
        # 전류 제거
        ph.write2ByteTxRx(port, dxl_id, ADDR_GOAL_CURRENT, 0)
        print("전류 제거 완료.")
        
        # Torque OFF
        ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 0)
        print("Joint %d 테스트 종료." % dxl_id)

    print("\n모든 모터 테스트 완료.")

finally:
    port.closePort()
    print("포트 닫힘.")
