#!/usr/bin/env python
# -*- coding: utf-8 -*-

import time
import math
from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncRead, COMM_SUCCESS

# === Dynamixel 설정 ===
DEVICENAME = '/dev/ttyUSB0'
BAUDRATE = 1000000
PROTOCOL_VERSION = 2.0
DXL_IDS = [4,5]

ADDR_TORQUE_ENABLE = 64
ADDR_OPERATING_MODE = 11
MODE_PWM = 16
ADDR_GOAL_PWM = 100
LEN_GOAL_PWM = 2
ADDR_PRESENT_POSITION = 132
LEN_POSITION = 4

READ_PERIOD = 0.1   # 10Hz

# === 초기화 ===
port = PortHandler(DEVICENAME)
if not port.openPort():
    raise RuntimeError("포트를 열 수 없습니다.")
if not port.setBaudRate(BAUDRATE):
    raise RuntimeError("Baudrate를 설정할 수 없습니다.")
ph = PacketHandler(PROTOCOL_VERSION)

grp_pos = GroupSyncRead(port, ph, ADDR_PRESENT_POSITION, LEN_POSITION)

try:
    for dxl_id in DXL_IDS:
        print("\n=== Joint %d PWM 모드 설정 ===" % dxl_id)
        ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 0)
        ph.write1ByteTxRx(port, dxl_id, ADDR_OPERATING_MODE, MODE_PWM)
        ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 1)

        # PWM duty 10% forward
        pwm_value = int(885 * 0.0)
        ph.write2ByteTxRx(port, dxl_id, ADDR_GOAL_PWM, pwm_value)
        print("Joint %d에 PWM %.1f%% duty 주입." % (dxl_id, 0.1*100))

        # GroupSyncRead에 파라미터 추가
        grp_pos.addParam(dxl_id)

    print("\nPWM 주입 후 실시간 위치 읽기 시작 (Ctrl+C로 중지)")

    while True:
        # 데이터 요청
        dxl_comm_result = grp_pos.txRxPacket()
        if dxl_comm_result != COMM_SUCCESS:
            print("GroupSyncRead 통신 오류!")

        pos_deg = []
        for dxl_id in DXL_IDS:
            if not grp_pos.isAvailable(dxl_id, ADDR_PRESENT_POSITION, LEN_POSITION):
                print("Joint %d 위치 데이터 미수신" % dxl_id)
                continue

            raw_u = grp_pos.getData(dxl_id, ADDR_PRESENT_POSITION, LEN_POSITION)
            if raw_u >= (1<<31):
                raw = raw_u - (1<<32)
            else:
                raw = raw_u

            rad = (raw / 4096.0) * 2 * math.pi
            deg = math.degrees(rad)
            pos_deg.append(deg)

        print("현재 위치 [deg]:", ["%.2f" % d for d in pos_deg])

        time.sleep(READ_PERIOD)

except KeyboardInterrupt:
    print("중지 요청 받음. 종료합니다.")

finally:
    # 안전하게 Torque OFF
    for dxl_id in DXL_IDS:
        ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 0)
    port.closePort()
    print("포트 닫힘.")
