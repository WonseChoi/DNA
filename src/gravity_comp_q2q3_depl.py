#!/usr/bin/env python
# -*- coding: utf-8 -*-

import time
import math
import numpy as np
from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncRead, COMM_SUCCESS

# === Dynamixel 설정 ===
DEVICENAME = '/dev/ttyUSB0'
BAUDRATE = 1000000
PROTOCOL_VERSION = 2.0
DXL_IDS = [1,2,3,4,5,6]
READ_PERIOD = 0.02

K_t = [1.36,1.78,1.78,1.36,1.36,0.95]

ADDR_PRESENT_POSITION = 132
LEN_POSITION = 4

ADDR_TORQUE_ENABLE = 64
ADDR_OPERATING_MODE = 11
MODE_CURRENT = 0
ADDR_GOAL_CURRENT = 102
LEN_GOAL_CURRENT = 2
l1 = 0.31
l2 = 0.28
PI = np.pi

# === 데이터 로드 ===
q2_q3_data = np.load("q2_q3_positions_smooth_temp_edited.npy")  # shape (N,2)
currents_data = np.load("q2_q3_currents_smooth_temp_edited.npy")  # shape (N,2)
print("Loaded q2_q3_data shape:", q2_q3_data.shape)
print("Loaded currents_data shape:", currents_data.shape)

port = PortHandler(DEVICENAME)
if not port.openPort():
    raise RuntimeError("Cannot open port")
if not port.setBaudRate(BAUDRATE):
    raise RuntimeError("Cannot set baudrate")
ph = PacketHandler(PROTOCOL_VERSION)

# === 모드 설정 ===
print("Setting modes...")
for dxl_id in DXL_IDS:
    ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 0)
    if dxl_id in [2,3]:
        ph.write1ByteTxRx(port, dxl_id, ADDR_OPERATING_MODE, MODE_CURRENT)
        ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 1)
    else:
        print("Joint %d: Torque disabled." % dxl_id)

time.sleep(0.5)

grp_pos = GroupSyncRead(port, ph, ADDR_PRESENT_POSITION, LEN_POSITION)
for dxl_id in DXL_IDS:
    grp_pos.addParam(dxl_id)

print("Deploying gravity compensation... (Ctrl+C to stop)")

# 커스텀 게인 (원하시면 조절)
k_gain_2 = 0.50
k_gain_3 = 1.2

# Initialize previous currents
prev_current2 = 0.0
prev_current3 = 0.0
alpha2 = 0.98  # Smoothing factor (0.0~1.0)
alpha3 = 0.98  # Smoothing factor (0.0~1.0)
# alpha2 = 0.65  # Smoothing factor (0.0~1.0)
# alpha3 = 0.5  # Smoothing factor (0.0~1.0)

try:
    while True:
        # 모든 모터 위치 요청
        dxl_comm_result = grp_pos.txRxPacket()
        if dxl_comm_result != 0:
            print("COMM error:", dxl_comm_result)

        q2_rad = None
        q3_rad = None

        for i, dxl_id in enumerate(DXL_IDS):
            if not grp_pos.isAvailable(dxl_id, ADDR_PRESENT_POSITION, LEN_POSITION):
                print("Joint %d data not available!" % (dxl_id))
                continue

            raw_p = grp_pos.getData(dxl_id, ADDR_PRESENT_POSITION, LEN_POSITION)
            if raw_p >= (1<<31):
                raw_p -= (1<<32)
            rad = (raw_p/4096.0)*2*math.pi

            if dxl_id==2:
                q2_rad = rad
            elif dxl_id==3:
                q3_rad = rad

        if q2_rad is None or q3_rad is None:
            print("Could not get q2 or q3!")
            time.sleep(READ_PERIOD)
            continue

        # Nearest Neighbor Search in (q2,q3)
        diffs = np.linalg.norm(q2_q3_data - np.array([q2_rad, q3_rad]), axis=1)
        idx = np.argmin(diffs)
        current2 = currents_data[idx,0]
        current3 = currents_data[idx,1]

        # 게인 적용
        current2_scaled = current2 * k_gain_2
        current3_scaled = current3 * k_gain_3

        # Low-pass filter
        filtered_current2 = alpha2 * prev_current2 + (1 - alpha2) * current2_scaled
        filtered_current3 = alpha3 * prev_current3 + (1 - alpha3) * current3_scaled

        # Save for next step
        prev_current2 = filtered_current2
        prev_current3 = filtered_current3

        # Convert A->mA and clamp
        reg_current2 = int(max(min(filtered_current2 * 1000.0, 1193), -1193))
        reg_current3 = int(max(min(filtered_current3 * 1000.0, 1193), -1193))
        
        # if reg_current2 > -110:
        #     reg_current2 = -110
        if reg_current2 < -200:
            reg_current2 = -200
        if q2_rad < 2.95:
            reg_current2 = -30
            reg_current3 = -85
        if q2_rad > 4.0:
            reg_current2 = reg_current2*0.9

        if q2_rad > 3.80:
            reg_current2 = int(reg_current2*1.2)
            reg_current3 = int(reg_current3*0.7)

        if reg_current3 < -100:
            reg_current3 = int(reg_current3*0.8)
            if reg_current3 < -110:
                reg_current3 = -110
        # if q3_rad > 5.1:
        #     reg_current3 = -100
        if reg_current3 > 80:
            reg_current3 = 80

        target_q2 = (2120.0 / 2048.0) * math.pi
        target_q3 = (3500.0 / 2048.0) * math.pi
        TOL = 0.05
        # if abs(q2_rad - target_q2) < TOL*2 and abs(q3_rad - target_q3) < TOL*3:
        #     reg_current2 = -50
        #     reg_current3 = -50

        if abs(q2_rad - 3.5) < TOL*2 and abs(q3_rad - 4.0) < TOL*3:
            reg_current2 = int(reg_current2*0.8)

        if q3_rad < 3.3:
            reg_current3 = 60
        if q2_rad < 2.6:
            reg_current2 = 60

        
        # Forward kinematics 계산
        x = l1 * math.cos(q2_rad- PI/2) + l2 * math.cos(q2_rad + q3_rad - PI*1.5)
        y = l1 * math.sin(q2_rad- PI/2) + l2 * math.sin(q2_rad + q3_rad - PI*1.5)
        # Joint angles
        # 출력
        print("x: %.3f m, y: %.3f m |q2: %.3f rad, q3: %.3f rad | Filtered currents: [%.3f, %.3f] A" %
            (x, y, q2_rad, q3_rad,filtered_current2, filtered_current3), reg_current2, reg_current3)
            
        # Apply to q2, q3
        ph.write2ByteTxRx(port, 2, ADDR_GOAL_CURRENT, reg_current2)
        ph.write2ByteTxRx(port, 3, ADDR_GOAL_CURRENT, reg_current3)

        time.sleep(READ_PERIOD)

except KeyboardInterrupt:
    print("Stopped by user.")
finally:
    for dxl_id in DXL_IDS:
        ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 0)
    port.closePort()
    print("Port closed.")
