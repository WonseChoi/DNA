#!/usr/bin/env python
# -*- coding: utf-8 -*-

import time
import math
import numpy as np
# from dynamixel_sdk import PortHandler, PacketHandler
from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncRead, COMM_SUCCESS

DEVICENAME = '/dev/ttyUSB0'
BAUDRATE = 1000000
PROTOCOL_VERSION =2.0
DXL_IDS = [1,2,3,4,5,6]
READ_PERIOD=0.02

K_t = [1.36,1.78,1.78,1.36,1.36,0.95]

ADDR_PRESENT_POSITION=132
LEN_POSITION=4

ADDR_TORQUE_ENABLE=64
ADDR_OPERATING_MODE=11
MODE_CURRENT=0
ADDR_GOAL_CURRENT=102
LEN_GOAL_CURRENT=2
MODE_CURRENT_BASED_POSITION = 5

# Load data
pos_data = np.load("positions.npy")
torque_data = np.load("torques.npy")
print("Loaded position data shape:", pos_data)
print("Loaded torque data shape:", torque_data)

port=PortHandler(DEVICENAME)
if not port.openPort():
    raise RuntimeError("Cannot open port")
if not port.setBaudRate(BAUDRATE):
    raise RuntimeError("Cannot set baudrate")
ph=PacketHandler(PROTOCOL_VERSION)

# Current-based Position Mode
print("Setting Current-based Position Mode...")
for dxl_id in DXL_IDS:
    ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 0)
    ph.write1ByteTxRx(port, dxl_id, ADDR_OPERATING_MODE, MODE_CURRENT)
    ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 1)
time.sleep(0.5)

print("Applying gravity compensation (Ctrl+C to stop)")
grp_pos = GroupSyncRead(port, ph, ADDR_PRESENT_POSITION, LEN_POSITION)
for dxl_id in DXL_IDS:
    grp_pos.addParam(dxl_id)

# === 커스텀 게인 ===
k_gains = [0.0, 1.5, 2.0, 1.0, 0.0, 0.0]

try:
    while True:
        applied_currents=[]

        # 모든 모터 위치 동시 요청
        dxl_comm_result = grp_pos.txRxPacket()
        if dxl_comm_result != 0:
            print("COMM error:", dxl_comm_result)

        for i, dxl_id in enumerate(DXL_IDS):
            if not grp_pos.isAvailable(dxl_id, ADDR_PRESENT_POSITION, LEN_POSITION):
                print("Joint %d | Data not available!" % (i+1))
                continue

            raw_p = grp_pos.getData(dxl_id, ADDR_PRESENT_POSITION, LEN_POSITION)
            if raw_p >= (1<<31):
                raw_p -= (1<<32)
            rad = (raw_p/4096.0)*2*math.pi

            # Nearest neighbor search
            diffs = np.abs(pos_data[:,i]-rad)
            idx = np.argmin(diffs)
            torque = torque_data[idx,i]
            curr = torque / K_t[i]

            # 게인 적용
            curr_scaled = curr * k_gains[i]

            # Convert A->mA and clamp
            goal_current = int(max(min(curr_scaled * 1000.0, 1193), -1193))

            if i in [1, 2, 3]:
                print("Joint %d | pos: %.3f rad | torque: %.3f Nm | current: %.3f A | scaled: %.3f A | reg: %d" %
                  (i+1, rad, torque, curr, curr_scaled, goal_current))

            # Uncomment to apply current
            ph.write2ByteTxRx(port, dxl_id, ADDR_GOAL_CURRENT, goal_current)
            # applied_currents.append(curr_scaled)

        # print("Currents:", ["%.3f"%c for c in applied_currents])

        time.sleep(READ_PERIOD)

except KeyboardInterrupt:
    print("Stopped.")
finally:
    for dxl_id in DXL_IDS:
        ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE,0)
    port.closePort()
    print("Port closed.")
