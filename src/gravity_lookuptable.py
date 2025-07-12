#!/usr/bin/env python
# -*- coding: utf-8 -*-

import time
import math
import numpy as np
from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncRead

# === Dynamixel 설정 ===
DEVICENAME = '/dev/ttyUSB0'
BAUDRATE = 1000000
PROTOCOL_VERSION = 2.0
DXL_IDS = [1,2,3,4,5,6]
READ_PERIOD = 0.05

K_t = [1.36, 1.78, 1.78, 1.36, 1.36, 0.95]

ADDR_PRESENT_POSITION = 132
LEN_POSITION = 4
ADDR_PRESENT_CURRENT = 126
LEN_CURRENT = 2

ADDR_TORQUE_ENABLE = 64
ADDR_OPERATING_MODE = 11
MODE_POSITION = 3
ADDR_GOAL_POSITION = 116

port = PortHandler(DEVICENAME)
if not port.openPort():
    raise RuntimeError("Cannot open port")
if not port.setBaudRate(BAUDRATE):
    raise RuntimeError("Cannot set baudrate")
ph = PacketHandler(PROTOCOL_VERSION)

print("Setting Position Mode...")
for dxl_id in DXL_IDS:
    ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 0)
    ph.write1ByteTxRx(port, dxl_id, ADDR_OPERATING_MODE, MODE_POSITION)
    ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 1)
time.sleep(0.5)

# initial_pos =  [3500, 1800, 0, 4080, 1000, 5000]]
# lower_bounds = [3300, 1500, -300, 4400, 1200, 5300]
# upper_bounds = [3700, 2100, 300, 3700, 800, 4700]
initial_pos =  [3500,1800,-300,4080,1000,5000]
lower_bounds = [3300,1500,-300,4400,1200,5300]
upper_bounds = [3700,2300,-600,3700,800,4700]

grp_pos = GroupSyncRead(port, ph, ADDR_PRESENT_POSITION, LEN_POSITION)
grp_cur = GroupSyncRead(port, ph, ADDR_PRESENT_CURRENT, LEN_CURRENT)
for dxl_id in DXL_IDS:
    grp_pos.addParam(dxl_id)
    grp_cur.addParam(dxl_id)

print("Moving to initial pose...")
for i, dxl_id in enumerate(DXL_IDS):
    ph.write4ByteTxRx(port, dxl_id, ADDR_GOAL_POSITION, initial_pos[i])
time.sleep(3)

data_positions = []
data_torques = []

print("Sampling... Ctrl+C to stop.")
try:
    t = 0.0
    while t<8:
        # 사인파 명령
        for i, dxl_id in enumerate(DXL_IDS):
            amp = (upper_bounds[i] - lower_bounds[i])/2.0
            mid = (upper_bounds[i] + lower_bounds[i])/2.0
            goal = int(mid + amp*math.sin(t/5.0))
            ph.write4ByteTxRx(port, dxl_id, ADDR_GOAL_POSITION, goal)

        grp_pos.txRxPacket()
        grp_cur.txRxPacket()

        pos_rads = []
        torques = []
        for i, dxl_id in enumerate(DXL_IDS):
            raw_p = grp_pos.getData(dxl_id, ADDR_PRESENT_POSITION, LEN_POSITION)
            if raw_p >= (1<<31):
                raw_p -= (1<<32)
            rad = (raw_p/4096.0)*2*math.pi
            pos_rads.append(rad)

            raw_c = grp_cur.getData(dxl_id, ADDR_PRESENT_CURRENT, LEN_CURRENT)
            if raw_c >=32768:
                raw_c -=65536
            curr = raw_c/1000.0
            torque = curr*K_t[i]
            torques.append(torque)

        data_positions.append(pos_rads)
        data_torques.append(torques)

        print("t {:.2f} Torques: {}".format(t, ["%.3f"%x for x in torques]))

        time.sleep(READ_PERIOD)
        t+=READ_PERIOD

except KeyboardInterrupt:
    print("Sampling stopped.")
finally:
    for dxl_id in DXL_IDS:
        ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE,0)
    port.closePort()
    print("Port closed.")

np.save("positions.npy", np.array(data_positions))
np.save("torques.npy", np.array(data_torques))
print("Saved positions.npy and torques.npy")
