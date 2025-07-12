#!/usr/bin/env python
# -*- coding: utf-8 -*-
from __future__ import print_function, division

import time
import math
import numpy as np
import matplotlib.pyplot as plt
from dynamixel_sdk import PortHandler, PacketHandler, GroupBulkRead

# === settings ===
DEVICENAME       = '/dev/ttyUSB0'
BAUDRATE         = 1000000
PROTOCOL_VERSION = 2.0
DXL_IDS          = [1, 2, 3, 4, 5, 6]

READ_PERIOD      = 0.02  # 50 Hz

K_t = [1.36, 1.78, 1.78, 1.36, 1.36, 0.95]  # Nm/A

ADDR_TORQUE_ENABLE    = 64
ADDR_OPERATING_MODE   = 11
MODE_CURRENT_BASE_POS = 5
ADDR_GOAL_POSITION    = 116
ADDR_PRESENT_POSITION = 132
LEN_POSITION          = 4
ADDR_PRESENT_CURRENT  = 126
LEN_CURRENT           = 2

INITIAL_POS  = [3500, 1800, 0, 4080, 1000, 5000]
LOWER_BOUNDS = [3300, 1500, 300, 4400, 1200, 5300]
UPPER_BOUNDS = [3700, 2100, -300, 3700, 800, 4700]

# initialize port
port = PortHandler(DEVICENAME)
if not port.openPort():
    raise RuntimeError("Cannot open port {}".format(DEVICENAME))
if not port.setBaudRate(BAUDRATE):
    raise RuntimeError("Cannot set baudrate {}".format(BAUDRATE))
ph = PacketHandler(PROTOCOL_VERSION)

# set mode to Current-based Position
print("→ Setting mode to Current-based Position")
for dxl_id in DXL_IDS:
    ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 0)
    ph.write1ByteTxRx(port, dxl_id, ADDR_OPERATING_MODE, MODE_CURRENT_BASE_POS)
    ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 1)
time.sleep(0.2)

# move to initial positions
print("→ Moving to initial pose")
for i, dxl_id in enumerate(DXL_IDS):
    ph.write4ByteTxRx(port, dxl_id, ADDR_GOAL_POSITION, INITIAL_POS[i])
time.sleep(2.0)

# setup bulk read
bulk = GroupBulkRead(port, ph)
for dxl_id in DXL_IDS:
    bulk.addParam(dxl_id, ADDR_PRESENT_POSITION, LEN_POSITION)
    bulk.addParam(dxl_id, ADDR_PRESENT_CURRENT,  LEN_CURRENT)

q_data   = [[] for _ in DXL_IDS]
tau_data = [[] for _ in DXL_IDS]

print("→ Sampling at {} Hz, Ctrl-C to stop".format(int(1/READ_PERIOD)))
try:
    t0 = time.time()
    t  = 0.0
    loop_count = 0
    while True:
        # bulk read all joints
        bulk.txRxPacket()
        currents = []
        for i, dxl_id in enumerate(DXL_IDS):
            pos_raw     = bulk.getData(dxl_id, ADDR_PRESENT_POSITION, LEN_POSITION)
            q_rad       = (pos_raw / 4096.0) * 2 * math.pi
            curr_raw    = bulk.getData(dxl_id, ADDR_PRESENT_CURRENT, LEN_CURRENT)
            if curr_raw >= 32768: curr_raw -= 65536
            I_amp       = curr_raw / 1000.0  # A
            tau         = K_t[i] * I_amp

            q_data[i].append(q_rad)
            tau_data[i].append(tau)
            currents.append(I_amp)

        # print currents once per 5 loops to reduce console spam
        loop_count += 1
        if loop_count % 5 == 0:
            print("Currents (A):", ["{:.3f}".format(c) for c in currents])

        # update goal positions
        for i, dxl_id in enumerate(DXL_IDS):
            amp = (UPPER_BOUNDS[i] - LOWER_BOUNDS[i]) / 2.0
            mid = (UPPER_BOUNDS[i] + LOWER_BOUNDS[i]) / 2.0
            goal = int(mid + amp * math.sin(t / 3.0))
            ph.write4ByteTxRx(port, dxl_id, ADDR_GOAL_POSITION, goal)

        # maintain timing
        elapsed = time.time() - t0
        t0 += READ_PERIOD
        sleep_time = READ_PERIOD - (time.time() - (t0 - READ_PERIOD))
        if sleep_time > 0:
            time.sleep(sleep_time)
        t += READ_PERIOD

except KeyboardInterrupt:
    print("\n→ Sampling stopped by user")

finally:
    for dxl_id in DXL_IDS:
        ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 0)
    port.closePort()
    print("→ Port closed")

# fit parameters
theta_list = []
for i in range(len(DXL_IDS)):
    q   = np.array(q_data[i])
    tau = np.array(tau_data[i])
    A   = np.sin(q).reshape(-1, 1)
    theta_hat, _, _, _ = np.linalg.lstsq(A, tau, rcond=None)
    theta_list.append(theta_hat[0])

# save CSV
with open("gravity_params.csv", "w") as f:
    f.write("joint,theta_Nm\n")
    for i, theta in enumerate(theta_list, 1):
        f.write("{},{}\n".format(i, theta))

print("→ Saved parameters to gravity_params.csv")
print("→ Estimated thetas:", theta_list)

# plot (ASCII labels only)
for i, theta in enumerate(theta_list):
    plt.figure()
    plt.plot(q_data[i], tau_data[i], 'bo', label='measured')
    plt.plot(q_data[i], theta*np.sin(q_data[i]), 'r-', label='fitted')
    plt.title("Joint {}".format(i+1))
    plt.xlabel("q (rad)")
    plt.ylabel("Torque (Nm)")
    plt.legend()
    plt.grid()

plt.show()

