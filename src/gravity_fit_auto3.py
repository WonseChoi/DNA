#!/usr/bin/env python
# -*- coding: utf-8 -*-

import time
import math
import numpy as np
import matplotlib.pyplot as plt
from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncRead, COMM_SUCCESS

# === Dynamixel 설정 ===
DEVICENAME = '/dev/ttyUSB0'
BAUDRATE = 1000000
PROTOCOL_VERSION = 2.0
DXL_IDS = [1,2,3,4,5,6]
READ_PERIOD = 0.05  # 20Hz sampling

# === Torque constant per joint (Nm/A) ===
K_t = [1.36, 1.78, 1.78, 1.36, 1.36, 0.95]

# === Control table addresses ===
ADDR_PRESENT_POSITION = 132
LEN_POSITION = 4
ADDR_PRESENT_CURRENT = 126
LEN_CURRENT = 2

ADDR_TORQUE_ENABLE = 64
ADDR_OPERATING_MODE = 11
MODE_POSITION = 3
ADDR_GOAL_POSITION = 116

# === 초기화 ===
port = PortHandler(DEVICENAME)
if not port.openPort():
    raise RuntimeError("Cannot open port")
if not port.setBaudRate(BAUDRATE):
    raise RuntimeError("Cannot set baudrate")
ph = PacketHandler(PROTOCOL_VERSION)

# === Position Mode 설정 ===
print("Setting Operating Mode to Position Mode...")
for dxl_id in DXL_IDS:
    ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 0)
    ph.write1ByteTxRx(port, dxl_id, ADDR_OPERATING_MODE, MODE_POSITION)
    ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 1)
time.sleep(0.5)

# === 모터별 초기 값, 상/하한 (counts 단위) === do not change below
initial_pos =  [3500, 1800, 0, 4080, 1000, 5000]
lower_bounds = [3300, 1500, -300, 4400, 1200, 5300]
upper_bounds = [3700, 2100, 300, 3700, 800, 4700]
# =========================================================

# === GroupSyncRead 생성 ===
grp_pos = GroupSyncRead(port, ph, ADDR_PRESENT_POSITION, LEN_POSITION)
grp_cur = GroupSyncRead(port, ph, ADDR_PRESENT_CURRENT, LEN_CURRENT)
for dxl_id in DXL_IDS:
    grp_pos.addParam(dxl_id)
    grp_cur.addParam(dxl_id)

# === 초기 위치 이동 ===
print("Moving to initial pose...")
for i, dxl_id in enumerate(DXL_IDS):
    ph.write4ByteTxRx(port, dxl_id, ADDR_GOAL_POSITION, initial_pos[i])
time.sleep(3)

# === 데이터 버퍼 ===
q_data = [[] for _ in DXL_IDS]
tau_data = [[] for _ in DXL_IDS]

print("Start moving & sampling... (Ctrl+C to stop)")
try:
    t = 0.0
    while t < 8:
        # 1) 목표 위치 업데이트 (사인파)
        for i, dxl_id in enumerate(DXL_IDS):
            amp = (upper_bounds[i] - lower_bounds[i]) / 2.0
            mid = (upper_bounds[i] + lower_bounds[i]) / 2.0
            goal = int(mid + amp * math.sin(t / 5.0))
            ph.write4ByteTxRx(port, dxl_id, ADDR_GOAL_POSITION, goal)

        # 2) 읽기
        grp_pos.txRxPacket()
        grp_cur.txRxPacket()

        currents = []
        for i, dxl_id in enumerate(DXL_IDS):
            raw_u = grp_pos.getData(dxl_id, ADDR_PRESENT_POSITION, LEN_POSITION)
            if raw_u >= (1 << 31):
                raw_p = raw_u - (1 << 32)
            else:
                raw_p = raw_u
            rad = (raw_p / 4096.0) * 2 * math.pi

            raw_c = grp_cur.getData(dxl_id, ADDR_PRESENT_CURRENT, LEN_CURRENT)
            if raw_c >= 32768:
                raw_c -= 65536
            curr = raw_c / 1000.0

            tau = curr * K_t[i]

            q_data[i].append(rad)
            tau_data[i].append(tau)
            currents.append(curr)

        print("t", "{:.2f}".format(t), "Currents (A):", ["{:.3f}".format(c) for c in currents])

        time.sleep(READ_PERIOD)
        t += READ_PERIOD

except KeyboardInterrupt:
    print("Sampling stopped.")

finally:
    for dxl_id in DXL_IDS:
        ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 0)
    port.closePort()
    print("Port closed.")

# === 파라미터 추정 및 시각화 ===
theta_list = []
for i, dxl_id in enumerate(DXL_IDS):
    q = np.array(q_data[i])
    tau = np.array(tau_data[i])

    #linear
    # A = np.sin(q).reshape(-1,1)
    # theta_hat, _, _, _ = np.linalg.lstsq(A, tau, rcond=None)
    # theta_list.append(theta_hat[0])
    A = np.vstack([np.sin(q),np.cos(q),np.ones_like(q)]).T
    theta_hat, _, _, _ = np.linalg.lstsq(A, tau, rcond=None)
    theta_list.append(theta_hat[0])

    print("\n[Joint {}] Estimated theta: {:.4f} Nm".format(i+1, theta_hat[0]))
    plt.figure()
    plt.plot(q, tau, 'bo', label='Measured torque')
    # plt.plot(q, theta_hat[0]*np.sin(q), 'r-', label='Fitted torque')
    tau_fit = A.dot(theta_hat)
    plt.plot(q, tau_fit, 'r-', label='Fitted torque')
    plt.xlabel('Joint position (rad)')
    plt.ylabel('Torque (Nm)')
    plt.title('Joint {}'.format(i+1))
    plt.legend()
    plt.grid()

# === 파라미터 저장 ===
with open("gravity_params.csv", "w") as f:
    f.write("joint,theta_Nm\n")
    for i, theta in enumerate(theta_list):
        f.write("{},{}\n".format(i+1, theta))

print("Saved estimated parameters to gravity_params.csv")

plt.show()