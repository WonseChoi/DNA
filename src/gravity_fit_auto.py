#!/usr/bin/env python
# -*- coding: utf-8 -*-

import time
import math
import numpy as np
import matplotlib.pyplot as plt
from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncRead, COMM_SUCCESS

# === Dynamixel 설정 ===
DEVICENAME      = '/dev/ttyUSB0'
BAUDRATE        = 1000000
PROTOCOL_VERSION= 2.0
DXL_IDS         = [1,2,3,4,5,6]
READ_PERIOD     = 0.05  # 20Hz sampling

# === Torque constant per joint (Nm/A) ===
K_t = [1.36, 1.78, 1.78, 1.36, 1.36, 0.95]

# === Control table addresses ===
ADDR_TORQUE_ENABLE    = 64
ADDR_OPERATING_MODE   = 11
MODE_CURRENT_BASED_POSITION = 5
ADDR_GOAL_POSITION    = 116
ADDR_PRESENT_POSITION = 132
ADDR_PRESENT_CURRENT  = 126
LEN_POSITION          = 4
LEN_CURRENT           = 2

# === Port & PacketHandler 초기화 ===
port = PortHandler(DEVICENAME)
if not port.openPort():
    raise RuntimeError("Cannot open port {}".format(DEVICENAME))
if not port.setBaudRate(BAUDRATE):
    raise RuntimeError("Cannot set baudrate {}".format(BAUDRATE))
ph = PacketHandler(PROTOCOL_VERSION)

# === Operating Mode 설정 (Current-based Position Mode) ===
print("Configuring Operating Mode → Current-based Position Mode...")
for dxl_id in DXL_IDS:
    # Torque OFF
    ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 0)
    # Mode 변경
    ph.write1ByteTxRx(port, dxl_id, ADDR_OPERATING_MODE, MODE_CURRENT_BASED_POSITION)
    # Torque ON
    ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 1)
time.sleep(0.5)

# === 모터별 초기 값, 상/하한 (counts 단위: 0~4095) ===
initial_pos   = [3500, 1800, 0, 4080, 1000, 5000]
lower_bounds  = [3300, 1500, 300, 4400, 1200, 5300]
upper_bounds  = [3700, 2100, -300, 3700, 800, 4700]

# === 데이터 버퍼 ===
q_data   = [[] for _ in DXL_IDS]  # rad
tau_data = [[] for _ in DXL_IDS]  # Nm

# === 목표 위치 초기화 ===
print("Moving to initial pose...")
for i, dxl_id in enumerate(DXL_IDS):
    ph.write4ByteTxRx(port, dxl_id, ADDR_GOAL_POSITION, initial_pos[i])
time.sleep(3)

print("Start moving & sampling... (Ctrl+C to stop)")
try:
    t = 0.0
    while True:
        # 1) 목표 위치 업데이트 (사인파로 상/하한 간 왕복)
        for i, dxl_id in enumerate(DXL_IDS):
            amp = (upper_bounds[i] - lower_bounds[i]) / 2.0
            mid = (upper_bounds[i] + lower_bounds[i]) / 2.0
            offset = amp * math.sin(t / 5.0)
            goal = int(mid + offset)
            ph.write4ByteTxRx(port, dxl_id, ADDR_GOAL_POSITION, goal)

        # 2) 현재 위치 및 전류 읽기 → 토크 계산 → 저장
        for i, dxl_id in enumerate(DXL_IDS):
            # Position (4-byte read)
            dxl_comm_result, dxl_error, pos_raw = ph.read4ByteTxRx(
                port, dxl_id, ADDR_PRESENT_POSITION)
            rad = (pos_raw / 4096.0) * 2 * math.pi

            # Current (2-byte read, signed)
            dxl_comm_result, dxl_error, curr_raw = ph.read2ByteTxRx(
                port, dxl_id, ADDR_PRESENT_CURRENT)
            if curr_raw >= 32768:
                curr_raw -= 65536
            curr = curr_raw / 1000.0  # convert mA → A

            # Compute torque
            tau = curr * K_t[i]
            print('t, rad, tau', t, rad, tau)

            q_data[i].append(rad)
            tau_data[i].append(tau)

        time.sleep(READ_PERIOD)
        t += READ_PERIOD

except KeyboardInterrupt:
    print("Sampling stopped by user.")

finally:
    # Torque OFF & 포트 닫기
    for dxl_id in DXL_IDS:
        ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 0)
    port.closePort()
    print("Port closed.")

# === 파라미터 추정 및 시각화 ===
theta_list = []
for i, dxl_id in enumerate(DXL_IDS):
    q   = np.array(q_data[i])
    tau = np.array(tau_data[i])
    A   = np.sin(q).reshape(-1, 1)
    theta_hat, _, _, _ = np.linalg.lstsq(A, tau, rcond=None)
    theta_list.append(theta_hat[0])

    print("\n[Joint {}] Estimated theta: {:.4f} Nm".format(i+1, theta_hat[0]))
    plt.figure()
    plt.plot(q, tau, 'bo', label='Measured')
    plt.plot(q, theta_hat[0]*np.sin(q), 'r-', label='Fitted')
    plt.xlabel('Joint pos (rad)')
    plt.ylabel('Torque (Nm)')
    plt.title('Joint {}'.format(i+1))
    plt.legend()
    plt.grid()

plt.show()

# === 파라미터 저장 ===
with open("gravity_params.csv", "w") as f:
    f.write("joint,theta_Nm\n")
    for i, theta in enumerate(theta_list):
        f.write("{},{}\n".format(i+1, theta))
print("Saved estimated parameters to gravity_params.csv")
