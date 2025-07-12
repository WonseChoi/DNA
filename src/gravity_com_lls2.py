#!/usr/bin/env python2
# -*- coding: utf-8 -*-
from __future__ import print_function

import time
import math
import numpy as np
import matplotlib.pyplot as plt
from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncRead, COMM_SUCCESS

# === Dynamixel 설정 ===
DEVICENAME = '/dev/ttyUSB0'
BAUDRATE = 1000000
PROTOCOL_VERSION = 2.0
DXL_IDS = [1, 2, 3, 4, 5, 6]
READ_PERIOD = 0.05  # 20Hz sampling

# === Torque constant per joint (Nm/A) ===
K_t = [1.36, 1.78, 1.78, 1.36, 1.36, 0.95, 0.95]

# === Control table addresses ===
ADDR_PRESENT_POSITION = 132
LEN_POSITION = 4
ADDR_PRESENT_CURRENT = 126
LEN_CURRENT = 2

# === 초기화 ===
port = PortHandler(DEVICENAME)
if not port.openPort():
    raise RuntimeError("Cannot open port")
if not port.setBaudRate(BAUDRATE):
    raise RuntimeError("Cannot set baudrate")
ph = PacketHandler(PROTOCOL_VERSION)

# === 상수 정의 ===
ADDR_TORQUE_ENABLE       = 64
ADDR_OPERATING_MODE      = 11
MODE_CURRENT_BASED_POSITION = 5

print("Setting Operating Mode to Current-based Position Mode...")
for dxl_id in DXL_IDS:
    ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 0)  # torque off
    ph.write1ByteTxRx(port, dxl_id, ADDR_OPERATING_MODE, MODE_CURRENT_BASED_POSITION)
    ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 1)  # torque on

# === GroupSyncRead 생성 ===
grp_pos = GroupSyncRead(port, ph, ADDR_PRESENT_POSITION, LEN_POSITION)
grp_cur = GroupSyncRead(port, ph, ADDR_PRESENT_CURRENT, LEN_CURRENT)
for dxl_id in DXL_IDS:
    grp_pos.addParam(dxl_id)
    grp_cur.addParam(dxl_id)

print("Start sampling... (press Ctrl+C to stop)")

# === 데이터 버퍼 ===
q_data   = [[] for _ in DXL_IDS]  # rad
tau_data = [[] for _ in DXL_IDS]  # Nm

try:
    while True:
        # 동기 읽기
        grp_pos.txRxPacket()
        grp_cur.txRxPacket()

        # 한 사이클 출력 라인 모아두기
        line_elems = []

        for i, dxl_id in enumerate(DXL_IDS):
            # Position
            raw_u = grp_pos.getData(dxl_id, ADDR_PRESENT_POSITION, LEN_POSITION)
            if raw_u >= (1 << 31):
                raw_p = raw_u - (1 << 32)
            else:
                raw_p = raw_u
            rad = (raw_p / 4096.0) * 2 * math.pi

            # Current (signed 16bit, mA → A)
            raw_c = grp_cur.getData(dxl_id, ADDR_PRESENT_CURRENT, LEN_CURRENT)
            if raw_c >= 32768:
                raw_c -= 65536
            curr = raw_c / 1000.0  # A

            # Torque
            tau = curr * K_t[i]

            # 저장
            q_data[i].append(rad)
            tau_data[i].append(tau)

            # 출력 요소 추가
            line_elems.append(
                "J{0}: {1:+.3f} rad / {2:+.3f} A / {3:+.3f} Nm".format(
                    dxl_id, rad, curr, tau
                )
            )

        # 한 줄로 출력
        print(" | ".join(line_elems))

        time.sleep(READ_PERIOD)

except KeyboardInterrupt:
    print("Sampling stopped by user.")

finally:
    port.closePort()
    print("Port closed.")

# === 파라미터 추정 및 시각화 ===
theta_list = []
for i, dxl_id in enumerate(DXL_IDS):
    q   = np.array(q_data[i])
    tau = np.array(tau_data[i])

    A = np.sin(q).reshape(-1, 1)
    theta_hat, _, _, _ = np.linalg.lstsq(A, tau, rcond=None)
    theta_list.append(theta_hat[0])

    print("\n[Joint {}]".format(dxl_id))
    print("Estimated theta (m*g*l): {:.4f} Nm".format(theta_hat[0]))

    plt.figure()
    plt.plot(q, tau, 'bo', label='Measured torque')
    plt.plot(q, theta_hat[0] * np.sin(q), 'r-', label='Fitted torque')
    plt.xlabel('Joint position (rad)')
    plt.ylabel('Torque (Nm)')
    plt.title('Joint {}'.format(dxl_id))
    plt.legend()
    plt.grid()

plt.show()

# === 파라미터 저장 ===
with open("gravity_params.csv", "w") as f:
    f.write("joint,theta_Nm\n")
    for i, theta in enumerate(theta_list):
        f.write("{},{}\n".format(DXL_IDS[i], theta))

print("Saved estimated parameters to gravity_params.csv")
