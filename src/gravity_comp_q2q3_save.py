#!/usr/bin/env python
# -*- coding: utf-8 -*-

import time
import math
import numpy as np
from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncRead
import matplotlib.pyplot as plt

# Dynamixel 설정
DEVICENAME = '/dev/ttyUSB0'
BAUDRATE = 1000000
PROTOCOL_VERSION = 2.0
DXL_IDS = [1,2,3,4,5,6]
READ_PERIOD = 0.05

ADDR_PRESENT_POSITION = 132
LEN_POSITION = 4
ADDR_PRESENT_CURRENT = 126
LEN_CURRENT = 2

ADDR_TORQUE_ENABLE = 64
ADDR_OPERATING_MODE = 11
MODE_POSITION = 3
ADDR_GOAL_POSITION = 116

# Waypoints
# q2_waypoints = [2500, 2200, 1900, 2000, 2500,  1900]
# q3_waypoints = [2500, 3000, 3500, 3000, 2500,  3500]
# q2_waypoints = [2400, 2200, 2100, 2000, 1900, 1800]
# q3_waypoints = [2800, 3000, 3200, 3000, 3200, 3000]
# q2_waypoints = [2400, 2200, 2100, 2000, 1900, 1800,1900,2000,2100,2200,2400]
# q3_waypoints = [2800, 3000, 3200, 3000, 3200, 3000,3200,3000,3200,3000,2800]
# q2_waypoints = [2500, 2400, 2250, 2350, 2050, 2150, 1800, 1600, 1700]
# q3_waypoints = [2900, 3100, 3150, 3300, 3050, 3550, 3150, 3600, 2900]
# q2_waypoints = [2500, 2400, 2250, 2350, 2050, 2150, 1800, 1600, 1700, 1600, 1800, 2150, 2050, 2350, 2250, 2400, 2500]
# q3_waypoints = [2900, 3100, 3150, 3300, 3050, 3550, 3150, 3600, 2900, 3600, 3150, 3550, 3050, 3300, 3150, 3100, 2900]

q2_waypoints = [2500, 2400, 2250, 2350, 2050, 2200, 1900, 1950, 1800, 1750, 1700, 1750, 1800, 1950, 1900, 2200, 2050, 2350, 2250, 2400, 2500]
q3_waypoints = [2900, 3100, 3150, 3300, 3050, 3500, 3100, 3550, 3050, 3450, 2900, 3450, 3050, 3550, 3100, 3500, 3050, 3300, 3150, 3100, 2900]


# Other joints fixed positions
fixed_positions = {
    1: 3500,
    4: 1300,
    5: 1000,
    6: 5000
}

# Constants
l1 = 0.31
l2 = 0.28
PI = np.pi

# Trajectory parameters
points_per_segment = 80  # Number of interpolated points between each waypoint

# Generate smooth trajectory
q2_traj = []
q3_traj = []
for i in range(len(q2_waypoints) - 1):
    q2_start = q2_waypoints[i]
    q2_end = q2_waypoints[i + 1]
    q3_start = q3_waypoints[i]
    q3_end = q3_waypoints[i + 1]
    
    q2_interp = np.linspace(q2_start, q2_end, points_per_segment, endpoint=False)
    q3_interp = np.linspace(q3_start, q3_end, points_per_segment, endpoint=False)
    
    q2_traj.extend(q2_interp)
    q3_traj.extend(q3_interp)

# Append last waypoint
q2_traj.append(q2_waypoints[-1])
q3_traj.append(q3_waypoints[-1])

# Convert encoder values to radians
q2_rad = np.array(q2_traj) / 4096.0 * 2 * PI
q3_rad = np.array(q3_traj) / 4096.0 * 2 * PI

# Apply offsets
q2_rad -= PI / 2
q3_rad -= PI

# Forward kinematics
x = l1 * np.cos(q2_rad) + l2 * np.cos(q2_rad + q3_rad)
y = l1 * np.sin(q2_rad) + l2 * np.sin(q2_rad + q3_rad)

# Plot
plt.figure(figsize=(8,6))
plt.plot(x, y, '-', label="Smooth Interpolated Trajectory")
plt.xlabel("X [m]")
plt.ylabel("Y [m]")
plt.title("2D Cartesian Trajectory (Interpolated)")
plt.grid(True)
plt.axis("equal")
plt.legend()
plt.show()

# Prompt user
choice = raw_input("Run smooth trajectory? (y/n): ").strip().lower()

if choice == 'y':

    print("Generated smooth trajectory with %d points." % len(q2_traj))

    # Initialize port
    port = PortHandler(DEVICENAME)
    if not port.openPort():
        raise RuntimeError("Cannot open port")
    if not port.setBaudRate(BAUDRATE):
        raise RuntimeError("Cannot set baudrate")
    ph = PacketHandler(PROTOCOL_VERSION)

    # Set all joints to Position Mode
    print("Setting Position Mode...")
    for dxl_id in DXL_IDS:
        ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 0)
        ph.write1ByteTxRx(port, dxl_id, ADDR_OPERATING_MODE, MODE_POSITION)
        ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE, 1)
    time.sleep(0.5)

    # Group read
    grp_pos = GroupSyncRead(port, ph, ADDR_PRESENT_POSITION, LEN_POSITION)
    grp_cur = GroupSyncRead(port, ph, ADDR_PRESENT_CURRENT, LEN_CURRENT)
    for dxl_id in DXL_IDS:
        grp_pos.addParam(dxl_id)
        grp_cur.addParam(dxl_id)

    # Data storage
    data_q2_q3 = []
    data_currents_2_3 = []

    print("Starting smooth trajectory execution... (Ctrl+C to stop)")

    try:
        for idx in range(len(q2_traj)):
            q2_goal = int(q2_traj[idx])
            q3_goal = int(q3_traj[idx])
            # print('q2_goal:', q2_goal, ', q3_goal: ', q3_goal)

            # Send goal positions for q2,q3
            ph.write4ByteTxRx(port, 2, ADDR_GOAL_POSITION, q2_goal)
            ph.write4ByteTxRx(port, 3, ADDR_GOAL_POSITION, q3_goal)

            # Other joints fixed
            # for j_id, pos in fixed_positions.items():
                # ph.write4ByteTxRx(port, j_id, ADDR_GOAL_POSITION, pos)

            # Read positions and currents
            grp_pos.txRxPacket()
            grp_cur.txRxPacket()

            # time.sleep(4.5)

            q2_q3_rads = []
            currents_2_3 = []

            for dxl_id in DXL_IDS:
                raw_p = grp_pos.getData(dxl_id, ADDR_PRESENT_POSITION, LEN_POSITION)
                if raw_p >= (1 << 31):
                    raw_p -= (1 << 32)
                rad = (raw_p/4096.0)*2*math.pi

                raw_c = grp_cur.getData(dxl_id, ADDR_PRESENT_CURRENT, LEN_CURRENT)
                if raw_c >= 32768:
                    raw_c -= 65536
                curr = raw_c/1000.0

                if dxl_id == 2 or dxl_id == 3:
                    q2_q3_rads.append(rad)
                    currents_2_3.append(curr)

            data_q2_q3.append(q2_q3_rads)
            data_currents_2_3.append(currents_2_3)

            print("[%03d/%03d] q2,q3:" ,q2_goal, q3_goal,
                " currents(A):", ["%.3f"%x for x in currents_2_3])

            time.sleep(READ_PERIOD)

    except KeyboardInterrupt:
        print("Stopped by user.")
    finally:
        for dxl_id in DXL_IDS:
            ph.write1ByteTxRx(port, dxl_id, ADDR_TORQUE_ENABLE,1)
        port.closePort()
        print("Port closed.")

    # # Save data
    # np.save("q2_q3_positions_smooth_temp.npy", np.array(data_q2_q3))
    # np.save("q2_q3_currents_smooth_temp.npy", np.array(data_currents_2_3))
    # print("Saved q2_q3_positions_smooth_temp.npy and q2_q3_currents_smooth_temp.npy")

elif choice == 'n':
    print("Exiting without running trajectory.")
else:
    print("Invalid input. Exiting.")