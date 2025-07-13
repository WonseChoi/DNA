#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import math
import time
import socket
import numpy as np
from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncRead, COMM_SUCCESS
from serial.serialutil import SerialException

# Control table addresses
ADDR_TORQUE_ENABLE = 64
ADDR_PRESENT_POSITION = 132
LEN_POSITION = 4
ADDR_OPERATING_MODE = 11
MODE_CURRENT = 0
ADDR_GOAL_CURRENT = 102
LEN_GOAL_CURRENT = 2

DEVICENAME = '/dev/ttyUSB0'
BAUDRATE = 1000000
PROTOCOL_VERSION = 2.0
DXL_IDS = [1,2,3,4,5,6]
READ_PERIOD = 0.02  # seconds

# Safety
POS_LIMIT = 360

# RB10 IP & Port
RB10_IP = "192.168.111.50"
RB10_CMD_PORT = 5000

# Load gravity compensation data
q2_q3_data = np.load("q2_q3_positions_smooth.npy")
currents_data = np.load("q2_q3_currents_smooth.npy")
print("Loaded gravity compensation data.")

# Gains & Filters
k_gain_2 = 0.6
k_gain_3 = 1.2
alpha2 = 0.65
alpha3 = 0.57

# Global socket
cmd_socket = None

def sendCommand(cmd):
    global cmd_socket
    if cmd_socket is None:
        raise RuntimeError("cmd_socket is not connected")
    cmd_socket.send(cmd.encode())

def setRealMode():
    sendCommand("pgmode real")
    time.sleep(1)

def setSimulationMode():
    sendCommand("pgmode simulation")
    time.sleep(1)

def radians_to_degrees(r):
    return r * 180.0 / math.pi

class LeaderArmTeleop:
    def __init__(self):
        rospy.init_node('leader_arm_teleop')
        self.rate = rospy.Rate(1.0 / READ_PERIOD)

        # Connect RB10
        global cmd_socket
        cmd_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        cmd_socket.connect((RB10_IP, RB10_CMD_PORT))
        rospy.loginfo("Connected to RB10.")

        print("real? (y/n)")
        comm = raw_input().strip()
        if comm == "y":
            setRealMode()
        elif comm == "n":
            setSimulationMode()
        else:
            raise ValueError("y or n")

        # Initialize Dynamixel
        self.port = PortHandler(DEVICENAME)
        if not self.port.openPort():
            raise RuntimeError("Cannot open port")
        if not self.port.setBaudRate(BAUDRATE):
            raise RuntimeError("Cannot set baudrate")
        self.ph = PacketHandler(PROTOCOL_VERSION)

        # Set modes: q2/q3 to current mode
        for dxl_id in DXL_IDS:
            self.ph.write1ByteTxRx(self.port, dxl_id, ADDR_TORQUE_ENABLE, 0)
            if dxl_id in [2,3,5]:
                self.ph.write1ByteTxRx(self.port, dxl_id, ADDR_OPERATING_MODE, MODE_CURRENT)
                self.ph.write1ByteTxRx(self.port, dxl_id, ADDR_TORQUE_ENABLE, 1)
            else:
                rospy.loginfo("Joint %d: Torque disabled.", dxl_id)

        self.grp_pos = GroupSyncRead(self.port, self.ph, ADDR_PRESENT_POSITION, LEN_POSITION)
        for dxl_id in DXL_IDS:
            self.grp_pos.addParam(dxl_id)

        self.prev_current2 = 0.0
        self.prev_current3 = 0.0

    def loop(self):
        while not rospy.is_shutdown():
            self.grp_pos.txRxPacket()
            pos_deg = []
            q2_rad = None
            q3_rad = None

            for dxl_id in DXL_IDS:
                raw_u = self.grp_pos.getData(dxl_id, ADDR_PRESENT_POSITION, LEN_POSITION)
                if raw_u >= (1<<31):
                    raw = raw_u - (1<<32)
                else:
                    raw = raw_u
                rad = (raw / 4096.0) * 2 * math.pi
                deg = radians_to_degrees(rad)
                pos_deg.append(deg)

                if dxl_id ==2:
                    q2_rad = rad
                if dxl_id ==3:
                    q3_rad = rad

            # Gravity compensation
            if q2_rad is not None and q3_rad is not None:
                diffs = np.linalg.norm(q2_q3_data - np.array([q2_rad, q3_rad]), axis=1)
                idx = np.argmin(diffs)
                current2 = currents_data[idx,0] * k_gain_2
                current3 = currents_data[idx,1] * k_gain_3

                # 2) Apply condition overrides BEFORE filtering
                if current2 * 1000 > -110:
                    current2 = -110.0 / 1000.0
                if q2_rad < 2.95:
                    current2 = -30.0 / 1000.0
                if current3 * 1000 < -195:
                    current3 = -195.0 / 1000.0

                # 3) Low-pass filter AFTER applying conditions
                filtered2 = alpha2 * self.prev_current2 + (1-alpha2)*current2
                filtered3 = alpha3 * self.prev_current3 + (1-alpha3)*current3

                # 4) Save for next iteration
                self.prev_current2 = filtered2
                self.prev_current3 = filtered3

                # 5) Convert to mA and clamp
                reg2 = int(max(min(filtered2 * 1000, 1193), -1193))
                reg3 = int(max(min(filtered3 * 1000, 1193), -1193))

                self.ph.write2ByteTxRx(self.port, 2, ADDR_GOAL_CURRENT, reg2)
                self.ph.write2ByteTxRx(self.port, 3, ADDR_GOAL_CURRENT, reg3)
            
            print("q2: %.3f rad, q3: %.3f rad | Filtered currents: [%.3f, %.3f] A" %
            (radians_to_degrees(q2_rad), radians_to_degrees(q3_rad), reg2, reg3))

            # Convert angles to RB10 joint positions
            pos_calibrated = [
                pos_deg[0]-180,
                -pos_deg[1]+180,
                -pos_deg[2]+180,
                -pos_deg[3]+360,
                pos_deg[4]+180,
                -pos_deg[5]+90
            ]
            cmd_pos = [max(-POS_LIMIT, min(POS_LIMIT, p)) for p in pos_calibrated]

            sendCommand(
                "move_servo_j(jnt[{:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}],0.010,0.1,0.02,0.2)".format(
                    *cmd_pos
                )
            )

            # print("RB10 Command:", cmd_pos)
            self.rate.sleep()

    def shutdown(self):
        self.port.closePort()
        rospy.loginfo("Dynamixel port closed.")
        if cmd_socket:
            cmd_socket.close()
            rospy.loginfo("RB10 socket closed.")

if __name__ == '__main__':
    node = None
    try:
        node = LeaderArmTeleop()
        node.loop()
    except rospy.ROSInterruptException:
        pass
    finally:
        if node is not None:
            node.shutdown()
