#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import math
import time
import socket
from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncRead, COMM_SUCCESS
from serial.serialutil import SerialException

# Control table addresses
ADDR_TORQUE_ENABLE    = 64
ADDR_PRESENT_POSITION = 132
LEN_POSITION          = 4

DEVICENAME      = '/dev/ttyUSB0'
BAUDRATE        = 1000000
PROTOCOL_VERSION= 2.0
DXL_IDS         = [1,2,3,4,5,6]
READ_PERIOD     = 0.01  # seconds

# safety
POS_LIMIT = 360
# MAX_JUMP = 30.0

# VEL_LIMIT = 60.0 -> better change limit setting in sdk
# RB10 IP & ports
RB10_IP = "192.168.111.50"
RB10_CMD_PORT = 5000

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

class DynamixelToRB10:
    def __init__(self):
        rospy.init_node('dynamixel_to_rb10')
        self.rate = rospy.Rate(1.0 / READ_PERIOD)

        # === Connect RB10 Command Socket ===
        global cmd_socket
        cmd_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        cmd_socket.connect((RB10_IP, RB10_CMD_PORT))
        rospy.loginfo("Connected to RB10 at %s:%d", RB10_IP, RB10_CMD_PORT)

        # === Mode selection (style you provided) ===
        print("real? (y/n)")
        comm = raw_input().strip()
        if comm == "y":
            setRealMode()
            print("set_real_mode")
        elif comm == "n":
            setSimulationMode()
            print("set_simulation_mode")
        else:
            raise ValueError("y or n")

        # === Dynamixel port and handler ===
        self.port = PortHandler(DEVICENAME)
        if not self.port.openPort():
            rospy.logerr("Cannot open port %s", DEVICENAME)
            raise RuntimeError()
        if not self.port.setBaudRate(BAUDRATE):
            rospy.logerr("Cannot set baudrate %d", BAUDRATE)
            raise RuntimeError()
        self.ph = PacketHandler(PROTOCOL_VERSION)

        # === Torque on ===
        # for dxl_id in DXL_IDS:
        #     self.ph.write1ByteTxRx(self.port, dxl_id, ADDR_TORQUE_ENABLE, 1)

        # === GroupSyncRead ===
        self.grp_pos = GroupSyncRead(self.port, self.ph, ADDR_PRESENT_POSITION, LEN_POSITION)
        for dxl_id in DXL_IDS:
            self.grp_pos.addParam(dxl_id)

        rospy.loginfo("Initialization done.")

    def loop(self):
        while not rospy.is_shutdown():
            try:
                self.grp_pos.txRxPacket()
            except SerialException as e:
                rospy.logwarn("Read error: %s", str(e))
                self.rate.sleep()
                continue

            pos_deg = []
            # for dxl_id in DXL_IDS:
            #     raw_p = self.grp_pos.getData(dxl_id, ADDR_PRESENT_POSITION, LEN_POSITION)
            #     
            for dxl_id in DXL_IDS:
                # 1) unsigned 32-bit 읽어오기
                raw_u = self.grp_pos.getData(dxl_id, ADDR_PRESENT_POSITION, LEN_POSITION)

                # 2) signed 32-bit 으로 변환
                if raw_u >= (1 << 31):
                    raw = raw_u - (1 << 32)
                else:
                    raw = raw_u

                # 3) radians/degrees 변환 (4096 counts = 2π)
                rad = (raw / 4096.0) * 2 * math.pi
                deg = radians_to_degrees(rad)
                pos_deg.append(deg)


            pos_calibrated = [
                pos_deg[0],
                -pos_deg[1]+180,
                -pos_deg[2]+180,
                -pos_deg[3],
                pos_deg[4]+180-45,
                -pos_deg[5]+90
            ]
            
            # pos_calibrated = [
            #     pos_deg[0]-180,
            #     -pos_deg[1]+180,
            #     -pos_deg[2]-90,
            #     -pos_deg[3]+360,
            #     pos_deg[4]+180,
            #     -pos_deg[5]
            # ]

            # pos_calibrated = [
            #     pos_deg[0]-180,
            #     -pos_deg[1]+180,
            #     -pos_deg[2]+180,
            #     -pos_deg[3],
            #     pos_deg[4]+180,
            #     -pos_deg[5]+90
            # ]

                # -pos_deg[3],
                # pos_deg[4]-180,
                # -pos_deg[5]+360

            #When pos_calibrated has been modified, the code below should be updated accordingly.!!

            if pos_calibrated == [0.0, 180.0, 180.0, 0.0, 135.0, 90.0]:
                print("[WARNING] Default pose detected, skipping sendCommand.")
            else:
                cmd_pos = [max(-POS_LIMIT, min(POS_LIMIT, p)) for p in pos_calibrated]
                sendCommand(
                    "move_servo_j(jnt[{:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}],0.010,0.1,0.02,0.2)".format(
                        *cmd_pos
                    )
                )
                print("pos_deg", pos_calibrated)

            # 사용자 입력으로 루프 종료
            # user_input = raw_input("Press Enter to continue or type 'q' to quit: ")
            # if user_input.strip().lower() == 'q':
            #     print("Quitting loop.")
            #     break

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
        node = DynamixelToRB10()
        node.loop()
    except rospy.ROSInterruptException:
        pass
    finally:
        if node is not None:
            node.shutdown()
