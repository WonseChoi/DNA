#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
from sensor_msgs.msg import JointState
import time
import math
from dynamixel_sdk import PortHandler, PacketHandler, GroupSyncRead, COMM_SUCCESS
from serial.serialutil import SerialException

# Control table addresses (X-series, Protocol 2.0)
ADDR_OPERATING_MODE   = 11
ADDR_TORQUE_ENABLE    = 64
ADDR_PRESENT_CURRENT  = 126
ADDR_PRESENT_VELOCITY = 128
ADDR_PRESENT_POSITION = 132
LEN_CURRENT           = 2
LEN_VELOCITY          = 4
LEN_POSITION          = 4

OP_MODE_CURRENT = 0
DEVICENAME      = '/dev/ttyUSB0'
BAUDRATE        = 4000000
PROTOCOL_VERSION= 2.0
DXL_IDS         = [1,2,3,4,5,6]
READ_PERIOD     = 0.002    # seconds

class DynamixelStatePublisher:
    def __init__(self):
        rospy.init_node('dynamixel_state_publisher')
        self.joint_pub = rospy.Publisher('joint_states', JointState, queue_size=10)
        self.joint_names = ['joint{}'.format(i) for i in DXL_IDS]

        # 1) Port and packet handler setup
        self.port = PortHandler(DEVICENAME)
        if not self.port.openPort():
            rospy.logerr("Cannot open port %s", DEVICENAME)
            raise RuntimeError()
        if not self.port.setBaudRate(BAUDRATE):
            rospy.logerr("Cannot set baudrate %d", BAUDRATE)
            raise RuntimeError()
        self.ph = PacketHandler(PROTOCOL_VERSION)

        # 2) Set operating mode and torque off
        for dxl_id in DXL_IDS:
            self.ph.write1ByteTxRx(self.port, dxl_id, ADDR_OPERATING_MODE, OP_MODE_CURRENT)
            self.ph.write1ByteTxRx(self.port, dxl_id, ADDR_TORQUE_ENABLE, 0)

        # 3) GroupSyncRead setup
        self.grp_curr = GroupSyncRead(self.port, self.ph, ADDR_PRESENT_CURRENT, LEN_CURRENT)
        self.grp_vel  = GroupSyncRead(self.port, self.ph, ADDR_PRESENT_VELOCITY, LEN_VELOCITY)
        self.grp_pos  = GroupSyncRead(self.port, self.ph, ADDR_PRESENT_POSITION, LEN_POSITION)
        for g in (self.grp_curr, self.grp_vel, self.grp_pos):
            for dxl_id in DXL_IDS:
                g.addParam(dxl_id)

    def read_and_publish(self):
        rate = rospy.Rate(1.0 / READ_PERIOD)
        while not rospy.is_shutdown():
            try:
                self.grp_curr.txRxPacket()
                self.grp_vel.txRxPacket()
                self.grp_pos.txRxPacket()
            except SerialException as e:
                rospy.logwarn("Read error: %s", str(e))
                rate.sleep()
                continue

            msg = JointState()
            msg.header.stamp = rospy.Time.now()
            msg.name = self.joint_names
            msg.position = []
            msg.velocity = []
            msg.effort = []

            for dxl_id in DXL_IDS:
                raw_i = self.grp_curr.getData(dxl_id, ADDR_PRESENT_CURRENT, LEN_CURRENT)
                raw_v = self.grp_vel.getData(dxl_id, ADDR_PRESENT_VELOCITY, LEN_VELOCITY)
                raw_p = self.grp_pos.getData(dxl_id, ADDR_PRESENT_POSITION, LEN_POSITION)

                current_A = raw_i * 2.69/1000.0
                vel_rpm   = raw_v * 0.229
                # pos_rad   = (raw_p / 4096.0) * 2 * math.pi
                pos_rad   = (raw_p / 4096.0) * 360

                msg.effort.append(current_A)
                msg.velocity.append(vel_rpm)
                msg.position.append(pos_rad)

            self.joint_pub.publish(msg)
            rate.sleep()

    def shutdown(self):
        self.port.closePort()
        rospy.loginfo("Port closed.")

if __name__ == '__main__':
    try:
        node = DynamixelStatePublisher()
        node.read_and_publish()
    except rospy.ROSInterruptException:
        pass
    finally:
        node.shutdown()
