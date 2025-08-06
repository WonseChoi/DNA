#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import time
import socket
import select, sys, termios, tty
import numpy as np
import pinocchio as pin
import rospy
from ft_data_acquisit.msg import ftsensorMsg
from dynamixel_sdk import (
    PortHandler, PacketHandler,
    GroupSyncRead, GroupSyncWrite,
    COMM_SUCCESS
)

# ===== 사용자 설정 =====
URDF_PATH = "/home/gene/catkin_ws/src/rec_gripper_rgmc/src/SimRobot_0719.urdf"
MOTOR_IDS           = [1,2,3,4,5,6]
MODEL_JOINT_TO_ID   = [1,2,3,4,5]         # Pinocchio joint idx → DXL ID
GRAV_JOINT_INDEXES  = [1,2,3,4]           # 중력보상 대상 joint idx
JOINT_SIGNS         = np.array([1,-1,-1,1],dtype=float)
GRAV_DXL_IDS        = [MODEL_JOINT_TO_ID[i] for i in GRAV_JOINT_INDEXES]
OPERATING_MODE      = {1:0,2:0,3:0,4:16,5:16,6:0}
KT                  = {1:0.80,2:0.85,3:0.6,4:0.78,5:0.78,6:0.52}
PWM_TORQUE_REF      = {4:1.0,5:1.0}
PWM_LIMIT           = int(0.70 * 885)
GRAV_GAIN_INIT      = 0.1
GAIN_STEP           = 0.05
LPF_ALPHA           = 0.1
GAIN_RAMP_TIME      = 2.0
TORQUE_LIMITS       = np.array([1.0,1.0,0.6,0.6])
RATE_DMAX           = 0.05

FREQUENCY           = 400.0
DT                   = 1.0 / FREQUENCY
OFFSET_AVG_SAMPLES  = 15
PRINT_PERIOD        = 1.0

# 통신 설정
DEVICENAME         = '/dev/ttyUSB0'
BAUDRATE           = 1000000
PROTOCOL_VERSION   = 2.0

# Control table 레지스터
ADDR_TORQUE_ENABLE   = 64
ADDR_OPERATING_MODE  = 11
ADDR_GOAL_CURRENT    = 102
ADDR_PRESENT_CURRENT = 126
ADDR_PRESENT_VELOCITY= 128
ADDR_PRESENT_POSITION= 132
LEN_PRESENT_POSITION = 4
LEN_PRESENT_VELOCITY = 4
LEN_CUR              = 2

# RB10 설정
RB10_IP             = "192.168.111.50"
RB10_CMD_PORT       = 5000
CMD_TIMEOUT         = 1.0

# 단위 변환
CURRENT_UNIT_A      = 0.00269
TICKS_TO_RAD        = 2.0 * math.pi / 4096.0
VEL_UNIT_TO_RAD_PER_SEC = 0.229 * 2.0 * math.pi / 60.0

# ===== 유틸 함수 =====
def _signed(val, bits):
    if val & (1 << (bits-1)):
        val -= (1 << bits)
    return val

def kbhit():
    dr, _, _ = select.select([sys.stdin], [], [], 0)
    return dr

def getch():
    if not kbhit():
        return None
    return sys.stdin.read(1)

def set_cbreak():
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    return fd, old

def restore(fd, old):
    termios.tcsetattr(fd, termios.TCSADRAIN, old)

def setRealMode():
    # cmd_socket.send("pgmode real".encode())
    time.sleep(1)

def setSimulationMode():
    cmd_socket.send("pgmode simulation".encode())
    time.sleep(1)

class LeaderArmTeleop:
    def __init__(self):
        global cmd_socket
        rospy.init_node("teleop_with_force_feedback", anonymous=True)
        self.ft_data = np.zeros(6)
        rospy.Subscriber("/ftsensor", ftsensorMsg, self.ft_callback)

        cmd_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        cmd_socket.settimeout(CMD_TIMEOUT)
        cmd_socket.connect((RB10_IP, RB10_CMD_PORT))
        print("[INFO] Connected to RB10.")

        print("real? (y/n)")
        comm = input().strip().lower()
        if comm == "y":
            setRealMode()
        elif comm == "n":
            setSimulationMode()
        else:
            raise ValueError("Input must be 'y' or 'n'.")

        self.port = PortHandler(DEVICENAME)
        if not self.port.openPort():
            raise RuntimeError("Cannot open port")
        if not self.port.setBaudRate(BAUDRATE):
            raise RuntimeError("Cannot set baudrate")
        self.ph = PacketHandler(PROTOCOL_VERSION)

        for dxl in MOTOR_IDS:
            self.ph.write1ByteTxRx(self.port, dxl, ADDR_TORQUE_ENABLE, 0)
        time.sleep(0.05)
        for dxl in GRAV_DXL_IDS:
            self.ph.write1ByteTxRx(self.port, dxl, ADDR_OPERATING_MODE, OPERATING_MODE[dxl])
            self.ph.write1ByteTxRx(self.port, dxl, ADDR_TORQUE_ENABLE, 1)
        self.ph.write1ByteTxRx(self.port, 5, ADDR_TORQUE_ENABLE, 0)

        self.grp_pos = GroupSyncRead(self.port, self.ph, ADDR_PRESENT_POSITION, LEN_PRESENT_POSITION)
        self.grp_vel = GroupSyncRead(self.port, self.ph, ADDR_PRESENT_VELOCITY, LEN_PRESENT_VELOCITY)
        self.grp_cur = GroupSyncRead(self.port, self.ph, ADDR_PRESENT_CURRENT, LEN_CUR)
        for dxl in MOTOR_IDS:
            self.grp_pos.addParam(dxl)
            self.grp_vel.addParam(dxl)
            self.grp_cur.addParam(dxl)
        self.writer_cur = GroupSyncWrite(self.port, self.ph, ADDR_GOAL_CURRENT, 2)

        self.model = pin.buildModelFromUrdf(URDF_PATH)
        self.data  = self.model.createData()

        self.offsets = self.capture_offsets(OFFSET_AVG_SAMPLES)
        print(f"[INFO] Offsets: {self.offsets}")

        self.fd, self.old = set_cbreak()
        self.gain_target = GRAV_GAIN_INIT
        self.tau_prev    = np.zeros(len(GRAV_JOINT_INDEXES))
        self.tau_rl_prev = np.zeros(len(GRAV_JOINT_INDEXES))

    def ft_callback(self, msg):
        self.ft_data = np.array([
            msg.Fx,
            msg.Fy,
            msg.Fz,
            msg.Mx,
            msg.My,
            msg.Mz
        ])

    def capture_offsets(self, samples):
        acc = {i:0 for i in GRAV_DXL_IDS}
        for _ in range(samples):
            self.grp_pos.txRxPacket()
            self.grp_cur.txRxPacket()
            for i in GRAV_DXL_IDS:
                p = self.grp_pos.getData(i, ADDR_PRESENT_POSITION, LEN_PRESENT_POSITION)
                acc[i] += _signed(p, 32)
            time.sleep(0.002)
        return {i:int(round(acc[i]/samples)) for i in GRAV_DXL_IDS}

    def read_states(self):
        self.grp_pos.txRxPacket()
        self.grp_vel.txRxPacket()
        self.grp_cur.txRxPacket()
        pos, vel, cur = {}, {}, {}
        for dxl in MOTOR_IDS:
            pos[dxl] = _signed(self.grp_pos.getData(dxl, ADDR_PRESENT_POSITION, LEN_PRESENT_POSITION), 32)
            vel[dxl] = _signed(self.grp_vel.getData(dxl, ADDR_PRESENT_VELOCITY, LEN_PRESENT_VELOCITY), 32)
            cur[dxl] = _signed(self.grp_cur.getData(dxl, ADDR_PRESENT_CURRENT, LEN_CUR), 16)
        return pos, vel, cur

    def send_gravity_and_teleop(self):
        print("[INFO] Loop start. g/G to adjust gain, q to quit.")
        start = time.time()
        last_print = start
        try:
            while not rospy.is_shutdown():
                t0 = time.time()
                pos_raw, vel_raw, _ = self.read_states()

                q_full  = np.zeros(self.model.nq)
                dq_full = np.zeros(self.model.nv)
                for sign, pj in zip(JOINT_SIGNS, GRAV_JOINT_INDEXES):
                    dxl = MODEL_JOINT_TO_ID[pj]
                    ticks = pos_raw[dxl] - self.offsets[dxl]
                    q_full[pj]  = sign * ticks * TICKS_TO_RAD
                    dq_full[pj] = sign * vel_raw[dxl] * VEL_UNIT_TO_RAD_PER_SEC
                tau_full = pin.rnea(self.model, self.data, q_full, dq_full, np.zeros_like(dq_full))
                tau = tau_full[GRAV_JOINT_INDEXES]

                elapsed = t0 - start
                ramp = min(1.0, elapsed/GAIN_RAMP_TIME)
                tau_g = LPF_ALPHA*(self.gain_target*ramp*tau) + (1-LPF_ALPHA)*self.tau_prev
                self.tau_prev = tau_g.copy()
                tau_clamped = np.clip(tau_g, -TORQUE_LIMITS, TORQUE_LIMITS)
                delta = np.clip(tau_clamped - self.tau_rl_prev, -RATE_DMAX, RATE_DMAX)
                tau_clamped = self.tau_rl_prev + delta
                self.tau_rl_prev = tau_clamped.copy()

                # External force torque
                ee_id = self.model.getJointId("Joint5")
                J = pin.computeJointJacobian(self.model, self.data, q_full, ee_id)
                J_tool = J[:6, GRAV_JOINT_INDEXES]
                FORCE_GAIN = 0.5
                tau_ext = np.clip(FORCE_GAIN*(J_tool.T @ self.ft_data), -0.3, 0.3)
            
                tau_total = tau_clamped + tau_ext

                self.writer_cur.clearParam()
                for idx, pj in enumerate(GRAV_JOINT_INDEXES):
                    dxl = MODEL_JOINT_TO_ID[pj]
                    I = tau_total[idx] / KT[dxl]
                    unit = int(np.clip(I/CURRENT_UNIT_A, -2047, 2047)) & 0xFFFF
                    self.writer_cur.addParam(dxl, [unit & 0xFF, (unit >> 8) & 0xFF])
                self.writer_cur.txPacket()

                pos_deg = [pos_raw[i] * 360.0 / 4096.0 for i in MOTOR_IDS]
                pos_calibrated = [pos_deg[0], -pos_deg[1]+290, -pos_deg[2]+180, -pos_deg[3], pos_deg[4]+135, -pos_deg[5]+90]
                if pos_calibrated != [0.0, 290.0, 180.0, 360.0, 135.0, 90.0]:
                    cmd_pos = [max(-360, min(360, p)) for p in pos_calibrated]
                    cmd_str = ("move_servo_j(jnt[{:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}],0.010,0.1,0.02,0.2)").format(*cmd_pos)
                    cmd_socket.send(cmd_str.encode())

                if t0 - last_print > PRINT_PERIOD:
                    last_print = t0
                    qd = np.round(np.degrees(q_full[GRAV_JOINT_INDEXES]), 2)
                    print(f"[{elapsed:5.2f}s] gain={self.gain_target:.2f} q(deg)={qd}, tau_ext={np.round(tau_ext, 3)}")

                k = getch()
                if k == 'q':
                    break
                elif k == 'g':
                    self.gain_target = max(0.0, self.gain_target - GAIN_STEP)
                    print(f"[INFO] gain={self.gain_target:.2f}")
                elif k == 'G':
                    self.gain_target += GAIN_STEP
                    print(f"[INFO] gain={self.gain_target:.2f}")

                dt_loop = time.time() - t0
                if dt_loop < DT:
                    time.sleep(DT - dt_loop)
                else:
                    print(f"[OVERRUN] {dt_loop*1000:.2f} ms")
        finally:
            self.shutdown()

    def shutdown(self):
        for dxl in MOTOR_IDS:
            self.ph.write1ByteTxRx(self.port, dxl, ADDR_TORQUE_ENABLE, 0)
        self.port.closePort()
        cmd_socket.close()
        restore(self.fd, self.old)
        print("[INFO] Clean shutdown")

if __name__ == '__main__':
    node = LeaderArmTeleop()
    node.send_gravity_and_teleop()
  