#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import math
import time
import socket
import select, sys, termios, tty
import numpy as np
import pinocchio as pin
from dynamixel_sdk import (
    PortHandler, PacketHandler,
    GroupSyncRead, GroupSyncWrite,
    COMM_SUCCESS
)
from pymodbus.client import ModbusTcpClient   # RG2 제어를 위한 추가

# ===== 사용자 설정 =====
URDF_PATH = "/home/gene/catkin_ws/src/rec_gripper_rgmc/src/SimRobot_0719.urdf"
MOTOR_IDS = [1,2,3,4,5,6,7]  # 7번 모터까지 제어
MODEL_JOINT_TO_ID   = [1,2,3,4,5]  # (수정: 6자유도라면 [1,2,3,4,5,6])
GRAV_JOINT_INDEXES  = [1,2,3,4]
JOINT_SIGNS         = np.array([1,-1,-1,1],dtype=float)
GRAV_DXL_IDS        = [MODEL_JOINT_TO_ID[i] for i in GRAV_JOINT_INDEXES]
OPERATING_MODE      = {1:0,2:0,3:0,4:16,5:16,6:0,7:0}
KT                  = {1:0.80,2:0.85,3:0.6,4:0.78,5:0.78,6:0.52,7:0.52}
PWM_TORQUE_REF      = {4:1.0,5:1.0}
PWM_LIMIT           = int(0.70 * 885)
GRAV_GAIN_INIT      = 0.0
GAIN_STEP           = 0.025
LPF_ALPHA           = 0.1
GAIN_RAMP_TIME      = 2.0
TORQUE_LIMITS       = np.array([1.0,1.0,0.6,0.6])
RATE_DMAX           = 0.05

FREQUENCY           = 400.0
DT                  = 1.0 / FREQUENCY
OFFSET_AVG_SAMPLES  = 15
PRINT_PERIOD        = 1.0

# 통신 설정
DEVICENAME         = '/dev/ttyUSB0'
BAUDRATE           = 1000000
PROTOCOL_VERSION   = 2.0

# Control table 레지스터
ADDR_TORQUE_ENABLE   = 64
ADDR_OPERATING_MODE  = 11
ADDR_GOAL_PWM        = 100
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

# ===== RG2 Gripper 설정 =====
RG2_IP = "192.168.1.100"  # 실제 그리퍼 IP로 변경
RG2_PORT = 502
RG2_MIN_WIDTH = 0     # mm (완전 닫힘)
RG2_MAX_WIDTH = 110   # mm (완전 열림)
RG2_REGISTER_ADDR = 1000  # 실제 RG2 그리퍼 매뉴얼에서 width 제어용 register 번호를 확인하세요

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
    cmd_socket.send("pgmode real".encode())
    time.sleep(1)

def setSimulationMode():
    cmd_socket.send("pgmode simulation".encode())
    time.sleep(1)

# ===== Teleoperation + GravityComp 클래스 =====
class LeaderArmTeleop:
    def __init__(self):
        # RB10 소켓 연결
        global cmd_socket
        cmd_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        cmd_socket.settimeout(CMD_TIMEOUT)
        cmd_socket.connect((RB10_IP, RB10_CMD_PORT))
        print("[INFO] Connected to RB10.")

        # real/simulation 모드 선택
        print("real? (y/n)")
        comm = input().strip().lower()
        if comm == "y":
            setRealMode()
        elif comm == "n":
            setSimulationMode()
        else:
            raise ValueError("Input must be 'y' or 'n'.")

        # Dynamixel 초기화
        self.port = PortHandler(DEVICENAME)
        if not self.port.openPort():
            raise RuntimeError("Cannot open port")
        if not self.port.setBaudRate(BAUDRATE):
            raise RuntimeError("Cannot set baudrate")
        self.ph = PacketHandler(PROTOCOL_VERSION)

        # Torque off → mode 설정 → Torque on
        for dxl in MOTOR_IDS:
            self.ph.write1ByteTxRx(self.port, dxl, ADDR_TORQUE_ENABLE, 0)
        time.sleep(0.05)
        for dxl in GRAV_DXL_IDS:
            self.ph.write1ByteTxRx(self.port, dxl, ADDR_OPERATING_MODE, OPERATING_MODE[dxl])
            self.ph.write1ByteTxRx(self.port, dxl, ADDR_TORQUE_ENABLE, 1)

        # 상태 리더: Position, Velocity, Current
        self.grp_pos = GroupSyncRead(self.port, self.ph, ADDR_PRESENT_POSITION, LEN_PRESENT_POSITION)
        self.grp_vel = GroupSyncRead(self.port, self.ph, ADDR_PRESENT_VELOCITY, LEN_PRESENT_VELOCITY)
        self.grp_cur = GroupSyncRead(self.port, self.ph, ADDR_PRESENT_CURRENT, LEN_CUR)
        for dxl in MOTOR_IDS:
            self.grp_pos.addParam(dxl)
            self.grp_vel.addParam(dxl)
            self.grp_cur.addParam(dxl)
        self.writer_cur = GroupSyncWrite(self.port, self.ph, ADDR_GOAL_CURRENT, 2)

        # Pinocchio 모델 로드
        self.model = pin.buildModelFromUrdf(URDF_PATH)
        self.data  = self.model.createData()

        # 오프셋 캡처
        self.offsets = self.capture_offsets(OFFSET_AVG_SAMPLES)
        print(f"[INFO] Offsets: {self.offsets}")

        # 키보드 비차단 모드
        self.fd, self.old = set_cbreak()
        self.gain_target = GRAV_GAIN_INIT
        self.tau_prev    = np.zeros(len(GRAV_JOINT_INDEXES))
        self.tau_rl_prev = np.zeros(len(GRAV_JOINT_INDEXES))

        # --- RG2 Gripper Modbus TCP setup ---
        self.rg2_client = ModbusTcpClient(RG2_IP, port=RG2_PORT)
        if not self.rg2_client.connect():
            print("[ERROR] Cannot connect to RG2 gripper")
            exit(1)
        print("[INFO] Connected to RG2 gripper at {}:{}".format(RG2_IP, RG2_PORT))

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
            p_raw = self.grp_pos.getData(dxl, ADDR_PRESENT_POSITION, LEN_PRESENT_POSITION)
            v_raw = self.grp_vel.getData(dxl, ADDR_PRESENT_VELOCITY, LEN_PRESENT_VELOCITY)
            c_raw = self.grp_cur.getData(dxl, ADDR_PRESENT_CURRENT, LEN_CUR)
            pos[dxl] = _signed(p_raw, 32)
            vel[dxl] = _signed(v_raw, 32)
            cur[dxl] = _signed(c_raw, 16)
        return pos, vel, cur

    def send_gravity_and_teleop(self):
        print("[INFO] Loop start. g/G to adjust gain, q to quit.")
        start = time.time()
        last_print = start
        try:
            while True:
                t0 = time.time()
                pos_raw, vel_raw, _ = self.read_states()

                # 중력보상 계산 (생략 가능)
                q_full  = np.zeros(self.model.nq)
                dq_full = np.zeros(self.model.nv)
                for sign, pj in zip(JOINT_SIGNS, GRAV_JOINT_INDEXES):
                    dxl = MODEL_JOINT_TO_ID[pj]
                    ticks = pos_raw[dxl] - self.offsets[dxl]
                    q_full[pj]  = sign * ticks * TICKS_TO_RAD
                    dq_full[pj] = sign * vel_raw[dxl] * VEL_UNIT_TO_RAD_PER_SEC
                tau_full = pin.rnea(self.model, self.data, q_full, dq_full, np.zeros_like(dq_full))
                tau = tau_full[GRAV_JOINT_INDEXES]

                # gain ramp, LPF, clamp, rate limit
                elapsed     = t0 - start
                ramp        = min(1.0, elapsed/GAIN_RAMP_TIME)
                tau_g       = LPF_ALPHA*(self.gain_target*ramp*tau) + (1-LPF_ALPHA)*self.tau_prev
                self.tau_prev = tau_g.copy()
                tau_clamped = np.clip(tau_g, -TORQUE_LIMITS, TORQUE_LIMITS)
                delta       = np.clip(tau_clamped-self.tau_rl_prev, -RATE_DMAX, RATE_DMAX)
                tau_clamped = self.tau_rl_prev + delta
                self.tau_rl_prev = tau_clamped.copy()

                # Dynamixel 전류 명령 송신
                self.writer_cur.clearParam()
                for idx, pj in enumerate(GRAV_JOINT_INDEXES):
                    dxl = MODEL_JOINT_TO_ID[pj]
                    I    = tau_clamped[idx] / KT[dxl]
                    unit = int(np.clip(I/CURRENT_UNIT_A, -2047, 2047)) & 0xFFFF
                    self.writer_cur.addParam(dxl, [unit & 0xFF, (unit >> 8) & 0xFF])
                self.writer_cur.txPacket()

                # RB10 텔레오퍼레이션 (생략 가능)
                pos_deg = [pos_raw[i] * 360.0 / 4096.0 for i in MOTOR_IDS]
                pos_calibrated = [
                    pos_deg[0],
                    -pos_deg[1] +290,
                    -pos_deg[2] + 180,
                    -pos_deg[3] + 360,
                    pos_deg[4] + 135,
                    -pos_deg[5] + 90,
                    pos_deg[6] if len(pos_deg) > 6 else 0  # 7번째 모터 각도 (디버깅용)
                ]
                # 기본 포즈(디폴트 위치)일 경우 전송 건너뛰기
                if pos_calibrated[:6] == [0.0, 290.0, 180.0, 360.0, 135.0, 90.0]:
                    print("[WARNING] Default pose detected, skipping sendCommand.")
                else:
                    cmd_pos = [max(-360, min(360, p)) for p in pos_calibrated[:6]]
                    cmd_str = (
                        "move_servo_j(jnt[{:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}],"
                        "0.010,0.1,0.02,0.2)"
                    ).format(*cmd_pos)
                    cmd_socket.send(cmd_str.encode())
                    print("pos_deg", pos_calibrated)

                # === RG2 그리퍼 제어 (7번 모터 → RG2 width 매핑) ===
               # === RG2 그리퍼 제어 (7번 모터 → RG2 width 매핑) ===
                dyna7_ticks = pos_raw[7] - (self.offsets[7] if 7 in self.offsets else 0)
                dyna7_deg = dyna7_ticks * (360.0 / 4096.0)

# 범위 제한 (0 ~ 28도)
                dyna7_deg = max(0.0, min(28.0, dyna7_deg))

# 0(open) ~ 1(close) 비율
                grip_ratio = dyna7_deg / 28.0

# RG2 width 계산 (110mm: open, 0mm: close)
                rg2_width = int(RG2_MAX_WIDTH - grip_ratio * (RG2_MAX_WIDTH - RG2_MIN_WIDTH))

                try:
                    self.rg2_client.write_register(RG2_REGISTER_ADDR, rg2_width)
                except Exception as e:
                    print(f"[WARN] RG2 송신 실패: {e}")

                # 출력 및 키 입력 처리
                if t0 - last_print > PRINT_PERIOD:
                    last_print = t0
                    qd = np.round(np.degrees(q_full[GRAV_JOINT_INDEXES]), 2)
                    print(f"[{elapsed:5.2f}s] gain={self.gain_target:.2f} q(deg)={qd}")
                    print(f"[INFO] Dyna7 rad: {dyna7_rad:.3f}, RG2 width: {rg2_width}")

                k = getch()
                if k == 'q':
                    break
                elif k == 'g':
                    self.gain_target = max(0.0, self.gain_target - GAIN_STEP)
                    print(f"[INFO] gain={self.gain_target:.2f}")
                elif k == 'G':
                    self.gain_target += GAIN_STEP
                    print(f"[INFO] gain={self.gain_target:.2f}")

                # 루프 타이밍
                dt_loop = time.time() - t0
                if dt_loop < DT:
                    time.sleep(DT - dt_loop)
                else:
                    print(f"[OVERRUN] {dt_loop*1000:.2f} ms")
        except KeyboardInterrupt:
            pass
        finally:
            self.shutdown()

    def shutdown(self):
        # 토크 해제 및 자원 정리
        for dxl in MOTOR_IDS:
            self.ph.write1ByteTxRx(self.port, dxl, ADDR_TORQUE_ENABLE, 0)
        self.port.closePort()
        cmd_socket.close()
        restore(self.fd, self.old)
        self.rg2_client.close()
        print("[INFO] Clean shutdown")

# ============ 메인 실행 ============
if __name__ == '__main__':
    node = LeaderArmTeleop()
    node.send_gravity_and_teleop()
