#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys, time, math, select, termios, tty
from pathlib import Path
import numpy as np
import pinocchio as pin
from dynamixel_sdk import (
    PortHandler, PacketHandler,
    GroupSyncRead, GroupSyncWrite,
    COMM_SUCCESS
)

# ============================= USER CONFIG =============================

URDF_PATH = Path("/home/gene/catkin_ws/src/rec_gripper_rgmc/src/SimRobot_0719.urdf").resolve()

# Dynamixel IDs physically present
MOTOR_IDS = [1,2,3,4,5,6]

# Pinocchio joint 순서(가정): [base, shoulder, elbow, wrist1, wrist2]
# 각 Pinocchio joint index -> Dynamixel ID
MODEL_JOINT_TO_ID = [1, 2, 3, 4,5]

# 중력보상 적용할 Pinocchio joint 인덱스( base 제외 )
GRAV_JOINT_INDEXES = [1, 2, 3, 4]   # shoulder, elbow, wrist1, wrist2

# 위 GRAV_JOINT_INDEXES 순서대로 관절 방향 부호
JOINT_SIGNS = np.array([1, -1, -1, 1], dtype=float)



# 해당 중력보상 대상 Pinocchio joints에 대응하는 Dynamixel ID 리스트
GRAV_DXL_IDS = [MODEL_JOINT_TO_ID[i] for i in GRAV_JOINT_INDEXES]

# Operating mode: 0=current, 16=PWM
OPERATING_MODE = {
    1: 0,    # base (torque disable 예정)
    2: 0,    # shoulder current
    3: 0,    # elbow current
    4: 16,   # wrist1 PWM
    5: 16,   # wrist2 PWM
    6: 0,    # optional (not in gravity set)
    7: 0     # optional
}

# 전류→토크 Kt (N·m / A), PWM 관절도 참고용으로 둠
KT = {
    1: 0.80,
    2: 0.85,
    3: 0.6,
    4: 0.78,
    5: 0.78,
    6: 0.52,
    7: 0.52
}

# PWM 선형 매핑용 참조 토크 (보수적으로 낮게)
PWM_TORQUE_REF = {4: 1.0, 5: 1.0}
PWM_LIMIT = int(0.70 * 885)   # soft limit (70%)

# 초기 중력보상 gain
GRAV_GAIN_INIT = 0.1
GAIN_STEP = 0.05
LPF_ALPHA = 0.1           # 낮을수록 더 부드럽게
GAIN_RAMP_TIME = 2.0       # 초

# 중력보상 대상 4관절 토크 제한 (Nm) 순서: shoulder, elbow, wrist1, wrist2
TORQUE_LIMITS = np.array([1.0, 1.0, 0.6, 0.6])

# 안전한 토크 변화 rate limit (Nm / loop)
RATE_DMAX = 0.05

# 제어 주기
FREQUENCY = 400.0
DT = 1.0 / FREQUENCY

OFFSET_AVG_SAMPLES = 15
PRINT_PERIOD = 1.0
OVERRUN_FACTOR = 1.5

# 통신
PORT_NAME = "/dev/ttyUSB0"
BAUDRATE  = 1000000
PROTOCOL_VERSION = 2.0

# Dynamixel Control Table 주소
ADDR_TORQUE_ENABLE     = 64
ADDR_OPERATING_MODE    = 11
ADDR_GOAL_PWM          = 100
ADDR_GOAL_CURRENT      = 102
ADDR_PRESENT_CURRENT   = 126
ADDR_PRESENT_VELOCITY  = 128
ADDR_PRESENT_POSITION  = 132

LEN_PRESENT_CURRENT    = 2
LEN_PRESENT_VELOCITY   = 4
LEN_PRESENT_POSITION   = 4

# 단위 변환
CURRENT_UNIT_A = 0.00269                  # A per raw current unit
TICKS_TO_RAD   = 2.0 * math.pi / 4096.0
VEL_UNIT_TO_RAD_PER_SEC = 0.229 * 2.0 * math.pi / 60.0  # rev/min 단위 변환

# ======================================================================

def _signed(val, bits):
    if val & (1 << (bits-1)):
        val -= (1 << bits)
    return val

def kbhit():
    dr,_,_ = select.select([sys.stdin],[],[],0)
    return dr

def getch():
    if not kbhit(): return None
    return sys.stdin.read(1)

def set_cbreak():
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    tty.setcbreak(fd)
    return fd, old

def restore(fd, old):
    termios.tcsetattr(fd, termios.TCSADRAIN, old)

def load_model():
    if not URDF_PATH.is_file():
        print("[ERR] URDF not found:", URDF_PATH)
        sys.exit(1)
    model = pin.buildModelFromUrdf(str(URDF_PATH))
    data  = model.createData()
    if model.nq != len(MODEL_JOINT_TO_ID):
        print(f"[WARN] model.nq={model.nq} vs mapping length={len(MODEL_JOINT_TO_ID)}")
    return model, data

def open_port():
    port = PortHandler(PORT_NAME)
    if not port.openPort():
        print("[ERR] openPort fail"); sys.exit(1)
    if not port.setBaudRate(BAUDRATE):
        print("[ERR] setBaudRate fail"); sys.exit(1)
    ph = PacketHandler(PROTOCOL_VERSION)
    print(f"[INFO] Port {PORT_NAME} @ {BAUDRATE}")
    return port, ph

def ping_all(port, ph):
    for i in MOTOR_IDS:
        model_no, r, e = ph.ping(port, i)
        if r == COMM_SUCCESS and e == 0:
            print(f"[INFO] ID {i} OK (Model:{model_no})")
        else:
            print(f"[PING WARN] id={i} comm={r} status={e}")

def write1(ph, port, dxl_id, addr, val, length=1):
    if length == 1:
        r,e = ph.write1ByteTxRx(port, dxl_id, addr, val)
    elif length == 2:
        r,e = ph.write2ByteTxRx(port, dxl_id, addr, val & 0xFFFF)
    elif length == 4:
        r,e = ph.write4ByteTxRx(port, dxl_id, addr, val & 0xFFFFFFFF)
    else:
        return False
    if r != COMM_SUCCESS or e != 0:
        print(f"[WR ERR] id={dxl_id} addr={addr} comm={r} status={e}")
        return False
    return True

def write_retry(ph, port, dxl_id, addr, val, length=1, tries=4, delay=0.03):
    for _ in range(tries):
        if write1(ph, port, dxl_id, addr, val, length):
            return True
        time.sleep(delay)
    print(f"[FAIL] write final id={dxl_id} addr={addr}")
    return False

def configure_modes(port, ph):
    # Torque off
    for i in MOTOR_IDS:
        write_retry(ph, port, i, ADDR_TORQUE_ENABLE, 0)
    time.sleep(0.05)
    # Set mode (skip base if 굳이 안 바꾸고 싶으면 continue)
    for i in MOTOR_IDS:
        if i == 1:  # base skip if failing
            continue
        mode = OPERATING_MODE.get(i,0)
        if write_retry(ph, port, i, ADDR_OPERATING_MODE, mode):
            print(f"[MODE] id={i}={mode}")
    time.sleep(0.05)
    # Torque on (skip base)
    for i in MOTOR_IDS:
        if i == 1:
            continue
        write_retry(ph, port, i, ADDR_TORQUE_ENABLE, 1)
    # Ensure base torque disabled
    write_retry(ph, port, 1, ADDR_TORQUE_ENABLE, 0)

class StateReader:
    def __init__(self, port, ph):
        self.ph = ph
        self.grp_posvel = GroupSyncRead(port, ph, ADDR_PRESENT_VELOCITY, 8)
        self.grp_cur    = GroupSyncRead(port, ph, ADDR_PRESENT_CURRENT, 2)
        for i in MOTOR_IDS:
            self.grp_posvel.addParam(i)
            self.grp_cur.addParam(i)
    def read(self):
        r1 = self.grp_posvel.txRxPacket()
        r2 = self.grp_cur.txRxPacket()
        if r1 != COMM_SUCCESS: print("[RD WARN] posvel comm=", r1)
        if r2 != COMM_SUCCESS: print("[RD WARN] cur comm=", r2)
        pos, vel, cur = {}, {}, {}
        for i in MOTOR_IDS:
            v_raw = self.grp_posvel.getData(i, ADDR_PRESENT_VELOCITY, LEN_PRESENT_VELOCITY)
            p_raw = self.grp_posvel.getData(i, ADDR_PRESENT_POSITION, LEN_PRESENT_POSITION)
            c_raw = self.grp_cur.getData(i, ADDR_PRESENT_CURRENT, LEN_PRESENT_CURRENT)
            vel[i] = _signed(v_raw,32)
            pos[i] = _signed(p_raw,32)
            cur[i] = _signed(c_raw,16)
        return pos, vel, cur

class CommandWriter:
    def __init__(self, port, ph):
        self.grp_current = GroupSyncWrite(port, ph, ADDR_GOAL_CURRENT, 2)
        self.grp_pwm     = GroupSyncWrite(port, ph, ADDR_GOAL_PWM, 2)
    def send(self, tau_dict):
        self.grp_current.clearParam()
        self.grp_pwm.clearParam()
        cur_flag = False
        pwm_flag = False
        for dxl_id, tau in tau_dict.items():
            mode = OPERATING_MODE.get(dxl_id, 0)
            if mode == 0:  # current
                kt = KT[dxl_id]
                I = tau / kt
                unit = int(np.clip(I / CURRENT_UNIT_A, -2047, 2047))
                if unit < 0: unit &= 0xFFFF
                param = [unit & 0xFF, (unit >> 8) & 0xFF]
                if self.grp_current.addParam(dxl_id, bytes(param)):
                    cur_flag = True
            elif mode == 16:  # PWM
                ref  = PWM_TORQUE_REF[dxl_id]
                dead = 0.05 * ref
                if abs(tau) <= dead:
                    tau_eff = 0.0
                else:
                    tau_eff = (abs(tau) - dead) * (tau / abs(tau))
                ratio   = np.clip(tau_eff / (ref - dead), -1.0, 1.0)
                pwm_val = int(ratio * PWM_LIMIT)
                if pwm_val < 0: pwm_val &= 0xFFFF
                param = [pwm_val & 0xFF, (pwm_val >> 8) & 0xFF]
                if self.grp_pwm.addParam(dxl_id, bytes(param)):
                    pwm_flag = True
        if cur_flag: self.grp_current.txPacket()
        if pwm_flag: self.grp_pwm.txPacket()

def capture_offsets(reader, dxl_ids, samples=15):
    acc = {i:0 for i in dxl_ids}
    for _ in range(samples):
        pos,vel,cur = reader.read()
        for i in dxl_ids:
            acc[i] += pos[i]
        time.sleep(0.002)
    return {i:int(round(acc[i]/samples)) for i in dxl_ids}



def main():
    model, data = load_model()
    port, ph = open_port()
    ping_all(port, ph)
    configure_modes(port, ph)

    reader = StateReader(port, ph)
    writer = CommandWriter(port, ph)

    offsets = capture_offsets(reader, GRAV_DXL_IDS, OFFSET_AVG_SAMPLES)
    print("[INFO] Offsets:", offsets)

    fd, old = set_cbreak()

    start = time.time()
    last_print = start
    last_sat_report = start
    gain_target = GRAV_GAIN_INIT
    tau_prev = np.zeros(len(GRAV_JOINT_INDEXES))
    tau_rl_prev = np.zeros(len(GRAV_JOINT_INDEXES))

    print("[INFO] Loop start. Keys: g/G (gain -/+), q (quit)")

    try:
        while True:
            loop_t0 = time.time()
            pos_raw, vel_raw, cur_raw = reader.read()

            # Build full q (model.nq)
            q_full  = np.zeros(model.nq)
            dq_full = np.zeros(model.nv)

            # Base( index 0 ) 는 0 으로 둠 (원하면 읽어서 넣어도 됨)
            for sign, pj_idx in zip(JOINT_SIGNS, GRAV_JOINT_INDEXES):
                dxl_id = MODEL_JOINT_TO_ID[pj_idx]
                ticks = pos_raw[dxl_id] - offsets[dxl_id]
                q_full[pj_idx]  = sign * ticks * TICKS_TO_RAD
                dq_full[pj_idx] = sign * vel_raw[dxl_id] * VEL_UNIT_TO_RAD_PER_SEC

            tau_full = pin.rnea(model, data, q_full, dq_full, np.zeros_like(dq_full))
            tau_used = tau_full[GRAV_JOINT_INDEXES]

            elapsed = loop_t0 - start
            ramp = min(1.0, elapsed / GAIN_RAMP_TIME)
            tau_g = gain_target * ramp * tau_used

            # LPF
            tau_g = LPF_ALPHA * tau_g + (1 - LPF_ALPHA) * tau_prev
            tau_prev = tau_g.copy()

            # Clamp
            tau_clamped = np.clip(tau_g, -TORQUE_LIMITS, TORQUE_LIMITS)

            # Rate limit
            delta = np.clip(tau_clamped - tau_rl_prev, -RATE_DMAX, RATE_DMAX)
            tau_clamped = tau_rl_prev + delta
            tau_rl_prev = tau_clamped.copy()

            # Saturation 보고
            sat_mask = (np.abs(tau_g) >= TORQUE_LIMITS * 0.999)
            if sat_mask.any() and (loop_t0 - last_sat_report > 1.0):
                print("[SAT] joints(local idx):", np.where(sat_mask)[0].tolist())
                last_sat_report = loop_t0

            # 명령 dict
            torque_cmd = {}
            for local_i, pj_idx in enumerate(GRAV_JOINT_INDEXES):
                dxl_id = MODEL_JOINT_TO_ID[pj_idx]
                torque_cmd[dxl_id] = tau_clamped[local_i]

            writer.send(torque_cmd)

            if loop_t0 - last_print > PRINT_PERIOD:
                last_print = loop_t0
                q_show = np.degrees(q_full[GRAV_JOINT_INDEXES])
                print(f"[{elapsed:5.2f}s] gain={gain_target:.2f} ramp={ramp:.2f} q(deg)={np.round(q_show,2)} tau={np.round(tau_clamped,3)}")

            k = getch()
            if k == 'q':
                print("[INFO] quit.")
                break
            elif k == 'g':
                gain_target = max(0.0, gain_target - GAIN_STEP)
                print(f"[INFO] gain={gain_target:.2f}")
            elif k == 'G':
                gain_target += GAIN_STEP
                print(f"[INFO] gain={gain_target:.2f}")

            loop_elapsed = time.time() - loop_t0
            if loop_elapsed > DT * OVERRUN_FACTOR:
                print(f"[OVERRUN] {loop_elapsed*1000:.2f} ms")

            remaining = DT - (time.time() - loop_t0)
            if remaining > 0:
                time.sleep(remaining)

    except KeyboardInterrupt:
        print("\n[INFO] KeyboardInterrupt")
    finally:
        try:
            writer.send({dxl_id:0.0 for dxl_id in GRAV_DXL_IDS})
            for i in MOTOR_IDS:
                write_retry(ph, port, i, ADDR_TORQUE_ENABLE, 0)
        except:
            pass
        port.closePort()
        restore(fd, old)
        print("[INFO] Clean exit.")

if __name__ == "__main__":
    main()
    offsets = capture_offsets(reader, GRAV_DXL_IDS, OFFSET_AVG_SAMPLES)
