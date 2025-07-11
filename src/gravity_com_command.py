from dynamixel_sdk import *  # Dynamixel SDK 임포트
import time
import numpy as np

# ---- 설정 부분 ---- #
DEVICENAME = '/dev/ttyUSB0'  # 포트 설정
BAUDRATE = 57600
PROTOCOL = 2.0

dxl_ids = [1, 2, 3]  # 사용 중인 모터 ID
K_t = [1.78, 1.36, 0.95]  # 각 조인트별 토크 상수 (Nm/A)
ADDR_CURRENT = 126
ADDR_GOAL_CURRENT = 102
ADDR_PRESENT_POSITION = 132

port = PortHandler(DEVICENAME)
packet = PacketHandler(PROTOCOL)
port.openPort()
port.setBaudRate(BAUDRATE)

def g(q):
    # 예시: 3-DOF 로봇의 중력 토크 함수
    T1 = 2.0 * np.sin(q[0])
    T2 = 1.5 * np.sin(q[1])
    T3 = 0.8 * np.sin(q[2])
    return np.array([T1, T2, T3])

# ---- 제어 루프 ---- #
while True:
    # 1) 현재 위치 읽기
    q = []
    for dxl_id in dxl_ids:
        _, pos, _ = packet.read4ByteTxRx(port, PROTOCOL, dxl_id, ADDR_PRESENT_POSITION)
        q.append(pos * 0.00153398)  # 예: raw-to-rad 변환

    q = np.array(q)

    # 2) g(q) 계산
    Tg = g(q)  # in Nm

    # 3) 전류로 변환
    Ig = Tg / np.array(K_t)  # **홈 피드포워드**

    # 4) Goal Current 발행
    for dxl_id, ig in zip(dxl_ids, Ig):
        ig_raw = int(ig * 1000)  # 예: mA 단위로 변환
        packet.write2ByteTxRx(port, PROTOCOL, dxl_id, ADDR_GOAL_CURRENT, ig_raw)

    time.sleep(0.01)  # 100 Hz control 주기
