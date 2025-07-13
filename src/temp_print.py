#!/usr/bin/env python
# -*- coding: utf-8 -*-

import numpy as np
import pandas as pd

# -------- 경로 수정 -----------
q_file = "/home/gene/catkin_ws/src/rec_gripper_rgmc/src/q2_q3_positions_smooth_temp.npy"
c_file = "/home/gene/catkin_ws/src/rec_gripper_rgmc/src/q2_q3_currents_smooth_temp.npy"
# ------------------------------

# 1) 로드
q = np.load(q_file)   # shape (N, 2)
c = np.load(c_file)   # shape (N, 2)

# 2) DataFrame으로 묶기
df = pd.DataFrame({
    "q2_rad"       : q[:, 0],
    "q3_rad"       : q[:, 1],
    # "q2_rad"       : (q[:, 0]-3.14)*180/3.14,  # 라디안 -> 도 변환
    # "q3_rad"       : (q[:, 1]-3.14)*180/3.14,  # 라디안 -> 도 변환
    "current_q2_A" : c[:, 0]*1000,
    "current_q3_A" : c[:, 1]*1000,
})

# --- 콘솔에 전부 출력 ---
pd.set_option("display.max_rows", None)      # 모든 행
pd.set_option("display.max_columns", None)   # 모든 열
pd.set_option("display.width", None)         # 줄바꿈 없이
print(df.to_string(index=False))             # index 번호 숨김

# --- CSV 저장 (필요 시 주석 해제) ---
# df.to_csv("q2_q3_current_table.csv", index=False)
# print("Saved to q2_q3_current_table.csv")
