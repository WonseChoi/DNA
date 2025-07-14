#!/usr/bin/env python
# -*- coding: utf-8 -*-

import numpy as np
import pandas as pd

# ---------- 설정 ----------
TOL_DECIMALS = 1  # binning precision

q_file = "/home/gene/catkin_ws/src/rec_gripper_rgmc/src/q2_q3_positions_smooth_temp_round.npy"
c_file = "/home/gene/catkin_ws/src/rec_gripper_rgmc/src/q2_q3_currents_smooth_temp_round.npy"

out_q = "/home/gene/catkin_ws/src/rec_gripper_rgmc/src/q2_q3_positions_avg2.npy"
out_c = "/home/gene/catkin_ws/src/rec_gripper_rgmc/src/q2_q3_currents_avg2.npy"
# ---------------------------

# 1) Load
q = np.load(q_file)
c = np.load(c_file)

# 2) DataFrame
df = pd.DataFrame({
    "q2"      : q[:,0],
    "q3"      : q[:,1],
    "cur_q2"  : c[:,0],
    "cur_q3"  : c[:,1],
})

# 3) Bin key 생성
df["q2_bin"] = df["q2"].round(TOL_DECIMALS)
df["q3_bin"] = df["q3"].round(TOL_DECIMALS)

# 4) Groupby
agg = (
    df.groupby(["q2_bin", "q3_bin"])
      .agg({
          "q2": "mean",
          "q3": "mean",
          "cur_q2": "mean",
          "cur_q3": "mean",
      })
)

print("원본 샘플 수:", len(df))
print("압축 후 unique bin 수:", len(agg))

# 5) 결과 배열
q_avg = agg[["q2","q3"]].values
c_avg = agg[["cur_q2","cur_q3"]].values

np.save(out_q, q_avg)
np.save(out_c, c_avg)
print("Saved:", out_q, out_c)
