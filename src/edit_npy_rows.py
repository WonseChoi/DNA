#!/usr/bin/env python
# -*- coding: utf-8 -*-

import numpy as np

# ------------ 설정 ------------
positions_file = "q2_q3_positions_smooth_temp.npy"
currents_file  = "q2_q3_currents_smooth_temp.npy"

output_positions = "q2_q3_positions_smooth_temp_edited.npy"
output_currents  = "q2_q3_currents_smooth_temp_edited.npy"
# ------------------------------

# 1) Load files
q = np.load(positions_file)
c = np.load(currents_file)

# 2) Check shape
if q.shape[0] != c.shape[0]:
    raise ValueError("Positions and currents rows do not match!")

# 3) Print all rows with numbering
print("==== DATA ====")
for idx in range(q.shape[0]):
    print("Row %3d | q2=%.5f q3=%.5f | cur_q2=%.5f cur_q3=%.5f" % (
        idx,
        q[idx,0],
        q[idx,1],
        c[idx,0],
        c[idx,1],
    ))

# 4) Ask user for deletion
resp = raw_input("Do you want to delete any rows? (y/n): ").strip().lower()
if resp == "y":
    to_delete = raw_input("Enter row indices to delete (comma separated): ")
    # Parse indices
    indices = [int(x.strip()) for x in to_delete.split(",") if x.strip().isdigit()]
    print("Will delete rows:", indices)

    # Remove rows
    mask = np.ones(q.shape[0], dtype=bool)
    mask[indices] = False

    q_new = q[mask]
    c_new = c[mask]

    # Save edited arrays
    np.save(output_positions, q_new)
    np.save(output_currents, c_new)

    print("Edited files saved:")
    print("  ", output_positions)
    print("  ", output_currents)
else:
    print("No rows deleted.")
