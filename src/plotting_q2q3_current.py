#!/usr/bin/env python
# -*- coding: utf-8 -*-

import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # 반드시 있어야 함

# Load data
q2_q3_data = np.load("q2_q3_positions_smooth_temp_edited.npy")
currents_data = np.load("q2_q3_currents_smooth_temp_edited.npy")

# Link lengths (adjust as needed)
l1 = 0.31
l2 = 0.28
PI = 3.141592

# Joint angles
q2 = q2_q3_data[:,0] - PI/2
q3 = q2_q3_data[:,1] - PI

print('q2', q2, 'q3', q3)

# Cartesian positions
x = l1 * np.cos(q2) + l2 * np.cos(q2 + q3)
y = l1 * np.sin(q2) + l2 * np.sin(q2 + q3)

# Currents
curr_q2 = currents_data[:,0]
curr_q3 = currents_data[:,1]

# Plot
fig = plt.figure(figsize=(14,6))

# q2 current
ax1 = fig.add_subplot(121, projection='3d')
p1 = ax1.scatter(x, y, curr_q2*-1000, c=curr_q2, cmap='viridis', s=15)
ax1.set_xlabel("X (m)")
ax1.set_ylabel("Y (m)")
ax1.set_zlabel("Current q2 (mA)")
ax1.set_title("Current of q2 over workspace")
fig.colorbar(p1, ax=ax1, shrink=0.5)

# q3 current
ax2 = fig.add_subplot(122, projection='3d')
p2 = ax2.scatter(x, y, curr_q3*-1000, c=curr_q3, cmap='plasma', s=15)
ax2.set_xlabel("X (m)")
ax2.set_ylabel("Y (m)")
ax2.set_zlabel("Current q3 (mA)")
ax2.set_title("Current of q3 over workspace")
fig.colorbar(p2, ax=ax2, shrink=0.5)

plt.tight_layout()
plt.show()
