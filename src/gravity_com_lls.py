import numpy as np
import matplotlib.pyplot as plt

# 예시: 단일 조인트(1-link) 중력보상 모델
# tau = m * g * l * sin(q)  (m: 질량, l: 길이, g: 중력가속도, q: 각도)
# 여기서는 m*g*l을 하나의 파라미터 theta로 추정

# 1. 데이터 수집 (예시 데이터)
q = np.linspace(-np.pi/2, np.pi/2, 50)  # 조인트 각도 (rad)
true_theta = 2.5  # 실제 파라미터 (예: m*g*l)
tau = true_theta * np.sin(q) + np.random.normal(0, 0.05, size=q.shape)  # 측정 토크(노이즈 포함)

# 2. 파라미터 추정 (최소자승법)
# tau = theta * sin(q)  =>  [tau] = [sin(q)] * [theta]
A = np.sin(q).reshape(-1, 1)
theta_hat, _, _, _ = np.linalg.lstsq(A, tau, rcond=None)

print(f"추정된 파라미터(theta): {theta_hat[0]:.4f}")

# 3. 결과 시각화
plt.plot(q, tau, 'bo', label='Measured torque')
plt.plot(q, theta_hat[0]*np.sin(q), 'r-', label='Fitted torque')
plt.xlabel('Joint position (rad)')
plt.ylabel('Joint torque (Nm)')
plt.legend()
plt.show()