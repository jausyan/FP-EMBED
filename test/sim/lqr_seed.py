#!/usr/bin/env python3
"""Model-based starting point for the gains: linearise the robot model used in sim.cpp, solve an LQR,
and convert the state-feedback gains to the cascade PID structure of balance.h:
    u = -[kx kv kth kw] [x v theta omega]   ->   kp=-kth, kd=-kw, kvp = kv/kth, kvi = kx/kth
Usage: python3 lqr_seed.py [N] [Vbat]   (plant numbers = defaults of sim.cpp)"""
import sys
import numpy as np
from scipy.linalg import solve_continuous_are

N = float(sys.argv[1]) if len(sys.argv) > 1 else 34.0
Vbat = float(sys.argv[2]) if len(sys.argv) > 2 else 7.4
mb, l, Ib, mw, Iw, r, Jr = 0.384, 0.0358, 6e-4, 0.06, 3.2e-5, 0.0325, 6e-7
Kt = Ke = 0.0127
R = 6.0
g = 9.80665
J = Jr * N * N
M = np.array([[mw + mb + (Iw + J) / r**2, mb * l - J / r],
              [mb * l - J / r, Ib + mb * l**2 + J]])
# tau = 2*N*Kt/R*(Vbat*u - Ke*N*(xd/r - thd))
c = 2 * N * Kt / R
# [M] [xdd, thdd]^T = [tau/r ; mb g l th - tau]
# tau = c*Vbat*u - c*Ke*N*xd/r + c*Ke*N*thd
Bt = np.array([1 / r, -1.0])
Ft = np.array([[0, 0, -c * Ke * N / r / r, c * Ke * N / r],      # tau/r row coefficients on [x th xd thd]
               [0, mb * g * l, c * Ke * N / r, -c * Ke * N]])
Fm = np.array([[0, 0, -c * Ke * N / r**2, c * Ke * N / r],
               [0, mb * g * l, c * Ke * N / r, -c * Ke * N]])
Minv = np.linalg.inv(M)
A = np.zeros((4, 4))
A[0, 2] = 1
A[1, 3] = 1
A[2:, :] = Minv @ Fm
B = np.zeros((4, 1))
B[2:, 0] = Minv @ (c * Vbat * Bt)
print("eig(A):", np.round(np.linalg.eigvals(A), 2))
best = None
for qth, qw, qv, qx, rr in [(1000, 10, 20, 5, 1), (3000, 20, 50, 20, 1), (3000, 20, 50, 20, 3), (6000, 40, 200, 100, 1),
                              (6000, 40, 100, 30, 3), (1500, 10, 30, 10, 1)]:
    Q = np.diag([qx, qth, qv, qw])
    P = solve_continuous_are(A, B, Q, np.array([[rr]]))
    K = (B.T @ P / rr).ravel()
    kx, kth, kv, kw = K
    print(f"Q(x,th,v,w)=({qx},{qth},{qv},{qw}) R={rr}:  kp={-kth:.3f} kd={-kw:.4f} kvp={kv/kth:.3f} kvi={kx/kth:.3f}   (K={np.round(K,3)})")
