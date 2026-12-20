#!/usr/bin/env python3
"""
============================================================================
Part 1: Missile Longitudinal Dynamics Linearization
Course: Flight Control and Guidance - Final Project
Student: Mustafa Elnahass (艾哈斯)  ID: 1820232003
============================================================================
This script performs Jacobian linearization of missile longitudinal
dynamics at a trim condition, computes transfer functions, and
analyzes open-loop characteristics.
============================================================================
"""
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.font_manager as fm
from scipy import signal, linalg

# Font setup for Chinese support
fm.fontManager.addfont('/usr/share/fonts/truetype/chinese/SarasaMonoSC-Regular.ttf')
fm.fontManager.addfont('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf')
plt.rcParams['font.sans-serif'] = ['Sarasa Mono SC', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False
plt.rcParams['figure.dpi'] = 150

RESULTS_DIR = '/home/z/my-project/download/results'

def save_fig(fig, name):
    fig.savefig(f'{RESULTS_DIR}/{name}', dpi=150, bbox_inches='tight')
    plt.close(fig)
    print(f'  Saved: {name}')

print('=== Part 1: Missile Longitudinal Dynamics Linearization ===\n')

# ============================================================
# 1.2 Operating Point Parameters
# ============================================================
alpha_e = 0       # deg, trim angle of attack
M_e = 2.0         # Mach number at trim
V = M_e * 340     # m/s
d = 0.2           # m, reference diameter
S = np.pi * (d/2)**2  # m^2
Q = 0.5 * 1.225 * V**2  # Pa, dynamic pressure
m = 150           # kg
Iyy = 30          # kg*m^2

print('Operating Point Parameters:')
print(f'  Mach = {M_e}, V = {V:.1f} m/s, Q = {Q:.2f} Pa')
print(f'  S = {S:.6f} m^2, m = {m} kg, Iyy = {Iyy} kg*m^2')

# ============================================================
# 1.3 Linearized Coefficients
# ============================================================
Z_alpha = -1.3853
Z_delta = -0.63462
M_alpha = -333.32
M_q = -0.80783
M_delta = -837.03
A_alpha = -942.77
A_delta = -431.88

print('\nLinearized Stability Derivatives:')
print(f'  Z_alpha  = {Z_alpha:8.4f}  1/s')
print(f'  Z_delta  = {Z_delta:8.4f}  1/s')
print(f'  M_alpha  = {M_alpha:8.2f}  1/s^2')
print(f'  M_q      = {M_q:8.4f}  1/s')
print(f'  M_delta  = {M_delta:8.2f}  1/s^2')
print(f'  A_alpha  = {A_alpha:8.2f}  m/s^2')
print(f'  A_delta  = {A_delta:8.2f}  m/s^2')

# ============================================================
# 1.4 State-Space Model
# ============================================================
A = np.array([[Z_alpha, 1],
              [M_alpha, M_q]])
B = np.array([[Z_delta],
              [M_delta]])
C = np.array([[A_alpha, 0],
              [0, 1]])
D = np.array([[A_delta],
              [0]])

print('\nState-Space Matrices:')
print(f'  A = [{A[0,0]:8.4f}  {A[0,1]:8.4f}]')
print(f'      [{A[1,0]:8.2f}  {A[1,1]:8.4f}]')
print(f'  B = [{B[0,0]:8.4f}]')
print(f'      [{B[1,0]:8.2f}]')

# ============================================================
# 1.5 Open-Loop Eigenvalue Analysis
# ============================================================
eigenvalues = linalg.eig(A)[0]
print('\nOpen-Loop Eigenvalues:')
for i, ev in enumerate(eigenvalues):
    print(f'  lambda_{i+1} = {ev.real:.4f} + {ev.imag:.4f}j')

# Natural frequency and damping
den_coeffs = [1, -(Z_alpha + M_q), Z_alpha*M_q - M_alpha]
den_roots = np.roots(den_coeffs)
print('\nCharacteristic Equation Roots:')
for r in den_roots:
    wn = abs(r)
    zeta = -r.real / wn if wn != 0 else 0
    print(f'  s = {r:.4f}, wn = {wn:.4f} rad/s, zeta = {zeta:.6f}')

if all(eigenvalues.real < 0):
    print('\n  => Open-loop system is STABLE')

# ============================================================
# 1.6 Transfer Functions
# ============================================================
# G_az: delta -> az
num_az = [A_delta, A_alpha*Z_delta - (Z_alpha+M_q)*A_delta,
          A_alpha*M_delta - A_delta*M_alpha + (A_delta*Z_alpha - A_alpha*0)]
# Simplify: the constant term
const_term = A_alpha*M_delta - A_delta*M_alpha + A_delta*Z_alpha
num_az = [A_delta, A_alpha*Z_delta - (Z_alpha+M_q)*A_delta, const_term]
den = [1, -(Z_alpha+M_q), Z_alpha*M_q - M_alpha]

sys_az = signal.TransferFunction(num_az, den)

# G_q: delta -> q
num_q = [M_delta, M_alpha*Z_delta - M_delta*Z_alpha]
sys_q = signal.TransferFunction(num_q, den)

print('\nTransfer Function G_q(s) = q(s)/delta(s):')
print(f'  Numerator:   {num_q}')
print(f'  Denominator: {den}')

print('\nTransfer Function G_az(s) = az(s)/delta(s):')
print(f'  Numerator:   {num_az}')
print(f'  Denominator: {den}')

# Zeros
zeros_az = np.roots(num_az)
zeros_q = np.roots(num_q)
print('\nZeros of G_az(s):')
for z in zeros_az:
    print(f'  z = {z:.4f}')
if any(zeros_az.real > 0):
    print('  => NON-MINIMUM PHASE (RHP zero) - Tail-controlled missile characteristic')

print('\nZeros of G_q(s):')
for z in zeros_q:
    print(f'  z = {z:.4f}')
if all(zeros_q.real < 0):
    print('  => MINIMUM PHASE')

# ============================================================
# 1.8 Step Response Plots
# ============================================================
t = np.linspace(0, 5, 2000)

fig, axes = plt.subplots(1, 2, figsize=(14, 5))

# Pitch rate step response
t_out, y_q = signal.step(sys_q, T=t)
axes[0].plot(t_out, y_q, 'b-', linewidth=1.5)
axes[0].set_title('Open-Loop Pitch Rate Step Response', fontsize=13)
axes[0].set_xlabel('Time (s)')
axes[0].set_ylabel('Pitch Rate q (rad/s)')
axes[0].grid(True, alpha=0.3)

# Acceleration step response (non-minimum phase)
t_out, y_az = signal.step(sys_az, T=t)
axes[1].plot(t_out, y_az, 'r-', linewidth=1.5)
axes[1].set_title('Open-Loop Acceleration Step Response\n(Non-Minimum Phase)', fontsize=13)
axes[1].set_xlabel('Time (s)')
axes[1].set_ylabel('Acceleration $a_z$ (m/s$^2$)')
axes[1].grid(True, alpha=0.3)

plt.tight_layout()
save_fig(fig, 'openloop_step_response.png')

# ============================================================
# 1.9 Pole-Zero Map
# ============================================================
fig, axes = plt.subplots(1, 2, figsize=(14, 5))

# G_q pole-zero
axes[0].scatter(den_roots.real, den_roots.imag, marker='x', color='red', s=100, linewidths=2, label='Poles')
axes[0].scatter(zeros_q.real, zeros_q.imag, marker='o', color='blue', s=80, facecolors='none', linewidths=2, label='Zeros')
axes[0].axhline(y=0, color='k', linewidth=0.5)
axes[0].axvline(x=0, color='k', linewidth=0.5)
axes[0].set_title('Pole-Zero Map: $G_q(s)$', fontsize=13)
axes[0].set_xlabel('Real')
axes[0].set_ylabel('Imaginary')
axes[0].grid(True, alpha=0.3)
axes[0].legend()

# G_az pole-zero
axes[1].scatter(den_roots.real, den_roots.imag, marker='x', color='red', s=100, linewidths=2, label='Poles')
axes[1].scatter(zeros_az.real, zeros_az.imag, marker='o', color='blue', s=80, facecolors='none', linewidths=2, label='Zeros')
axes[1].axhline(y=0, color='k', linewidth=0.5)
axes[1].axvline(x=0, color='k', linewidth=0.5)
axes[1].set_title('Pole-Zero Map: $G_{a_z}(s)$ - Non-Minimum Phase', fontsize=13)
axes[1].set_xlabel('Real')
axes[1].set_ylabel('Imaginary')
axes[1].grid(True, alpha=0.3)
axes[1].legend()

plt.tight_layout()
save_fig(fig, 'pole_zero_map.png')

# ============================================================
# 1.10 Bode Plots
# ============================================================
fig, axes = plt.subplots(2, 2, figsize=(14, 8))

# G_q Bode
w = np.logspace(-1, 3, 1000)
w_out, H_q = signal.freqresp(sys_q, w)
w_out, H_az = signal.freqresp(sys_az, w)

axes[0,0].semilogx(w, 20*np.log10(np.abs(H_q)), 'b-', linewidth=1.5)
axes[0,0].set_title('Bode Magnitude: $G_q(s)$', fontsize=12)
axes[0,0].set_ylabel('Magnitude (dB)')
axes[0,0].grid(True, alpha=0.3, which='both')

axes[1,0].semilogx(w, np.degrees(np.angle(H_q)), 'b-', linewidth=1.5)
axes[1,0].set_title('Bode Phase: $G_q(s)$', fontsize=12)
axes[1,0].set_xlabel('Frequency (rad/s)')
axes[1,0].set_ylabel('Phase (deg)')
axes[1,0].grid(True, alpha=0.3, which='both')

axes[0,1].semilogx(w, 20*np.log10(np.abs(H_az)), 'r-', linewidth=1.5)
axes[0,1].set_title('Bode Magnitude: $G_{a_z}(s)$', fontsize=12)
axes[0,1].set_ylabel('Magnitude (dB)')
axes[0,1].grid(True, alpha=0.3, which='both')

axes[1,1].semilogx(w, np.degrees(np.angle(H_az)), 'r-', linewidth=1.5)
axes[1,1].set_title('Bode Phase: $G_{a_z}(s)$', fontsize=12)
axes[1,1].set_xlabel('Frequency (rad/s)')
axes[1,1].set_ylabel('Phase (deg)')
axes[1,1].grid(True, alpha=0.3, which='both')

plt.tight_layout()
save_fig(fig, 'bode_plot.png')

# ============================================================
# 1.11 Simple Pendulum Linearization
# ============================================================
g_val = 9.81
L_val = 1.0
c_val = 0.1

# Equilibrium 1: theta_e = 0 (stable)
A_pend1 = np.array([[0, 1], [-g_val/L_val, -c_val]])
eigs1 = linalg.eig(A_pend1)[0]
print('\nPendulum at theta_e = 0:')
print(f'  Eigenvalues: {eigs1}')
print('  => Stable (oscillatory)')

# Equilibrium 2: theta_e = pi (unstable)
A_pend2 = np.array([[0, 1], [g_val/L_val, -c_val]])
eigs2 = linalg.eig(A_pend2)[0]
print('\nPendulum at theta_e = pi:')
print(f'  Eigenvalues: {eigs2}')
print('  => Unstable (saddle point)')

sys_pend1 = signal.StateSpace(A_pend1, [[0],[1]], [[1,0]], 0)
sys_pend2 = signal.StateSpace(A_pend2, [[0],[1]], [[1,0]], 0)

t_pend = np.linspace(0, 10, 1000)
_, y1 = signal.impulse(sys_pend1, T=t_pend)
_, y2 = signal.impulse(sys_pend2, T=t_pend[:200])  # Shorter time for unstable

fig, axes = plt.subplots(1, 2, figsize=(14, 5))

axes[0].plot(t_pend, y1, 'b-', linewidth=1.5)
axes[0].set_title(r'Linearized Pendulum at $\theta_e = 0$ (Stable)', fontsize=13)
axes[0].set_xlabel('Time (s)')
axes[0].set_ylabel(r'$\theta$ (rad)')
axes[0].grid(True, alpha=0.3)

axes[1].plot(t_pend[:200], y2, 'r-', linewidth=1.5)
axes[1].set_title(r'Linearized Pendulum at $\theta_e = \pi$ (Unstable)', fontsize=13)
axes[1].set_xlabel('Time (s)')
axes[1].set_ylabel(r'$\theta$ (rad)')
axes[1].grid(True, alpha=0.3)

plt.tight_layout()
save_fig(fig, 'pendulum_linearization.png')

# ============================================================
# 1.12 State Transition Matrix Illustration
# ============================================================
print('\n=== State Transition Matrix ===')
print('Phi(t) = e^(At)')

# Compute e^(At) for the missile system at t = 0.1s
from scipy.linalg import expm
t_val = 0.1
Phi = expm(A * t_val)
print(f'\nPhi(0.1) = e^(A*0.1):')
print(f'  [{Phi[0,0]:8.6f}  {Phi[0,1]:8.6f}]')
print(f'  [{Phi[1,0]:8.6f}  {Phi[1,1]:8.6f}]')

# Verify: Phi(0) = I
Phi_0 = expm(A * 0)
print(f'\nPhi(0) = I: {np.allclose(Phi_0, np.eye(2))}')

print('\n=== Part 1 Complete ===')
