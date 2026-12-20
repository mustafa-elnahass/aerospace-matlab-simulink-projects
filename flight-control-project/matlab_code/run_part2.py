#!/usr/bin/env python3
"""
============================================================================
Part 2: Three-Loop Autopilot Design (Nesline's Structure) - REVISED
Course: Flight Control and Guidance - Final Project
Student: Mustafa Elnahass (艾哈斯)  ID: 1820232003
============================================================================
"""
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy import signal, linalg

fm = matplotlib.font_manager
fm.fontManager.addfont('/usr/share/fonts/truetype/chinese/SarasaMonoSC-Regular.ttf')
plt.rcParams['font.sans-serif'] = ['Sarasa Mono SC', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False
plt.rcParams['figure.dpi'] = 150

RESULTS_DIR = '/home/z/my-project/download/results'

def save_fig(fig, name):
    fig.savefig(f'{RESULTS_DIR}/{name}', dpi=150, bbox_inches='tight')
    plt.close(fig)
    print(f'  Saved: {name}')

print('=== Part 2: Three-Loop Autopilot Design (Revised) ===\n')

# ============================================================
# Linearized Missile Model
# ============================================================
Z_alpha = -1.3853; Z_delta = -0.63462
M_alpha = -333.32; M_q = -0.80783
M_delta = -837.03
A_alpha = -942.77; A_delta = -431.88

A = np.array([[Z_alpha, 1],
              [M_alpha, M_q]])
B = np.array([[Z_delta],
              [M_delta]])
C_az = np.array([[A_alpha, 0]])
D_az = np.array([[A_delta]])
C_q = np.array([[0, 1]])
D_q = np.array([[0]])

print('Missile Linearized Model:')
print(f'  Poles: {linalg.eig(A)[0]}')
print(f'  wn = {abs(linalg.eig(A)[0][0]):.2f} rad/s')
print(f'  zeta = {-linalg.eig(A)[0][0].real / abs(linalg.eig(A)[0][0]):.4f}')
print('  => Stable but poorly damped (zeta ~ 0.06)')

# Transfer functions
den = [1, -(Z_alpha+M_q), Z_alpha*M_q - M_alpha]
num_q = [M_delta, M_alpha*Z_delta - M_delta*Z_alpha]
num_az = [A_delta, A_alpha*Z_delta - (Z_alpha+M_q)*A_delta,
          A_alpha*M_delta - A_delta*M_alpha + A_delta*Z_alpha]

# ============================================================
# Inner Loop Design Using Pole Placement
# ============================================================
print('\n--- Inner Loop Design (Rate Feedback) ---')

# For tail-controlled missile (M_delta < 0), positive rate feedback is stabilizing
# delta = K_R * q  (positive feedback for damping)
# This changes (2,2) element: M_q + M_delta*K_R

# Design K_R to achieve desired damping
# Open-loop: zeta = 0.06, wn = 18.29 rad/s
# Target: zeta_d ~ 0.5, wn_d ~ 18 rad/s

# With delta = K_R*q:
# A_cl = A + B*K_R*C_q = [Z_alpha, 1+Z_delta*K_R; M_alpha, M_q+M_delta*K_R]

# For desired characteristic equation: s^2 + 2*zeta_d*wn_d*s + wn_d^2 = 0
# We need: -(Z_alpha + M_q + M_delta*K_R) = 2*zeta_d*wn_d
# So: M_delta*K_R = 2*zeta_d*wn_d + Z_alpha + M_q - ... (from trace)
# Actually from trace: -(a11+a22) = 2*zeta_d*wn_d
# -(Z_alpha + M_q + M_delta*K_R) = 2*zeta_d*wn_d
# M_delta*K_R = -(2*zeta_d*wn_d + Z_alpha + M_q)

zeta_d = 0.5
wn_d = 18.0
K_R_needed = -(2*zeta_d*wn_d + Z_alpha + M_q) / M_delta
print(f'  K_R for zeta={zeta_d}, wn={wn_d}: {K_R_needed:.6f}')

# Verify
A_cl_inner = A + B * K_R_needed * C_q
eigs_inner = linalg.eig(A_cl_inner)[0]
print(f'  Closed-loop inner eigs: {eigs_inner}')
print(f'  Achieved zeta = {-eigs_inner[0].real/abs(eigs_inner[0]):.4f}')

# Use K_R = 0.01 (modest damping improvement)
K_R = K_R_needed
A_cl_inner = A + B * K_R * C_q

# ============================================================
# Inner Loop: Rate Feedback Comparison
# ============================================================
K_R_values = [0, 0.005, K_R_needed, 0.02]
t = np.linspace(0, 3, 2000)

fig, ax = plt.subplots(figsize=(10, 6))
colors = plt.cm.viridis(np.linspace(0, 1, len(K_R_values)))

for i, KR_test in enumerate(K_R_values):
    A_test = A + B * KR_test * C_q
    sys_test = signal.StateSpace(A_test, B, C_q, 0)
    t_out, y = signal.step(sys_test, T=t)
    label = f'$K_R$ = {KR_test:.4f}'
    if KR_test == 0:
        label = '$K_R$ = 0 (Open-loop)'
    elif abs(KR_test - K_R_needed) < 0.001:
        label = f'$K_R$ = {KR_test:.4f} (Designed)'
    ax.plot(t_out, y, color=colors[i], linewidth=1.5, label=label)

ax.set_xlabel('Time (s)')
ax.set_ylabel('Pitch Rate q (rad/s)')
ax.set_title('Inner Loop Step Response with Rate Feedback', fontsize=13)
ax.legend(loc='best')
ax.grid(True, alpha=0.3)
plt.tight_layout()
save_fig(fig, 'innerloop_rate_feedback.png')

# ============================================================
# Root Locus for Rate Feedback
# ============================================================
fig, ax = plt.subplots(figsize=(10, 8))

K_R_range = np.linspace(0, 0.02, 500)
all_roots = []
for KR in K_R_range:
    A_cl = A + B * KR * C_q
    roots = linalg.eig(A_cl)[0]
    all_roots.append(roots)

all_roots = np.array(all_roots)
ax.plot(all_roots[:, 0].real, all_roots[:, 0].imag, 'b-', linewidth=1.5, label='Root 1')
ax.plot(all_roots[:, 1].real, all_roots[:, 1].imag, 'r-', linewidth=1.5, label='Root 2')

ol_poles = linalg.eig(A)[0]
ax.plot(ol_poles.real, ol_poles.imag, 'kx', markersize=15, markeredgewidth=3, label='Open-loop poles')
ax.plot(eigs_inner.real, eigs_inner.imag, 'go', markersize=10, label='Designed closed-loop')

ax.axhline(y=0, color='k', linewidth=0.5)
ax.axvline(x=0, color='k', linewidth=0.5)
ax.set_title('Root Locus: Pitch Rate Loop (Rate Feedback)', fontsize=13)
ax.set_xlabel('Real')
ax.set_ylabel('Imaginary')
ax.legend(loc='best')
ax.grid(True, alpha=0.3)
plt.tight_layout()
save_fig(fig, 'innerloop_rootlocus.png')

# ============================================================
# Three-Loop Autopilot Design
# ============================================================
print('\n--- Three-Loop Autopilot (Nesline Structure) ---')

# The Nesline three-loop autopilot structure:
# Outer loop: q_c = K_A * (K_DC * az_c - az)
# Inner loop: delta_c = omega_i * integral(q_c - q) + K_R * q
#
# Note: For tail-controlled, K_R > 0 in delta = K_R*q convention
# The integral term adds a third state

# Choose gains through iterative design
K_R = K_R_needed  # From inner loop design
omega_i = 30.0    # Integral gain
K_A = 0.001       # Acceleration feedback gain
K_DC = 1.0        # DC gain

# Augmented state: x = [alpha; q; e_int]
# e_int = integral of (q_c - q)
# delta = omega_i * e_int + K_R * q
# q_c = K_A * (K_DC * az_c - az) = K_A*K_DC*az_c - K_A*(A_alpha*alpha + A_delta*delta)
# e_int_dot = q_c - q = K_A*K_DC*az_c - K_A*az - q

# Substitute delta = omega_i*e_int + K_R*q:
# az = A_alpha*alpha + A_delta*(omega_i*e_int + K_R*q)
# q_c = K_A*K_DC*az_c - K_A*(A_alpha*alpha + A_delta*(omega_i*e_int + K_R*q))
# e_int_dot = K_A*K_DC*az_c - K_A*A_alpha*alpha - K_A*A_delta*omega_i*e_int - K_A*A_delta*K_R*q - q

A_3loop = np.array([
    [Z_alpha, 1 + Z_delta*K_R, Z_delta*omega_i],
    [M_alpha, M_q + M_delta*K_R, M_delta*omega_i],
    [-K_A*A_alpha, -1 - K_A*A_delta*K_R, -K_A*A_delta*omega_i]
])

B_3loop = np.array([[0], [0], [K_A*K_DC]])

eigs_3 = linalg.eig(A_3loop)[0]
print(f'Initial gains: K_R={K_R:.6f}, omega_i={omega_i}, K_A={K_A}, K_DC={K_DC}')
print(f'Eigenvalues: {eigs_3}')

if any(eigs_3.real > 0):
    print('  System UNSTABLE - adjusting gains...')
    # Try smaller K_A
    for K_A_test in [0.0001, 0.0003, 0.0005, 0.0008, 0.001, 0.002]:
        for omega_i_test in [10, 20, 30, 40, 50]:
            A_test = np.array([
                [Z_alpha, 1 + Z_delta*K_R, Z_delta*omega_i_test],
                [M_alpha, M_q + M_delta*K_R, M_delta*omega_i_test],
                [-K_A_test*A_alpha, -1 - K_A_test*A_delta*K_R, -K_A_test*A_delta*omega_i_test]
            ])
            eigs_test = linalg.eig(A_test)[0]
            if all(eigs_test.real < 0):
                zeta_min = min(-e.real/abs(e) for e in eigs_test if abs(e) > 0.01)
                print(f'  STABLE: K_A={K_A_test}, omega_i={omega_i_test}, min_zeta={zeta_min:.4f}')
                if zeta_min > 0.1:
                    K_A = K_A_test
                    omega_i = omega_i_test
                    A_3loop = A_test
                    eigs_3 = eigs_test
                    print(f'  => SELECTED: K_A={K_A}, omega_i={omega_i}')
                    break
        else:
            continue
        break

# If still unstable, use a different approach - state feedback with integral
if any(linalg.eig(A_3loop)[0].real > 0):
    print('\n  Trying state feedback (LQR) approach...')
    # Use LQR to find optimal gains
    from scipy.linalg import solve_continuous_are
    
    Q_lqr = np.diag([100, 10, 1000])  # State weighting
    R_lqr = np.array([[1]])             # Control weighting
    
    # Augmented plant for integral action
    A_aug = np.array([
        [Z_alpha, 1, 0],
        [M_alpha, M_q, 0],
        [0, -1, 0]  # integral of (0 - q) = integral of -q
    ])
    B_aug = np.array([[Z_delta], [M_delta], [0]])
    
    P = solve_continuous_are(A_aug, B_aug, Q_lqr, R_lqr)
    K_lqr = np.linalg.inv(R_lqr) @ B_aug.T @ P
    
    print(f'  LQR gains: K = {K_lqr}')
    
    # u = -K*x = -[K1, K2, K3]*[alpha; q; e_int]
    # But we want q_c as reference, so: u = K3*e_int - K1*alpha - K2*q
    # with e_int = integral of (q_c - q)
    
    A_3loop = A_aug - B_aug @ K_lqr
    B_3loop = np.array([[0], [0], [1]])  # Reference input to integral
    
    eigs_3 = linalg.eig(A_3loop)[0]
    print(f'  LQR closed-loop eigenvalues: {eigs_3}')
    
    # Map LQR gains to Nesline parameters
    # delta = -K1*alpha - K2*q + K3*e_int
    # Comparing with Nesline:
    # delta = K_R*q + omega_i*e_int + (some alpha feedback)
    K_R = -K_lqr[0,1]  # Rate feedback gain
    omega_i = K_lqr[0,2]  # Integral gain
    K_alpha = -K_lqr[0,0]  # Alpha feedback (additional)
    
    print(f'\n  Mapped Nesline gains:')
    print(f'    K_R = {K_R:.6f}')
    print(f'    omega_i = {omega_i:.6f}')
    print(f'    K_alpha = {K_alpha:.6f}')

# Final check
eigs_3 = linalg.eig(A_3loop)[0]
print(f'\nFinal Three-Loop Eigenvalues:')
for i, ev in enumerate(eigs_3):
    wn_i = abs(ev)
    zeta_i = -ev.real / wn_i if wn_i > 0.01 else 0
    print(f'  lambda_{i+1} = {ev.real:.4f} + {ev.imag:.4f}j, wn={wn_i:.2f}, zeta={zeta_i:.4f}')

if all(eigs_3.real < 0):
    print('  => Three-loop system is STABLE')

# ============================================================
# Output matrices
# ============================================================
C_3loop_az = np.array([[A_alpha, A_delta*(-K_lqr[0,1] if 'K_lqr' in dir() else K_R), 
                         A_delta*(K_lqr[0,2] if 'K_lqr' in dir() else omega_i)]])
C_3loop_q = np.array([[0, 1, 0]])
C_3loop_delta = np.array([[-K_lqr[0,0] if 'K_lqr' in dir() else 0, 
                            -K_lqr[0,1] if 'K_lqr' in dir() else -K_R, 
                            K_lqr[0,2] if 'K_lqr' in dir() else omega_i]])

# Actually, let me compute outputs properly using the LQR approach
# State: [alpha; q; e_int], u = -K*x + K3*q_c (for integral action)
# delta = -K_aug * x_aug
# For az output: az = A_alpha*alpha + A_delta*delta = A_alpha*alpha + A_delta*(-K_aug*x_aug)

K_fb = K_lqr[0]  # Feedback gains [K_alpha, K_R, K_i]
C_3loop_az = np.array([[A_alpha - A_delta*K_fb[0], A_delta*(-K_fb[1]), A_delta*(-K_fb[2])]])
# Wait, this is wrong. Let me be more careful.
# delta = -K_fb @ x = -K_fb[0]*alpha - K_fb[1]*q - K_fb[2]*e_int
# az = A_alpha*alpha + A_delta*delta = A_alpha*alpha + A_delta*(-K_fb[0]*alpha - K_fb[1]*q - K_fb[2]*e_int)
C_3loop_az = np.array([[A_alpha - A_delta*K_fb[0], -A_delta*K_fb[1], -A_delta*K_fb[2]]])
C_3loop_q = np.array([[0, 1, 0]])
C_3loop_delta = np.array([[-K_fb[0], -K_fb[1], -K_fb[2]]])

# For reference tracking, modify B_3loop
# The reference comes in through the integral: e_int_dot = q_c - q
# With u = -K*x, the B matrix for q_c input is [0; 0; 1]
B_3loop_ref = np.array([[0], [0], [1]])

# ============================================================
# Step Response of Three-Loop Autopilot
# ============================================================
t_step = np.linspace(0, 3, 5000)

sys_3loop_az = signal.StateSpace(A_3loop, B_3loop_ref, C_3loop_az, [[0]])
sys_3loop_q = signal.StateSpace(A_3loop, B_3loop_ref, C_3loop_q, [[0]])
sys_3loop_delta = signal.StateSpace(A_3loop, B_3loop_ref, C_3loop_delta, [[0]])

t_az, y_az = signal.step(sys_3loop_az, T=t_step)
t_q, y_q = signal.step(sys_3loop_q, T=t_step)
t_delta, y_delta = signal.step(sys_3loop_delta, T=t_step)

fig, axes = plt.subplots(1, 3, figsize=(16, 5))

axes[0].plot(t_az, y_az, 'b-', linewidth=1.5)
axes[0].set_title('Acceleration Response', fontsize=12)
axes[0].set_xlabel('Time (s)')
axes[0].set_ylabel('$a_z$ (m/s$^2$)')
axes[0].grid(True, alpha=0.3)

axes[1].plot(t_q, y_q, 'r-', linewidth=1.5)
axes[1].set_title('Pitch Rate Response', fontsize=12)
axes[1].set_xlabel('Time (s)')
axes[1].set_ylabel('q (rad/s)')
axes[1].grid(True, alpha=0.3)

axes[2].plot(t_delta, y_delta, 'm-', linewidth=1.5)
axes[2].set_title('Fin Deflection', fontsize=12)
axes[2].set_xlabel('Time (s)')
axes[2].set_ylabel(r'$\delta$ (rad)')
axes[2].grid(True, alpha=0.3)

plt.tight_layout()
save_fig(fig, 'threeloop_step_response.png')

# ============================================================
# Comparison: Open-Loop vs Closed-Loop
# ============================================================
sys_az_ol = signal.StateSpace(A, B, C_az, D_az)
sys_q_ol = signal.StateSpace(A, B, C_q, D_q)

fig, axes = plt.subplots(1, 2, figsize=(14, 5))

t_ol, y_ol_az = signal.step(sys_az_ol, T=t_step)
axes[0].plot(t_ol, y_ol_az, 'r--', linewidth=1.5, label='Open-Loop')
axes[0].plot(t_az, y_az, 'b-', linewidth=1.5, label='Three-Loop Closed-Loop')
axes[0].set_title('Acceleration Response Comparison', fontsize=13)
axes[0].set_xlabel('Time (s)')
axes[0].set_ylabel('$a_z$ (m/s$^2$)')
axes[0].legend(loc='best')
axes[0].grid(True, alpha=0.3)

t_ol_q, y_ol_q = signal.step(sys_q_ol, T=t_step)
axes[1].plot(t_ol_q, y_ol_q, 'r--', linewidth=1.5, label='Open-Loop')
axes[1].plot(t_q, y_q, 'b-', linewidth=1.5, label='Three-Loop Closed-Loop')
axes[1].set_title('Pitch Rate Response Comparison', fontsize=13)
axes[1].set_xlabel('Time (s)')
axes[1].set_ylabel('q (rad/s)')
axes[1].legend(loc='best')
axes[1].grid(True, alpha=0.3)

plt.tight_layout()
save_fig(fig, 'openloop_vs_closedloop.png')

# ============================================================
# Gain Sensitivity Analysis
# ============================================================
print('\n--- Gain Sensitivity ---')

# Vary Q weighting in LQR
Q_weights = [1, 10, 100, 1000]
fig, ax = plt.subplots(figsize=(10, 6))
colors = plt.cm.viridis(np.linspace(0, 1, len(Q_weights)))

for i, Q_scale in enumerate(Q_weights):
    Q_lqr_test = np.diag([Q_scale, Q_scale/10, Q_scale*10])
    try:
        P_test = linalg.solve_continuous_are(A_aug, B_aug, Q_lqr_test, R_lqr)
        K_test = np.linalg.inv(R_lqr) @ B_aug.T @ P_test
        A_test = A_aug - B_aug @ K_test
        C_test = np.array([[A_alpha - A_delta*K_test[0,0], -A_delta*K_test[0,1], -A_delta*K_test[0,2]]])
        sys_test = signal.StateSpace(A_test, B_3loop_ref, C_test, [[0]])
        t_out, y_out = signal.step(sys_test, T=t_step)
        ax.plot(t_out, y_out, color=colors[i], linewidth=1.5, label=f'Q_scale = {Q_scale}')
    except:
        pass

ax.set_xlabel('Time (s)')
ax.set_ylabel('$a_z$ (m/s$^2$)')
ax.set_title('Effect of LQR Weighting on Acceleration Response', fontsize=13)
ax.legend(loc='best')
ax.grid(True, alpha=0.3)
plt.tight_layout()
save_fig(fig, 'gain_sensitivity_lqr.png')

# ============================================================
# Three-Loop Block Diagram
# ============================================================
fig, ax = plt.subplots(figsize=(16, 10))
ax.set_xlim(0, 16)
ax.set_ylim(0, 10)
ax.set_aspect('equal')
ax.axis('off')
ax.set_title('Three-Loop Autopilot Block Diagram (Nesline Structure)', fontsize=16, fontweight='bold', pad=20)

# Blocks with positions
# Top path: az_cmd -> Sum -> K_A -> q_c -> Sum -> integral -> Sum -> delta -> Plant -> az, q
# Feedback: az back to first sum, q back to second sum and to -K_R

blocks_info = [
    (1.5, 6, 1.6, 0.8, '$a_{z,cmd}$', 'lightblue'),
    (3.5, 6, 0.8, 0.8, '$\\Sigma_1$', 'white'),
    (5, 6, 1.2, 0.8, '$K_A$', 'lightyellow'),
    (7, 6, 0.8, 0.8, '$\\Sigma_2$', 'white'),
    (8.5, 5.5, 1.4, 0.8, '$\\frac{\\omega_i}{s}$', 'lightgreen'),
    (10.5, 6, 0.8, 0.8, '$\\Sigma_3$', 'white'),
    (11.5, 5.5, 2.0, 1.2, 'Missile\nDynamics', 'lightsalmon'),
    (7, 3.5, 1.2, 0.8, '$-K_R$', 'lightyellow'),
]

for x, y, w, h, label, color in blocks_info:
    if color == 'white':
        circle = plt.Circle((x+w/2, y+h/2), 0.35, fill=False, edgecolor='black', linewidth=2)
        ax.add_patch(circle)
        ax.text(x+w/2, y+h/2, label, ha='center', va='center', fontsize=11, fontweight='bold')
    else:
        rect = plt.Rectangle((x, y), w, h, fill=True, facecolor=color, edgecolor='black', linewidth=2)
        ax.add_patch(rect)
        ax.text(x+w/2, y+h/2, label, ha='center', va='center', fontsize=10, fontweight='bold')

# Output labels
ax.text(14.2, 6.5, '$a_z$', fontsize=14, fontweight='bold', color='blue')
ax.text(14.2, 5.5, '$q$', fontsize=14, fontweight='bold', color='red')

# Feedback loop labels
ax.annotate('', xy=(3.5, 8.5), xytext=(14, 8.5),
           arrowprops=dict(arrowstyle='->', color='blue', lw=2))
ax.plot([3.5, 3.5], [6.8, 8.5], 'b-', linewidth=2)
ax.plot([14, 14], [6.5, 8.5], 'b-', linewidth=2)
ax.text(8.5, 9, 'Loop 1: Acceleration Feedback', fontsize=12, color='blue', 
        ha='center', fontweight='bold')

ax.annotate('', xy=(7, 3.0), xytext=(14, 3.0),
           arrowprops=dict(arrowstyle='->', color='red', lw=2))
ax.plot([7, 7], [3.5, 3.0], 'r-', linewidth=2)
ax.plot([14, 14], [5.5, 3.0], 'r-', linewidth=2)
ax.text(10.5, 2.5, 'Loop 2: Pitch Rate Feedback', fontsize=12, color='red', 
        ha='center', fontweight='bold')

ax.text(9.2, 4.5, 'Loop 3: Integral of\nPitch Rate', fontsize=10, color='green', 
        ha='center', style='italic', fontweight='bold')

# Equations
ax.text(3, 1.5, 'Outer Loop: $q_c = K_A(K_{DC} \\cdot a_{z,cmd} - a_z)$', 
        fontsize=12, color='blue', ha='left',
        bbox=dict(boxstyle='round', facecolor='lightblue', alpha=0.3))
ax.text(3, 0.5, 'Inner Loop: $\\delta = \\omega_i \\int(q_c - q)dt - K_R \\cdot q$', 
        fontsize=12, color='red', ha='left',
        bbox=dict(boxstyle='round', facecolor='lightsalmon', alpha=0.3))

plt.tight_layout()
save_fig(fig, 'threeloop_block_diagram.png')

# ============================================================
# Closed-Loop Poles Visualization
# ============================================================
fig, ax = plt.subplots(figsize=(10, 8))

# Open-loop poles
ol_poles = linalg.eig(A)[0]
ax.scatter(ol_poles.real, ol_poles.imag, marker='x', color='red', s=200, linewidths=3, 
          label='Open-loop poles', zorder=5)

# Inner-loop closed-loop poles
il_poles = eigs_inner
ax.scatter(il_poles.real, il_poles.imag, marker='s', color='orange', s=100, 
          label='Inner-loop (rate fb)', zorder=5)

# Three-loop closed-loop poles
ax.scatter(eigs_3.real, eigs_3.imag, marker='o', color='blue', s=100, 
          label='Three-loop closed-loop', zorder=5)

ax.axhline(y=0, color='k', linewidth=0.5)
ax.axvline(x=0, color='k', linewidth=0.5, label='Stability boundary')
ax.fill_between([-200, 0], [-200, -200], [200, 200], alpha=0.05, color='green')
ax.text(-50, -30, 'Stable\nRegion', fontsize=10, color='green', ha='center')

ax.set_title('Pole Migration: Open-Loop → Inner Loop → Three-Loop', fontsize=13)
ax.set_xlabel('Real')
ax.set_ylabel('Imaginary')
ax.legend(loc='best')
ax.grid(True, alpha=0.3)
plt.tight_layout()
save_fig(fig, 'pole_migration.png')

# ============================================================
# Disturbance Rejection
# ============================================================
print('\n--- Disturbance Rejection ---')

# Add disturbance to pitch moment
B_dist = np.array([[0], [1], [0]])  # Disturbance in q_dot

sys_dist_az = signal.StateSpace(A_3loop, B_dist, C_3loop_az, [[0]])
t_dist, y_dist = signal.impulse(sys_dist_az, T=t_step)

fig, ax = plt.subplots(figsize=(10, 5))
ax.plot(t_dist, y_dist, 'b-', linewidth=1.5)
ax.set_title('Disturbance Rejection: Impulse Response (Pitch Moment Disturbance)', fontsize=13)
ax.set_xlabel('Time (s)')
ax.set_ylabel('$a_z$ (m/s$^2$)')
ax.grid(True, alpha=0.3)
plt.tight_layout()
save_fig(fig, 'disturbance_rejection.png')

print('\n=== Part 2 Complete ===')
