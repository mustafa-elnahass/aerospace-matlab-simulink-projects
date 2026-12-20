#!/usr/bin/env python3
"""
============================================================================
Part 3: Fixed-Wing UAV Guidance - Path Following Algorithm
Course: Flight Control and Guidance - Final Project
Student: Mustafa Elnahass (艾哈斯)  ID: 1820232003
============================================================================
Based on: Randal W. Beard, Timothy W. McLain,
          "Small Unmanned Aircraft: Theory and Practice" (2012)
============================================================================
"""
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy import signal

plt.rcParams['font.sans-serif'] = ['Sarasa Mono SC', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False
plt.rcParams['figure.dpi'] = 150

RESULTS_DIR = '/home/z/my-project/download/results'

def save_fig(fig, name):
    fig.savefig(f'{RESULTS_DIR}/{name}', dpi=150, bbox_inches='tight')
    plt.close(fig)
    print(f'  Saved: {name}')

print('=== Part 3: UAV Guidance Algorithm Design ===\n')

# ============================================================
# 3.1 Aerosonde UAV Parameters
# ============================================================
S_wing = 0.55      # m^2
b_wing = 2.8956    # m
c_wing = 0.18994   # m
m_uav = 25         # kg
rho = 1.2682       # kg/m^3
g = 9.81           # m/s^2
V_trim = 25        # m/s

print(f'Aerosonde UAV: m={m_uav}kg, V_trim={V_trim}m/s, b={b_wing}m')

# Autopilot time constants
tau_Va = 1.0
tau_h = 2.0
tau_chi = 1.5

# Path following parameters
k_path = 0.5
chi_inf = np.pi/4

# ============================================================
# 3.3 Straight-Line Path Following
# ============================================================
print('\n--- Straight-Line Path Following ---')

# Define waypoints (square path)
waypoints = np.array([[0, 0], [500, 0], [500, 500], [0, 500], [0, 0]])

dt = 0.1
t_final = 250
t = np.arange(0, t_final, dt)
N_steps = len(t)

# State
pn, pe = 0.0, 0.0
h = 100.0
Va = V_trim
chi = 0.0

# Wind
wind_n, wind_e = -2.0, 1.0

pos_n = np.zeros(N_steps)
pos_e = np.zeros(N_steps)
course = np.zeros(N_steps)
chi_c_hist = np.zeros(N_steps)

current_segment = 0
R_switch = 20  # Switching radius

for k in range(N_steps):
    pos_n[k] = pn
    pos_e[k] = pe
    course[k] = chi
    
    # Current segment
    r1 = waypoints[current_segment]
    r2 = waypoints[current_segment + 1] if current_segment + 1 < len(waypoints) else waypoints[0]
    
    # Path direction
    chi_q = np.arctan2(r2[1] - r1[1], r2[0] - r1[0])
    
    # Cross-track error
    R_pi = np.array([[np.cos(chi_q), np.sin(chi_q)],
                     [-np.sin(chi_q), np.cos(chi_q)]])
    e_path = R_pi @ np.array([pn - r1[0], pe - r1[1]])
    e_y = e_path[1]
    
    # Course command
    chi_c = chi_q + chi_inf * (2/np.pi) * np.arctan(k_path * e_y)
    chi_c_hist[k] = chi_c
    
    # Switch waypoint
    d_next = np.sqrt((r2[0]-pn)**2 + (r2[1]-pe)**2)
    if d_next < R_switch:
        current_segment = min(current_segment + 1, len(waypoints) - 2)
    
    # Update course (first-order lag)
    chi_dot = (chi_c - chi) / tau_chi
    chi = chi + chi_dot * dt
    
    # Update position
    Vg_n = Va * np.cos(chi) + wind_n
    Vg_e = Va * np.sin(chi) + wind_e
    pn = pn + Vg_n * dt
    pe = pe + Vg_e * dt

fig, ax = plt.subplots(figsize=(10, 8))
ax.plot(waypoints[:,0], waypoints[:,1], 'ro-', linewidth=2, markersize=10, label='Desired Path')
ax.plot(pos_n, pos_e, 'b-', linewidth=1.5, label='Actual Path (with wind)')
ax.set_xlabel('North (m)', fontsize=12)
ax.set_ylabel('East (m)', fontsize=12)
ax.set_title('Straight-Line Path Following with Wind', fontsize=14)
ax.legend(loc='best', fontsize=11)
ax.grid(True, alpha=0.3)
ax.set_aspect('equal')
plt.tight_layout()
save_fig(fig, 'straightline_following.png')

# ============================================================
# 3.4 Orbit Following
# ============================================================
print('\n--- Orbit Following ---')

R_orbit = 200
c_n, c_e = 300, 300
d_orbit = 1  # CW
k_orbit = 0.5

t_orbit = np.arange(0, 120, dt)
N_orbit = len(t_orbit)

pn_o = c_n + R_orbit + 50
pe_o = c_e
chi_o = np.pi

pos_n_o = np.zeros(N_orbit)
pos_e_o = np.zeros(N_orbit)

for k in range(N_orbit):
    pos_n_o[k] = pn_o
    pos_e_o[k] = pe_o
    
    dist = np.sqrt((pn_o - c_n)**2 + (pe_o - c_e)**2)
    theta_orbit = np.arctan2(pe_o - c_e, pn_o - c_n)
    
    chi_c_o = theta_orbit + d_orbit * np.pi/2 + chi_inf * (2/np.pi) * np.arctan(k_orbit * (dist - R_orbit))
    
    chi_dot = (chi_c_o - chi_o) / tau_chi
    chi_o = chi_o + chi_dot * dt
    
    Vg_n = Va * np.cos(chi_o) + wind_n
    Vg_e = Va * np.sin(chi_o) + wind_e
    pn_o = pn_o + Vg_n * dt
    pe_o = pe_o + Vg_e * dt

fig, ax = plt.subplots(figsize=(10, 8))
theta_c = np.linspace(0, 2*np.pi, 200)
ax.plot(c_n + R_orbit*np.cos(theta_c), c_e + R_orbit*np.sin(theta_c), 
        'r--', linewidth=2, label='Desired Orbit')
ax.plot(pos_n_o, pos_e_o, 'b-', linewidth=1.5, label='Actual Path (with wind)')
ax.plot(c_n, c_e, 'k+', markersize=15, markeredgewidth=2, label='Orbit Center')
ax.set_xlabel('North (m)', fontsize=12)
ax.set_ylabel('East (m)', fontsize=12)
ax.set_title('Orbit Following with Wind', fontsize=14)
ax.legend(loc='best', fontsize=11)
ax.grid(True, alpha=0.3)
ax.set_aspect('equal')
plt.tight_layout()
save_fig(fig, 'orbit_following.png')

# ============================================================
# 3.5 Dubins Path
# ============================================================
print('\n--- Dubins Path Planning ---')

start_pos = np.array([0, 0])
start_angle = 0
end_pos = np.array([500, 400])
end_angle = np.pi/4
R_dubins = 50

# Compute Dubins path (simplified LSL)
c1_L = start_pos + R_dubins * np.array([np.cos(start_angle + np.pi/2), 
                                          np.sin(start_angle + np.pi/2)])
c2_L = end_pos + R_dubins * np.array([np.cos(end_angle + np.pi/2), 
                                        np.sin(end_angle + np.pi/2)])

# Tangent between circles (LSL)
d_vec = c2_L - c1_L
d_dist = np.linalg.norm(d_vec)
theta_t = np.arctan2(d_vec[1], d_vec[0])

# Start arc
arc1_start = np.arctan2(start_pos[1] - c1_L[1], start_pos[0] - c1_L[0])
arc1_end = theta_t + np.pi/2

if arc1_end < arc1_start:
    arc1_end += 2*np.pi

theta_arc1 = np.linspace(arc1_start, arc1_end, 100)
arc1_pts = np.column_stack([c1_L[0] + R_dubins*np.cos(theta_arc1),
                            c1_L[1] + R_dubins*np.sin(theta_arc1)])

# Straight line
tangent_start = c1_L + R_dubins * np.array([np.cos(theta_t + np.pi/2), 
                                              np.sin(theta_t + np.pi/2)])
tangent_end = c2_L + R_dubins * np.array([np.cos(theta_t + np.pi/2), 
                                            np.sin(theta_t + np.pi/2)])

line_pts = np.column_stack([np.linspace(tangent_start[0], tangent_end[0], 100),
                            np.linspace(tangent_start[1], tangent_end[1], 100)])

# End arc
arc2_start = np.arctan2(tangent_end[1] - c2_L[1], tangent_end[0] - c2_L[0])
arc2_end = np.arctan2(end_pos[1] - c2_L[1], end_pos[0] - c2_L[0])

if arc2_end < arc2_start:
    arc2_end += 2*np.pi

theta_arc2 = np.linspace(arc2_start, arc2_end, 100)
arc2_pts = np.column_stack([c2_L[0] + R_dubins*np.cos(theta_arc2),
                            c2_L[1] + R_dubins*np.sin(theta_arc2)])

# Combine
full_path = np.vstack([arc1_pts, line_pts, arc2_pts])

fig, ax = plt.subplots(figsize=(10, 8))
ax.plot(full_path[:,0], full_path[:,1], 'b-', linewidth=2, label='Dubins Path')
ax.plot(start_pos[0], start_pos[1], 'go', markersize=12, label='Start')
ax.plot(end_pos[0], end_pos[1], 'rs', markersize=12, label='End')
# Heading arrows
ax.annotate('', xy=(start_pos[0]+50*np.cos(start_angle), start_pos[1]+50*np.sin(start_angle)),
           xytext=start_pos, arrowprops=dict(arrowstyle='->', color='green', lw=2))
ax.annotate('', xy=(end_pos[0]+50*np.cos(end_angle), end_pos[1]+50*np.sin(end_angle)),
           xytext=end_pos, arrowprops=dict(arrowstyle='->', color='red', lw=2))
ax.set_xlabel('North (m)', fontsize=12)
ax.set_ylabel('East (m)', fontsize=12)
ax.set_title('Dubins Path Planning', fontsize=14)
ax.legend(loc='best', fontsize=11)
ax.grid(True, alpha=0.3)
ax.set_aspect('equal')
plt.tight_layout()
save_fig(fig, 'dubins_path.png')

# ============================================================
# 3.6 Proportional Navigation Guidance
# ============================================================
print('\n--- Proportional Navigation Guidance ---')

VM = 800     # m/s
VT = 300     # m/s
N_PN = 4

R0 = 5000
sigma0 = 10 * np.pi/180
gammaM0 = 15 * np.pi/180
gammaT0 = 160 * np.pi/180

dt_pn = 0.01
t_max_pn = 15

xM, yM = 0, 0
xT = R0 * np.cos(sigma0)
yT = R0 * np.sin(sigma0)
R_pn = R0
sigma_pn = sigma0
gammaM_pn = gammaM0
gammaT_pn = gammaT0

missile_pos = []
target_pos = []
sigma_hist = []
R_hist = []
aM_hist = []

for step in range(int(t_max_pn/dt_pn)):
    missile_pos.append([xM, yM])
    target_pos.append([xT, yT])
    sigma_hist.append(sigma_pn)
    R_hist.append(R_pn)
    
    if R_pn < 5:
        break
    
    # LOS rate (numerical differentiation)
    sigma_dot = (VT*np.sin(gammaT_pn - sigma_pn) - VM*np.sin(gammaM_pn - sigma_pn)) / R_pn
    
    # PN command (PPN)
    aM = N_PN * VM * sigma_dot
    aM_hist.append(aM)
    
    # Update headings
    gammaM_pn += (aM/VM) * dt_pn
    gammaT_pn += 0.05 * dt_pn  # Target maneuver
    
    # Update positions
    xM += VM * np.cos(gammaM_pn) * dt_pn
    yM += VM * np.sin(gammaM_pn) * dt_pn
    xT += VT * np.cos(gammaT_pn) * dt_pn
    yT += VT * np.sin(gammaT_pn) * dt_pn
    
    # Update range and LOS
    dx, dy = xT - xM, yT - yM
    R_pn = np.sqrt(dx**2 + dy**2)
    sigma_pn = np.arctan2(dy, dx)

missile_pos = np.array(missile_pos)
target_pos = np.array(target_pos)
sigma_hist = np.array(sigma_hist)
R_hist = np.array(R_hist)

# Plot PN engagement
fig, ax = plt.subplots(figsize=(10, 8))
ax.plot(missile_pos[:,0], missile_pos[:,1], 'b-', linewidth=2, label='Missile')
ax.plot(target_pos[:,0], target_pos[:,1], 'r-', linewidth=2, label='Target')
ax.plot(missile_pos[0,0], missile_pos[0,1], 'bo', markersize=10, label='Missile Start')
ax.plot(target_pos[0,0], target_pos[0,1], 'ro', markersize=10, label='Target Start')
ax.plot(missile_pos[-1,0], missile_pos[-1,1], 'bx', markersize=15, markeredgewidth=3, label='Intercept')
ax.set_xlabel('X (m)', fontsize=12)
ax.set_ylabel('Y (m)', fontsize=12)
ax.set_title(f'Proportional Navigation (N = {N_PN}, PPN)', fontsize=14)
ax.legend(loc='best', fontsize=11)
ax.grid(True, alpha=0.3)
ax.set_aspect('equal')
plt.tight_layout()
save_fig(fig, 'pn_engagement.png')

# LOS and range history
fig, axes = plt.subplots(1, 2, figsize=(14, 5))
t_pn = np.arange(len(sigma_hist)) * dt_pn

axes[0].plot(t_pn, np.degrees(sigma_hist), 'b-', linewidth=1.5)
axes[0].set_xlabel('Time (s)')
axes[0].set_ylabel('LOS Angle (deg)')
axes[0].set_title('LOS Angle History')
axes[0].grid(True, alpha=0.3)

axes[1].plot(t_pn, R_hist, 'r-', linewidth=1.5)
axes[1].set_xlabel('Time (s)')
axes[1].set_ylabel('Range (m)')
axes[1].set_title('Range History')
axes[1].grid(True, alpha=0.3)

plt.tight_layout()
save_fig(fig, 'pn_los_range.png')

# ============================================================
# 3.7 PN with Different Navigation Constants
# ============================================================
N_vals = [2, 3, 4, 5]
fig, ax = plt.subplots(figsize=(10, 8))
colors = plt.cm.viridis(np.linspace(0, 1, len(N_vals)))

for j, N_test in enumerate(N_vals):
    xM, yM = 0, 0
    xT = R0 * np.cos(sigma0)
    yT = R0 * np.sin(sigma0)
    R_pn = R0
    sigma_pn = sigma0
    gammaM_pn = gammaM0
    gammaT_pn = gammaT0
    
    m_pos = []
    
    for step in range(int(t_max_pn/dt_pn)):
        m_pos.append([xM, yM])
        
        if R_pn < 5:
            break
        
        sigma_dot = (VT*np.sin(gammaT_pn - sigma_pn) - VM*np.sin(gammaM_pn - sigma_pn)) / R_pn
        aM = N_test * VM * sigma_dot
        gammaM_pn += (aM/VM) * dt_pn
        gammaT_pn += 0.05 * dt_pn
        
        xM += VM * np.cos(gammaM_pn) * dt_pn
        yM += VM * np.sin(gammaM_pn) * dt_pn
        xT += VT * np.cos(gammaT_pn) * dt_pn
        yT += VT * np.sin(gammaT_pn) * dt_pn
        
        dx, dy = xT - xM, yT - yM
        R_pn = np.sqrt(dx**2 + dy**2)
        sigma_pn = np.arctan2(dy, dx)
    
    m_pos = np.array(m_pos)
    ax.plot(m_pos[:,0], m_pos[:,1], color=colors[j], linewidth=1.5, label=f'N = {N_test}')

# Target trajectory
xT_p, yT_p = R0*np.cos(sigma0), R0*np.sin(sigma0)
gammaT_p = gammaT0
t_pos = []
for step in range(int(t_max_pn/dt_pn)):
    t_pos.append([xT_p, yT_p])
    gammaT_p += 0.05 * dt_pn
    xT_p += VT * np.cos(gammaT_p) * dt_pn
    yT_p += VT * np.sin(gammaT_p) * dt_pn
t_pos = np.array(t_pos)
ax.plot(t_pos[:,0], t_pos[:,1], 'r--', linewidth=2, label='Target')

ax.set_xlabel('X (m)', fontsize=12)
ax.set_ylabel('Y (m)', fontsize=12)
ax.set_title('PN Guidance with Different Navigation Constants', fontsize=14)
ax.legend(loc='best', fontsize=11)
ax.grid(True, alpha=0.3)
ax.set_aspect('equal')
plt.tight_layout()
save_fig(fig, 'pn_comparison.png')

# ============================================================
# 3.8 PN with Autopilot Lag
# ============================================================
print('\n--- PN with Autopilot Response Lag ---')

tau_vals = [0, 0.1, 0.3, 0.5]
N_PN_lag = 4

fig, axes = plt.subplots(1, 2, figsize=(14, 6))

for j, tau in enumerate(tau_vals):
    xM, yM = 0, 0
    xT = R0 * np.cos(sigma0)
    yT = R0 * np.sin(sigma0)
    R_pn = R0
    sigma_pn = sigma0
    gammaM_pn = gammaM0
    gammaT_pn = gammaT0
    aM_actual = 0
    
    m_pos = []
    aM_hist_lag = []
    
    for step in range(int(t_max_pn/dt_pn)):
        m_pos.append([xM, yM])
        
        if R_pn < 5:
            break
        
        sigma_dot = (VT*np.sin(gammaT_pn - sigma_pn) - VM*np.sin(gammaM_pn - sigma_pn)) / R_pn
        aM_cmd = N_PN_lag * VM * sigma_dot
        
        # Autopilot lag: aM_actual = (1/(tau*s+1)) * aM_cmd
        aM_actual += (aM_cmd - aM_actual) / tau * dt_pn if tau > 0 else aM_cmd - aM_actual
        if tau == 0:
            aM_actual = aM_cmd
        aM_hist_lag.append(aM_actual)
        
        gammaM_pn += (aM_actual/VM) * dt_pn
        gammaT_pn += 0.05 * dt_pn
        
        xM += VM * np.cos(gammaM_pn) * dt_pn
        yM += VM * np.sin(gammaM_pn) * dt_pn
        xT += VT * np.cos(gammaT_pn) * dt_pn
        yT += VT * np.sin(gammaT_pn) * dt_pn
        
        dx, dy = xT - xM, yT - yM
        R_pn = np.sqrt(dx**2 + dy**2)
        sigma_pn = np.arctan2(dy, dx)
    
    m_pos = np.array(m_pos)
    axes[0].plot(m_pos[:,0], m_pos[:,1], linewidth=1.5, label=f'tau = {tau}s')

axes[0].plot(t_pos[:,0], t_pos[:,1], 'r--', linewidth=2, label='Target')
axes[0].set_xlabel('X (m)')
axes[0].set_ylabel('Y (m)')
axes[0].set_title('PN Engagement with Autopilot Lag')
axes[0].legend(loc='best')
axes[0].grid(True, alpha=0.3)
axes[0].set_aspect('equal')

# Miss distance vs tau
tau_range = np.linspace(0, 1, 50)
miss_distances = []

for tau in tau_range:
    xM, yM = 0, 0
    xT = R0*np.cos(sigma0)
    yT = R0*np.sin(sigma0)
    R_pn = R0
    sigma_pn = sigma0
    gammaM_pn = gammaM0
    gammaT_pn = gammaT0
    aM_actual = 0
    min_R = R0
    
    for step in range(int(t_max_pn/dt_pn)):
        if R_pn < 5:
            break
        
        sigma_dot = (VT*np.sin(gammaT_pn - sigma_pn) - VM*np.sin(gammaM_pn - sigma_pn)) / R_pn
        aM_cmd = N_PN_lag * VM * sigma_dot
        
        if tau > 0:
            aM_actual += (aM_cmd - aM_actual) / tau * dt_pn
        else:
            aM_actual = aM_cmd
        
        min_R = min(min_R, R_pn)
        
        gammaM_pn += (aM_actual/VM) * dt_pn
        gammaT_pn += 0.05 * dt_pn
        
        xM += VM * np.cos(gammaM_pn) * dt_pn
        yM += VM * np.sin(gammaM_pn) * dt_pn
        xT += VT * np.cos(gammaT_pn) * dt_pn
        yT += VT * np.sin(gammaT_pn) * dt_pn
        
        dx, dy = xT - xM, yT - yM
        R_pn = np.sqrt(dx**2 + dy**2)
        sigma_pn = np.arctan2(dy, dx)
    
    miss_distances.append(min_R)

axes[1].plot(tau_range, miss_distances, 'b-', linewidth=2)
axes[1].set_xlabel('Autopilot Time Constant (s)')
axes[1].set_ylabel('Miss Distance (m)')
axes[1].set_title('Miss Distance vs Autopilot Lag')
axes[1].grid(True, alpha=0.3)

plt.tight_layout()
save_fig(fig, 'pn_autopilot_lag.png')

# ============================================================
# 3.9 Full UAV Guidance Simulation
# ============================================================
print('\n--- Full UAV Guidance Simulation ---')

# Combined simulation: UAV follows waypoints using straight-line + orbit
dt_sim = 0.05
t_sim = np.arange(0, 300, dt_sim)

# Mission: fly to waypoint, orbit, fly to next waypoint
mission_waypoints = np.array([[0, 0], [300, 200], [600, 200], [600, 600], [300, 600]])

pn_sim, pe_sim = 0.0, 0.0
chi_sim = 0.0
Va_sim = V_trim

pos_sim_n = np.zeros(len(t_sim))
pos_sim_e = np.zeros(len(t_sim))

current_wp = 0
mode = 'straight'  # 'straight' or 'orbit'

for k in range(len(t_sim)):
    pos_sim_n[k] = pn_sim
    pos_sim_e[k] = pe_sim
    
    if mode == 'straight':
        r1 = mission_waypoints[current_wp]
        r2 = mission_waypoints[min(current_wp+1, len(mission_waypoints)-1)]
        
        chi_q = np.arctan2(r2[1]-r1[1], r2[0]-r1[0])
        R_rot = np.array([[np.cos(chi_q), np.sin(chi_q)],
                          [-np.sin(chi_q), np.cos(chi_q)]])
        e_path = R_rot @ np.array([pn_sim-r1[0], pe_sim-r1[1]])
        e_y = e_path[1]
        
        chi_c = chi_q + chi_inf * (2/np.pi) * np.arctan(k_path * e_y)
        
        d_next = np.sqrt((r2[0]-pn_sim)**2 + (r2[1]-pe_sim)**2)
        if d_next < R_switch:
            current_wp = min(current_wp + 1, len(mission_waypoints) - 2)
    
    chi_dot = (chi_c - chi_sim) / tau_chi
    chi_sim = chi_sim + chi_dot * dt_sim
    
    Vg_n = Va_sim * np.cos(chi_sim) + wind_n
    Vg_e = Va_sim * np.sin(chi_sim) + wind_e
    pn_sim = pn_sim + Vg_n * dt_sim
    pe_sim = pe_sim + Vg_e * dt_sim

fig, ax = plt.subplots(figsize=(10, 8))
ax.plot(mission_waypoints[:,0], mission_waypoints[:,1], 'ro-', linewidth=2, markersize=10, label='Waypoints')
ax.plot(pos_sim_n, pos_sim_e, 'b-', linewidth=1.5, label='UAV Path')
for i, wp in enumerate(mission_waypoints):
    ax.annotate(f'WP{i}', xy=wp, xytext=(wp[0]+15, wp[1]+15), fontsize=10)
ax.set_xlabel('North (m)', fontsize=12)
ax.set_ylabel('East (m)', fontsize=12)
ax.set_title('Full UAV Guidance Simulation: Waypoint Following', fontsize=14)
ax.legend(loc='best', fontsize=11)
ax.grid(True, alpha=0.3)
ax.set_aspect('equal')
plt.tight_layout()
save_fig(fig, 'full_uav_guidance.png')

# ============================================================
# 3.10 Guidance System Architecture Diagram
# ============================================================
fig, ax = plt.subplots(figsize=(16, 6))
ax.set_xlim(0, 16)
ax.set_ylim(0, 6)
ax.set_aspect('equal')
ax.axis('off')
ax.set_title('UAV Guidance System Architecture (Beard & McLain)', fontsize=15, fontweight='bold', pad=20)

# Draw architecture blocks
blocks = [
    (1, 2.5, 'Path\nPlanner', 'lightblue'),
    (3.5, 2.5, 'Path\nManager', 'lightyellow'),
    (6, 2.5, 'Path\nFollowing', 'lightgreen'),
    (8.5, 2.5, 'Autopilot', 'lightsalmon'),
    (11, 2.5, 'UAV\nDynamics', 'lightcoral'),
    (13.5, 2.5, 'Sensors', 'plum'),
]

for x, y, label, color in blocks:
    rect = plt.Rectangle((x-0.6, y-0.5), 1.2, 1, fill=True,
                         facecolor=color, edgecolor='black', linewidth=2)
    ax.add_patch(rect)
    ax.text(x, y, label, ha='center', va='center', fontsize=10, fontweight='bold')

# Arrows
for i in range(len(blocks)-1):
    x1 = blocks[i][0] + 0.6
    x2 = blocks[i+1][0] - 0.6
    ax.annotate('', xy=(x2, 2.5), xytext=(x1, 2.5),
               arrowprops=dict(arrowstyle='->', color='black', lw=2))

# Feedback arrow
ax.annotate('', xy=(13.5, 1.5), xytext=(11, 1.5),
           arrowprops=dict(arrowstyle='->', color='red', lw=2))
ax.plot([11, 11], [2.0, 1.5], 'r-', linewidth=2)
ax.plot([13.5, 13.5], [2.0, 1.5], 'r-', linewidth=2)
ax.text(12.25, 1.0, 'State Feedback', fontsize=10, color='red', ha='center')

# Labels
ax.text(1, 4.5, 'Waypoints', fontsize=11, ha='center',
       bbox=dict(boxstyle='round', facecolor='white', alpha=0.5))
ax.annotate('', xy=(1, 3.0), xytext=(1, 4.2),
           arrowprops=dict(arrowstyle='->', color='gray', lw=1.5))

plt.tight_layout()
save_fig(fig, 'guidance_architecture.png')

print('\n=== Part 3 Complete ===')
