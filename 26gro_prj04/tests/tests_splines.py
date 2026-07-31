import matplotlib.pyplot as plt
import numpy as np
from scipy.interpolate import CubicSpline

# Importiert alles aus deiner planning.py
from path.planning import *

# 1. Kartesische Stützstellen laden
points, times = load_points_from_csv("trajectory.csv")

# 2. Glatte Spline-Bahn generieren (X, Y, Z)
# Berechnet die Anzahl der Schritte basierend auf 0.004 Sekunden Schritten
duration = times[-1] - times[0]

#Anpassen für groebere Schritte
time_step = 0.004   #in sekunden
samples = int(duration / time_step) + 1

spline_points, spline_time = generate_spline_path(points, times, samples=samples)

# =================================================================
# NEU: LOG-DATEI FÜR DIE KARTESISCHEN SPLINE-WERTE SCHREIBEN
# =================================================================
log_spline_points("data/spline_log.txt", spline_time, spline_points)


# 3. Jeden kartesischen Punkt per IK in Gelenkwinkel umrechnen
joint_angles = []
for p in spline_points:
    q = inverse_kinematics(p)  # IK aufrufen
    joint_angles.append(q)

joint_angles = np.array(joint_angles)

# 4. Datei für den Roboter speichern (Semikolon-Format)
save_robot_trajectory("data/robot_trajectory.csv", spline_time, joint_angles)


# =================================================================
# KONTROLL-PLOTS (3D-Bahn + 6 Gelenke)
# =================================================================

# Fenster 1: Kartesische Trajektorie
fig1 = plt.figure(figsize=(8, 6))
ax = fig1.add_subplot(111, projection='3d')
ax.scatter(points[:,0], points[:,1], points[:,2], color="red", s=50, label="Stützstellen")
ax.plot(spline_points[:,0], spline_points[:,1], spline_points[:,2], linewidth=3, label="Spline-Bahn")
ax.set_xlabel("X")
ax.set_ylabel("Y")
ax.set_zlabel("Z")
ax.set_title("Kartesische Trajektorie")
ax.legend()

# Fenster 2: Die 6 Gelenktrajektorien für den Roboter
n_joints = joint_angles.shape[1]
fig2, axs = plt.subplots(3, n_joints, figsize=(3 * n_joints, 8), sharex='col')

for i in range(n_joints):
    spline = CubicSpline(spline_time, joint_angles[:, i])
    theta = spline(spline_time)
    velocity = spline(spline_time, 1)
    acceleration = spline(spline_time, 2)

    axs[0, i].plot(spline_time, theta, color='blue')
    axs[0, i].set_title(f"q{i+1}")
    if i == 0: axs[0, i].set_ylabel("Winkel")

    axs[1, i].plot(spline_time, velocity, color='orange')
    if i == 0: axs[1, i].set_ylabel("Geschwindigkeit")

    axs[2, i].plot(spline_time, acceleration, color='green')
    axs[2, i].set_xlabel("Zeit")
    if i == 0: axs[2, i].set_ylabel("Beschleunigung")

plt.tight_layout()
plt.show()