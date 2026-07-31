import csv
import numpy as np
import matplotlib.pyplot as plt
from scipy.interpolate import CubicSpline

# =================================================================
# 1. FUNKTIONEN FÜR DATEN-IN / OUT & SPLINES
# =================================================================

def load_points_from_csv(file_path):
    """Lädt die ursprünglichen kartesischen Punkte aus deiner trajectory.csv"""
    points = []
    times = []
    with open(file_path, mode='r', encoding='utf-8') as f:
        first_line = f.readline()
        if any(c.isalpha() for c in first_line):
            f.seek(0)
            next(f)
        else:
            f.seek(0)
            
        reader = csv.reader(f)
        for row in reader:
            if not row or len(row) < 4: 
                continue
            try:
                vals = [float(val) for val in row]
                points.append(vals[:3])
                times.append(vals[3])
            except ValueError:
                continue
    return np.array(points), np.array(times)


def generate_spline_path(points, times, samples=300):
    """Generiert die glatte Bahn im Raum"""
    spline = CubicSpline(times, points, axis=0)
    spline_time = np.linspace(times[0], times[-1], samples)
    spline_points = spline(spline_time)
    return spline_points, spline_time


def save_robot_trajectory(file_path, times, joint_angles):
    """
    Speichert die berechneten Gelenkwinkel im geforderten Roboter-Format:
    execution_time;q1;q2;q3;q4;q5;q6
    """
    with open(file_path, mode='w', encoding='utf-8', newline='') as f:
        f.write("execution_time;q1;q2;q3;q4;q5;q6\n")
        for t, q in zip(times, joint_angles):
            line = f"{t:.1f};{q[0]:.4f};{q[1]:.4f};{q[2]:.4f};{q[3]:.4f};{q[4]:.4f};{q[5]:.4f}\n"
            f.write(line)
    print(f"-> Roboter-Format gespeichert unter: {file_path}")


def log_spline_points(file_path, spline_time, spline_points):
    """
    Schreibt alle interpolierten Kartesischen Spline-Werte in ein Logfile,
    damit man sieht, wie viele es sind und wie die Werte aussehen.
    """
    total_points = len(spline_time)
    with open(file_path, mode='w', encoding='utf-8') as f:
        f.write("==================================================\n")
        f.write(f" SPLINE PATH LOG - ANZAHL GENERIERTER PUNKTE: {total_points}\n")
        f.write("==================================================\n")
        f.write(f"Index | Zeit (s) | X         | Y         | Z         \n")
        f.write("--------------------------------------------------\n")
        
        for idx, (t, p) in enumerate(zip(spline_time, spline_points)):
            f.write(f"{idx:04d}  | {t:8.2f} | {p[0]:9.4f} | {p[1]:9.4f} | {p[2]:9.4f}\n")
            
    print(f"-> Spline-Werte protokolliert ({total_points} Punkte) in: {file_path}")


# =================================================================
# 2. DEINE INVERSE KINEMATIK (6 GELENKE DUMMY)
# =================================================================

def inverse_kinematics(p):
    """
    Deine Inverse Kinematik für einen 6-Achs-Roboter.
    ERSETZE DAS DURCH DEINE ECHTE MATHEMATISCHE IK-BERECHNUNG!
    """
    q1 = p[0] * 0.5
    q2 = p[1] * 0.3
    q3 = p[2] * 0.2
    q4 = 0.0
    q5 = 0.0
    q6 = 0.0
    return np.array([q1, q2, q3, q4, q5, q6])


if __name__ == '__main__':
    pass

def compute_spline_commands(cartesian_commands, kinematic, factor: int = 10, stride: int = 1):
    """
    Plant eine 3D-Spline-Bahn auf kartesischen Stützstellen (Aufgabe Punkt 2)
    und transformiert per IK in JointCommands für die Spline-Queue.

    Flow: CartesianCommands → CubicSpline X/Y/Z/Roll/Pitch/Yaw
          → stride-gefilterte interpolierte Punkte → IK → JointCommands
    """
    from robot_control.cartesian_command import CartesianCommand
    from robot_control.kinematic_command_transformer import transform_cartesian_commands

    times = np.array([cmd.execution_time for cmd in cartesian_commands])
    poses = np.array([cmd.pose for cmd in cartesian_commands])

    t_new = np.linspace(times[0], times[-1], len(cartesian_commands) * factor)
    interpolated = np.column_stack([
        CubicSpline(times, poses[:, i])(t_new) for i in range(poses.shape[1])
    ])

    # Alle Punkte berechnen, nur jeden stride-ten fahren
    spline_cartesian = [
        CartesianCommand(execution_time=float(t), pose=list(row))
        for t, row in zip(t_new[::stride], interpolated[::stride])
    ]

    return transform_cartesian_commands(
        cartesian_commands=spline_cartesian,
        kinematic=kinematic,
        log_path="spline_kinematic_transform.log",
    )
