import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from scipy.interpolate import CubicSpline

# ============================================
# 1. EIGENE SPLINE-IMPLEMENTIERUNG (ohne scipy)
# ============================================

def natural_cubic_spline_coeffs(x, y):
    """Berechnet Koeffizienten für natürlichen kubischen Spline"""
    n = len(x) - 1
    h = np.diff(x)
    
    A = np.zeros((n+1, n+1))
    b = np.zeros(n+1)
    
    A[0, 0] = 1
    A[n, n] = 1
    
    for i in range(1, n):
        A[i, i-1] = h[i-1]
        A[i, i] = 2 * (h[i-1] + h[i])
        A[i, i+1] = h[i]
        b[i] = 3 * ((y[i+1] - y[i]) / h[i] - (y[i] - y[i-1]) / h[i-1])
    
    m = np.linalg.solve(A, b)
    
    coeffs = []
    for i in range(n):
        a = y[i]
        b_i = (y[i+1] - y[i]) / h[i] - h[i] * (2*m[i] + m[i+1]) / 6
        c = m[i] / 2
        d = (m[i+1] - m[i]) / (6 * h[i])
        coeffs.append([a, b_i, c, d])
    
    return coeffs, x

def evaluate_spline(coeffs, x_nodes, t):
    """Wertet Spline an Stelle t aus"""
    n = len(x_nodes) - 1
    
    if t <= x_nodes[0]:
        return coeffs[0][0]
    if t >= x_nodes[-1]:
        a, b, c, d = coeffs[-1]
        dx = t - x_nodes[-2]
        return a + b*dx + c*dx**2 + d*dx**3
    
    for i in range(n):
        if x_nodes[i] <= t <= x_nodes[i+1]:
            a, b, c, d = coeffs[i]
            dx = t - x_nodes[i]
            return a + b*dx + c*dx**2 + d*dx**3
    
    return 0.0

def generate_spline_own(points, times, samples=200):
    """Eigene Spline-Implementierung"""
    coeffs_x, x_nodes = natural_cubic_spline_coeffs(times, points[:, 0])
    coeffs_y, y_nodes = natural_cubic_spline_coeffs(times, points[:, 1])
    coeffs_z, z_nodes = natural_cubic_spline_coeffs(times, points[:, 2])
    
    t_new = np.linspace(times[0], times[-1], samples)
    
    x_new = np.array([evaluate_spline(coeffs_x, x_nodes, t) for t in t_new])
    y_new = np.array([evaluate_spline(coeffs_y, y_nodes, t) for t in t_new])
    z_new = np.array([evaluate_spline(coeffs_z, z_nodes, t) for t in t_new])
    
    return np.column_stack((x_new, y_new, z_new)), t_new

# ============================================
# 2. SCIPY SPLINE-IMPLEMENTIERUNG
# ============================================

def generate_spline_scipy(points, times, samples=200):
    """Scipy CubicSpline Implementierung"""
    spline_x = CubicSpline(times, points[:, 0])
    spline_y = CubicSpline(times, points[:, 1])
    spline_z = CubicSpline(times, points[:, 2])
    
    t_new = np.linspace(times[0], times[-1], samples)
    
    x_new = spline_x(t_new)
    y_new = spline_y(t_new)
    z_new = spline_z(t_new)
    
    return np.column_stack((x_new, y_new, z_new)), t_new

# ============================================
# 3. CSV EINLESEN
# ============================================

def load_points_from_csv(filename):
    """Lädt Punkte aus CSV"""
    data = np.loadtxt(filename, delimiter=',', skiprows=1)
    points = data[:, :3]
    times = data[:, 3]
    return points, times

# ============================================
# 4. PLOT (BEIDE IMPLEMENTIERUNGEN)
# ============================================

def plot_comparison(points, spline_own, spline_scipy):
    """Vergleicht beide Spline-Implementierungen"""
    fig = plt.figure(figsize=(12, 8))
    ax = fig.add_subplot(111, projection='3d')
    
    # Stützstellen
    ax.scatter(
        points[:, 0],
        points[:, 1],
        points[:, 2],
        color='black',
        s=80,
        label='Stützstellen'
    )
    
    # Eigene Implementierung (blau)
    ax.plot(
        spline_own[:, 0],
        spline_own[:, 1],
        spline_own[:, 2],
        color='blue',
        linewidth=2.5,
        label='Eigene Implementierung'
    )
    
    # Scipy Implementierung (rot)
    ax.plot(
        spline_scipy[:, 0],
        spline_scipy[:, 1],
        spline_scipy[:, 2],
        color='red',
        linewidth=2,
        linestyle='--',
        label='Scipy CubicSpline'
    )
    
    # Beschriftung
    ax.set_xlabel('X', fontsize=12)
    ax.set_ylabel('Y', fontsize=12)
    ax.set_zlabel('Z', fontsize=12)
    ax.set_title('Vergleich: Eigene vs. Scipy Spline-Implementierung', fontsize=14)
    ax.legend(fontsize=12)
    
    # Gleiche Skalierung
    ax.set_box_aspect([1, 1, 1])
    
    plt.tight_layout()
    plt.show()

# ============================================
# 5. HAUPTTEIL
# ============================================

if __name__ == "__main__":
    # CSV einlesen
    points, times = load_points_from_csv("data/trajectory.csv")
    
    # Beide Splines berechnen
    spline_own, _ = generate_spline_own(points, times, samples=300)
    spline_scipy, _ = generate_spline_scipy(points, times, samples=300)
    
    # Vergleich plotten
    plot_comparison(points, spline_own, spline_scipy)
    
    # Unterschied berechnen
    diff = np.max(np.abs(spline_own - spline_scipy))
    print(f"Maximale Abweichung zwischen den Implementierungen: {diff:.6f}")