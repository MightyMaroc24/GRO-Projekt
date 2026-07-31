from config.dh_config import *
import numpy as np
import time
import matplotlib.pyplot as plt
import math

def plot_tool_at_the_end_of_robot_arm(fig, ax,X,Y,Z, orientation):
    # letzter Punkt (TCP)
    x_tcp = X[0, -1]
    y_tcp = Y[0, -1]
    z_tcp = Z[0, -1]
    # orientation
    roll, pitch, yaw = orientation
    # Normale berechnen
    nx = np.cos(yaw) * np.sin(pitch) * np.cos(roll) + np.sin(yaw) * np.sin(roll)
    ny = np.sin(yaw) * np.sin(pitch) * np.cos(roll) - np.cos(yaw) * np.sin(roll)
    nz = np.cos(pitch) * np.cos(roll)
    scale = 0.4
    # Linie plotten
    ax.plot([x_tcp, x_tcp + scale*nx],
            [y_tcp, y_tcp + scale*ny],
            [z_tcp, z_tcp + scale*nz],
            color='r', linewidth=1)
    ax.plot([x_tcp, x_tcp - scale*nx],
            [y_tcp, y_tcp - scale*ny],
            [z_tcp, z_tcp - scale*nz],
            color='r', linewidth=1)
    #plt.draw()
    ax.set_xlabel('x axis')
    ax.set_ylabel('y axis')
    ax.set_zlabel('z axis')
    ax.set_xlim3d([0, 2])
    ax.set_ylim3d([0, 2])
    ax.set_zlim3d([0, 2])
    ax.set_autoscale_on(False)
    fig.canvas.draw()
    fig.canvas.flush_events()
    #plt.pause(3)
    #ax.cla()
    #ax.plot_wireframe(Z,Y,X,color='r')

def plot_coord_system_at_the_end_of_robot_arm(fig, ax, X, Y, Z, orientation):
    # TCP position
    x_tcp = X[0, -1]
    y_tcp = Y[0, -1]
    z_tcp = Z[0, -1]
    roll, pitch, yaw = orientation

    Rx = np.array([
        [1, 0, 0],
        [0, math.cos(roll), -math.sin(roll)],
        [0, math.sin(roll),  math.cos(roll)]
    ])

    Ry = np.array([
        [ math.cos(pitch), 0, math.sin(pitch)],
        [0, 1, 0],
        [-math.sin(pitch), 0, math.cos(pitch)]
    ])

    Rz = np.array([
        [math.cos(yaw), -math.sin(yaw), 0],
        [math.sin(yaw),  math.cos(yaw), 0],
        [0, 0, 1]
    ])

    # Combined rotation (ZYX convention = yaw → pitch → roll)
    R = Rz @ Ry @ Rx

    scale = 0.5

    # X-axis (red)
    ax.quiver(x_tcp, y_tcp, z_tcp,
              R[0,0], R[1,0], R[2,0],
              length=scale, color='r')

    ax.text(x_tcp + scale * R[0,0],
            y_tcp + scale * R[1,0],
            z_tcp + scale * R[2,0],
            'X', color='r')


    # Y-axis (green)
    ax.quiver(x_tcp, y_tcp, z_tcp,
              R[0,1], R[1,1], R[2,1],
              length=scale, color='g')

    ax.text(x_tcp + scale * R[0,1],
            y_tcp + scale * R[1,1],
            z_tcp + scale * R[2,1],
            'Y', color='g')


    # Z-axis (blue)
    ax.quiver(x_tcp, y_tcp, z_tcp,
              R[0,2], R[1,2], R[2,2],
              length=scale, color='b')

    ax.text(x_tcp + scale * R[0,2],
            y_tcp + scale * R[1,2],
            z_tcp + scale * R[2,2],
            'Z', color='b')

    # Axes settings (unchanged)
    ax.set_xlabel('x axis')
    ax.set_ylabel('y axis')
    ax.set_zlabel('z axis')
    ax.set_xlim3d([0, 2])
    ax.set_ylim3d([0, 2])
    ax.set_zlim3d([0, 2])
    ax.set_autoscale_on(False)
    fig.canvas.draw()
    fig.canvas.flush_events()

def plot_coord_system_at_start(fig, ax):
    scale = 0.5

    # X-axis (red)
    ax.quiver(0, 0, 0,
              1, 0, 0,
              length=scale, color='r')

    ax.text(0 + scale * 1,
            0 + scale * 0,
            0 + scale * 0,
            'X', color='r')

    # Y-axis (green)
    ax.quiver(0, 0, 0,
              0, 1, 0,
              length=scale, color='g')

    ax.text(0 + scale * 0,
            0 + scale * 1,
            0 + scale * 0,
            'Y', color='g')

    # Z-axis (blue)
    ax.quiver(0, 0, 0,
              0, 0, 1,
              length=scale, color='b')

    ax.text(0 + scale * 0,
            0 + scale * 0,
            0 + scale * 1,
            'Z', color='b')

    # Axes settings (unchanged)
    ax.set_xlabel('x axis')
    ax.set_ylabel('y axis')
    ax.set_zlabel('z axis')
    ax.set_xlim3d([0, 2])
    ax.set_ylim3d([0, 2])
    ax.set_zlim3d([0, 2])
    ax.set_autoscale_on(False)
    fig.canvas.draw()
    fig.canvas.flush_events()


def update_plot(X, Y, Z, fig, ax, orientation=None, soll_points=None, ist_points=None):
    ax.cla()
    ax.plot(X.flatten(), Y.flatten(), Z.flatten(), linewidth=1)

    # Trajectory markers — drawn before the coord-system helpers so they
    # appear underneath the axis arrows but survive the cla() wipe.
    if soll_points:
        xs, ys, zs = zip(*soll_points)
        ax.scatter(xs, ys, zs, color='green', s=8, marker='.',
                   depthshade=False, zorder=5, label='Soll-TCP')
    if ist_points:
        xs, ys, zs = zip(*ist_points)
        ax.scatter(xs, ys, zs, color='red', s=8, marker='.',
                   depthshade=False, zorder=5, label='Ist-TCP')

    if orientation is not None:
        plot_coord_system_at_the_end_of_robot_arm(fig, ax, X, Y, Z, orientation)
    plot_coord_system_at_start(fig, ax)

    fig.canvas.draw_idle()
    fig.canvas.flush_events()

def plot_data_coords(px, py, pz, roll, pitch, yaw, fig, ax, kinematic):
    q1,q2,q3,q4,q5,q6 = kinematic.inverse_kinematic(px,py,pz,roll,pitch,yaw)
    X, Y, Z, orientation, valid = kinematic.forward_kinematic([q1,q2,q3,q4,q5,q6])
    if valid:
        update_plot(X,Y,Z,fig,ax,orientation)
        endpoint = [X[0][-1], Y[0][-1], Z[0][-1]]
        return endpoint

def plot_data_angles(q1, q2, q3, q4, q5, q6, fig, ax, kinematic):
    start = time.time()
    X, Y, Z, orientation, valid = kinematic.forward_kinematic([q1,q2,q3,q4,q5,q6])

    if valid:
        update_plot(X,Y,Z,fig,ax)
        endpoint = [X[0][-1], Y[0][-1], Z[0][-1]]
        end = time.time()
        return endpoint

def plot_endpoints(endpoints, fig, ax):
    xs = np.array([float(p[0]) for p in endpoints]).flatten()
    ys = np.array([float(p[1]) for p in endpoints]).flatten()
    zs = np.array([float(p[2]) for p in endpoints]).flatten()

    nPoints = len(endpoints)
    colors = np.linspace(0.2, 1.0, nPoints)
    rgba_colors = np.zeros((nPoints, 4))
    rgba_colors[:, 0] = 1.0       # Rot
    rgba_colors[:, 3] = colors    # Alpha (Transparenz)

    ax.scatter(xs, ys, zs, color=rgba_colors, s=1, depthshade=False)
    #ax.plot(xs, ys, zs, color=rgba_colors, linestyle='--', linewidth=2)
    for i in range(nPoints-1):
        ax.plot(xs[i:i+2], ys[i:i+2], zs[i:i+2],
                color=(1, 0, 0, 0.2 + 0.8 * i/(nPoints-1)), linestyle='--')
    fig.canvas.draw()
    fig.canvas.flush_events()

def plot_csv_coords(df, fig, ax, interval, kinematic):
    X = df['X'].to_numpy()
    Y = df['Y'].to_numpy()
    Z = df['Z'].to_numpy()
    Roll = df['Roll'].to_numpy()
    Pitch = df['Pitch'].to_numpy()
    Yaw = df['Yaw'].to_numpy()
    saved_endpoints = []
    for i in range(len(df)):
        print(f"coord: {float(X[i]),float(Y[i]),float(Z[i]),float(Roll[i]),float(Pitch[i]),float(Yaw[i])}")
        endpoint = plot_data_coords(X[i],Y[i],Z[i],Roll[i],Pitch[i],Yaw[i],fig,ax,kinematic)
        saved_endpoints.append(endpoint)
        plot_endpoints(saved_endpoints, fig, ax)
        time.sleep(interval)

def plot_csv_angles(df, fig, ax, interval, kinematic):
    Joint1 = df['Joint1'].to_numpy()
    Joint2 = df['Joint2'].to_numpy()
    Joint3 = df['Joint3'].to_numpy()
    Joint4 = df['Joint4'].to_numpy()
    Joint5 = df['Joint5'].to_numpy()
    Joint6 = df['Joint6'].to_numpy()
    saved_endpoints = []
    for i in range(len(df)):
        print(f"joints: {float(Joint1[i]),float(Joint2[i]),float(Joint3[i]),float(Joint4[i]),float(Joint5[i]),float(Joint6[i])}")
        endpoint = plot_data_angles(Joint1[i],Joint2[i],Joint3[i],Joint4[i],Joint5[i],Joint6[i],fig,ax,kinematic)
        saved_endpoints.append(endpoint)
        plot_endpoints(saved_endpoints, fig, ax)
        time.sleep(interval)


def create_plot():
    fig = plt.figure()
    ax = fig.add_subplot(111,projection = '3d')
    ax.set_xlabel('x axis')
    ax.set_ylabel('y axis')
    ax.set_zlabel('z axis')
    ax.set_xlim3d([0, 3])
    ax.set_ylim3d([0, 3])
    ax.set_zlim3d([0, 3])
    ax.set_autoscale_on(False)
    return fig,ax

def plot_cylinder(ax, p1, p2, radius=0.1, n_theta=30, n_length=20):
    p1 = np.asarray(p1)
    p2 = np.asarray(p2)

    # Richtungsvektor
    v = p2 - p1
    length = np.linalg.norm(v)
    v = v / length

    # Zwei orthogonale Vektoren zur Achse finden
    not_v = np.array([1, 0, 0])
    if np.allclose(v, not_v):
        not_v = np.array([0, 1, 0])

    n1 = np.cross(v, not_v)
    n1 /= np.linalg.norm(n1)

    n2 = np.cross(v, n1)

    # Parametrisierung
    theta = np.linspace(0, 2*np.pi, n_theta)
    z = np.linspace(0, length, n_length)

    theta, z = np.meshgrid(theta, z)

    X = (
        p1[0]
        + v[0] * z
        + radius * np.cos(theta) * n1[0]
        + radius * np.sin(theta) * n2[0]
    )

    Y = (
        p1[1]
        + v[1] * z
        + radius * np.cos(theta) * n1[1]
        + radius * np.sin(theta) * n2[1]
    )

    Z = (
        p1[2]
        + v[2] * z
        + radius * np.cos(theta) * n1[2]
        + radius * np.sin(theta) * n2[2]
    )

    ax.plot_surface(X, Y, Z, color="steelblue")

    # Beispiel
    #fig = plt.figure()
    #ax = fig.add_subplot(111, projection="3d")
    #
    #p1 = [1, 2, 1]
    #p2 = [4, 5, 6]
    #
    #plot_cylinder(ax, p1, p2, radius=0.2)
    #
    #ax.set_box_aspect([1,1,1])
    #plt.show()