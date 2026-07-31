from enum import IntEnum

class CartesianControlIdx(IntEnum):
    x = 0,
    y = 1,
    z = 2,
    roll = 3,
    pitch = 4,
    yaw = 5

class JointControlIdx(IntEnum):
    joint1 = 0,
    joint2 = 1,
    joint3 = 2,
    joint4 = 3,
    joint5 = 4,
    joint6 = 5