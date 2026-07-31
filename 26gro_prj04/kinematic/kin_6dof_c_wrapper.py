from kinematic.IKinematic import IKinematic
from utils.c_integration import *
import numpy as np

class SixDOF_C_Wrapper(IKinematic):
    def __init__(self, lib_path='kinematic/scara/kin_6dof_scara.so'):
        clib = get_c_lib(lib_path)
        robot_init = get_robot_init(clib)
        robot_init()
        self._fk = get_forward_kinematic_6dof(clib)
        self._ik = get_inverse_kinematic_6dof(clib)

    def forward_kinematic(self, joints:list):
        joint_c_arr = (ctypes.c_double * len(joints))(*joints)
        X = [0.0, 0.0, 0.0, 0.0, 0.0]
        Y = [0.0, 0.0, 0.0, 0.0, 0.0]
        Z = [0.0, 0.0, 0.0, 0.0, 0.0]
        RPY = [0.0, 0.0, 0.0]
        c_arr_X = (ctypes.c_double * len(X))(*X)
        c_arr_Y = (ctypes.c_double * len(Y))(*Y)
        c_arr_Z = (ctypes.c_double * len(Z))(*Z)
        c_arr_RPY = (ctypes.c_double * len(RPY))(*RPY)
        self._fk(joint_c_arr, c_arr_X, c_arr_Y, c_arr_Z, c_arr_RPY)
        X = np.reshape(c_arr_X,(1,5))
        Y = np.reshape(c_arr_Y,(1,5))
        Z = np.reshape(c_arr_Z,(1,5))
        RPY = list(c_arr_RPY)
        #print(f"X: {X[0,-1]}, Y: {Y[0,-1]}, Z: {Z[0,-1]}")
        #print(f"rpy: {RPY}")
        return X,Y,Z, RPY, True

    def inverse_kinematic(self, coords): #, thetas):
        arr_coords = (ctypes.c_double * len(coords))(*coords)
        joints = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        c_arr_joints = (ctypes.c_double * len(joints))(*joints)
        self._ik(arr_coords, c_arr_joints)
        joints = list(c_arr_joints)
        #print(f"cur thetas: {thetas}")
        #print(f"Updated joints after ik: {joints}")
        return joints
    
    def get_number_of_joints(self):
        return 6