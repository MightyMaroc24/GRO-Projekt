from kinematic.IKinematic import IKinematic
from utils.c_integration import *
import numpy as np

class ThreeDOF_C_Wrapper(IKinematic):
    def __init__(self, lib_path='kinematic/scara/kin_3dof_scara.so'):
        clib = get_c_lib(lib_path)
        robot_init = get_robot_init(clib)
        robot_init()
        self._fk = get_forward_kinematic_3dof(clib)
        self._ik = get_inverse_kinematic_3dof(clib)

    def forward_kinematic(self, joints:list):
        joint_c_arr = (ctypes.c_double * len(joints))(*joints)
        X = [0.0, 0.0, 0.0, 0.0]
        Y = [0.0, 0.0, 0.0, 0.0]
        Z = [0.0, 0.0, 0.0, 0.0]
        arr_X = (ctypes.c_double * 4)(*X)
        arr_Y = (ctypes.c_double * 4)(*Y)
        arr_Z = (ctypes.c_double * 4)(*Z)
        self._fk(joint_c_arr, arr_X, arr_Y, arr_Z)
        X = np.reshape(arr_X,(1,4))
        Y = np.reshape(arr_Y,(1,4))
        Z = np.reshape(arr_Z,(1,4))
        #print(f"X: {X[0,-1]}, Y: {Y[0,-1]}, Z: {Z[0,-1]}")
        return X,Y,Z, [0.0, 0.0, 0.0], True

    def inverse_kinematic(self, coords:list):
        arr_coords = (ctypes.c_double * len(coords))(*coords)
        theta_arr = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        thetas_c_arr = (ctypes.c_double * len(theta_arr))(*theta_arr)
        self._ik(arr_coords, thetas_c_arr)
        arr = thetas_c_arr
        joint_arr = (ctypes.c_double * len(arr))(*arr)
        #print(f"coords: {coords}")
        #print(f"Updated joints after ik: {list(joint_arr)}")
        return list(joint_arr)
    
    def get_number_of_joints(self):
        return 3
        