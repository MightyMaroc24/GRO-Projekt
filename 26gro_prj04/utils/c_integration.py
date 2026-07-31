
import ctypes
import os

def get_c_lib(shared_lib_path):
    path = os.path.join(os.getcwd(), shared_lib_path)
    clib = ctypes.cdll.LoadLibrary(path)
    return clib

def get_robot_init(clib):
    argtypes = []
    clib.robot_init.argtypes = argtypes
    return clib.robot_init

def get_forward_kinematic_3dof(clib):
    c_double_p = ctypes.POINTER(ctypes.c_double)
    argtypes = [c_double_p, c_double_p, c_double_p, c_double_p]
    clib.forward_kinematic.argtypes = argtypes
    return clib.forward_kinematic

def get_inverse_kinematic_3dof(clib):
    c_double_p = ctypes.POINTER(ctypes.c_double)
    argtypes = [c_double_p, c_double_p]
    clib.inverse_kinematic.argtypes = argtypes
    return clib.inverse_kinematic

def get_forward_kinematic_6dof(clib):
    c_double_p = ctypes.POINTER(ctypes.c_double)
    argtypes = [c_double_p, c_double_p, c_double_p, c_double_p, c_double_p]
    clib.forward_kinematic.argtypes = argtypes
    return clib.forward_kinematic


def get_inverse_kinematic_6dof(clib):
    #mat4 = (ctypes.c_double * 4) * 4
    c_double_p = ctypes.POINTER(ctypes.c_double)
    argtypes = [c_double_p, c_double_p]
    clib.inverse_kinematic.argtypes = argtypes
    return clib.inverse_kinematic