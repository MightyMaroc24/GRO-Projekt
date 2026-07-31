#ifndef KIN_WRIST_H
#define KIN_WRIST_H
#include "global.h"
#include "mat.h"

void inverse_wrist(double *thetas, Mat3 orT31, robotConfigs flipNoflip);
void forward_wrist (const double* thetas, double flansch, Mat4 mat);
void get_wrist(double *pose, double *wrist, double d);
void rpy_to_matrix(double roll, double pitch, double yaw, Mat3 R_1_7);
void create_tcp_matrix(double *pose, Mat4 T_1_TCP);

#endif