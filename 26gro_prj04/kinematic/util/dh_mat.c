#include "dh_mat.h"

void get_DH_Matrix(DHParam dh, double theta, Mat4 T)
{
    double theta_modified = theta + dh.theta;
    double ct = cos(theta_modified);
    double st = sin(theta_modified);
    double ca = cos(dh.alpha);
    double sa = sin(dh.alpha);

    T[0][0] = ct;
    T[0][1] = -st * ca;
    T[0][2] =  st * sa;
    T[0][3] =  dh.a * ct;

    T[1][0] = st;
    T[1][1] =  ct * ca;
    T[1][2] = -ct * sa;
    T[1][3] =  dh.a * st;

    T[2][0] = 0.0;
    T[2][1] = sa;
    T[2][2] = ca;
    T[2][3] = dh.d;

    T[3][0] = 0.0;
    T[3][1] = 0.0;
    T[3][2] = 0.0;
    T[3][3] = 1.0;
}