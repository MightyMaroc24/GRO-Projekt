#include <stdio.h>
#include <math.h>
#include <string.h>

#define PI 3.14159265358979323846

typedef struct {
    double m[4][4];
} Mat4;

typedef struct {
    double d1;
    double l2;
    double l3;
    double flansch;
    int leftyRighty;
} Scara;

static Scara s;


void mat_identity(Mat4 *T)
{
    memset(T->m, 0, sizeof(T->m));
    for (int i = 0; i < 4; i++)
        T->m[i][i] = 1.0;
}

void mat_mul(Mat4 *C, const Mat4 *A, const Mat4 *B)
{
    Mat4 R;

    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
        {
            R.m[i][j] = 0.0;
            for (int k = 0; k < 4; k++)
                R.m[i][j] += A->m[i][k] * B->m[k][j];
        }

    *C = R;
}


Mat4 dh(double theta, double d, double a, double alpha)
{
    Mat4 T;
    mat_identity(&T);

    double ct = cos(theta);
    double st = sin(theta);
    double ca = cos(alpha);
    double sa = sin(alpha);

    T.m[0][0] = ct;
    T.m[0][1] = -st * ca;
    T.m[0][2] = st * sa;
    T.m[0][3] = a * ct;

    T.m[1][0] = st;
    T.m[1][1] = ct * ca;
    T.m[1][2] = -ct * sa;
    T.m[1][3] = a * st;

    T.m[2][0] = 0;
    T.m[2][1] = sa;
    T.m[2][2] = ca;
    T.m[2][3] = d;

    T.m[3][0] = 0;
    T.m[3][1] = 0;
    T.m[3][2] = 0;
    T.m[3][3] = 1;

    return T;
}


void robot_init()
{
    s.d1 = 1.0; //starthöhe
    s.l2 = 0.7;
    s.l3 = 0.7;
    s.flansch = 0.303;
    s.leftyRighty = 1;
}

void forward_kinematic(const double *q,
                       double *x,
                       double *y,
                       double *z,
                       double *rpy)
{
    Mat4 T;
    mat_identity(&T);

    Mat4 A;

    // FRAME 0

    x[0] = 0.0;
    y[0] = 0.0;
    z[0] = 0.0;

    // Z

    A = dh(0.0, q[0], 0.0, 0.0);
    mat_mul(&T, &T, &A);

    x[1] = T.m[0][3];
    y[1] = T.m[1][3];
    z[1] = T.m[2][3];

    // JOINT 1 

    A = dh(q[1], 0.0, s.l2, 0.0);
    mat_mul(&T, &T, &A);

    x[2] = T.m[0][3];
    y[2] = T.m[1][3];
    z[2] = T.m[2][3];

    // JOINT 2 

    A = dh(q[2], 0.0, s.l3, 0.0);
    mat_mul(&T, &T, &A);

    x[3] = T.m[0][3];
    y[3] = T.m[1][3];
    z[3] = T.m[2][3];

    // WRIST ORIENTATION
    double cr = cos(q[3]);
    double sr = sin(q[3]);

    double cp = cos(q[4]);
    double sp = sin(q[4]);

    double cy = cos(q[5]);
    double sy = sin(q[5]);

    Mat4 R;
    mat_identity(&R);

    // ZYX

    R.m[0][0] = cy * cp;
    R.m[0][1] = cy * sp * sr - sy * cr;
    R.m[0][2] = cy * sp * cr + sy * sr;

    R.m[1][0] = sy * cp;
    R.m[1][1] = sy * sp * sr + cy * cr;
    R.m[1][2] = sy * sp * cr - cy * sr;

    R.m[2][0] = -sp;
    R.m[2][1] = cp * sr;
    R.m[2][2] = cp * cr;

    // Rotation auf Gesamtmatrix anwenden

    Mat4 Ttmp = T;

    for(int i=0;i<3;i++)
    {
        for(int j=0;j<3;j++)
        {
            T.m[i][j] = 0.0;

            for(int k=0;k<3;k++)
            {
                T.m[i][j] +=
                    Ttmp.m[i][k] * R.m[k][j];
            }
        }
    }

    A = dh(0.0, s.flansch, 0.0, 0.0);   //Flansch versatz

    mat_mul(&T, &T, &A);

    x[4] = T.m[0][3];
    y[4] = T.m[1][3];
    z[4] = T.m[2][3];

    rpy[0] = atan2(T.m[2][1], T.m[2][2]);
    rpy[1] = atan2(-T.m[2][0], sqrt( T.m[2][1]*T.m[2][1] + T.m[2][2]*T.m[2][2]));
    rpy[2] = atan2(T.m[1][0], T.m[0][0]);
}

void inverse_kinematic(const double *pos, double *th)
{
    // Eingangsposition + Orientierung des TCP:
    double roll  = pos[3];
    double pitch = pos[4];
    double yaw   = pos[5];

    // Vorberechnung der trigonometrischen Funktionen 
    double cr = cos(roll);
    double sr = sin(roll);

    double cp = cos(pitch);
    double sp = sin(pitch);

    double cy = cos(yaw);
    double sy = sin(yaw);
  
    
    // TCP lokale Z-Achse (Orientierung des Werkzeugs im Raum) R_17, z
    double zx = cy * sp * cr + sy * sr;
    double zy = sy * sp * cr - cy * sr;
    double zz = cp * cr;

    // Berechnung des Wrist Centers (Gelenkzentrum vor dem Tool)
    double x = pos[0] - s.flansch * zx;
    double y = pos[1] - s.flansch * zy;
    double z = pos[2] - s.flansch * zz;

    double r2 = x*x + y*y;

    // ersatz c2 = cos(theta2)
    double c2 = (r2 - s.l2*s.l2 - s.l3*s.l3) / (2.0 * s.l2 * s.l3);

    // verhindert Floating-Point-Drift
    if(c2 > 1.0) c2 = 1.0;
    if(c2 < -1.0) c2 = -1.0;
    
    double tmp = 1.0 - c2*c2;

    // Schutz gegen numerische Rundungsfehler (keine negativen Wurzeln)
    if(tmp < 0.0) tmp = 0.0;

    double s2 = sqrt(tmp);

    if(s.leftyRighty == 2) {
        s2 = -s2;
        printf("IK: LEFTY solution\n");
    }
    else {
        printf("IK: RIGHTY solution\n");
    }

    double k1 = s.l2 + s.l3 * c2;
    double k2 = s.l3 * s2;
    
    th[0] = z;  // z-versatz
    th[1] = atan2(y, x) - atan2(k2, k1);    // Schulterwinkel
    th[2] = atan2(s2, c2);  // Ellbogenwinkel

    th[3] = pos[3]; // Orientierung des Endeffektors aus Input
    th[4] = pos[4];
    th[5] = pos[5] - (th[1] + th[2]);   // Korrektur der letzten Gelenkachse durch Zerlegung der Gesamtrotation kompensiert bereits erzeugte Rotation aus th[1] + th[2]
}

int main(void)
{
    robot_init();

    double thetas[6] = {
        0.4,
        0.1,
        0.12,
        0.02,
        0.025,
        0.012
    };

    printf("Input:\n");
    printf("%f %f %f %f %f %f\n\n",
           thetas[0], thetas[1], thetas[2],
           thetas[3], thetas[4], thetas[5]);


    double x[5], y[5], z[5];
    double rpy[3];

    //start pos
    x[0] = s.d1;

    forward_kinematic(thetas, x, y, z, rpy);

    printf("Nch FK:\n");

    printf("x y z = %f %f %f\n",
           x[4], y[4], z[4]);

    printf("rpy   = %f %f %f\n\n",
           rpy[0], rpy[1], rpy[2]);


    double pose[6] = {
        x[4], y[4], z[4],
        rpy[0], rpy[1], rpy[2]
    };

    double thetas_inv[6];

    inverse_kinematic(pose, thetas_inv);

    printf("Nach IK:\n");

    printf("%f %f %f %f %f %f\n\n",
           thetas_inv[0], thetas_inv[1], thetas_inv[2],
           thetas_inv[3], thetas_inv[4], thetas_inv[5]);


    double x2[5], y2[5], z2[5];
    double rpy2[3];

    forward_kinematic(thetas_inv, x2, y2, z2, rpy2);

    printf("Nach FK:\n");

    printf("x y z = %f %f %f\n",
           x2[4], y2[4], z2[4]);

    printf("rpy   = %f %f %f\n",
           rpy2[0], rpy2[1], rpy2[2]);

    return 0;
}