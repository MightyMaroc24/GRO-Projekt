#ifndef STRUCT_H
#define STRUCT_H

#define PI 3.14159265358979323846
#define PI_HALF PI/2.0

typedef enum {
	superposition=1, lefty, righty, above, below, flip, noflip
} robotConfigs;

typedef struct {
    double alpha;
    double a;
    double d;
    double theta;
} DHParam;

typedef struct {
    double rumpf_hoehe;
	double ober_arm_laenge;
	double unter_arm_laenge;
	//double flansch_laenge;
	double offset_23;

    DHParam dh[3];

    // superposition = 1, lefty=2, righty=3, above=4, below=5, flip=6, noflip=7
    robotConfigs aboveBelow;
    robotConfigs leftyRighty;
    robotConfigs flipNoflip;
} Knick;

typedef struct {
    double d1;
    double l2;
    double l3;
    DHParam dh[6];
    // superposition = 1, lefty=2, righty=3, above=4, below=5, flip=6, noflip=7
    robotConfigs leftyRighty;
    robotConfigs aboveBelow;
    robotConfigs flipNoflip;
} Scara;

typedef struct {
    DHParam dh[4]; // joints 4,5,6
} Wrist;

#endif