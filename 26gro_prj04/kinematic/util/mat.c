#include "mat.h"

void mat_mult_4_4(Mat4 A, Mat4 B, Mat4 C) {
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            C[i][j] = 0.0;
            for (int k = 0; k < 4; k++) {
                C[i][j] += A[i][k] * B[k][j];
            }
        }
    }
}

void mat_mult_3_3(Mat3 A, Mat3 B, Mat3 C) {
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            C[i][j] = 0.0;
            for (int k = 0; k < 3; k++) {
                C[i][j] += A[i][k] * B[k][j];
            }
        }
    }
}

void mat4x4_frame_inv(Mat4 result_mat, Mat4 mat_in) {
	int i, j;

	for (i=0; i<3; i++)
		for (j=0; j<3; j++)
			result_mat[i][j] = mat_in[j][i];
	
	for (j=0; j<3; j++)
		result_mat[3][j] = 0.0;
	for (i=0; i<3; i++)
		result_mat[i][3] = -(mat_in[0][i] * mat_in[0][3] + mat_in[1][i] * mat_in[1][3] + mat_in[2][i] * mat_in[2][3]);
	result_mat[3][3] = 1.0;
}

void einh_frame_4_4(Mat4 A) {
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            if (i == j) {
                A[i][j] = 1.0;
            } else {
                A[i][j] = 0.0;
            }
        }
    }
}

void mat_transpose_3_3(Mat3 A, Mat3 B) {
    Mat3 tmp;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            tmp[i][j] = A[j][i];
        }
    }
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            B[i][j] = tmp[i][j];
        }
    }
}

void invert_transformation_4_4(Mat4 A, Mat4 B) {
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            B[i][j] = A[j][i];
        }
    }

    for (int i = 0; i < 3; i++) {
        B[i][3] = -(
            B[i][0] * A[0][3] +
            B[i][1] * A[1][3] +
            B[i][2] * A[2][3]
        );
    }

    B[3][0] = 0.0;
    B[3][1] = 0.0;
    B[3][2] = 0.0;
    B[3][3] = 1.0;
}



