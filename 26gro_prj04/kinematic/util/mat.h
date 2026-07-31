#ifndef MAT_MULT_H
#define MAT_MULT_H

typedef double Mat4[4][4];
typedef double Mat3[3][3];

void mat_mult_3_3(Mat3 A, Mat3 B, Mat3 C);
void mat_mult_4_4(Mat4 A, Mat4 B, Mat4 C);
//void mat_mult_3_3_4 (Mat3 orT71_ein, Mat4 mat_in, Mat3 res_orT71);
void mat4x4_frame_inv(Mat4 result_mat, Mat4 mat_in);
void invert_transformation_4_4(Mat4 A, Mat4 B);
void einh_frame_4_4(Mat4 A);
void mat_transpose_3_3(Mat3 A, Mat3 B);

#endif