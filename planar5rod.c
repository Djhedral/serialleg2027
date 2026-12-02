#include "planar5rod.h"

#define fourrodlen pfr->four_rod.length
#define fourrodth pfr->four_rod.angle
#define springlen pfr->spring.length
#define cos(x) arm_cos_f32(x)
#define sin(x) arm_sin_f32(x)
#define PI 3.14159265358979323846f

void pfr_init(struct planar_five_rod_t* pfr, float r1, float r2, float r3, float r4, float r5, float bias_angle, float s1, float s2, float s3, float force, float alphas) {
	pfr->four_rod.length[0] = r1;
	pfr->four_rod.length[1] = r2;
	pfr->four_rod.length[2] = r3;
	pfr->four_rod.length[3] = r4;

	pfr->ex_length = r5;
	pfr->bias_angle = bias_angle;

	pfr->spring.length[0] = s1;
	pfr->spring.length[1] = s2;
	pfr->spring.length[2] = s3;

	pfr->spring.force = force;
	pfr->spring.alphas = alphas;

	Matrix_Init(&pfr->Jacobian, 2, 2, *pfr->Jacobian_buf);
}

void pfr_angle_update(struct planar_five_rod_t* pfr, float th1, float th2) {
	pfr->four_rod.angle[0] = th1;
	pfr->four_rod.angle[1] = th2;
}

void pfr_forward_kinematic(struct planar_five_rod_t* pfr) {
	/* 两个电机角之差，就是四杆机构的输入角；angle_limit 把它折到 0~2π 之间，
	   否则 cos/sin 在角度接缝处会跳变 */
	float gamma[3];
	gamma[0] = angle_limit(fourrodth[0] - fourrodth[1], 0, 2 * PI);

	float l0 = sqrtf(pow(fourrodlen[0], 2) + pow(fourrodlen[3], 2) - 2 * fourrodlen[0] * fourrodlen[3] * cos(gamma[0]));
	float cos_alpha = (fourrodlen[3] - fourrodlen[0] * cos(gamma[0])) / l0;
	float sin_alpha = fourrodlen[0] * sin(gamma[0]) / l0;
	float cos_beta = (pow(fourrodlen[1], 2) + pow(l0, 2) - pow(fourrodlen[2], 2)) / (2 * fourrodlen[1] * l0);
	float sin_beta = sqrtf(1 - pow(cos_beta, 2));

	float alpha = atan2f(sin_alpha, cos_alpha);
	float beta = atan2f(sin_beta, cos_beta);

	float xc1 = fourrodlen[0] * cos(gamma[0]) + fourrodlen[1] * cos(beta - alpha);
	float yc1 = fourrodlen[0] * sin(gamma[0]) + fourrodlen[1] * sin(beta - alpha);

	gamma[1] = beta - alpha;
	gamma[2] = atan2f(yc1, xc1 - fourrodlen[3]);

	float A = (fourrodlen[0] * sin(gamma[0] - gamma[1]) / (fourrodlen[2] * sin(gamma[2] - gamma[1])));
	float P[2][2], G[2][2];

	float xc2 = fourrodlen[3] * cos(fourrodth[0]) - pfr->ex_length * cos(gamma[2] - pfr->bias_angle - fourrodth[0]);
	float yc2 = fourrodlen[3] * sin(fourrodth[0]) + pfr->ex_length * sin(gamma[2] - pfr->bias_angle - fourrodth[0]);
	float L0 = sqrtf(pow(xc2, 2) + pow(yc2, 2));

	P[0][0] = -fourrodlen[3] * sin(fourrodth[0]) + pfr->ex_length * sin(gamma[2] - pfr->bias_angle - fourrodth[0]) * (A - 1);
	P[0][1] = -pfr->ex_length * sin(gamma[2] - pfr->bias_angle - fourrodth[0]) * A;
	P[1][0] = fourrodlen[3] * cos(fourrodth[0]) + pfr->ex_length * cos(gamma[2] - pfr->bias_angle - fourrodth[0]) * (A - 1);
	P[1][1] = -pfr->ex_length * cos(gamma[2] - pfr->bias_angle - fourrodth[0]) * A;

	G[0][0] = xc2 / L0;
	G[0][1] = yc2 / L0;
	G[1][0] = -yc2 / pow(L0, 2);
	G[1][1] = xc2 / pow(L0, 2);

	float ls = sqrtf(pow(springlen[2], 2) + pow(springlen[1], 2) - 2 * springlen[2] * springlen[1] * cos(gamma[2] - pfr->bias_angle - pfr->spring.alphas));
	float rate = (fourrodlen[3] * pfr->ex_length * sin(gamma[2] - pfr->bias_angle) * ls) /
		(springlen[2] * springlen[1] * sin(gamma[2] - pfr->bias_angle - pfr->spring.alphas) * L0);

	pfr->springforce = pfr->spring.force / rate;
	pfr->target_force[LEG_FORCE] -= pfr->springforce;

	float Jt_buf[2][2];
	matrix_t P_matrix, G_matrix, Jt;
	Matrix_Init(&P_matrix, 2, 2, *P);
	Matrix_Init(&G_matrix, 2, 2, *G);
	Matrix_Init(&Jt, 2, 2, *Jt_buf);

	Matrix_multiply(&G_matrix, &P_matrix, &pfr->Jacobian); // J = G * P 顺序：输入*输入=结果
	Jt_buf[0][0] = pfr->Jacobian.data[0][0];
	Jt_buf[0][1] = pfr->Jacobian.data[1][0];
	Jt_buf[1][0] = pfr->Jacobian.data[0][1];
	Jt_buf[1][1] = pfr->Jacobian.data[1][1];


	matrix_t target_force_matrix, motor_torque_matrix;
	Matrix_Init(&target_force_matrix, 2, 1, pfr->target_force);
	Matrix_Init(&motor_torque_matrix, 2, 1, pfr->motor_torque);

	matrix_mult(&Jt, &target_force_matrix, &motor_torque_matrix);
}
