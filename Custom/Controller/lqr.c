/*
 ******************************************************************************
 * @file    lqr.c
 * @brief   LQR（线性二次型最优控制）的"算一次"实现：u = K × (x_d − x)。
 *
 * 大白话：LQR 就是一张"换算表" K。它把 10 个状态各自偏了多少，
 * 按事先算好的比例合起来，得到 4 个输出（两个轮子多大力矩、两条腿多大前馈力）。
 * 表 K 不是手调的，是离线用 MATLAB 按整车模型算出来的，存在 Param.c 里；
 * 而且这张表随"当前腿长"变化，所以每个控制周期都要用 Generate_K 重新插值一次。
 *
 * 这个文件里没有"解方程"也没有"迭代"，只有矩阵乘减和多项式求值，跑起来很便宜。
 * 调用者：task_control_core.c（每 1 ms 一次：先 Generate_K，再 lqr_setX/setXd，最后 lqr_update）。
 ******************************************************************************
 */
#include "lqr.h"
typedef struct 
{
    struct
    {
        float pitch, yaw, roll;
        float pitch_w, yaw_w, roll_w;
    } imu;

    struct 
    {
        float wheel_speed;
        float joint_angle[4];   // joint angles
			  float phi4_w[2],phi1_w[2];
    } motor;

    float odometry;     // odometry
    
		uint32_t DWT_count;
		float dt;
} estimate_data_t;

/* !!! 注意：这里把 estimate_data_t 又"抄"了一遍 !!!
   真正的定义在 Custom/Tasks/Inc/task_general.h，本文件只是为了让下面那句 extern
   能编译通过而重复声明了一次同样的结构体。C 语言不检查两次定义是否一致，
   所以两个结构体字段的顺序/类型必须严格对齐；一旦哪天在 task_general.h 里
   增删了字段而这里没跟着改，estimateData 的读取就会悄悄错位（编译不报错，上车才乱）。
   如果要改，优先考虑删掉这里的副本、直接 include task_general.h。 */
extern estimate_data_t estimateData;
/**
* \brief Initializes a lqr structure
* \param[in] lqr The lqr to initialize
* \param[in] num_states The number of state variables
* \param[in] num_outputs The number of output variables
* \param[in] K The K matrix (size: num_outputs*num_states)
* \param[in] x The state vector (size: num_states*1)
* \param[in] u The output vector (size: num_outputs*1)
*/
void lqr_initialize(lqr_t *const lqr, uint8_t const num_states, uint8_t const num_outputs,
										matrix_data_t *K, matrix_data_t *x, matrix_data_t *u, matrix_data_t *x_d, matrix_data_t *e)
{
	/* 这里做两件事：
	   1) 把 lqr 结构体里那些"数组"包成矩阵对象（只是记下行列数+指针，不复制数据）
	   2) 把传进来的初始值拷进去（K 是完整的增益表，x/x_d/e/u 通常先给 0）
	   注意：结构体里的数组才是真存储，矩阵对象只是"视图"，所以拷贝目标是 lqr->K 而不是 K_mat */
	lqr->num_states = num_states;
	lqr->num_outputs = num_outputs;
	
	matrix_init(&lqr->K_mat, num_outputs, num_states, lqr->K);
	for(uint8_t i = 0; i < num_states*num_outputs; i++)	
		lqr->K[i] = K[i];
	
	matrix_init(&lqr->x_mat, num_states, 1, lqr->x);
	matrix_init(&lqr->x_d_mat, num_states, 1, lqr->x_d);
	matrix_init(&lqr->e_mat, num_states, 1, lqr->e);
	for(uint8_t j = 0; j < num_states;  j++)
	{	
		lqr->x[j] = x[j];
		lqr->x_d[j] = x_d[j];
		lqr->e[j] = e[j];
	}
	
	matrix_init(&lqr->u_mat, num_outputs, 1, lqr->u);
	for(uint8_t k = 0; k < num_outputs; k++)						
		lqr->u[k] = u[k];
}

/**
* \brief Compute lqr output
* \param[in] lqr The lqr to be updated
*/
void lqr_update(lqr_t* lqr)
{    
		/* 两行就是 LQR 的全部：e = 期望 − 实际；u = K × e */
		matrix_sub(&lqr->x_d_mat, &lqr->x_mat, &lqr->e_mat);
		matrix_mult(&lqr->K_mat, &lqr->e_mat, &lqr->u_mat);
}

//Compute K*error
void lqr_Ke(lqr_t* lqr)
{    
		/* 只算 u = K×e，偏差 e 用上一次算好的（想省掉减法时用，正常流程请用 lqr_update） */
		//matrix_sub(&lqr->x_d_mat, &lqr->x_mat, &lqr->e_mat);
		matrix_mult(&lqr->K_mat, &lqr->e_mat, &lqr->u_mat);
}
//Compute error
void lqr_CalError(lqr_t* lqr)
{
		/* 只算偏差 e，不乘 K。配合 lqr_Ke 可以把"求偏差"和"乘增益"拆到两个地方做 */
		matrix_sub(&lqr->x_d_mat, &lqr->x_mat, &lqr->e_mat);
}
/**
* \brief Set K matrix of lqr
* \param[in] buffer Data buffer of matrix K (float*)
*/
void lqr_setK(lqr_t *const lqr, matrix_data_t *buffer)
{
	 uint_fast16_t len = lqr->K_mat.numCols * lqr->K_mat.numRows;
	 memcpy(lqr->K_mat.pData, buffer, len * sizeof(matrix_data_t)); 
}

/**
 * \brief Set x matrix of lqr 
 */
inline void lqr_setX(lqr_t* const lqr, matrix_data_t *buffer)
{
	memcpy(lqr->x,buffer,sizeof(float) * lqr->num_states);
}

/**
 * \brief Set xd matrix of lqr 
 */
inline void lqr_setXd(lqr_t* const lqr, matrix_data_t *buffer)
{
	memcpy(lqr->x_d,buffer,sizeof(float) * lqr->num_states);
}

/* 多项式求值：pData[0] 是最高次项系数，pData[degree] 是常数项。
   也就是 res = a0·x^n + a1·x^(n-1) + … + an。
   Param.c 里的系数就是按这个"从高次到低次"的顺序生成的，别按常规习惯倒过来读。 */
float Poly_Cal(float *pData, float x,int degree){
	float res = 0;
	for(int i=0; i< degree + 1; i++){
		res += pData[i] * powf(x, degree - i);
	}
	return res;
}

/* 按当前腿长，把 K 表"插值"出来。
   Param.c 里的 K 不是一份，而是"每个元素各有一条关于腿长的 6 次多项式"曲线：
   腿长 0.17 m 和 0.31 m 时最优增益完全不同，所以拿当前腿长一代入，就得到这一拍的 K。
   结果按行优先写回 lqr->K：K[i*状态数 + j]，i 是输出（轮/髋），j 是状态。 */
void Generate_K(lqr_t* const lqr, matrix_data_t buffer[LQR_NUM_OUTPUT][LQR_NUM_STATE_I][POLY_DEGREE + 1], float length_d){
	float K_temp[LQR_NUM_OUTPUT * LQR_NUM_STATE_I] = {0};
	for(int i=0; i < LQR_NUM_OUTPUT; i++){
		for(int j=0; j < LQR_NUM_STATE_I; j++){
		K_temp[i * LQR_NUM_STATE_I + j] = Poly_Cal(buffer[i][j], length_d, POLY_DEGREE);
		}
	}
	lqr_setK(lqr, K_temp);
}
/* 同理按腿长插值 A 矩阵（整车模型里 A 也是随腿长变的）。
   注意：当前工程里 A_data 没有任何地方读取，属于调试/预留用途，改了不影响上车行为。 */
void Generate_A_(float* A, matrix_data_t buffer[1][LQR_NUM_STATE_I][POLY_DEGREE + 1], float length_d){
	for(int i=0; i < LQR_NUM_STATE; i++){
		A[i] = Poly_Cal(buffer[0][i], length_d, POLY_DEGREE);
	}
}

/* 同理插值 B 矩阵（输入矩阵）。同样地，B_data 当前没有读者，只做调试观察 */
void Generate_B_(float* B, matrix_data_t buffer[1][LQR_NUM_OUTPUT][POLY_DEGREE + 1], float length_d){
	for(int i=0; i < LQR_NUM_OUTPUT; i++){
		B[i] = Poly_Cal(buffer[0][i], length_d, POLY_DEGREE);
	}
}
