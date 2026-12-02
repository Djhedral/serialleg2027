/*
 ******************************************************************************
 * @file    lqr.h
 * @brief   LQR 控制器结构体与接口（实现在 lqr.c）。
 *
 * 字段含义（尺寸由 config.h 的宏决定：4 个输出、10 个状态）：
 *   K / K_mat     增益表与它的矩阵外壳；K 按"行优先"存放：K[输出*10 + 状态]
 *   x / x_mat     当前实际状态（10 个）
 *   x_d / x_d_mat 期望状态（10 个），由任务层每周期写进来
 *   e / e_mat     偏差 = x_d − x（中间量）
 *   u / u_mat     输出（4 个）：前两个是左右轮力矩，后两个是左右髋前馈力矩
 * 小提醒：matrix_t 只是"指针 + 行列数"，真正存数据的是上面那些 float 数组，
 * 所以 memcpy 的目标永远是数组（如 lqr->K），不是矩阵对象。
 ******************************************************************************
 */
#ifndef _LQR_H_
#define _LQR_H_

#include <string.h>
#include "arm_matrix.h"
#include "config.h"
/**
* \brief LQR definition
*/
typedef struct {

	/**
	 * \brief Num of elements in state vector 
	 */
	uint16_t num_states;

	/**
	 * \brief Num of elements in output vector 
	 */
	uint16_t num_outputs;

	/**
    * \brief K matrix
    */
	matrix_data_t K[LQR_NUM_OUTPUT * LQR_NUM_STATE_I];
	matrix_t K_mat;
	/**
	* \brief State vector of the model
	*/
	matrix_data_t x[LQR_NUM_STATE_I];
	matrix_t x_mat;
	/**
	* \brief Expected state
	*/
	matrix_data_t x_d[LQR_NUM_STATE_I];
	matrix_t x_d_mat;
	/**
	* \brief Error of the state
	*/
	matrix_data_t e[LQR_NUM_STATE_I];
	matrix_t e_mat;
	/**
	* \brief Output vector of the model
	*/
	matrix_data_t u[LQR_NUM_OUTPUT];
	matrix_t u_mat;
} lqr_t;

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
										matrix_data_t *K, matrix_data_t *x, matrix_data_t *u, matrix_data_t *x_d, matrix_data_t *e);

/**
* \brief Compute lqr output
* \param[in] lqr The lqr to be updated
*/
void lqr_update(lqr_t *lqr);

/**
* \brief Set K matrix of lqr
* \param[in] buffer Data buffer of matrix K (float*)
*/
void lqr_setK(lqr_t *const lqr, matrix_data_t *buffer);

/**
 * \brief Set x matrix of lqr 
 */
void lqr_setX(lqr_t* const lqr, matrix_data_t *buffer);

/**
 * \brief Set xd matrix of lqr 
 */
void lqr_setXd(lqr_t* const lqr, matrix_data_t *buffer);

/**
* \brief Get an lqr output element
* \param[in] index Index of the output to be retrieved
* \return Output value
*/
#define lqr_get_output(plqr, index) ((plqr)->u[index])

void Generate_K(lqr_t* const lqr, matrix_data_t buffer[LQR_NUM_OUTPUT][LQR_NUM_STATE_I][POLY_DEGREE + 1], float length_d);

void Generate_B_(float* B, matrix_data_t buffer[1][LQR_NUM_OUTPUT][POLY_DEGREE + 1], float length_d);
void Generate_A_(float* A, matrix_data_t buffer[1][LQR_NUM_STATE_I][POLY_DEGREE + 1], float length_d);
#endif
// -------------------------------------------- End of File -------------------------------------------- //
