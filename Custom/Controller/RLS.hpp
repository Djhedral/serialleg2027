#include "FreeRTOS.h"
#include "Matrix.hpp"
#include "task.h"

#pragma once

/* ----------------------------------------------------------------------------
 * 【当前工程未使用 · 历史遗留】
 * RLS = 递推最小二乘（Recursive Least Squares），一种"边跑边估参数"的算法：
 * 比如在线估计腿的实际负载质量，或者估计某个传感器的零点漂移。
 * 依赖上面的 Matrix.hpp（C++ 模板矩阵库），也是 JiaoLong 战队开源代码的一部分。
 *
 * 现状：本仓库没有任何文件 #include 它，Keil 工程里也没有对应 .cpp，
 * 所以它不参与固件编译，属于"留着的可能性"而不是"能用的功能"。
 *
 * 如果哪天真要启用，注意两个坑：
 *   1) 这是 C++ 头文件，必须在 .cpp 里用（当前工程全部按 C 编译）；
 *   2) 文件末尾的 rls_update / rls_update_c 是**非 inline 的函数定义**，
 *      被两个 .cpp 同时 include 会报重复定义，得先改成 inline 或挪进 .cpp。
 * ------------------------------------------------------------------------- */

namespace Core
{
namespace Control
{
namespace Math
{

template <uint32_t dim>
class RLS
{
   public:
    /**
     * @brief Delete the default constructor
     */
    RLS() = delete;

    /**
     * @brief The constructor
     * @param delta_ The intialized non-singular value of the transfer matrix
     * @param lambda_ The forgotten index
     */
    constexpr RLS(float delta_, float lambda_)
        : dimension(dim), lambda(lambda_), delta(delta_), lastUpdate(0), updateCnt(0), defaultParamsVector(Matrixf<dim, 1>::zeros())
    {
        this->reset();
        this->validate();
    }

    constexpr RLS(float delta_, float lambda_, Matrixf<dim, 1> initParam) : RLS(delta_, lambda_) { defaultParamsVector = initParam; }

    /**
     * @brief Reset the RLS module
     * @retval None
     */
    void reset()
    {
        transMatrix  = Matrixf<dim, dim>::eye() * delta;
        gainVector   = Matrixf<dim, 1>::zeros();
        paramsVector = Matrixf<dim, 1>::zeros();
    }

    /**
     * @brief Proccess a cycle of RLS update
     * @param sampleVector The new samples input expressed in n x 1 dimensionasl vector form
     * @param actualOutput The actual feedback real output
     * @retval paramsVector
     */
    const Matrixf<dim, 1> &update(Matrixf<dim, 1> &sampleVector, float actualOutput)
    {
        gainVector =
            (transMatrix * sampleVector) / (1.0f + (sampleVector.trans() * transMatrix * sampleVector)[0][0] / lambda) / lambda;  // Get gain vector
        paramsVector += gainVector * (actualOutput - (sampleVector.trans() * paramsVector)[0][0]);                                // Get params vector
        transMatrix = (transMatrix - gainVector * sampleVector.trans() * transMatrix) / lambda;  // Get transferred matrix

        updateCnt++;
        lastUpdate = xTaskGetTickCount();
        return paramsVector;
    }

    /**
     * @brief Set the default regression parameters
     * @param updatedParams
     * @retval None
     */
    void setParamVector(const Matrixf<dim, 1> &updatedParams)
    {
        paramsVector        = updatedParams;
        defaultParamsVector = updatedParams;
    }
    /**
     * @brief The getter function of the params vector
     * @param None
     * @retval paramsVector
     */
    constexpr const Matrixf<dim, 1> &getParamsVector() const { return paramsVector; }

    /**
     * @brief The getter function of the output vector
     * @param None
     * @retval The estimated / filterd output of the RLS module
     */
    const float &getOutput() const { return output; }

   private:
    /**
     * @brief Lambda and delta validate check
     * @param None
     * @retval None
     */
    void validate() const
    {
        configASSERT(lambda >= 0.0f || lambda <= 1.0f);
        configASSERT(delta > 0);
    }

    uint32_t dimension;  // Dimension of the RLS space
    float lambda;        // The forget index
    float delta;         // Intialized value of the transferred matrix

    TickType_t lastUpdate;  // Last update tick
    uint32_t updateCnt;     // Total update Count

    /*RLS relvant matrix*/
    Matrixf<dim, dim> transMatrix;  // Transfer matrix instance
    Matrixf<dim, 1> gainVector;     // Gain vector for params update
    Matrixf<dim, 1> paramsVector;   // Params vector
    Matrixf<dim, 1> defaultParamsVector;
    float output;  // Estimated / filtered output
};

}  // namespace Math
}  // namespace Control
}  // namespace Core
using Core::Control::Math::RLS;

void rls_update(float actual_power,float sample[4],float params[4])
{
    RLS<4> rls(1e-2, 0.95);
    Matrixf<4, 1> sampleVector;
    Matrixf<4, 1> paramsVector;
    for(int i=0;i<4;i++)
    {
        paramsVector[i][0]=params[i];
    }
    for (int i = 0; i < 4; ++i) {
        sampleVector[i][0] = sample[i];
    }
    rls.update(sampleVector,actual_power);
    paramsVector=rls.getParamsVector();
    for(int i=0;i<4;i++)
    {
        params[i]=paramsVector[i][0];
    }
}

extern "C" void rls_update_c(float actual_power,float sample[4],float params[4])
{
    rls_update(actual_power, sample, params);
}