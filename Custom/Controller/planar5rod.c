/*
 ******************************************************************************
 * @file    planar5rod.c
 * @brief   五连杆腿（VMC）的正解、雅可比矩阵，以及"腿力/髋力矩 → 电机力矩"换算。
 *
 * 先把名词统一，下面所有注释都用这套说法：
 *   髋电机    腿根部的两个电机，前一个记作 phi1，后一个记作 phi4
 *   腿长 L0   两个髋电机连线的中点到"脚"（轮轴）的距离
 *   摆角 phi0  这条腿相对竖直方向偏了多少
 *   腿力 F     控制器希望腿"往上顶"多大的力，单位 N
 *   髋力矩 T   控制器希望把腿往前/后掰的力矩，单位 N·m
 *
 * 这个文件只回答两个问题：
 *   1) 已知两个髋电机现在的角度，脚在哪？（pfr_forward_kinematic，顺便算出雅可比 J）
 *   2) 想让腿使 F 的力、同时给 T 的掰劲，两个电机各要出多大力矩？（pfr_update，用 J 换算）
 *
 * 特别注意：这里**没有**"给定腿长，反算电机角"的逆解。腿长是靠力控把腿顶出来的，
 * 不是靠角度解算摆出来的——这是理解这条腿控链路最关键的一点。
 *
 * 谁在用：task_control_core.c 每个 1 ms 控制周期先调 pfr_forward_kinematic 更新几何，
 * 算完腿力后再调 pfr_update 得到两台髋电机的目标力矩。
 ******************************************************************************
 */
#include "planar5rod.h"
#include "robot_profile.h"
/* 老工程遗留的两个全局量，当前控制链里没有读写（保留是为了不打断其他文件里的 extern 声明） */
float params[2];
smooth_filter_t Filter_Planar5Rod_w[2];

/**
 * \brief 用当前机型参数把五连杆初始化一遍（上电时调一次）
 * \param[in,out] pfr 五连杆结构体
 * \note 杆长、弹簧几何、弹簧力拟合参数全部从 robot_profile 取，本文件不写死具体机型，
 *       换机器人只要改机型表，不用改这里。
 */
void pfr_initialize(planar_five_rod_t * pfr)
{
  const robot_profile_t *profile = RobotProfile_Get();
  /* 弹簧的一端挂在机架上，相对电机轴心偏了 48 mm；算弹簧安装角时要先把这个偏置减掉 */
  const float spring_mount_offset = 48.f * 1e-3f;
  memcpy(pfr->four_rod.l, profile->four_rod, sizeof(float) * 5);
  memcpy(pfr->spring_length, profile->spring_length, sizeof(float) * 3);
  /* alpha_ 是弹簧"完全自由"时的安装夹角：用余弦定理，由弹簧两段长度和 48 mm 偏置反算出来。
     后面算弹簧长度时会减去它，相当于把弹簧的安装姿态对齐到零位。 */
  pfr->alpha_ = acosf((profile->spring_length[1] * profile->spring_length[1] + profile->five_rod_l[1] * profile->five_rod_l[1] - spring_mount_offset * spring_mount_offset) /
                      (2.f * profile->spring_length[1] * profile->five_rod_l[1]));
  /* 3/4 号机型没有实测弹簧曲线，先用常数 300 N 当弹簧力；
     7 号机型会在 pfr_forward_kinematic 里用拟合多项式覆盖这个值 */
  pfr->spring_force = 300;
  memcpy(pfr->l, profile->five_rod_l, sizeof(float) * 3);
  /* 把数组包装成 CMSIS-DSP 的矩阵对象（只记录行列数和缓冲区指针，不做数据拷贝） */
  matrix_init(&pfr->P, 2, 2, (float32_t*)pfr->Pbuffer);
  matrix_init(&pfr->T, 2, 2, (float32_t*)pfr->Tbuffer);
  matrix_init(&pfr->J, 2, 2, (float32_t*)pfr->jacobian);
  matrix_init(&pfr->J_inv, 2, 2, (float32_t*)pfr->J_invbuffer);
  matrix_init(&pfr->J_, 2, 2, (float32_t*)pfr->jacobian_);
}

/**
 * \brief 把"腿想使的力 + 想掰的力矩"换算成两台髋电机各自要出的力矩
 * \param[in]  pfr 五连杆结构体（用里面已经算好的 J）
 * \param[in]  leg_force  希望腿顶出去/收回来的力，单位 N（往里压为负）
 * \param[in]  hip_torque 希望把腿绕髋关节掰的力矩，单位 N·m
 * \param[out] hip_motor_torque_1 前髋电机目标力矩
 * \param[out] hip_motor_torque_2 后髋电机目标力矩
 * \note 就是一行矩阵乘法：[T1, T2] = [F, T] × J。
 *       雅可比 J 描述"腿伸长一点 / 摆一点"分别对应两个电机转多少，
 *       所以反过来，"想让腿受多大力"也要按同样的比例分给两个电机。
 *       调用前必须已经跑过 pfr_forward_kinematic，否则 J 是上一次的旧值。
 */
void pfr_update(planar_five_rod_t * pfr, float leg_force, float hip_torque, \
                                         float* hip_motor_torque_1, float* hip_motor_torque_2)
{

    /* 结果放这里：[T1, T2]，1 行 2 列 */
    // Build joint-space torque matrix [T1, T2]
    float joint_space_buffer[2] = {0};
    matrix_t joint_space;
    matrix_init(&joint_space, 1, 2, (float32_t*)joint_space_buffer);

    /* 输入放这里：[F, T_hip]，1 行 2 列 */
    // Build virtual-force matrix [F, T_hip]
    float work_space_buffer[2];
    work_space_buffer[0] = leg_force;
    work_space_buffer[1] = hip_torque;

    matrix_t work_space;
    matrix_init(&work_space, 1, 2, (float32_t*)work_space_buffer);

    /* 一行乘法搞定：力矩 = 虚拟力向量 × 雅可比 */
    //[T1, T2] = [F, FT] * J
    matrix_mult(&work_space, &pfr->J, &joint_space);
    (*hip_motor_torque_1) = joint_space.pData[0];
    (*hip_motor_torque_2) = joint_space.pData[1];
}
/**
 * \brief 五连杆正解：输入两个髋电机角度，算出脚的位置、腿长 L0、摆角 phi0 和雅可比 J
 * \param[in,out] pfr 结构体里 th[1]/th[2] 是电机角（rad），th_[1]/th_[2] 是电机角速度；
 *                    函数把 xc/yc/L0/phi0/L0_v/phi0_w/J/J_inv/气弹簧相关量都写回同一个结构体
 * \note 没有入参，所有输入都从结构体里读，所以调用前必须先填好 th/th_。
 *       整个函数是一个 1 ms 周期里的"几何更新
 * *
 * "，每拍都跑。
 *
 * 计算顺序（照着看就行）：
 *   ① 先解一条四杆机构，算出中间连杆的姿态；
 *   ② 再用五连杆的两根杆算出脚的坐标 xc/yc；
 *   ③ 把坐标换成"腿长 + 摆角"这两个人更好理解的量；
 *   ④ 求速度关系（雅可比矩阵 J），保存下来给力矩换算用；
 *   ⑤ 顺带算气弹簧现在多长、产生多少力、给电机带来多少附加力矩。
 */
void pfr_forward_kinematic(planar_five_rod_t * pfr)
{
    /* 两个电机角之差，就是四杆机构的输入角；angle_limit 把它折到 0~2π 之间，
       否则 cos/sin 在角度接缝处会跳变 */
    pfr->four_rod.th[1] = angle_limit(-(pfr->th[2] - pfr->th[1]), 0, 2 * PI);
    pfr->four_rod.th_[1] = pfr->th_[2] - pfr->th_[1];
    float A;// 后面反复用到的中间量：四杆机构"输入杆转速 → 输出杆转速"的比例系数，public
    //namespace: four_rod
    {
      //l = sqrt(l1^2 + l4^2 - 2*l1*l4*cos(th1))
      pfr->four_rod.l[0] = sqrtf(pfr->four_rod.l[1] * pfr->four_rod.l[1] + pfr->four_rod.l[4] * pfr->four_rod.l[4] - 2 * pfr->four_rod.l[1] * pfr->four_rod.l[4] * arm_cos_f32(pfr->four_rod.th[1]));
      //cos(alpha) = (l4 - l1 * cos(th1)) / l0
      float cos_alpha = (pfr->four_rod.l[4] - pfr->four_rod.l[1] * arm_cos_f32(pfr->four_rod.th[1])) / pfr->four_rod.l[0];
      //sin(alpha) = l1 * sin(th1) / l0
      float sin_alpha = pfr->four_rod.l[1] * arm_sin_f32(pfr->four_rod.th[1]) / pfr->four_rod.l[0];
      //cos(beta) = (l2^2 + l0^2 - l3^2) / (2 * l2 * l0)
      float cos_beta = (pfr->four_rod.l[2] * pfr->four_rod.l[2] + pfr->four_rod.l[0] * pfr->four_rod.l[0] - pfr->four_rod.l[3] * pfr->four_rod.l[3]) / (2 * pfr->four_rod.l[2] * pfr->four_rod.l[0]);
      //sin(beta) = sqrt(1 - cos(beta)^2)
      float sin_beta = sqrtf(1 - cos_beta * cos_beta);
      //x_c = l1 * cos(th1) + l2 * (cos(alpha) * cos(beta) + sin(alpha) * sin(beta)) , th2 = beta - alpha
      pfr->four_rod.x_c = pfr->four_rod.l[1] * arm_cos_f32(pfr->four_rod.th[1]) + pfr->four_rod.l[2] * (cos_alpha * cos_beta + sin_alpha * sin_beta);
      //y_c = l1 * sin(th1) + l2 * (sin(beta) * cos(alpha) - cos(beta) * sin(alpha))
      pfr->four_rod.y_c = pfr->four_rod.l[1] * arm_sin_f32(pfr->four_rod.th[1]) + pfr->four_rod.l[2] * (sin_beta * cos_alpha - cos_beta * sin_alpha);
      //th2 = atan2(sin(beta) * cos(alpha) - cos(beta) * sin(alpha), cos(alpha) * cos(beta) - sin(alpha) * sin(beta))
      pfr->four_rod.th[2] = atan2f(sin_beta * cos_alpha - cos_beta * sin_alpha, cos_alpha * cos_beta + sin_alpha * sin_beta);
      //th3 = atan2(y_c, x_c - l4)
      pfr->four_rod.th[3] = atan2f(pfr->four_rod.y_c, pfr->four_rod.x_c - pfr->four_rod.l[4]);
      //th3_ = l1 * sin(th1 - th2) * th1_ / (l3 * sin(th3 - th2))
      /* A 就是四杆机构的"传动比"：电机的转得快慢，这个连杆按同样比例跟着转。
         后面的速度、雅可比全靠它把电机转速换成脚的移动速度 */
      A = (pfr->four_rod.l[1] * arm_sin_f32(pfr->four_rod.th[1] - pfr->four_rod.th[2])) / (pfr->four_rod.l[3] * arm_sin_f32(pfr->four_rod.th[3] - pfr->four_rod.th[2]));
      pfr->four_rod.th_[3] = A * pfr->four_rod.th_[1];
    }
    //end namespace: four_rod
    /* 装配时这根杆相对电机轴偏了 18°，所以四杆算出来的角度要减掉 18°才等于五连杆里的角度。
       这个偏置是机械做出来的，不同机型如果装配方式变了，这里也要跟着改 */
    pfr->th[3] = pfr->four_rod.th[3] - (18.f) * PI / 180.f;
    pfr->th_[3] =pfr->four_rod.th_[3];
    //namespace : five_rod
    /* 这里换了一套坐标：原点落在两个髋电机的连线上，x 朝前、y 朝上，
       用两根连杆的长度和夹角把"脚"的坐标 (xc, yc) 算出来 */
    //xc = l1 * cos(th1) - l2 * cos(th3 - th1)
    pfr->xc = pfr->l[1] * arm_cos_f32(pfr->th[1]) - pfr->l[2] * arm_cos_f32(pfr->th[3] - pfr->th[1]);
    //yc = l1 * sin(th1) + l2 * sin(th3 - th1)
    pfr->yc = pfr->l[1] * arm_sin_f32(pfr->th[1]) + pfr->l[2] * arm_sin_f32(pfr->th[3] - pfr->th[1]);
    //xc_ = -l1 * sin(th1) * th1_ + l2 * sin(th3 - th1) * (th3_ - th1_)
    //yc_ = l1 * cos(th1) * th1_ + l2 * cos(th3 - th1) * (th3_ - th1_)
    // Calculate L0 and phi0
    /* 腿长 L0 = 中点到脚的距离；摆角 phi0 = 这条腿相对竖直方向偏了多少。
       注意下面 atan2 的两个参数写的是 (x, y)，不是数学课本里的 (y, x)，
       所以它算出来的角度是"从竖直方向量起"，跟控制里用的摆角定义一致——别顺手改成常规写法。 */
    arm_sqrt_f32((pfr->xc-pfr->l[0]/2.f)*(pfr->xc-pfr->l[0]/2.f) + pfr->yc*pfr->yc, &pfr->L0);
    //phi0 % 90
    pfr->phi0 = atan2f(pfr->xc-pfr->l[0]/2.f, pfr->yc);

//      pfr->phi0 = atan2f(pfr->yc, pfr->xc-pfr->l5/2.f);

//    arm_atan2_f32(pfr->yc, pfr->xc-pfr->l5/2.f, &pfr->phi0);


/** Calculate velocity Jacobian **/
    /* 雅可比 J 说白了就是"换算表"：电机转一点点，脚会跟着动多少。
       这里分两步算：
         P：电机转速 → 脚在 x/y 方向的移动速度
         T：脚的移动速度 → 腿长的变化速度 + 摆角的变化速度
       最后 J = T × P，直接把电机转速对到"腿伸长多快、腿摆多快"上。
       pfr_update 里的力矩换算是同一条链条反过来用。 */
    // Map [phi1_, phi4_] to [xc_, yc_]
    //
    // P11 = l1 * sin(phi2) * sin(phi3-phi1) / sin(phi3-phi2) - l1 * sin(phi1)
    // P12 = l4 * sin(phi2) * sin(phi4-phi3) / sin(phi3-phi2)
    // P21 = -l1 * cos(phi2) * sin(phi3-phi1) / sin(phi3-phi2) + l1 * cos(phi1)
    // P22 = -l4 * cos(phi2) * sin(phi4-phi3) / sin(phi3-phi2)
    pfr->Pbuffer[0] = - pfr->l[1] * arm_sin_f32(pfr->th[1]) + pfr->l[2] * arm_sin_f32(pfr->th[3] - pfr->th[1]) * (A-1);
    pfr->Pbuffer[1] = - pfr->l[2] * arm_sin_f32(pfr->th[3] - pfr->th[1]) * A;
    pfr->Pbuffer[2] = pfr->l[1] * arm_cos_f32(pfr->th[1]) + pfr->l[2] * arm_cos_f32(pfr->th[3] - pfr->th[1]) * (A-1);
    pfr->Pbuffer[3] = - pfr->l[2] * arm_cos_f32(pfr->th[3] - pfr->th[1]) * A;

    // Put phi1 and phi4 angular velocities into the workspace
    float work_space_0_buffer[2], work_space_1_buffer[2] = {0}, work_space_2_buffer[2] = {0};
    work_space_0_buffer[0] = pfr->th_[1];
    work_space_0_buffer[1] = pfr->th_[2];

    matrix_t work_space_0 = {2, 1 , (float32_t*)work_space_0_buffer};
    matrix_t work_space_1 = {2, 1 , (float32_t*)work_space_1_buffer};
    // Calculate [xc_, yc_]' = P * [phi1_, phi4_]'
    matrix_mult(&pfr->P, &work_space_0, &work_space_1);
    pfr->xc_v = work_space_1.pData[0];
    pfr->yc_v = work_space_1.pData[1];

    // Map [xc_, yc_]' to [L0_, phi0_]'
    //
    // T11 = (xc - l5/2) / L0
    // T12 =  yc / L0
    // T21 = -yc / [(xc - l5/2)^2 + yc^2]  = -yc / L0^2
    // T22 = (xc - l5/2) / [(xc - l5/2)^2 + yc^2]  = (xc - l5/2) / L0^2
    pfr->Tbuffer[0] = (pfr->xc - pfr->l[0]/2.f) / pfr->L0;
    pfr->Tbuffer[1] = (pfr->yc) / pfr->L0;
    pfr->Tbuffer[2] = -pfr->yc / (pfr->L0 * pfr->L0) ;
    pfr->Tbuffer[3] = (pfr->xc - pfr->l[0]/2.f) / (pfr->L0 * pfr->L0);

    matrix_t work_space_2 = {2, 1 , (float32_t*)work_space_2_buffer};

    // Calculate [L0_, phi0_]' = T * [xc_, yc_]'
    matrix_mult(&pfr->T, &work_space_1, &work_space_2);
    pfr->L0_v = work_space_2.pData[0];
     pfr->phi0_w = work_space_2.pData[1];
        // J = T * P
    matrix_mult(&pfr->T, &pfr->P, &pfr->J);

        memcpy(pfr->jacobian_,pfr->jacobian,sizeof(float)*4);
        matrix_inv(&pfr->J_, &pfr->J_inv);
    // Calculate spring length
    /* 气弹簧这一段：先算弹簧当前长度 l_spring（余弦定理），
       再算两个东西：
         sbuffer[0..1]  弹簧力作用在两个髋关节上各产生多大力矩（一正一负，互相抵消一部分）
         ldc_dot/lae_dot 弹簧长度变化 / 腿长变化 的比例，用来把弹簧力折算成"等效腿力" */
    pfr->l_spring=sqrt(pow(pfr->spring_length[1],2)+pow(pfr->spring_length[2],2)-2*pfr->spring_length[1]*pfr->spring_length[2]*arm_cos_f32(pfr->th[3]-pfr->alpha_));
        float sbuffer[2];
        sbuffer[0]=(-pfr->spring_length[1]*pfr->spring_length[2]*arm_sin_f32(pfr->th[3]-pfr->alpha_)*A)/pfr->l_spring;
        sbuffer[1]=-sbuffer[0];
        float ldc_dot=1.0/sqrt(pow(pfr->spring_length[1],2)+pow(pfr->spring_length[2],2)-2*pfr->spring_length[1]*pfr->spring_length[2]*arm_cos_f32(pfr->th[3]-pfr->alpha_))*arm_sin_f32(pfr->th[3]-pfr->alpha_)*pfr->spring_length[1]*pfr->spring_length[2];
        float lae_dot=1.0/sqrt(pow(pfr->l[1],2)+pow(pfr->l[2],2)-2*pfr->l[1]*pfr->l[2]*arm_cos_f32(pfr->th[3]))*pfr->l[1]*pfr->l[2]*arm_sin_f32(pfr->th[3]);
        {
            /* 不同机型的弹簧差别很大，这里按机型分三路：
                 7 号（自变量取弹簧长度）：用实测拟合曲线算弹簧力，再折算成髋关节附加力矩 + 等效腿力
                 7 号（自变量取腿长）    ：同样用拟合曲线，但直接当成腿力，再乘雅可比得到力矩
                 3/4 号                  ：没有实测曲线，用初始化时的常数 300 N 近似 */
            const robot_profile_t *profile = RobotProfile_Get();
            /* 拟合多项式的自变量到底是"弹簧长度"还是"腿长"，由机型表的 spring_input 决定 */
            float spring_fit_input = (profile->spring_input == ROBOT_PROFILE_SPRING_INPUT_SPRING_LENGTH) ?
                pfr->l_spring :
                pfr->L0;
            if ((profile->id == ROBOT_PROFILE_INFANTRY_7) &&
                (profile->spring_input == ROBOT_PROFILE_SPRING_INPUT_SPRING_LENGTH)) {
                pfr->spring_force = (((profile->spring_force_poly[0] * spring_fit_input +
                                      profile->spring_force_poly[1]) * spring_fit_input +
                                      profile->spring_force_poly[2]) * spring_fit_input +
                                      profile->spring_force_poly[3]) * profile->spring_force_scale;
                pfr->torque_offset[0]=pfr->spring_force*sbuffer[0];
                pfr->torque_offset[1]=pfr->spring_force*sbuffer[1];
                pfr->force_virtual=pfr->spring_force*ldc_dot/lae_dot;
            } else if (profile->id == ROBOT_PROFILE_INFANTRY_7) {
                pfr->force_virtual = -((((profile->spring_force_poly[0] * spring_fit_input +
                                        profile->spring_force_poly[1]) * spring_fit_input +
                                        profile->spring_force_poly[2]) * spring_fit_input +
                                        profile->spring_force_poly[3]) * profile->spring_force_scale);
                pfr->torque_offset[0]=pfr->force_virtual*pfr->jacobian[0];
                pfr->torque_offset[1]=pfr->force_virtual*pfr->jacobian[1];
            } else {
                pfr->torque_offset[0]=pfr->spring_force*sbuffer[0];
                pfr->torque_offset[1]=pfr->spring_force*sbuffer[1];
                pfr->force_virtual=pfr->spring_force*ldc_dot/lae_dot;
            }
        }
        /* 轮轴位置：把"腿长 + 摆角"换成 x/y 坐标，软限位保护里"左右轮轴高度差"
           就是用 Wheel_axis[y] 相减判断的 */
        pfr->Wheel_axis[x_axis] = pfr->L0*arm_sin_f32(-pfr->phi0);
        pfr->Wheel_axis[y_axis] = pfr->L0*arm_cos_f32(-pfr->phi0);
        /* 57.3 是 180/π 的近似值：把弧度直接乘成角度，给调试/上位机看更直观 */
        pfr->phi0_degree = pfr->phi0*57.3;
        /* 弹簧伸长速度 = 腿长变化速度 × 弹簧与腿长的传动比 */
        pfr->spring_v = pfr->L0_v *ldc_dot / lae_dot;
}
