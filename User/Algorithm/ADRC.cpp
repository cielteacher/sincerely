/**
 * @file ADRC.cpp
 * @brief 自抗扰控制算法实现
 */

#include "ADRC.hpp"

/* ==================== LinearESO 实现 ==================== */

LinearESO::LinearESO(float b, float k_eso)
    : b(b), k_eso(k_eso), x1(0), x2(0), f(0) {}

float LinearESO::Fal(float e, float delta) const {
    // 非线性函数：在小范围内线性，在大范围内非线性
    if (std::fabs(e) <= delta) {
        return e / delta;
    } else {
        return (e > 0) ? 1.0f : -1.0f;
    }
}

void LinearESO::Update(float y, float u, float dt) {
    // 误差
    float e = x1 - y;
    
    // ESO微分方程：dx/dt = Ax + Bu + L*e
    // 一阶系统：x1' = x2 + b*u - L1*e
    //          x2' = -L2*e
    
    float k_eso2 = k_eso * k_eso;
    float L1 = 2.0f * k_eso;
    float L2 = k_eso2;
    
    float dx1 = x2 + b * u - L1 * e;
    float dx2 = -L2 * e;
    
    x1 += dx1 * dt;
    x2 += dx2 * dt;
    
    // 扰动估计：f = x2 - a*x1
    f = x2;
}

/* ==================== NonlinearFeedback 实现 ==================== */

NonlinearFeedback::NonlinearFeedback(float z1, float z2, float z3)
    : z1(z1), z2(z2), z3(z3) {}

float NonlinearFeedback::Fal(float e, float delta) const {
    if (std::fabs(e) <= delta) {
        return e / delta;
    } else {
        return (e > 0) ? 1.0f : -1.0f;
    }
}

float NonlinearFeedback::Calculate(float e, float de, float f) {
    // 非线性反馈律：u = -z1*fal(e) - z2*fal(de) - z3*f
    float delta = 0.1f;  // 非线性区间宽度
    
    float u = -z1 * Fal(e, delta) 
            - z2 * Fal(de, delta) 
            - z3 * f;
    
    return u;
}

/* ==================== ADRC_Controller 实现 ==================== */

ADRC_Controller::ADRC_Controller(float b0, float k_eso, float k_p, float k_d, float k_i)
    : eso(b0, k_eso), nlse(k_p, k_d, k_i),
      target(0), e1(0), e2(0), f_est(0),
      ref_pos(0), ref_vel(0), max_vel(1.0f), max_acc(1.0f) {}

void ADRC_Controller::Init(float b0, float k_eso, float k_p, float k_d, float k_i) {
    eso = LinearESO(b0, k_eso);
    nlse = NonlinearFeedback(k_p, k_d, k_i);
    Reset();
}

void ADRC_Controller::SetReference(float target, float max_v, float max_a) {
    this->target = target;
    this->max_vel = max_v;
    this->max_acc = max_a;
}

float ADRC_Controller::Update(float feedback, float dt) {
    // ESO观测
    // u 由反馈律产生，这里先用上一次的u或设为0
    static float last_u = 0;
    eso.Update(feedback, last_u, dt);
    
    // 获取观测状态
    float x1_est = eso.GetX1();
    float x2_est = eso.GetX2();
    f_est = eso.GetF();
    
    // 参考轨迹规划（梯形速度曲线）
    float pos_err = target - ref_pos;
    float max_speed_to_target = std::sqrt(2.0f * max_acc * std::fabs(pos_err));
    ref_vel = std::min(max_vel, max_speed_to_target);
    
    if (pos_err > 0) {
        ref_pos += std::min(ref_vel, pos_err) * dt;
    } else if (pos_err < 0) {
        ref_pos -= std::min(ref_vel, -pos_err) * dt;
    }
    
    // 误差计算
    e1 = ref_pos - x1_est;
    e2 = ref_vel - x2_est;
    
    // 反馈律计算控制输入
    float u = nlse.Calculate(e1, e2, f_est);
    
    last_u = u;
    return u;
}

void ADRC_Controller::Reset() {
    eso = LinearESO(0.1f, 1.0f);
    ref_pos = 0;
    ref_vel = 0;
    e1 = 0;
    e2 = 0;
    f_est = 0;
}
