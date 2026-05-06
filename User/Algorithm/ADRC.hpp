/**
 * @file ADRC.hpp
 * @brief 自抗扰控制（Active Disturbance Rejection Control）
 * @note  基于线性ADRC算法，用于抗干扰和提高系统响应速度
 *        适用于功率控制、电机速度等非线性系统控制
 * @author Sincerely Robot Team
 */

#ifndef ADRC_HPP
#define ADRC_HPP

#include <cmath>
#include <algorithm>

/**
 * @brief 线性扩展状态观测器（Linear ESO）
 * @note  估计系统状态和总扰动
 */
class LinearESO {
public:
    LinearESO(float b, float k_eso);
    
    /**
     * @brief 更新观测器
     * @param y 系统输出（反馈）
     * @param u 控制输入
     * @param dt 采样周期(s)
     */
    void Update(float y, float u, float dt);
    
    /**
     * @brief 获取观测状态
     * @return x1: 位置, x2: 速度, f: 扰动估计
     */
    float GetX1() const { return x1; }
    float GetX2() const { return x2; }
    float GetF() const { return f; }
    
private:
    float b;           // 系统增益估计
    float k_eso;       // ESO带宽
    float x1, x2, f;   // 观测状态: 位置、速度、扰动
    
    float Fal(float e, float delta) const;  // 非线性函数
};

/**
 * @brief 非线性反馈律（NLSE）
 * @note  产生控制律
 */
class NonlinearFeedback {
public:
    NonlinearFeedback(float z1, float z2, float z3);
    
    /**
     * @brief 计算控制输出
     * @param e 误差
     * @param de 误差率
     * @param f 扰动估计
     * @return 控制输入u
     */
    float Calculate(float e, float de, float f);
    
private:
    float z1, z2, z3;  // NLSE增益
    
    float Fal(float e, float delta) const;  // 非线性函数
};

/**
 * @brief 线性ADRC控制器
 * @note  集成ESO和NLSE，提供完整的ADRC控制
 */
class ADRC_Controller {
public:
    ADRC_Controller(float b0, float k_eso, float k_p, float k_d, float k_i);
    
    /**
     * @brief 初始化控制器
     */
    void Init(float b0, float k_eso, float k_p, float k_d, float k_i);
    
    /**
     * @brief 设置参考轨迹（指令信号）
     * @param target 目标值
     * @param max_v 最大速度
     * @param max_a 最大加速度
     */
    void SetReference(float target, float max_v, float max_a);
    
    /**
     * @brief 更新控制器
     * @param feedback 反馈值（系统输出）
     * @param dt 采样周期(s)
     * @return 控制输出
     */
    float Update(float feedback, float dt);
    
    /**
     * @brief 获取内部状态（用于调试）
     */
    float GetX1Error() const { return e1; }
    float GetX2Error() const { return e2; }
    float GetDisturbance() const { return f_est; }
    
    /**
     * @brief 重置控制器状态
     */
    void Reset();
    
private:
    LinearESO eso;
    NonlinearFeedback nlse;
    
    float target;       // 参考指令
    float e1, e2;       // 误差
    float f_est;        // 扰动估计
    
    // 参考轨迹规划
    float ref_pos;
    float ref_vel;
    float max_vel;
    float max_acc;
};

#endif // ADRC_HPP
