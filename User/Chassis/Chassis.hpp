#ifndef CHASSIS_HPP
#define CHASSIS_HPP


#include "BMI088driver.h"
#include "DJIMotor.h"
#include "can_comm.h"
#include "pid.h"
#include "robot.h"



/**
 * @brief 底盘执行层
 * @note  负责：
 *        1. 麦克纳姆轮运动学解算
 *        2. 电机速度PID闭环控制
 *        3. 电机力控（转矩限制）
 *        4. 在线检测与故障处理
 */

class Chassis {
public:
    Chassis();
    
    /**
     * @brief 底盘初始化（初始化电机）
     */
    void Init();
    
    /**
     * @brief 更新底盘状态
     */
    void Chassis_Target_Update();
    
    /**
     * @brief 底盘控制循环（周期调用）
     */
    void ControlLoop();
    
    /**
     * @brief 设置底盘速度指令
     * @param v_x 前后速度(m/s)
     * @param v_y 左右速度(m/s)
     * @param v_omega 旋转速度(rad/s)
     */
    void SetMotorSpeeds(float v_x, float v_y, float v_omega);
    
    /**
     * @brief 获取电机转速反馈
     * @param index 电机索引 0:LF, 1:RF, 2:LB, 3:RB
     * @return 转速(RPM)
     */
    float GetMotorSpeed(uint8_t index) const;
    
    /**
     * @brief 获取电机转矩电流反馈
     * @param index 电机索引
     * @return 转矩电流(A)
     */
    float GetMotorCurrent(uint8_t index) const;
    
    /**
     * @brief 获取底盘当前状态
     * @return 底盘状态枚举
     */
    ChassisState_e GetChassisState() const { return state; }

private:
    // ===== 运动参数 =====
    static constexpr float CHASSIS_HALF_WIDTH = 0.15f;   // 轮距/2 (m)
    static constexpr float CHASSIS_HALF_LENGTH = 0.18f;   // 轴距/2 (m)纵向距离的一半
    static constexpr float kinematic_factor = CHASSIS_HALF_WIDTH + CHASSIS_HALF_LENGTH; // 运动学因子
    static constexpr float WHEEL_RADIUS = 0.15f;          // 轮子半径 (m)
    static constexpr float MOTOR_DECELE_RATIO = 19.203f;  // 电机减速比3508
    static constexpr float MAX_MOTOR_LINEAR_SPEED = 16000.0f;       // M3508最大线速度 
    static constexpr float Torque_Constant = 0.02f;      // 电机转矩常数 (Nm/A)
    
    // ===== 状态变量 =====
    ChassisState_e state;
    bool speed_up_flag;
    bool unlimit_flag;
    float target_v_x, target_v_y, target_v_omega;   // 目标速度指令
    float current_v_x, current_v_y, current_v_omega; // 当前速度指令
    float referee_power_limit_w;      // 裁判系统下发底盘功率限制(W)
    float referee_buffer_energy;      // 裁判系统剩余缓冲能量
    float power_attenuation_ratio;    // 根据剩余功率计算的衰减系数(0~1)
    float target_motor_speeds[4];  // 目标转速rad/s: LF, RF, LB, RB
    float current_motor_speeds[4];  // 当前转速rad/s: LF, RF, LB, RB

    
    // ===== 电机实例 =====
    DJI_Motor_Instance* motor[4];  // 0:LF, 1:RF, 2:LB, 3:RB
    static constexpr uint8_t MOTOR_COUNT = 4U;
    
    // ===== PID控制器 =====
    PID motor_speed_pid[4];   // 电机速度PID
    PID motor_current_pid[4];  // 电机电流PID
    
    // ===== 力控参数 =====
    float target_motor_torques[4]; // 目标转矩(Nm)
    float current_motor_torques[4];   // 当前转矩(Nm)
    
    // ===== 功率限制 =====

    
    // ===== 私有方法 =====
    /**
     * @brief 在线检测（离线自动停止）
     */
    void OnlineCheck();
    /**
     * @brief 麦克纳姆轮运动学解算
     */
    void CalculateMotorSpeeds();
    
    /**
     * @brief 发送电机速度指令
     */
    void SendMotorCommands();
    /**
     * @brief 处理功率限制
     */
    void PowerLimit();
    /**
     * @brief 上版消息发送
     */
    void SendUpboardMessages();
};

#endif // CHASSIS_HPP