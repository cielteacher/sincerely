#include "Chassis.hpp"
#include "DJIMotor.h"
#include "bsp_dwt.h"
#include "bsp_fdcan.h"
#include "pid.h"
#include "robot.h"
#include "Referee_System.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
Chassis chassis; // 创建底盘实例
namespace
{
constexpr float kPi = 3.14159265358979323846f;
constexpr float kRawToCurrent = 20.0f / 16384.0f;
constexpr float kSpeedPidOutLimit = 16384.0f;
constexpr float kCurrentPidOutLimit = 6000.0f;
constexpr float kCurrentFilterAlpha = 0.15f;
constexpr float kMinCurrentLimit = 4.0f;
constexpr float kMaxCurrentLimit = 20.0f;
constexpr float kRefereeBufferFullEnergy = 60.0f;
constexpr float kMinPowerAttenuation = 0.30f;
// 标定参数：将裁判功率限制(W)映射为底盘总电流预算(A)
constexpr float kPowerToCurrentGain = 1.0f;
constexpr float kPowerToCurrentOffset = 0.0f;

void ResetPid(PID& pid)
{
    pid.Iout = 0.0f;
    pid.ITerm = 0.0f;
    pid.Dout = 0.0f;
    pid.Pout = 0.0f;
    pid.pid_out = 0.0f;
    pid.error_last = 0.0f;
    pid.last_measure = 0.0f;
    pid.Dout_last = 0.0f;
}

void ConfigurePid(PID& pid, float kp, float ki, float kd, float out_limit, float inter_limit, float dead_band)
{
    pid.Kp = kp;
    pid.Ki = ki;
    pid.Kd = kd;
    pid.outlimit = out_limit;
    pid.interlimit = inter_limit;
    pid.inter_threLow = 400.0f;
    pid.inter_threUp = 1200.0f;
    pid.DeadBand = dead_band;
    pid.DWT_CNT = DWT->CYCCNT;
    ResetPid(pid);
}

bool IsOnline(const DJI_Motor_Instance* motor)
{
    return motor != nullptr && motor->dji_motor_online_flag != 0U;
}

float PowerLimitWToCurrentA(float power_limit_w)
{
    return std::max(0.0f, power_limit_w * kPowerToCurrentGain + kPowerToCurrentOffset);
}

DJI_Motor_Instance* SelectTxAnchor(DJI_Motor_Instance* const motors[], uint8_t count)
{
    for (uint8_t i = 0U; i < count; ++i) {
        if (IsOnline(motors[i])) {
            return motors[i];
        }
    }
    for (uint8_t i = 0U; i < count; ++i) {
        if (motors[i] != nullptr) {
            return motors[i];
        }
    }
    return nullptr;
}
} // namespace

Chassis::Chassis()
    : state(CHASSIS_DISABLED),
      speed_up_flag(false),
      unlimit_flag(false),
      target_v_x(0.0f),
      target_v_y(0.0f),
      target_v_omega(0.0f),
      current_v_x(0.0f),
      current_v_y(0.0f),
            current_v_omega(0.0f),
            referee_power_limit_w(kMaxCurrentLimit * 4.0f),
            referee_buffer_energy(kRefereeBufferFullEnergy),
            power_attenuation_ratio(1.0f)
{
    std::memset(motor, 0, sizeof(motor));
    std::memset(target_motor_speeds, 0, sizeof(target_motor_speeds));
    std::memset(current_motor_speeds, 0, sizeof(current_motor_speeds));
    std::memset(target_motor_torques, 0, sizeof(target_motor_torques));
    std::memset(current_motor_torques, 0, sizeof(current_motor_torques));

    for (uint8_t i = 0U; i < MOTOR_COUNT; ++i) {
        ConfigurePid(motor_speed_pid[i], 0.55f, 0.02f, 0.01f, kSpeedPidOutLimit, 6000.0f, 5.0f);
        ConfigurePid(motor_current_pid[i], 0.25f, 0.01f, 0.0f, kCurrentPidOutLimit, 3000.0f, 1.0f);
    }
}

void Chassis::Init()
{
    DJI_Motor_Config motor_config = {
        .Type = DJI3508,
        .Control_Type = SPEED_LOOP,
        .Can_Config = {
            .can_handle = &hfdcan1,
        },
    };

    motor_config.Can_Config.rx_id = 0x201;
    motor[WHEEL_LF] = DJI_Motor_Init(&motor_config);

    motor_config.Can_Config.rx_id = 0x202;
    motor[WHEEL_RF] = DJI_Motor_Init(&motor_config);

    motor_config.Can_Config.rx_id = 0x203;
    motor[WHEEL_LB] = DJI_Motor_Init(&motor_config);

    motor_config.Can_Config.rx_id = 0x204;
    motor[WHEEL_RB] = DJI_Motor_Init(&motor_config);
}

void Chassis::Chassis_Target_Update()
{
    // 首先检查CAN通信状态，如果通信异常则禁用底盘
    if (!can_comm_instance.can_comm_online_flag) {
        state = CHASSIS_DISABLED;
        return;
    }
    // 更新当前速度和转矩反馈
    for (uint8_t i = 0U; i < MOTOR_COUNT; ++i) 
    {
        if (motor[i] == nullptr || motor[i]->dji_motor_online_flag == 0U) {
            state = CHASSIS_DISABLED;
            return;
        }
        current_motor_speeds[i] = motor[i]->Data.SpeedFilter * kPi / 30.0f / MOTOR_DECELE_RATIO;
        current_motor_torques[i] = motor[i]->Data.CurrentFilter * Torque_Constant;
    }
    // 计算底盘当前的线速度和角速度
    const float v_lf = current_motor_speeds[WHEEL_LF] * WHEEL_RADIUS;
    const float v_rf = current_motor_speeds[WHEEL_RF] * WHEEL_RADIUS;
    const float v_lb = current_motor_speeds[WHEEL_LB] * WHEEL_RADIUS;
    const float v_rb = current_motor_speeds[WHEEL_RB] * WHEEL_RADIUS;

    current_v_x = (v_lf + v_rf + v_lb + v_rb) * 0.25f;
    current_v_y = (-v_lf + v_rf + v_lb - v_rb) * 0.25f;
    current_v_omega = (-v_lf + v_rf - v_lb + v_rb) * (0.25f / kinematic_factor);

    if (can_comm_instance.can_comm_rx_data.flag.bits.Close_flag) {
        state = CHASSIS_DISABLED;
        return;
    }
    state = static_cast<ChassisState_e>(can_comm_instance.can_comm_rx_data.Chassis_Mode);
    target_v_x = can_comm_instance.can_comm_rx_data.vx * 0.001f;
    target_v_y = can_comm_instance.can_comm_rx_data.vy * 0.001f;
    target_v_omega = can_comm_instance.can_comm_rx_data.rotate * 0.001f;
    unlimit_flag = can_comm_instance.can_comm_rx_data.flag.bits.Unlimit_flag;

    if (Referee_instance.referee_online_flag != 0U)
    {
        const uint16_t power_limit = Referee_instance.referee_robot_status.chassis_power_limit;
        referee_power_limit_w = (power_limit > 0U) ? static_cast<float>(power_limit) : (kMaxCurrentLimit * 4.0f);
        referee_buffer_energy = static_cast<float>(Referee_instance.referee_power_heat_data.buffer_energy);

        const float energy_ratio = std::clamp(referee_buffer_energy / kRefereeBufferFullEnergy, 0.0f, 1.0f);
        power_attenuation_ratio = kMinPowerAttenuation + (1.0f - kMinPowerAttenuation) * energy_ratio;

        if (Referee_instance.referee_game_status.game_progress == 0U) {
            state = CHASSIS_STOP;
        }
    }
    else
    {
        referee_power_limit_w = kMaxCurrentLimit * 4.0f;
        referee_buffer_energy = kRefereeBufferFullEnergy;
        power_attenuation_ratio = 1.0f;
    }

    if (!unlimit_flag)
    {
        target_v_x *= power_attenuation_ratio;
        target_v_y *= power_attenuation_ratio;
        target_v_omega *= power_attenuation_ratio;
    }
}

void Chassis::ControlLoop()
{
    OnlineCheck();
    Chassis_Target_Update();
    SendUpboardMessages();
    if (state == CHASSIS_DISABLED)
    {
        return;
    }
    if(state == CHASSIS_STOP)
    {
        SetMotorSpeeds(0.0f, 0.0f, 0.0f);
    }
    CalculateMotorSpeeds();
    PowerLimit();
    SendMotorCommands();
}

void Chassis::SetMotorSpeeds(float v_x_in, float v_y_in, float v_omega_in)
{
    target_v_x = v_x_in;
    target_v_y = v_y_in;
    target_v_omega = v_omega_in;
}

void Chassis::CalculateMotorSpeeds()
{
    float wheel_linear[4] = {
        target_v_x - target_v_y - kinematic_factor * target_v_omega,
        target_v_x + target_v_y + kinematic_factor * target_v_omega,
        target_v_x + target_v_y - kinematic_factor * target_v_omega,
        target_v_x - target_v_y + kinematic_factor * target_v_omega,
    };
    float max_abs_linear = 0.0f;
    for (float value : wheel_linear) 
    {
        max_abs_linear = std::max(max_abs_linear, std::fabs(value));
    }

    if (max_abs_linear > MAX_MOTOR_LINEAR_SPEED && max_abs_linear > 1e-6f) 
    {
        const float scale = MAX_MOTOR_LINEAR_SPEED / max_abs_linear;
        for (float& value : wheel_linear) {
            value *= scale;
        }
    }

    for (uint8_t i = 0U; i < MOTOR_COUNT; ++i) {
        target_motor_speeds[i] = wheel_linear[i] / WHEEL_RADIUS;
    }
}

void Chassis::SendMotorCommands()
{
    int16_t tx_current[4] = {0, 0, 0, 0};

    for (uint8_t i = 0U; i < MOTOR_COUNT; ++i) {
        const float limited = std::clamp(target_motor_torques[i], -kSpeedPidOutLimit, kSpeedPidOutLimit);
        tx_current[i] = static_cast<int16_t>(limited);
    }

    DJI_Motor_Instance* tx_anchor = SelectTxAnchor(motor, MOTOR_COUNT);
    if (tx_anchor != nullptr) {
        DJI_Motor_CAN_TxMessage(tx_anchor, tx_current);
    }
}

float Chassis::GetMotorSpeed(uint8_t index) const
{
    if (index >= MOTOR_COUNT || motor[index] == nullptr) {
        return 0.0f;
    }
    return motor[index]->Data.SpeedFilter;
}

float Chassis::GetMotorCurrent(uint8_t index) const
{
    if (index >= MOTOR_COUNT || motor[index] == nullptr)
    {
        return 0.0f;
    }
    return motor[index]->Data.CurrentFilter;
}

void Chassis::PowerLimit()
{
    if (state == CHASSIS_DISABLED)
    {
        return;
    }
    
    float requested_total_current = 0.0f;
    for (uint8_t i = 0U; i < MOTOR_COUNT; ++i)
    {
        const float speed_pid_out = PID_Control(current_motor_speeds[i], target_motor_speeds[i], &motor_speed_pid[i]);
        target_motor_torques[i] = std::clamp(speed_pid_out, -kSpeedPidOutLimit, kSpeedPidOutLimit);
    }

    if (!unlimit_flag)
    {
        for (uint8_t i = 0U; i < MOTOR_COUNT; ++i) {
            target_motor_torques[i] *= power_attenuation_ratio;
        }
    }

    for (uint8_t i = 0U; i < MOTOR_COUNT; ++i)
    {
        requested_total_current += std::fabs(target_motor_torques[i]) * kRawToCurrent;
    }

    const float min_total_current_limit = kMinCurrentLimit * static_cast<float>(MOTOR_COUNT);
    const float max_total_current_limit = kMaxCurrentLimit * static_cast<float>(MOTOR_COUNT);

    float total_current_limit = PowerLimitWToCurrentA(referee_power_limit_w);
    total_current_limit = std::clamp(total_current_limit, min_total_current_limit, max_total_current_limit);

    static float filtered_total_current_limit = kMaxCurrentLimit * static_cast<float>(MOTOR_COUNT);
    filtered_total_current_limit += kCurrentFilterAlpha * (total_current_limit - filtered_total_current_limit);
    filtered_total_current_limit = std::clamp(filtered_total_current_limit, min_total_current_limit, max_total_current_limit);

    if (requested_total_current > filtered_total_current_limit && requested_total_current > 1e-6f) {
        const float scale = filtered_total_current_limit / requested_total_current;
        for (uint8_t i = 0U; i < MOTOR_COUNT; ++i) {
            target_motor_torques[i] *= scale;
        }
    }

    for (uint8_t i = 0U; i < MOTOR_COUNT; ++i) {
        target_motor_torques[i] = std::clamp(target_motor_torques[i], -kSpeedPidOutLimit, kSpeedPidOutLimit);
    }
}

void Chassis::OnlineCheck()
{
    for (uint8_t i = 0U; i < MOTOR_COUNT; ++i) {
        if (!IsOnline(motor[i])) {
            state = CHASSIS_DISABLED;
            return;
        }
    }
}
void Chassis::SendUpboardMessages()
{
    Chassis_board_send_t msg;
    msg.chassis_gyro = static_cast<int16_t>(current_v_omega * 1000.0f); // 转换为整数发送
    msg.chassis_slop = 0; // 斜坡倾角暂时设置为0，后续可以根据实际传感器数据更新
    msg.game_progress = Referee_instance.referee_game_status  .game_progress;
    msg.heat_limit_remain = Referee_instance.referee_robot_status.shooter_barrel_heat_limit;
    msg.shoot_barrel_cooling = Referee_instance.referee_robot_status.shooter_barrel_cooling_value;
    CAN_Send(can_comm_instance.can_comm, reinterpret_cast<uint8_t*>(&msg));
}

