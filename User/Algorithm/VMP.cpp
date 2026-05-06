#include "VMP.h"

#include <cmath>

namespace
{
constexpr float kDefaultOmegaThreshold = 1.5f;
constexpr float kDefaultRadius = 0.45f;
constexpr float kDefaultCompensateRatio = 0.25f;
constexpr float kDefaultMaxAccel = 8.0f;
constexpr float kEpsilon = 1e-6f;

float AbsFloat(float value)
{
	return (value >= 0.0f) ? value : -value;
}
} // namespace

VectorMotionPlanner::VectorMotionPlanner()
{
	Reset();
	Init();
}

void VectorMotionPlanner::Init()
{
	VMP_Config_t config = {
		.omega_threshold = kDefaultOmegaThreshold,
		.radius = kDefaultRadius,
		.compensate_ratio = kDefaultCompensateRatio,
		.max_accel = kDefaultMaxAccel,
	};
	Init(config);
}

void VectorMotionPlanner::Init(const VMP_Config_t& config)
{
	config_ = config;

	if (config_.omega_threshold < 0.0f) {
		config_.omega_threshold = 0.0f;
	}
	if (config_.radius <= 0.0f) {
		config_.radius = kDefaultRadius;
	}
	if (config_.compensate_ratio < 0.0f) {
		config_.compensate_ratio = 0.0f;
	}
	if (config_.max_accel <= 0.0f) {
		config_.max_accel = kDefaultMaxAccel;
	}

	compensation_factor_ = 1.0f;
	last_omega_ = 0.0f;
	last_angular_accel_ = 0.0f;
}

float VectorMotionPlanner::CalculateCompensation(float omega, float angular_accel)
{
	last_omega_ = omega;
	last_angular_accel_ = angular_accel;
	compensation_factor_ = CalculateCompensationFactor(omega, angular_accel);
	return compensation_factor_;
}

void VectorMotionPlanner::CompensateMotorCurrent(float motor_current[4])
{
	if (motor_current == nullptr) {
		return;
	}

	const float factor = compensation_factor_;
	for (std::size_t i = 0; i < 4U; ++i) {
		motor_current[i] *= factor;
	}
}

void VectorMotionPlanner::Reset()
{
	compensation_factor_ = 1.0f;
	last_omega_ = 0.0f;
	last_angular_accel_ = 0.0f;
}

float VectorMotionPlanner::GetCompensationFactor() const
{
	return compensation_factor_;
}

const VMP_Config_t& VectorMotionPlanner::GetConfig() const
{
	return config_;
}

float VectorMotionPlanner::CalculateCompensationFactor(float omega, float angular_accel) const
{
	const float omega_abs = AbsFloat(omega);
	if (omega_abs <= config_.omega_threshold) {
		return 1.0f;
	}

	// 1) 角速度超过阈值后，按离心/向心等效加速度进行补偿。
	const float centripetal_accel = omega_abs * omega_abs * config_.radius;
	const float accel_ratio = Clamp(centripetal_accel / config_.max_accel, 0.0f, 1.0f);

	// 2) 阈值以上的角速度越高，补偿强度越高。
	const float omega_ratio = Clamp((omega_abs - config_.omega_threshold) /
									(config_.omega_threshold + kEpsilon),
									0.0f,
									1.0f);

	// 3) 角加速度用于处理转向瞬态，避免刚进入/退出转弯时响应过慢。
	const float angular_accel_ratio = Clamp(AbsFloat(angular_accel) / config_.max_accel, 0.0f, 1.0f);

	float factor = 1.0f;
	factor += config_.compensate_ratio * omega_ratio * accel_ratio;
	factor += 0.35f * config_.compensate_ratio * angular_accel_ratio;

	// 防止过度补偿导致输出失真。
	return Clamp(factor, 1.0f, 1.0f + config_.compensate_ratio * 1.5f);
}

float VectorMotionPlanner::Clamp(float value, float min_value, float max_value)
{
	if (value < min_value) {
		return min_value;
	}
	if (value > max_value) {
		return max_value;
	}
	return value;
}






