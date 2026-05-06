#ifndef VMP_H
#define VMP_H

#include <cstddef>

typedef struct
{
	float omega_threshold;
	float radius;
	float compensate_ratio;
	float max_accel;
} VMP_Config_t;

class VectorMotionPlanner
{
public:
	VectorMotionPlanner();

	void Init();
	void Init(const VMP_Config_t& config);

	float CalculateCompensation(float omega, float angular_accel);
	void CompensateMotorCurrent(float motor_current[4]);
	void Reset();

	float GetCompensationFactor() const;
	const VMP_Config_t& GetConfig() const;

private:
	float CalculateCompensationFactor(float omega, float angular_accel) const;
	static float Clamp(float value, float min_value, float max_value);

private:
	VMP_Config_t config_;
	float compensation_factor_;
	float last_omega_;
	float last_angular_accel_;
};

#endif