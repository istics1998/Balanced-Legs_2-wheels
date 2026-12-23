#ifndef VMC_H
#define VMC_H

#include <stdbool.h>
#include "robot_def.h"

// 双腿本周期解算是否有效
bool vmc_is_valid(void);

float cal_leg_theta(float phi0, float phi);
void vmc_forward_dynamics(void);
void calculate_f(void);
void forward_kinematics(void);
#endif