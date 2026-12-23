
#ifndef VMC_H
#define VMC_H

#include <stdbool.h>
#include "robot_def.h"

// 双腿本周期解算是否有效
bool vmc_is_valid(void);

void vmc_phi_update(Leg *leg_L, Leg *leg_R);

void vmc_forward_dynamics(VMC *vmc, const ChassisPhysicalConfig *physical_config);

void vmc_calc(float dt);

#endif
