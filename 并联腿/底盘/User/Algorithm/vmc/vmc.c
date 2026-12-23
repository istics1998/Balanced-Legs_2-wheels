#include <stdbool.h>
#include <float.h>
#include <math.h>
#include <stdio.h>

#include "robot_def.h"
#include "vmc.h"
#include "user_lib.h"
#include "joint.h"
#include "moving_filter.h"
#include "vofa.h"

extern Chassis chassis;
extern ChassisPhysicalConfig chassis_physical_config;

/*               正方向
 *    phi4                      phi4
 *
 *    phi1                      phi1
 */



/** 计算状态变量theta **/
/** 解算保护阈值 **/
#define VMC_MIN_LENGTH_M 1.0e-4f
#define VMC_MIN_SIN 1.0e-4f
static bool vmc_feedback_valid = false;

bool vmc_is_valid(void)
{
    return vmc_feedback_valid;
}

static float vmc_angle_diff_rad(float target, float current)
{
    float diff = target - current;
    return atan2f(sinf(diff), cosf(diff));
}

static void vmc_clear_output(void)
{
    chassis.leg_L.vmc.forward_kinematics.T1_T4_set_point.E.T1_set_point = 0.0f;
    chassis.leg_L.vmc.forward_kinematics.T1_T4_set_point.E.T4_set_point = 0.0f;
    chassis.leg_R.vmc.forward_kinematics.T1_T4_set_point.E.T1_set_point = 0.0f;
    chassis.leg_R.vmc.forward_kinematics.T1_T4_set_point.E.T4_set_point = 0.0f;
}

// phi2取正根，与原装配分支一致
static float vmc_solve_phi2(float A0, float B0, float C0)
{
    float scale = A0 * A0 + B0 * B0 + C0 * C0;
    float disc = A0 * A0 + B0 * B0 - C0 * C0;
    if (!isfinite(scale) || !isfinite(disc) || scale <= FLT_MIN ||
        disc < -8.0f * FLT_EPSILON * scale) {
        return NAN;
    }
    float root = sqrtf(fmaxf(disc, 0.0f));
    float y = B0 + root;
    float x = A0 + C0;
    // atan2参数同时趋零时，换用等价半角式
    if (fabsf(x) + fabsf(y) <= 8.0f * FLT_EPSILON * sqrtf(scale)) {
        y = C0 - A0;
        x = B0 - root;
    }
    if (x == 0.0f && y == 0.0f) {
        return NAN;
    }
    return 2.0f * atan2f(y, x);
}

static bool vmc_geometry_valid(const VMC *vmc)
{
    const FKPhi *phi = &vmc->forward_kinematics.fk_phi;
    float length = vmc->forward_kinematics.fk_L0.L0;
    return isfinite(length) && length > VMC_MIN_LENGTH_M &&
           isfinite(phi->phi0) && isfinite(phi->phi1) && isfinite(phi->phi2) &&
           isfinite(phi->phi3) && isfinite(phi->phi4) &&
           fabsf(sinf(phi->phi3 - phi->phi2)) > VMC_MIN_SIN;
}

float cal_leg_theta(float phi0, float phi)
{
    return vmc_angle_diff_rad(phi0, PI / 2.0f + phi);
}

/* =========================== 1. 正解算 =========================== */

void forward_kinematics(void)
{
    bool previously_valid = vmc_feedback_valid;
    vmc_feedback_valid = false;
    vmc_clear_output();
    for (int i = 0; i < 4; i++) {
        if (!isfinite(get_joint_motors()[i].pos_r)) {
            return;
        }
    }
    if (!isfinite(chassis_physical_config.l1) || chassis_physical_config.l1 <= 0.0f ||
        !isfinite(chassis_physical_config.l2) || chassis_physical_config.l2 <= 0.0f ||
        !isfinite(chassis_physical_config.l3) || chassis_physical_config.l3 <= 0.0f ||
        !isfinite(chassis_physical_config.l4) || chassis_physical_config.l4 <= 0.0f ||
        !isfinite(chassis_physical_config.l5) || chassis_physical_config.l5 < 0.0f ||
        !isfinite(chassis.imu_reference.roll_rad)) {
        return;
    }

    /* =========================== 中间变量 =========================== */

    float temp=0,y=0,x=0;

    /* =========================== 左腿 =========================== */

        /* =========================== 1.2.1 初始角度 =========================== */

        float LF_joint_pos = (get_joint_motors() + 0)->pos_r;
        float LB_joint_pos = (get_joint_motors() + 1)->pos_r;

        /* =========================== 1.2.2  实际角度  =========================== */

        chassis.leg_L.vmc.forward_kinematics.fk_phi.phi1 = (5*PI)/4 + LB_joint_pos - 7.0f * DEGREE_TO_RAD;
        chassis.leg_L.vmc.forward_kinematics.fk_phi.phi4 = -PI/4 + LF_joint_pos + 10.0f * DEGREE_TO_RAD;

        /* =========================== 1.3  B,D坐标 =========================== */

        chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.b_x = chassis_physical_config.l1 * cosf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi1);
        chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.b_y = chassis_physical_config.l1 * sinf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi1);
        chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.d_x = chassis_physical_config.l5 + chassis_physical_config.l4 * cosf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi4);
        chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.d_y = chassis_physical_config.l4 * sinf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi4);

        /* =========================== 1.4  lBD^2  =========================== */

        float L_BD_sq =  (chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.d_x - chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.b_x) * (chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.d_x - chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.b_x)
                     + (chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.d_y - chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.b_y) * (chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.d_y - chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.b_y);

        /* =========================== 1.5  phi2 =========================== */

        float L_A0 = 2.0f * chassis_physical_config.l2 * (chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.d_x - chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.b_x);
        float L_B0 = 2.0f * chassis_physical_config.l2 * (chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.d_y - chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.b_y);
        float L_C0 = chassis_physical_config.l2 * chassis_physical_config.l2 + L_BD_sq - chassis_physical_config.l3 * chassis_physical_config.l3;
        chassis.leg_L.vmc.forward_kinematics.fk_phi.phi2 = vmc_solve_phi2(L_A0, L_B0, L_C0);
        if (!isfinite(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi2)) {
            return;
        }

        /* =========================== 1.5  phi3 =========================== */

        chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.c_x = chassis_physical_config.l1 * cosf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi1) + chassis_physical_config.l2 * cosf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi2);
        chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.c_y = chassis_physical_config.l1 * sinf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi1) + chassis_physical_config.l2 * sinf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi2);
        y = chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.c_y - chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.d_y;
        x = chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.c_x - chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.d_x;
        chassis.leg_L.vmc.forward_kinematics.fk_phi.phi3 = atan2f(y, x);

        /* =========================== 1.6  L0 =========================== */

        chassis.leg_L.vmc.forward_kinematics.fk_L0.L0_last = chassis.leg_L.vmc.forward_kinematics.fk_L0.L0;

        temp =  (chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.c_x - chassis_physical_config.l5 * 0.5f) * (chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.c_x - chassis_physical_config.l5 * 0.5f)
                + chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.c_y * chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.c_y;
        chassis.leg_L.vmc.forward_kinematics.fk_L0.L0 = sqrtf(temp);
        if (!isfinite(chassis.leg_L.vmc.forward_kinematics.fk_L0.L0) ||
            chassis.leg_L.vmc.forward_kinematics.fk_L0.L0 <= VMC_MIN_LENGTH_M ||
            fabsf(sinf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi3 - chassis.leg_L.vmc.forward_kinematics.fk_phi.phi2)) <= VMC_MIN_SIN) {
            return;
        }
        if (!previously_valid) {
            chassis.leg_L.vmc.forward_kinematics.fk_L0.L0_last = chassis.leg_L.vmc.forward_kinematics.fk_L0.L0;
            chassis.leg_L.vmc.forward_kinematics.fk_L0.L0_dot = 0.0f;
        }

        chassis.leg_L.vmc.forward_kinematics.fk_L0.L0_dot_last = chassis.leg_L.vmc.forward_kinematics.fk_L0.L0_dot;
        chassis.leg_L.vmc.forward_kinematics.fk_L0.L0_dot =
                (chassis.leg_L.vmc.forward_kinematics.fk_L0.L0 - chassis.leg_L.vmc.forward_kinematics.fk_L0.L0_last)
                / (CHASSIS_PERIOD * 0.001f);
        chassis.leg_L.vmc.forward_kinematics.fk_L0.L0_ddot =
                (chassis.leg_L.vmc.forward_kinematics.fk_L0.L0_dot - chassis.leg_L.vmc.forward_kinematics.fk_L0.L0_dot_last)
                / (CHASSIS_PERIOD * 0.001f);

        /* =========================== 1.6  phi0 =========================== */

        chassis.leg_L.vmc.forward_kinematics.fk_phi.last_phi0 = chassis.leg_L.vmc.forward_kinematics.fk_phi.phi0;

        y = chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.c_y;
        x = chassis.leg_L.vmc.forward_kinematics.fk_point_coordinates.c_x - chassis_physical_config.l5 * 0.5f;
        chassis.leg_L.vmc.forward_kinematics.fk_phi.phi0 = atan2f(y, x);
        if (!previously_valid) {
            chassis.leg_L.vmc.forward_kinematics.fk_phi.last_phi0 = chassis.leg_L.vmc.forward_kinematics.fk_phi.phi0;
            chassis.leg_L.vmc.forward_kinematics.fk_phi.d_phi0 = 0.0f;
        }

        chassis.leg_L.vmc.forward_kinematics.fk_phi.last_d_phi0 = chassis.leg_L.vmc.forward_kinematics.fk_phi.d_phi0;
        chassis.leg_L.vmc.forward_kinematics.fk_phi.d_phi0 =  vmc_angle_diff_rad(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi0, chassis.leg_L.vmc.forward_kinematics.fk_phi.last_phi0)
                                                       / (CHASSIS_PERIOD * 0.001f);
        chassis.leg_L.vmc.forward_kinematics.fk_phi.dd_phi0 =  (chassis.leg_L.vmc.forward_kinematics.fk_phi.d_phi0 - chassis.leg_L.vmc.forward_kinematics.fk_phi.last_d_phi0)
                                                        / (CHASSIS_PERIOD * 0.001f);

        chassis.leg_L.vmc.forward_kinematics.d_alpha = 0.0f - chassis.leg_L.vmc.forward_kinematics.fk_phi.d_phi0;


    /* =========================== 右腿 =========================== */

        /* =========================== 1.2.1 初始角度 =========================== */

        float RF_joint_pos = (get_joint_motors() + 2)->pos_r;
        float RB_joint_pos = (get_joint_motors() + 3)->pos_r;

        /* =========================== 1.2.2  实际角度 =========================== */

        chassis.leg_R.vmc.forward_kinematics.fk_phi.phi1 = (5*PI)/4 - RB_joint_pos - 9.0f * DEGREE_TO_RAD;
        chassis.leg_R.vmc.forward_kinematics.fk_phi.phi4 = -PI/4 - RF_joint_pos + 7.0f * DEGREE_TO_RAD;

        /* =========================== 1.3  B,D坐标 =========================== */

        chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.b_x = chassis_physical_config.l1 * cosf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi1);
        chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.b_y = chassis_physical_config.l1 * sinf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi1);
        chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.d_x = chassis_physical_config.l5 + chassis_physical_config.l4 * cosf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi4);
        chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.d_y = chassis_physical_config.l4 * sinf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi4);

        /* =========================== 1.4  lBD^2  =========================== */

        float R_BD_sq =  (chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.d_x - chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.b_x) * (chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.d_x - chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.b_x)
                         + (chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.d_y - chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.b_y) * (chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.d_y - chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.b_y);

        /* =========================== 1.5  phi2 =========================== */

        float R_A0 = 2.0f * chassis_physical_config.l2 * (chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.d_x - chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.b_x);
        float R_B0 = 2.0f * chassis_physical_config.l2 * (chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.d_y - chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.b_y);
        float R_C0 = chassis_physical_config.l2 * chassis_physical_config.l2 + R_BD_sq - chassis_physical_config.l3 * chassis_physical_config.l3;
        chassis.leg_R.vmc.forward_kinematics.fk_phi.phi2 = vmc_solve_phi2(R_A0, R_B0, R_C0);
        if (!isfinite(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi2)) {
            return;
        }

        /* =========================== 1.5  phi3 =========================== */

        chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.c_x = chassis_physical_config.l1 * cosf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi1) + chassis_physical_config.l2 * cosf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi2);
        chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.c_y = chassis_physical_config.l1 * sinf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi1) + chassis_physical_config.l2 * sinf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi2);
        y = chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.c_y - chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.d_y;
        x = chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.c_x - chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.d_x;
        chassis.leg_R.vmc.forward_kinematics.fk_phi.phi3 = atan2f(y, x);

        /* =========================== 1.6  L0 =========================== */

        chassis.leg_R.vmc.forward_kinematics.fk_L0.L0_last = chassis.leg_R.vmc.forward_kinematics.fk_L0.L0;

        temp =  (chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.c_x - chassis_physical_config.l5 * 0.5f) * (chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.c_x - chassis_physical_config.l5 * 0.5f)
                + chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.c_y * chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.c_y;
        chassis.leg_R.vmc.forward_kinematics.fk_L0.L0 = sqrtf(temp);
        if (!isfinite(chassis.leg_R.vmc.forward_kinematics.fk_L0.L0) ||
            chassis.leg_R.vmc.forward_kinematics.fk_L0.L0 <= VMC_MIN_LENGTH_M ||
            fabsf(sinf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi3 - chassis.leg_R.vmc.forward_kinematics.fk_phi.phi2)) <= VMC_MIN_SIN) {
            return;
        }
        if (!previously_valid) {
            chassis.leg_R.vmc.forward_kinematics.fk_L0.L0_last = chassis.leg_R.vmc.forward_kinematics.fk_L0.L0;
            chassis.leg_R.vmc.forward_kinematics.fk_L0.L0_dot = 0.0f;
        }

        chassis.leg_R.vmc.forward_kinematics.fk_L0.L0_dot_last = chassis.leg_R.vmc.forward_kinematics.fk_L0.L0_dot;
        chassis.leg_R.vmc.forward_kinematics.fk_L0.L0_dot = (chassis.leg_R.vmc.forward_kinematics.fk_L0.L0 - chassis.leg_R.vmc.forward_kinematics.fk_L0.L0_last) / (CHASSIS_PERIOD * 0.001f);
        chassis.leg_R.vmc.forward_kinematics.fk_L0.L0_ddot = (chassis.leg_R.vmc.forward_kinematics.fk_L0.L0_dot - chassis.leg_R.vmc.forward_kinematics.fk_L0.L0_dot_last) / (CHASSIS_PERIOD * 0.001f);

        /* =========================== 1.6  phi0 =========================== */

        chassis.leg_R.vmc.forward_kinematics.fk_phi.last_phi0 = chassis.leg_R.vmc.forward_kinematics.fk_phi.phi0;

        y = chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.c_y;
        x = chassis.leg_R.vmc.forward_kinematics.fk_point_coordinates.c_x - chassis_physical_config.l5 * 0.5f;
        chassis.leg_R.vmc.forward_kinematics.fk_phi.phi0 = atan2f(y, x);
        if (!previously_valid) {
            chassis.leg_R.vmc.forward_kinematics.fk_phi.last_phi0 = chassis.leg_R.vmc.forward_kinematics.fk_phi.phi0;
            chassis.leg_R.vmc.forward_kinematics.fk_phi.d_phi0 = 0.0f;
        }

        chassis.leg_R.vmc.forward_kinematics.fk_phi.last_d_phi0 = chassis.leg_R.vmc.forward_kinematics.fk_phi.d_phi0;
        chassis.leg_R.vmc.forward_kinematics.fk_phi.d_phi0 =  vmc_angle_diff_rad(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi0, chassis.leg_R.vmc.forward_kinematics.fk_phi.last_phi0) / (CHASSIS_PERIOD * 0.001f);
        chassis.leg_R.vmc.forward_kinematics.fk_phi.dd_phi0 =  (chassis.leg_R.vmc.forward_kinematics.fk_phi.d_phi0 - chassis.leg_R.vmc.forward_kinematics.fk_phi.last_d_phi0) / (CHASSIS_PERIOD * 0.001f);

        chassis.leg_R.vmc.forward_kinematics.d_alpha = 0.0f - chassis.leg_R.vmc.forward_kinematics.fk_phi.d_phi0;

    /** 防劈叉 **/
    chassis.last_phi0_error = chassis.phi0_error;
    chassis.phi0_error = vmc_angle_diff_rad(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi0, chassis.leg_R.vmc.forward_kinematics.fk_phi.phi0);
    chassis.d_phi0_error = vmc_angle_diff_rad(chassis.phi0_error, chassis.last_phi0_error) / (CHASSIS_PERIOD * 0.001f);

    /** roll **/
    chassis.last_roll_error = chassis.roll_error;
    chassis.roll_error = chassis.imu_reference.roll_rad;
    chassis.d_roll_error = vmc_angle_diff_rad(chassis.roll_error, chassis.last_roll_error) / (CHASSIS_PERIOD * 0.001f);
    if (!previously_valid) {
        chassis.d_phi0_error = 0.0f;
        chassis.d_roll_error = 0.0f;
    }
    vmc_feedback_valid = vmc_geometry_valid(&chassis.leg_L.vmc) && vmc_geometry_valid(&chassis.leg_R.vmc) &&
                         isfinite(chassis.leg_L.vmc.forward_kinematics.fk_L0.L0_dot) &&
                         isfinite(chassis.leg_R.vmc.forward_kinematics.fk_L0.L0_dot) &&
                         isfinite(chassis.leg_L.vmc.forward_kinematics.fk_L0.L0_ddot) &&
                         isfinite(chassis.leg_R.vmc.forward_kinematics.fk_L0.L0_ddot) &&
                         isfinite(chassis.leg_L.vmc.forward_kinematics.fk_phi.d_phi0) &&
                         isfinite(chassis.leg_R.vmc.forward_kinematics.fk_phi.d_phi0) &&
                         isfinite(chassis.leg_L.vmc.forward_kinematics.fk_phi.dd_phi0) &&
                         isfinite(chassis.leg_R.vmc.forward_kinematics.fk_phi.dd_phi0) &&
                         isfinite(chassis.d_phi0_error) && isfinite(chassis.d_roll_error);

}

/* =========================== 2. 正动力学变换 =========================== */

void vmc_forward_dynamics(void)
{
    vmc_clear_output();
    if (!vmc_is_valid() || !vmc_geometry_valid(&chassis.leg_L.vmc) ||
        !vmc_geometry_valid(&chassis.leg_R.vmc) ||
        !isfinite(chassis.leg_L.vmc.forward_kinematics.Fxy_set_point.E.Tp_set_point) ||
        !isfinite(chassis.leg_L.vmc.forward_kinematics.Fxy_set_point.E.Fy_set_point) ||
        !isfinite(chassis.leg_R.vmc.forward_kinematics.Fxy_set_point.E.Tp_set_point) ||
        !isfinite(chassis.leg_R.vmc.forward_kinematics.Fxy_set_point.E.Fy_set_point)) {
        vmc_feedback_valid = false;
        return;
    }
    /* =========================== 左腿 =========================== */

        /* =========================== 矩阵 =========================== */
        chassis.leg_L.vmc.forward_kinematics.J_F_to_T.E.x1_1 =
                chassis_physical_config.l1 * cosf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi0 - chassis.leg_L.vmc.forward_kinematics.fk_phi.phi3) * sinf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi1 - chassis.leg_L.vmc.forward_kinematics.fk_phi.phi2)
                / (chassis.leg_L.vmc.forward_kinematics.fk_L0.L0 * sinf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi3 - chassis.leg_L.vmc.forward_kinematics.fk_phi.phi2));

        chassis.leg_L.vmc.forward_kinematics.J_F_to_T.E.x1_2 =
                chassis_physical_config.l1 * sinf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi0 - chassis.leg_L.vmc.forward_kinematics.fk_phi.phi3) * sinf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi1 - chassis.leg_L.vmc.forward_kinematics.fk_phi.phi2)
                / sinf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi3 - chassis.leg_L.vmc.forward_kinematics.fk_phi.phi2);

        chassis.leg_L.vmc.forward_kinematics.J_F_to_T.E.x2_1 =
                chassis_physical_config.l4 * cosf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi0 - chassis.leg_L.vmc.forward_kinematics.fk_phi.phi2) * sinf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi3 - chassis.leg_L.vmc.forward_kinematics.fk_phi.phi4)
                / (chassis.leg_L.vmc.forward_kinematics.fk_L0.L0 * sinf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi3 - chassis.leg_L.vmc.forward_kinematics.fk_phi.phi2));

        chassis.leg_L.vmc.forward_kinematics.J_F_to_T.E.x2_2 = chassis_physical_config.l4 * sinf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi0 - chassis.leg_L.vmc.forward_kinematics.fk_phi.phi2) * sinf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi3 - chassis.leg_L.vmc.forward_kinematics.fk_phi.phi4)
                                                  / sinf(chassis.leg_L.vmc.forward_kinematics.fk_phi.phi3 - chassis.leg_L.vmc.forward_kinematics.fk_phi.phi2);
        /* =========================== T1,T4 =========================== */
        Matrix_multiply(2, 2, chassis.leg_L.vmc.forward_kinematics.J_F_to_T.array,
                        2, 1, chassis.leg_L.vmc.forward_kinematics.Fxy_set_point.array,
                        chassis.leg_L.vmc.forward_kinematics.T1_T4_set_point.array);

    /* =========================== 右腿 =========================== */

        /* =========================== 矩阵 =========================== */
        chassis.leg_R.vmc.forward_kinematics.J_F_to_T.E.x1_1 =
            chassis_physical_config.l1 * cosf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi0 - chassis.leg_R.vmc.forward_kinematics.fk_phi.phi3) * sinf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi1 - chassis.leg_R.vmc.forward_kinematics.fk_phi.phi2)
            / (chassis.leg_R.vmc.forward_kinematics.fk_L0.L0 * sinf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi3 - chassis.leg_R.vmc.forward_kinematics.fk_phi.phi2));

        chassis.leg_R.vmc.forward_kinematics.J_F_to_T.E.x1_2 =
                chassis_physical_config.l1 * sinf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi0 - chassis.leg_R.vmc.forward_kinematics.fk_phi.phi3) * sinf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi1 - chassis.leg_R.vmc.forward_kinematics.fk_phi.phi2)
                / sinf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi3 - chassis.leg_R.vmc.forward_kinematics.fk_phi.phi2);

        chassis.leg_R.vmc.forward_kinematics.J_F_to_T.E.x2_1 =
                chassis_physical_config.l4 * cosf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi0 - chassis.leg_R.vmc.forward_kinematics.fk_phi.phi2) * sinf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi3 - chassis.leg_R.vmc.forward_kinematics.fk_phi.phi4)
                / (chassis.leg_R.vmc.forward_kinematics.fk_L0.L0 * sinf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi3 - chassis.leg_R.vmc.forward_kinematics.fk_phi.phi2));

        chassis.leg_R.vmc.forward_kinematics.J_F_to_T.E.x2_2 = chassis_physical_config.l4 * sinf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi0 - chassis.leg_R.vmc.forward_kinematics.fk_phi.phi2) * sinf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi3 - chassis.leg_R.vmc.forward_kinematics.fk_phi.phi4)
                                                  / sinf(chassis.leg_R.vmc.forward_kinematics.fk_phi.phi3 - chassis.leg_R.vmc.forward_kinematics.fk_phi.phi2);

        /* =========================== T1,T4 =========================== */
        Matrix_multiply(2, 2, chassis.leg_R.vmc.forward_kinematics.J_F_to_T.array,
                        2, 1, chassis.leg_R.vmc.forward_kinematics.Fxy_set_point.array,
                        chassis.leg_R.vmc.forward_kinematics.T1_T4_set_point.array);
    if (!isfinite(chassis.leg_L.vmc.forward_kinematics.T1_T4_set_point.E.T1_set_point) ||
        !isfinite(chassis.leg_L.vmc.forward_kinematics.T1_T4_set_point.E.T4_set_point) ||
        !isfinite(chassis.leg_R.vmc.forward_kinematics.T1_T4_set_point.E.T1_set_point) ||
        !isfinite(chassis.leg_R.vmc.forward_kinematics.T1_T4_set_point.E.T4_set_point)) {
        vmc_feedback_valid = false;
        vmc_clear_output();
    }

}


// 逆解算腿长变化速度、摆角变化速度
static void vmc_inverse_kinematics(VMC *vmc,
                                   float w1,
                                   float w4,
                                   const ChassisPhysicalConfig *chassis_physical_config) {
    if (vmc == NULL) {
        return;
    }
    vmc->inverse_kinematics.W_fdb.E.w1_fdb = w1;
    vmc->inverse_kinematics.W_fdb.E.w4_fdb = w4;

    vmc->inverse_kinematics.J_w_to_v.E.x1_1 =  -chassis_physical_config->l1 * sinf(vmc->forward_kinematics.fk_phi.phi0 - vmc->forward_kinematics.fk_phi.phi3) * sinf(vmc->forward_kinematics.fk_phi.phi1 - vmc->forward_kinematics.fk_phi.phi2)
                                               / sinf(vmc->forward_kinematics.fk_phi.phi2 - vmc->forward_kinematics.fk_phi.phi3);


    vmc->inverse_kinematics.J_w_to_v.E.x1_2 = -chassis_physical_config->l4 * sinf(vmc->forward_kinematics.fk_phi.phi0 - vmc->forward_kinematics.fk_phi.phi2) * sinf(vmc->forward_kinematics.fk_phi.phi3 - vmc->forward_kinematics.fk_phi.phi4)
                                              / sinf(vmc->forward_kinematics.fk_phi.phi2 - vmc->forward_kinematics.fk_phi.phi3);


    vmc->inverse_kinematics.J_w_to_v.E.x2_1 = -chassis_physical_config->l1 * cosf(vmc->forward_kinematics.fk_phi.phi0 - vmc->forward_kinematics.fk_phi.phi3) * sinf(vmc->forward_kinematics.fk_phi.phi1 - vmc->forward_kinematics.fk_phi.phi2)
                                              / (vmc->forward_kinematics.fk_L0.L0 * sinf(vmc->forward_kinematics.fk_phi.phi2 - vmc->forward_kinematics.fk_phi.phi3));


    vmc->inverse_kinematics.J_w_to_v.E.x2_2 = -chassis_physical_config->l4 * cosf(vmc->forward_kinematics.fk_phi.phi0 - vmc->forward_kinematics.fk_phi.phi2) * sinf(vmc->forward_kinematics.fk_phi.phi3 - vmc->forward_kinematics.fk_phi.phi4)
                                              / (vmc->forward_kinematics.fk_L0.L0 * sinf(vmc->forward_kinematics.fk_phi.phi2 - vmc->forward_kinematics.fk_phi.phi3));

    vmc->inverse_kinematics.V_fdb.E.last_d_L0_fdb = vmc->inverse_kinematics.V_fdb.E.d_L0_fdb;

    Matrix_multiply(2, 2, vmc->inverse_kinematics.J_w_to_v.array,
                    2, 1, vmc->inverse_kinematics.W_fdb.array,
                    vmc->inverse_kinematics.V_fdb.array);


    vmc->inverse_kinematics.V_fdb.E.dd_L0_fdb = (vmc->inverse_kinematics.V_fdb.E.d_L0_fdb - vmc->inverse_kinematics.V_fdb.E.last_d_L0_fdb) / (CHASSIS_PERIOD * 0.001f);
}

// 逆解算出虚拟力矩和沿腿方向支持力
static void vmc_inverse_dynamics(VMC *vmc,
                                 float T1, // phi1
                                 float T4, // phi4
                                 const ChassisPhysicalConfig *chassis_physical_config) {
    if (vmc == NULL) {
        return;
    }
    vmc->inverse_kinematics.T1_T4_fdb.E.T1_fdb = T1;
    vmc->inverse_kinematics.T1_T4_fdb.E.T4_fdb = T4;

    vmc->inverse_kinematics.J_T_to_F.E.x1_1 =
            vmc->forward_kinematics.fk_L0.L0 * sinf(vmc->forward_kinematics.fk_phi.phi0 - vmc->forward_kinematics.fk_phi.phi2)
            / (chassis_physical_config->l1
               * sinf(vmc->forward_kinematics.fk_phi.phi1 - vmc->forward_kinematics.fk_phi.phi2));

    vmc->inverse_kinematics.J_T_to_F.E.x1_2 =
            vmc->forward_kinematics.fk_L0.L0 * sinf(vmc->forward_kinematics.fk_phi.phi0 - vmc->forward_kinematics.fk_phi.phi3)
            / (chassis_physical_config->l4
               * sinf(vmc->forward_kinematics.fk_phi.phi4 - vmc->forward_kinematics.fk_phi.phi3));

    vmc->inverse_kinematics.J_T_to_F.E.x2_1 = cosf(vmc->forward_kinematics.fk_phi.phi0 - vmc->forward_kinematics.fk_phi.phi2)
                                              / (chassis_physical_config->l1 * sinf(vmc->forward_kinematics.fk_phi.phi2 - vmc->forward_kinematics.fk_phi.phi1));

    vmc->inverse_kinematics.J_T_to_F.E.x2_2 = cosf(vmc->forward_kinematics.fk_phi.phi0 - vmc->forward_kinematics.fk_phi.phi3)
                                              / (chassis_physical_config->l4 * sinf(vmc->forward_kinematics.fk_phi.phi3 - vmc->forward_kinematics.fk_phi.phi4));


    Matrix_multiply(2, 2, vmc->inverse_kinematics.J_T_to_F.array,
                    2, 1, vmc->inverse_kinematics.T1_T4_fdb.array,
                    vmc->inverse_kinematics.Fxy_fdb.array);
}

// 计算竖直方向支持力
static void fn_cal(Leg *leg, float body_az, const ChassisPhysicalConfig *chassis_physical_config) {

    if (leg == NULL) {
        return;
    }

    // 用逆解算的数据计算
    float P = leg->vmc.inverse_kinematics.Fxy_fdb.E.Fy_fdb * cosf(leg->state_variable_feedback.theta)
              + leg->vmc.inverse_kinematics.Fxy_fdb.E.Tp_fdb * sinf(leg->state_variable_feedback.theta) / leg->vmc.forward_kinematics.fk_L0.L0;

    float wheel_az = body_az - leg->vmc.inverse_kinematics.V_fdb.E.dd_L0_fdb * cosf(leg->state_variable_feedback.theta)
                     + 2.0f * leg->vmc.inverse_kinematics.V_fdb.E.d_L0_fdb * leg->state_variable_feedback.theta_dot
                       * sinf(leg->state_variable_feedback.theta)
                     + leg->vmc.forward_kinematics.fk_L0.L0 * leg->state_variable_feedback.theta_ddot
                       * sinf(leg->state_variable_feedback.theta)
                     + leg->vmc.forward_kinematics.fk_L0.L0 * leg->state_variable_feedback.theta_dot
                       * leg->state_variable_feedback.theta_dot * cosf(leg->state_variable_feedback.theta);


    leg->Fn = P + chassis_physical_config->wheel_weight * (GRAVITY + wheel_az);

}
/** 逆解算计算腿部支撑力 **/
void calculate_f(void)
{
    chassis.leg_L.Fn = 0.0f;
    chassis.leg_R.Fn = 0.0f;
    if (!vmc_is_valid()) {
        return;
    }
    VMC *legs[2] = {&chassis.leg_L.vmc, &chassis.leg_R.vmc};
    for (int i = 0; i < 2; i++) {
        const FKPhi *phi = &legs[i]->forward_kinematics.fk_phi;
        if (!vmc_geometry_valid(legs[i]) ||
            fabsf(sinf(phi->phi1 - phi->phi2)) <= VMC_MIN_SIN ||
            fabsf(sinf(phi->phi4 - phi->phi3)) <= VMC_MIN_SIN) {
            vmc_feedback_valid = false;
            return;
        }
    }
    for (int i = 0; i < 4; i++) {
        if (!isfinite(joint[i].torque) || !isfinite(joint[i].angular_vel)) {
            vmc_feedback_valid = false;
            return;
        }
    }
    // 计算左腿支撑力
    vmc_inverse_kinematics(&chassis.leg_L.vmc,joint[LB].angular_vel,joint[LF].angular_vel,&chassis_physical_config);
    vmc_inverse_dynamics(&chassis.leg_L.vmc,
                         -joint[LB].torque,
                         -joint[LF].torque,
                         &chassis_physical_config);

    fn_cal(&chassis.leg_L, chassis.imu_reference.robot_az, &chassis_physical_config);

    // 计算右腿支撑力
    vmc_inverse_kinematics(&chassis.leg_R.vmc,-joint[RB].angular_vel,-joint[RF].angular_vel,&chassis_physical_config);
    vmc_inverse_dynamics(&chassis.leg_R.vmc,
                         joint[RB].torque,
                         joint[RF].torque,
                         &chassis_physical_config);

    fn_cal(&chassis.leg_R, chassis.imu_reference.robot_az, &chassis_physical_config);
    if (!isfinite(chassis.leg_L.Fn) || !isfinite(chassis.leg_R.Fn)) {
        chassis.leg_L.Fn = 0.0f;
        chassis.leg_R.Fn = 0.0f;
        vmc_feedback_valid = false;
    }

}
/*******************************************************************************
 *                                     VMC                                     *
 *******************************************************************************/
