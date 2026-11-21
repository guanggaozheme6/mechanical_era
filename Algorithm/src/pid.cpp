/**
 ******************************************************************************
 * @file           : pid.cpp
 * @brief          : 纯 PID 控制器实现（Algorithm 层）
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "pid.hpp"

/* Private functions ---------------------------------------------------------*/
namespace {

/**
 * @brief 标量限幅
 * @param value 输入值
 * @param lower 下限
 * @param upper 上限
 * @return 限幅后的值
 */
float clamp(float value, float lower, float upper) {
    return value < lower ? lower : (value > upper ? upper : value);
}

} // namespace

/* Exported functions --------------------------------------------------------*/

/**
 * @brief 配置增益与限幅，并把积分清零
 * @param pid 控制器实例
 * @param kp 比例增益
 * @param ki 积分增益
 * @param integral_limit 积分限幅
 * @param output_min 输出下限
 * @param output_max 输出上限
 */
void pid_configure(Pid &pid, float kp, float ki, float integral_limit, float output_min,
                   float output_max) {
    pid.kp = kp;
    pid.ki = ki;
    pid.integral_limit = integral_limit;
    pid.output_min = output_min;
    pid.output_max = output_max;
    pid.integral = 0.0F;
}

/**
 * @brief 清积分
 * @param pid 控制器实例
 */
void pid_reset(Pid &pid) { pid.integral = 0.0F; }

/**
 * @brief 推一拍
 * @details 先算候选积分并限幅，再算输出并限幅；只有没饱和才把候选积分写回。
 * @param pid 控制器实例
 * @param error 当前误差
 * @param dt_s 采样周期（秒）
 * @param feedforward 前馈量，与 P、I 两项相加后一起参与限幅
 * @return 限幅到 [output_min, output_max] 的输出
 */
float pid_update(Pid &pid, float error, float dt_s, float feedforward) {
    const float candidate_integral =
        clamp(pid.integral + error * dt_s, -pid.integral_limit, pid.integral_limit);
    const float requested = pid.kp * error + pid.ki * candidate_integral + feedforward;
    const float output = clamp(requested, pid.output_min, pid.output_max);
    // 只有没饱和才采纳这次积分，避免积分项把输出顶在限幅上退不回来。
    if (requested == output) {
        pid.integral = candidate_integral;
    }
    return output;
}
