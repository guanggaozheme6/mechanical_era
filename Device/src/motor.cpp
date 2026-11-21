/**
 ******************************************************************************
 * @file           : motor.cpp
 * @brief          : 四路电机速度闭环实现（Device 层）
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "motor.hpp"
#include "encoder.hpp"
#include "pid.hpp"
#include "main.h"

/* Private typedef -----------------------------------------------------------*/
namespace {

constexpr uint32_t kUpdateMs = 10;        // 最小推进间隔
constexpr uint32_t kMaxDtMs = 50;         // dt 上限：主循环卡顿时积分不许跳步
constexpr uint32_t kEncoderStallMs = 300; // 无计数多久判堵转
// 100% 目标速度对应每个 10 ms 控制周期的编码器计数。实车可在此处统一调速。
constexpr float kTicksAtFullSpeed = 20.0F;

// 编码器增量的一阶低通系数（EMA）：filtered = α·ticks + (1−α)·filtered。
// 1 tick 的量化跳变经 Kp 会直接变成占空比抖动；先滤再进 PID，比加 Kd 便宜，
// 也不会像误差微分那样把噪声一起放大。
constexpr float kTicksFilterAlpha = 0.4F;

// PID 参数属于电机本体，不属于算法层：换底盘只改这几个数。
// 满速只有 20 tick，Kp 就是「每 1 tick 误差给多少占空比」：Kp=3 时 1 tick 就是 3%，
// 对编码器抖动过于敏感，取 1.5%（误差小的时候靠 Ki 补）。
constexpr float kProportionalGain = 1.5F;
constexpr float kIntegralGain = 8.0F;
constexpr float kIntegralLimit = 12.5F;
constexpr float kOutputMaxPercent = 100.0F;

// 加速度前馈：目标转速的差分（tick/s）乘此增益直接叠加到占空比，单位 %/(tick/s)。
// 满速阶跃（0→20 tick 落在一个 10 ms 周期内）约给 10% 提前量；只对目标求差分。
constexpr float kFeedForwardGain = 0.005F;

/**
 * @brief 单路电机的闭环状态
 */
struct Motor {
    Pid pid;                  // Algorithm 层的纯 PID
    uint32_t last_motion_ms = 0; // 最近一次编码器有变化的时刻（堵转判定）
    int previous_target = 0;     // 上一拍目标（起步/换向时清积分）
    int target = 0;
    int encoder_ticks = 0;
    float filtered_ticks = 0.0F;         // 编码器增量的一阶低通值（真正进 PID 的反馈）
    float previous_desired_ticks = 0.0F; // 上一拍目标转速（前馈差分用）
    bool stalled = false;
    int output = 0;
};

Motor g_motor[4];
uint32_t g_last_update_ms = 0;

/**
 * @brief 取绝对值
 * @param value 输入
 * @return |value|
 */
int magnitude(int value) { return value < 0 ? -value : value; }

/**
 * @brief 推进单路电机一个控制周期
 * @details 停车 → 清积分；起步/换向 → 重新计堵转与积分；堵转 → 输出 0 并置标志；
 *          正常 → 编码器增量先过 EMA、目标转速差分作前馈，再 PID 推一拍并按目标符号输出。
 * @param index 电机序号 0..3
 * @param target 目标占空比（-100..100）
 * @param now_ms 当前毫秒时基
 * @param dt_s 本次推进的真实间隔（秒），由调用方按实际时基算出
 * @return 该路实际输出占空比（-100..100）
 */
int update_one(unsigned index, int target, uint32_t now_ms, float dt_s) {
    Motor &motor = g_motor[index];
    const int ticks = magnitude(encoder::delta_ticks(index));
    motor.target = target;
    motor.encoder_ticks = ticks;

    if (target == 0) {
        pid_reset(motor.pid);
        motor.previous_target = 0;
        motor.filtered_ticks = 0.0F;
        motor.previous_desired_ticks = 0.0F;
        motor.output = 0;
        motor.stalled = false;
        motor.last_motion_ms = now_ms;
        return 0;
    }
    if (motor.previous_target == 0 || (target < 0) != (motor.previous_target < 0)) {
        // 从停车起步或换向时，重新开始堵转计时和积分；旧方向的滤波值也已失效。
        pid_reset(motor.pid);
        motor.filtered_ticks = 0.0F;
        motor.previous_desired_ticks = 0.0F;
        motor.last_motion_ms = now_ms;
        motor.stalled = false;
    }
    motor.previous_target = target;
    if (ticks != 0) {
        motor.last_motion_ms = now_ms;
    }
    if (now_ms - motor.last_motion_ms >= kEncoderStallMs) {
        pid_reset(motor.pid);
        motor.filtered_ticks = 0.0F;
        motor.output = 0;
        motor.stalled = true;
        return 0;
    }

    // 反馈先过低通：量化跳变不直接砸到 Kp 上。
    motor.filtered_ticks = kTicksFilterAlpha * static_cast<float>(ticks) +
                           (1.0F - kTicksFilterAlpha) * motor.filtered_ticks;
    const float desired_ticks = magnitude(target) * kTicksAtFullSpeed / 100.0F;
    // 前馈只看目标转速的差分（加速度），不看误差微分：不放大测量噪声。
    const float target_accel = (desired_ticks - motor.previous_desired_ticks) / dt_s;
    motor.previous_desired_ticks = desired_ticks;
    const float error = desired_ticks - motor.filtered_ticks;
    const float feedforward = target_accel * kFeedForwardGain;
    const float output = pid_update(motor.pid, error, dt_s, feedforward);
    motor.output = static_cast<int>(output + 0.5F);
    motor.stalled = false;
    return target < 0 ? -motor.output : motor.output;
}

} // namespace

/* Exported functions --------------------------------------------------------*/

/**
 * @brief 初始化四路编码器与 PID 参数
 * @note 由 init_outputs() 调用，必须先于任何 motor_update()。
 */
void motor_init() {
    encoder::init();
    const uint32_t now_ms = HAL_GetTick();
    for (auto &motor : g_motor) {
        pid_configure(motor.pid, kProportionalGain, kIntegralGain, kIntegralLimit, 0.0F,
                      kOutputMaxPercent);
        motor.last_motion_ms = now_ms;
    }
    g_last_update_ms = now_ms - kUpdateMs;
}

/**
 * @brief 推一拍闭环（10 ms 周期）
 * @details 周期间隔内沿用上一拍输出，方向跟随当前目标。
 * @param target 四路目标占空比（-100..100）
 * @param now_ms 当前毫秒时基
 * @return 四路要写进 PWM 的占空比
 */
DriveCommand motor_update(const DriveCommand &target, uint32_t now_ms) {
    DriveCommand output{};
    const uint32_t elapsed_ms = now_ms - g_last_update_ms;
    if (elapsed_ms < kUpdateMs) {
        // 周期间隔内沿用上一次的输出，方向跟随当前目标。
        for (unsigned i = 0; i < 4; ++i) {
            output.motor[i] = target.motor[i] == 0
                                  ? 0
                                  : (target.motor[i] < 0 ? -g_motor[i].output
                                                         : g_motor[i].output);
        }
        return output;
    }
    g_last_update_ms = now_ms;
    // dt 用真实间隔：主循环 HAL_Delay(1) 有抖动、换向等待的 2 ms 也会插进来。
    // 固定按 10 ms 积分会让积分项系统性偏小，这里钳住上限，卡顿时不至于积分跳步。
    const float dt_s = static_cast<float>(elapsed_ms > kMaxDtMs ? kMaxDtMs : elapsed_ms) / 1000.0F;
    for (unsigned i = 0; i < 4; ++i) {
        output.motor[i] = update_one(i, target.motor[i], now_ms, dt_s);
    }
    return output;
}

/**
 * @brief 查询某路电机的闭环状态
 * @param motor 电机序号 0..3
 * @return 状态快照；越界返回默认值
 */
MotorStatus motor_status(unsigned motor) {
    if (motor >= 4) {
        return {};
    }
    const Motor &state = g_motor[motor];
    return {state.target, state.encoder_ticks, state.output, state.stalled};
}
