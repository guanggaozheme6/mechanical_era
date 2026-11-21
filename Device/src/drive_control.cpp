/**
 ******************************************************************************
 * @file           : drive_control.cpp
 * @brief          : 麦轮混控与底盘按键映射实现（Device 层）
 ******************************************************************************
 */

/* Includes ------------------------------------------------------------------*/
#include "drive_control.hpp"

/* Private functions ---------------------------------------------------------*/
namespace {

/**
 * @brief 取绝对值
 * @param value 输入
 * @return |value|
 */
int magnitude(int value) { return value < 0 ? -value : value; }

/**
 * @brief 四舍五入到整数占空比
 * @param value 输入值
 * @return 最近的整数（0.5 远离零）
 */
int round_to_int(float value) { return static_cast<int>(value < 0.0F ? value - 0.5F : value + 0.5F); }

// 各轮在混控里的横向符号，下标是 wheel[] 的轮序（左前、右前、左后、右后）。
constexpr int kStrafeCoefficient[4] = {1, -1, -1, 1};

/**
 * @brief 编译期校验串扰系数
 * @details b = tan(θ)，机械偏角不可能超过 ±11°，超了就是填错（多半是把角度当 b 填了）。
 * @return 配置合法返回 true
 */
constexpr bool valid_crosstalk() {
    for (unsigned i = 0; i < 4; ++i) {
        if (car_config::kCrosstalkGain[i] < -0.2F || car_config::kCrosstalkGain[i] > 0.2F) {
            return false;
        }
    }
    return true;
}
static_assert(valid_crosstalk(), "Crosstalk gain is tan(toe), keep it within +/-0.2");

/**
 * @brief 编译期校验轮位与极性配置
 * @details 每个轮位只能出现一次，极性只能是 ±1。
 * @return 配置合法返回 true
 */
constexpr bool valid_configuration() {
    unsigned seen = 0;
    for (unsigned i = 0; i < 4; ++i) {
        const unsigned wheel = static_cast<unsigned>(car_config::kMotorWheel[i]);
        if (wheel >= 4 || (seen & (1U << wheel)) ||
            (car_config::kMotorPolarity[i] != 1 && car_config::kMotorPolarity[i] != -1)) {
            return false;
        }
        seen |= 1U << wheel;
    }
    return seen == 15U;
}
static_assert(valid_configuration(), "Assign every wheel once and use polarity +1/-1");

/**
 * @brief 底盘摇杆换算：0..255 → -100..100，含死区与半轴归一化
 * @param value 摇杆原始值
 * @param invert 是否反转极性
 * @return -100..100 的占空比
 */
int axis(uint8_t value, bool invert) {
    const int delta = static_cast<int>(value) - 128;
    const int distance = magnitude(delta);
    if (distance <= car_config::kAxisDeadzone) {
        return 0;
    }
    const int full_scale = delta < 0 ? 128 : 127;
    int scaled = (distance - car_config::kAxisDeadzone) * car_config::kMaxDutyPercent /
                 (full_scale - car_config::kAxisDeadzone);
    if (delta < 0) {
        scaled = -scaled;
    }
    return invert ? -scaled : scaled;
}
} // namespace

/* Exported functions --------------------------------------------------------*/

/**
 * @brief 麦轮逆运动学混控
 * @details 先按轮序算理想逆解，再按每轮安装偏角做串扰修正，归一化到峰值不超过
 *          kMaxDutyPercent，最后按轮位映射与极性输出。
 * @param forward 前进分量
 * @param strafe 向右平移分量
 * @param rotation 顺时针自转分量（差速量，不是角速度）
 * @param layout 麦轮布局，决定横向符号
 * @return 四路电机占空比
 */
DriveCommand mix_drive(int forward, int strafe, int rotation, car_config::MecanumLayout layout) {
    // O 型与 X 型的横向滚子方向相反。轮序为左前、右前、左后、右后。
    // 旋转指令仍表示归一化的左右差速量，不是角速度。
    if (layout == car_config::MecanumLayout::O) {
        strafe = -strafe;
    }
    int wheel[4] = {forward + strafe + rotation, forward - strafe - rotation,
                    forward - strafe + rotation, forward + strafe - rotation};
    // 装歪 θ 的轮子，真实滚动方向是 R(θ)u，横移会在它上面多投影出 b·(strafe − c·forward)
    // （b = tanθ，c 是该轮的横向符号）。预先把这份加回去，四轮合起来才是要的那个速度；
    // b 全 0 时不进循环，输出与未加这一项逐位相同。
    for (unsigned i = 0; i < 4; ++i) {
        const float gain = car_config::kCrosstalkGain[i];
        if (gain == 0.0F) {
            continue;
        }
        const unsigned wheel_index = static_cast<unsigned>(car_config::kMotorWheel[i]);
        const float crosstalk =
            gain * static_cast<float>(strafe - kStrafeCoefficient[wheel_index] * forward);
        wheel[wheel_index] += round_to_int(crosstalk);
    }
    int peak = car_config::kMaxDutyPercent;
    for (int speed : wheel) {
        if (magnitude(speed) > peak) {
            peak = magnitude(speed);
        }
    }
    DriveCommand result{};
    for (unsigned i = 0; i < 4; ++i) {
        result.motor[i] = wheel[static_cast<unsigned>(car_config::kMotorWheel[i])] *
                          car_config::kMaxDutyPercent / peak * car_config::kMotorPolarity[i];
    }
    return result;
}

/**
 * @brief 手柄 → 底盘指令
 * @details 左摇杆平移、肩键 L1/R1 自转。方向键已改给腕部（v0.4），
 *          所以没有按钮备份平移。这里只挡断线，停车判定（急停 latch + 断线）
 *          的唯一真值在 mode_control。
 * @param frame 解码后的手柄帧
 * @return 四路电机占空比；断线时全零
 */
DriveCommand drive_from_ps2(const Ps2Frame &frame) {
    if (!frame.connected) {
        return {};
    }
    const int forward = frame.analog ? axis(frame.left_y, true) : 0;
    const int strafe = frame.analog ? axis(frame.left_x, false) : 0;
    // L1 逆时针 / R1 顺时针自转；两键同按相抵为 0（扳机 L2/R2 归夹爪，不再参与底盘）。
    const int rotation =
        (static_cast<int>(ps2_pressed(frame, Ps2Button::R1)) -
         static_cast<int>(ps2_pressed(frame, Ps2Button::L1))) *
        car_config::kRotateDutyPercent;
    return mix_drive(forward, strafe, rotation);
}
