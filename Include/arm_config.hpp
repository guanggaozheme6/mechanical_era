/**
 ******************************************************************************
 * @file           : arm_config.hpp
 * @brief          : 机械臂参数的唯一真值（几何、限位、工作区、速度、中立位）
 ******************************************************************************
 */

/* Define to prevent recursive inclusion -------------------------------------*/
#pragma once

// 这里的每个数字都是"标定后该改的地方"，算法文件里不再出现任何硬编码数值。
//
// 注意：C++14（CMakeLists.txt 的 CXX_STANDARD 14 + CXX_EXTENSIONS OFF）不能用
// designated initializers（.field = x 是 C++20）。只能按声明顺序位置初始化，
// 所以字段顺序就是初始化顺序，以后只准在末尾追加。
//
// 本文件只装数值 + 编译期自检，不放任何逻辑。
//
// v0.4 起固件里**没有预设姿态表**：只剩一个中立位（kNeutralPose），按键不再绑坐标。
// 那 8 条规划坐标留在 sim/index.html 里当挑点工具（见 sim/README §9），不进固件。

/* Includes ------------------------------------------------------------------*/
#include "arm_joint.hpp"
#include "arm_kinematics.hpp"

namespace arm_config {

/* Exported constants --------------------------------------------------------*/

/**
 * @brief 两端各退的安全余量（度）
 * @details 「顶住结构后回退 3°」是 v0.2 起定下的标定约定；这里把它提前写进配置，
 *          重烧固件、换舵机都不会再退回到「一格余量都没有」的老值。
 * @note 现在只给 θ2 用（舵机自身 180° 行程两端各退 3°）；θ1 两端已改成策略限位 30°/120°。
 * @note 改它之前跑 node sim/verify/struct_limit.js：会重算内半径、弧带厚度与中立位余量。
 */
constexpr float kStopBackoffDeg = 3.0F;

/**
 * @brief 大臂两端限位（**策略**约束）
 * @details 30° ~ 120°：压在胸前一段，不往底盘贴、也不翻到头顶后方。
 *          percent 范围 = (30−90)/0.9 ~ (120−90)/0.9 = **−66.7% ~ +33.3%**，只用了 100% 行程。
 * @note percent = 0 仍是 90°（竖直）—— zero_deg 是标定值，不随限位移动。
 * @note 底盘接触角那套（asin(1/14)=4.10° + 3° 余量）已经删掉：30° 的下限比它保守得多，
 *       那组常量留着只会误导。结构接触判据本体仍在 sim/collide.js（页面用）。
 */
constexpr float kShoulderMinDeg = 30.0F;
constexpr float kShoulderMaxDeg = 120.0F;

/** @brief 工具段：腕点 → 夹爪尖（mm，与 sim 的 `geom.toolMm` 同一个数） */
constexpr float kToolMm = 128.35F;

/** @brief 抓取点深度（mm，0 = IK 末端就是夹爪尖，不再沿爪长取点） */
constexpr float kGraspMm = 0.0F;

/**
 * @brief 几何模型
 * @details **与仿真页同一套**：L2 = 40.08 腕点连杆 + 128.35 工具 = **168.43**（共线合并），
 *          抓取深度取 0 ⇒ IK 的末端就是夹爪尖。
 *          大臂 θ1 ∈ [30.00°, 120.00°]（两端策略限位），zero 90° = 竖直；
 *          小臂 θ2 ∈ [−42°, +132°]，zero 45° = 半折。
 *          小臂的 3° 余量是舵机自身 180° 行程（D-1）。
 *          小臂行程不对称：以伸直为基准，前（超伸侧）只有 42°，后（折叠侧）132°。
 *          两路跨度 90° / 174°（= 100% / 193.3% 行程），一格行程 0.9°。
 * @warning L2 从 40.08 变成 168.43 以后，可达域变成 r ∈ [230.59, 244.43] 的一条**窄环**
 *          （内半径 230.59 是肘 −42° 顶出来的）。所以中立位必须搬到环上，(105.2, 38.3) 已经不够。
 * @note θ1 的 zero 不再是行程中点（中点 75°），所以 `zero_at_mid` 只对 θ2 成立；
 *       要保证的是「percent = 0 仍落在 90° 竖直」，见文件末尾的 assert。
 */
constexpr arm_kinematics::Model kGeom = {
    76.0F, 168.43F, // L1 大臂 / L2 = 40.08 腕点连杆 + 128.35 工具（共线）
    {90.0F, 0.9F, kShoulderMinDeg, kShoulderMaxDeg}, // shoulder: zero / deg% / min=30 / max=120
    {45.0F, 0.9F, -45.0F + kStopBackoffDeg, // elbow: zero / deg% / min = −42.00
     135.0F - kStopBackoffDeg},             //        max = +132.00
    +1,                                     // elbow_sign = +1 高肘（上吊）构型
};

/**
 * @brief zero_deg 是否正好落在行程中点
 * @details 行程百分比是对称的（±100），所以只有 zero 在中点时「退余量」才不改变 percent=0
 *          的物理位置；重心不在这条上的话，上电中位、中立位百分比、摇杆零速全都要重算。
 * @param calib 该关节的标定
 * @return true 表示中点与 zero 的差小于 1e-3°
 */
constexpr bool zero_at_mid(const arm_kinematics::JointCalib &calib) {
    const float mid = 0.5F * (calib.range_min_deg + calib.range_max_deg);
    const float diff = mid - calib.zero_deg;
    return diff < 1.0e-3F && diff > -1.0e-3F;
}

/**
 * @brief 角度跨度是否还在舵机行程以内
 * @param calib 该关节的标定
 * @return true 表示 (max−min)/deg_per_percent ≤ 200%
 */
constexpr bool span_within_travel(const arm_kinematics::JointCalib &calib) {
    return calib.deg_per_percent == 0.0F
               ? false
               : (calib.range_max_deg - calib.range_min_deg) / calib.deg_per_percent <= 200.0F;
}

/**
 * @brief 内半径是否合理
 * @details 内半径 |L1-L2| 太小会让折叠区数值病态（r→0 时方向不可分辨）。
 * @note 下限 10 mm：|L1−L2| 小于此值时折叠区的方向不可分辨。
 */
constexpr bool inner_radius_ok() {
    const float diff = kGeom.upper_mm > kGeom.fore_mm ? kGeom.upper_mm - kGeom.fore_mm
                                                      : kGeom.fore_mm - kGeom.upper_mm;
    return diff > 10.0F;
}

/**
 * @brief 四路舵机的通道角色
 * @note 全工程唯一一处定义；0/1 参与解算，2/3 不参与。
 */
constexpr unsigned kServoCount = arm_joint::kChannelCount;
constexpr unsigned kShoulderServo = 0U; // 大臂，参与解算
constexpr unsigned kElbowServo = 1U;    // 小臂，参与解算
constexpr unsigned kGripperServo = 2U;  // 夹爪松紧，不参与解算
constexpr unsigned kWristServo = 3U;    // 腕 roll，不参与解算

/**
 * @brief 角度 → 行程百分比
 * @details 限位只存角度，百分比由本函数在编译期派生，避免两套限位漂移。
 * @param calib 该关节的标定
 * @param deg 连杆角（度）
 * @return 行程百分比；deg_per_percent 为 0 时返回 0
 */
constexpr float percent_of(const arm_kinematics::JointCalib &calib, float deg) {
    // C++14 constexpr 里只能用四则运算（不能调 std::），所以这里自己防零除。
    return calib.deg_per_percent == 0.0F ? 0.0F : (deg - calib.zero_deg) / calib.deg_per_percent;
}

/**
 * @brief 四路行程限位（由角度限位派生）
 * @note 改角度限位就不用再改百分比；1% 约 0.9°。
 */
constexpr arm_joint::Limits kJointLimits[kServoCount] = {
    // 1% ≈ 0.9°：角度限位 → 行程百分比，改角度就不用再改百分比
    {percent_of(kGeom.shoulder, kGeom.shoulder.range_min_deg),
     percent_of(kGeom.shoulder, kGeom.shoulder.range_max_deg)},
    {percent_of(kGeom.elbow, kGeom.elbow.range_min_deg),
     percent_of(kGeom.elbow, kGeom.elbow.range_max_deg)},
    {-100.0F, 100.0F}, // 夹爪：无几何约束，全行程
    {-100.0F, 100.0F}, // 腕 roll：全行程
};

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 笛卡尔工作区（矩形，第一级钳位）
 * @details 穿肩轴、力矩过大、折叠死区都靠这四个边界挡掉；够不着由 IK 的圆环钳位负责。
 */
struct Workspace {
    float x_min_mm;
    float x_max_mm;
    float y_min_mm;
    float y_max_mm;
};

/**
 * @brief 笛卡尔工作区实例
 * @details **跟仿真页一致**：到达域是 r ∈ [230.59, 244.43] 的一条窄环（L2 合并工具后，肘 −42° 顶出内半径），
 *          矩形只负责挡掉不该去的地方（地面 y < −1、超伸展区），框内够不着由 solve_xy 的圆环钳位
 *          投影到环带上，所以这里是"软边界"。
 * @note 跨肩轴（x_min < 0）是允许的：θ1 放开到 120° 以后末端可以去车身后上方。
 * @note 要更大的平面工作区只能放开小臂前侧行程或换连杆，加矩形没用。
 *       TBD-11：实物工位摆好后，按实际抓取点再往里缩一次。
 */
constexpr Workspace kWorkspace = {-207.0F, 234.0F, -1.0F, 243.0F};

/**
 * @brief 速度与手感参数
 * @note 字段顺序 = 位置初始化顺序，只在末尾追加。
 */
struct Motion {
    float cart_speed_mm_per_second;     // 右摇杆满偏时的末端速度
    float slew_percent_per_second;      // 关节插值限速（回中立位 / 追目标）
    float settle_percent;               // at_target 容差
    float sag_mm_per_100mm;             // 水平位下垂预补偿，0 = 关闭
    unsigned max_elapsed_ms;            // 单帧最大积分步长（主循环卡顿保护）
    int jog_percent_per_second[4];      // 夹爪/腕的满杆 jog 速度（轴 0/1 白名单禁止，值为占位）
    float stick_damping_mm_per_percent; // 摇杆关节兜底的阻尼 λ（mm/%）：越小越跟手，奇异区越抖
    float stick_box_tol_mm;             // 矩形当墙的线性化残差容差（mm）：法向剔除会残留这个量
};

/**
 * @brief 速度与手感实例
 * @note slew 600 %/s 是配 120 mm/s 的（4 倍余量算出来 509）；sag 默认 0 = 关闭（见风险表 R-1）。
 */
constexpr Motion kMotion = {
    120.0F,               // cart_speed_mm_per_second（满杆 120 mm/s；原 50 太钝）
    600.0F,               // slew_percent_per_second（配 120 mm/s，4 倍余量 509 → 600）
    1.0F,                 // settle_percent
    0.0F,                 // sag：默认关闭，见风险表
    100U,                 // max_elapsed_ms
    {150, 150, 600, 400}, // jog: 肩/肘（占位）/夹爪 600 腕 400 %/s（原 200/150 太钝）
    0.2F,                 // stick_damping：仿真实测 0.2 → 抖动 0.061 mm/帧²（0.02 时 3.08）
    0.02F,                // stick_box_tol：舵机一个步进 2.6 mm 的 1%，刚好盖住线性化残差
};

/**
 * @brief slew 余量是否够
 * @details 最坏情况（r=60 mm、末端 50 mm/s）实算需要约 53 %/s，这里要求 4 倍余量，
 *          否则末端精调会跟不上摇杆。
 */
constexpr bool slew_ok() {
    const float needed = kMotion.cart_speed_mm_per_second / 60.0F * arm_kinematics::kRadToDeg /
                         kGeom.shoulder.deg_per_percent;
    return kMotion.slew_percent_per_second > needed * 4.0F;
}

/**
 * @brief 一个腕点坐标（mm，原点在肩轴）
 * @note 固件里唯一的「目标姿态」就是中立位；v0.4 起不再有带 gripper/wrist 的预设表。
 */
struct Point {
    float x_mm;
    float y_mm;
};

/**
 * @brief 中立位（Start 的目标，也是上电点）
 * @details 必须等于 `arm_pose.cpp` 的 `kZeroPercent{-51.3, -88.3}` 的 FK，否则按 Start 第一帧会跳。
 * @note (221, 80)：r = 235.0 mm，落在 [230.59, 244.43] 的环带里（离内外边界 4.4 / 9.4 mm），
 *       对应 θ1 = 43.9°、θ2 = −34.5°。迁到工具模型（L2=168.43）后 (105.2, 38.3) 已在死区里。
 */
constexpr Point kNeutralPose = {221.0F, 80.0F};

/**
 * @brief 中立位是否落在工作区矩形内
 * @details 上电自检的一半；IK 的另一半（可达 / 限位）在运行期做。
 */
constexpr bool neutral_in_area() {
    return kNeutralPose.x_mm >= kWorkspace.x_min_mm && kNeutralPose.x_mm <= kWorkspace.x_max_mm &&
           kNeutralPose.y_mm >= kWorkspace.y_min_mm && kNeutralPose.y_mm <= kWorkspace.y_max_mm;
}

/* Exported macro ------------------------------------------------------------*/
/* 编译期自检：任何一条不过都编不过 ------------------------------------------*/

static_assert(kGeom.upper_mm > 0.0F && kGeom.fore_mm > 0.0F, "连杆长度必须为正");
static_assert(kGeom.elbow_sign == 1 || kGeom.elbow_sign == -1, "elbow_sign 只能是 ±1");
static_assert(inner_radius_ok(), "|L1-L2| 太小，折叠区数值病态，检查连杆长度");
static_assert(zero_at_mid(kGeom.elbow),
              "θ2 的 zero_deg 必须等于行程中点：否则退余量会挪动 percent=0 的物理位置");
static_assert(kGeom.shoulder.zero_deg == 90.0F && kGeom.shoulder.range_min_deg < 90.0F &&
                  kGeom.shoulder.range_max_deg > 90.0F,
              "θ1 的 zero 必须钉在 90°（竖直）且落在限位内：限位是策略，不能把标定挪走");
static_assert(kGraspMm >= 0.0F && kGraspMm < kToolMm,
              "抓取深度必须落在 [0, 工具段长度) 内：0 = IK 末端就是夹爪尖");
static_assert(span_within_travel(kGeom.shoulder) && span_within_travel(kGeom.elbow),
              "角度跨度超过舵机行程（200%），检查 range_*_deg 与 deg_per_percent");
static_assert(kStopBackoffDeg > 0.0F, "两端余量必须为正：0 就是回到「零余量顶死」的老问题");
static_assert(arm_joint::kChannelCount == 4U, "关节层通道数与四路舵机不一致");
static_assert(kShoulderServo < kServoCount && kElbowServo < kServoCount &&
                  kGripperServo < kServoCount && kWristServo < kServoCount,
              "通道编号越界");
static_assert(kJointLimits[kShoulderServo].min_percent >= -100.0F &&
                  kJointLimits[kShoulderServo].max_percent <= 100.0F,
              "大臂角度限位超出舵机行程，检查 deg_per_percent");
static_assert(kJointLimits[kElbowServo].min_percent >= -100.0F &&
                  kJointLimits[kElbowServo].max_percent <= 100.0F,
              "小臂角度限位超出舵机行程，检查 zero_deg 与 deg_per_percent");
static_assert(kJointLimits[kShoulderServo].min_percent < kJointLimits[kShoulderServo].max_percent &&
                  kJointLimits[kElbowServo].min_percent < kJointLimits[kElbowServo].max_percent,
              "角度限位上下界颠倒");
static_assert(kWorkspace.x_min_mm >= -(kGeom.upper_mm + kGeom.fore_mm),
              "工作区 x_min 超出最大伸展（负值 = 后方，允许跨肩轴，但不能超出 L1+L2）");
static_assert(kWorkspace.x_min_mm < kWorkspace.x_max_mm, "工作区 x 上下界颠倒");
static_assert(kWorkspace.y_min_mm < kWorkspace.y_max_mm, "工作区 y 上下界颠倒");
static_assert(kWorkspace.x_max_mm <= kGeom.upper_mm + kGeom.fore_mm,
              "工作区 x_max 超出 L1+L2，永远走不到");
static_assert(kMotion.cart_speed_mm_per_second > 0.0F, "满杆末端速度必须为正");
static_assert(kMotion.slew_percent_per_second > 0.0F, "slew 必须为正");
static_assert(kMotion.sag_mm_per_100mm >= 0.0F, "下垂补偿不允许为负");
static_assert(kMotion.jog_percent_per_second[kGripperServo] > 0, "夹爪 jog 速度必须为正");
static_assert(kMotion.stick_damping_mm_per_percent > 0.0F,
              "贴边滑阻尼必须为正：0 会让奇异区（θ2→0）来回抖");
static_assert(kMotion.stick_box_tol_mm > 0.0F,
              "矩形当墙的容差必须为正：法向剔除是线性化投影，容差 0 会被自己的残差判死");
static_assert(slew_ok(), "slew 余量不足 4 倍，末端精调会跟不上摇杆");
static_assert(neutral_in_area(), "中立位落在工作区矩形之外，按 Start 会被钳到边界");

} // namespace arm_config
