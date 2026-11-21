/**
 ******************************************************************************
 * @file           : dual_branch_test.cpp
 * @brief          : 双支（solve_xy_side / arm_pose::solve_dual）行为用例
 ******************************************************************************
 * 用法（仓库根目录）：
 *   g++ -std=c++14 -O2 -I Include -I Algorithm/inc -I Device/inc -I Task/inc \
 *       sim/verify/dual_branch_test.cpp Device/src/arm_pose.cpp Device/src/arm_joint.cpp \
 *       Device/src/arm_control.cpp Algorithm/src/arm_kinematics.cpp Algorithm/src/arm_limit.cpp \
 *       -o sim/verify/dual_branch_test.exe && ./sim/verify/dual_branch_test.exe
 *
 * 断言（坐标不写死，现场扫网格，改限位后不用改测试）：
 *   D1 统计两支各自的可达点：两支都能到 / 只有正支 / 只有镜像支
 *   D2 「只有镜像支能到」的点 arm_pose 必须接受（若一个都没有，这条退化成「正支覆盖全部」）
 *   D3 中立位在正支精确命中
 *   D4 「只有正支能到」的点 arm_pose 必须接受（典型：x 为负的后方点）
 ******************************************************************************
 */
#include "arm_config.hpp"
#include "arm_kinematics.hpp"
#include "arm_pose.hpp"

#include <cmath>
#include <cstdio>

namespace {

int g_failed = 0;

void check(bool ok, const char *name, const char *detail) {
    if (!ok) {
        ++g_failed;
    }
    std::printf("  %s  %s        %s\n", ok ? "PASS" : "FAIL", name, detail);
}

bool exact(const arm_kinematics::Solution &s) { return s.reachable && !s.limited; }

/** @brief 扫网格统计两支的覆盖关系 */
struct Scan {
    int only_hi = 0;
    int only_lo = 0;
    int both = 0;
    float hi_x = 0.0F;
    float hi_y = 0.0F;
    float lo_x = 0.0F;
    float lo_y = 0.0F;
};

Scan scan(float step) {
    Scan s;
    const auto &ws = arm_config::kWorkspace;
    for (float x = ws.x_min_mm; x <= ws.x_max_mm; x += step) {
        for (float y = ws.y_min_mm; y <= ws.y_max_mm; y += step) {
            const bool hi = exact(arm_kinematics::solve_xy_side(arm_config::kGeom, x, y, false));
            const bool lo = exact(arm_kinematics::solve_xy_side(arm_config::kGeom, x, y, true));
            if (hi && lo) {
                ++s.both;
            } else if (hi) {
                if (s.only_hi == 0) {
                    s.hi_x = x;
                    s.hi_y = y;
                }
                ++s.only_hi;
            } else if (lo) {
                if (s.only_lo == 0) {
                    s.lo_x = x;
                    s.lo_y = y;
                }
                ++s.only_lo;
            }
        }
    }
    return s;
}

} // namespace

int main() {
    const Scan s = scan(2.0F);
    char d[192];

    std::snprintf(d, sizeof(d), "两支都能到 %d 点 | 只有正支 %d | 只有镜像支 %d", s.both, s.only_hi,
                  s.only_lo);
    check(s.both + s.only_hi + s.only_lo > 0, "D1 扫出可达点，双支统计可用", d);

    // D2：只有镜像支能到的点必须被 arm_pose 接受；若没有这类点，断言退化成「正支覆盖全部」
    bool lo_ok = true;
    if (s.only_lo == 0) {
        std::snprintf(d, sizeof(d), "只有镜像支能到：0 点 ⇒ 正支覆盖全部可达点，双支只是保险");
    } else {
        arm_pose_init(0U);
        lo_ok = arm_pose_request_xy(s.lo_x, s.lo_y);
        std::snprintf(d, sizeof(d), "取 (%.0f,%.0f) 请求 → 命中=%d", static_cast<double>(s.lo_x),
                      static_cast<double>(s.lo_y), lo_ok ? 1 : 0);
    }
    check(lo_ok, "D2 「只有镜像支能到」的点也被接受（没有则为 0 点）", d);

    // D3：中立位在正支精确命中
    {
        const auto hi = arm_kinematics::solve_xy_side(
            arm_config::kGeom, arm_config::kNeutralPose.x_mm, arm_config::kNeutralPose.y_mm, false);
        std::snprintf(d, sizeof(d), "θ1=%.2f° θ2=%.2f° S1=%.1f%% S2=%.1f%%",
                      static_cast<double>(hi.shoulder_deg), static_cast<double>(hi.elbow_deg),
                      static_cast<double>(hi.shoulder_percent),
                      static_cast<double>(hi.elbow_percent));
        check(exact(hi), "D3 中立位在正支精确命中", d);
    }

    // D4：只有正支能到的点，arm_pose 必须接受
    {
        bool ok = false;
        if (s.only_hi > 0) {
            arm_pose_init(0U);
            ok = arm_pose_request_xy(s.hi_x, s.hi_y);
        }
        std::snprintf(d, sizeof(d), "取 (%.0f,%.0f) 请求 → 命中=%d（此类点共 %d 个）",
                      static_cast<double>(s.hi_x), static_cast<double>(s.hi_y), ok ? 1 : 0,
                      s.only_hi);
        check(ok, "D4 「只有正支能到」的点被接受", d);
    }

    // D5：横穿肩轴竖线（x=0）时不许跳变 —— 走半径 235 mm 的弧，β 从 60° 扫到 110°（跨 x=0）。
    //     规则与固件 pick_nearest_branch 一致：近支可行就用；只能换支且跳变 > 20% 就拒绝（停在边界）。
    {
        const float radius = 235.0F; // 工具模型环带内（r ∈ [230.59, 244.43]）
        float maxJump1 = 0.0F;
        float maxJump2 = 0.0F;
        int refusals = 0;
        int flips = 0;

        const auto at = [radius](float betaDeg, float &x, float &y) {
            const float rad = betaDeg * arm_kinematics::kDegToRad;
            x = radius * std::cos(rad);
            y = radius * std::sin(rad);
        };

        float x0 = 0.0F;
        float y0 = 0.0F;
        at(60.0F, x0, y0);
        const auto seed = arm_kinematics::solve_xy_both(arm_config::kGeom, x0, y0);
        arm_kinematics::Solution prev = exact(seed.primary) ? seed.primary : seed.mirrored;

        for (float beta = 60.5F; beta <= 110.0F; beta += 0.5F) {
            float x = 0.0F;
            float y = 0.0F;
            at(beta, x, y);
            const auto both = arm_kinematics::solve_xy_both(arm_config::kGeom, x, y);
            const auto distTo = [&prev](const arm_kinematics::Solution &s) {
                return std::fabs(s.shoulder_percent - prev.shoulder_percent) +
                       std::fabs(s.elbow_percent - prev.elbow_percent);
            };
            const bool primaryNear = distTo(both.primary) <= distTo(both.mirrored);
            const arm_kinematics::Solution &near = primaryNear ? both.primary : both.mirrored;
            const arm_kinematics::Solution &far = primaryNear ? both.mirrored : both.primary;

            arm_kinematics::Solution next = near;
            if (!exact(near) && exact(far)) {
                if (distTo(far) > 20.0F) {
                    ++refusals; // 与固件一致：换支太远 → 停在边界
                } else {
                    next = far;
                    ++flips;
                }
            }
            const float d1 = std::fabs(next.shoulder_deg - prev.shoulder_deg);
            const float d2 = std::fabs(next.elbow_deg - prev.elbow_deg);
            if (d1 > maxJump1) { maxJump1 = d1; }
            if (d2 > maxJump2) { maxJump2 = d2; }
            prev = next;
        }
        std::snprintf(d, sizeof(d),
                      "0.5°/步最大跳变 θ1=%.2f° θ2=%.2f°；换支 %d 次、拒绝 %d 次（阈值 3°）",
                      static_cast<double>(maxJump1), static_cast<double>(maxJump2), flips, refusals);
        check(maxJump1 < 3.0F && maxJump2 < 3.0F, "D5 跨 x=0 时关节角连续（大跳变改判为停在边界）", d);
    }

    std::printf(g_failed == 0 ? "\nPASS（5 组）\n" : "\nFAIL（%d 项）\n", g_failed);
    return g_failed == 0 ? 0 : 1;
}
