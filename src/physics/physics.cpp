#include "physics/physics.h"
#include "collision/collision.h"
#include <cmath>
#include <vector>

// ============================================================
// 核心③ 转动传递    负责人：C
// 每块骨牌绕自己的前下棱转动，theta 为倾角（弧度），omega 为角速度（弧度/秒）
// 1) 重力：alpha = 3 g r sin(theta - phi0) / (H^2 + T^2)，半隐式欧拉，步长 1 ms
// 2) 碰撞瞬间：用 B 的 touchesNext 判断是否碰到下一块，冲量传递，恢复系数 e
// 3) 碰撞之后：前一块靠在后一块上（Leaning），用二分法找“刚好贴着”的倾角
// 直线、曲线都适用：碰没碰到完全由 B 的碰撞检测（整块骨牌的分离轴测试）判断
// ============================================================

static const float G = 981.0f;                 // 重力加速度，cm/s^2（尺寸单位是厘米）

// 单块骨牌在重力下的角加速度（绕前下棱）
static float gravityAlpha(float theta) {
    const float H = DOMINO_H, T = DOMINO_T;
    const float r = 0.5f * std::sqrt(H * H + T * T);   // 重心到前下棱的距离
    const float phi0 = std::atan(T / H);               // 竖直时重心偏后的角度
    return 3.0f * G * r * std::sin(theta - phi0) / (H * H + T * T);
}

// 第 i 块此刻是否碰到第 i+1 块 —— 调用 B 的碰撞检测（分离轴法，只判断不求接触点）
static bool touching(const Scene& s, int i) {
    return touchesNext(s, i);
}

// 接触约束：二分法找第 i 块“刚好贴着下一块”的倾角
// 一步之内倾角变化不超过 0.01 弧度，所以只在上一步角度附近找；
// 精度到 1e-4 弧度（约 0.006°）就停。结果停在接触一侧，B 的 drawContacts 能画出接触点
static float solveContactAngle(Scene& s, int i, float thetaPrev, float hi) {
    Domino& d = s.dominoes[i];
    float lo = thetaPrev - 0.01f;
    if (lo < 0.0f) lo = 0.0f;
    d.theta = lo;
    if (touching(s, i)) lo = 0.0f;          // 极少数情况：附近都在接触，就从竖直开始找
    while (hi - lo > 1e-4f) {
        float mid = 0.5f * (lo + hi);
        d.theta = mid;
        if (touching(s, i)) hi = mid; else lo = mid;
    }
    d.theta = hi;
    return hi;
}

void physicsReset(Scene& s) {
    for (auto& d : s.dominoes) { d.theta = 0; d.omega = 0; d.state = DominoState::Standing; }
}

void pushDomino(Scene& s, int i, float omega0) {
    if (i < 0 || i >= (int)s.dominoes.size()) return;
    auto& d = s.dominoes[i];
    if (d.state == DominoState::Standing) d.state = DominoState::Falling;
    d.omega += omega0;
}

static void step(Scene& s, float dt) {
    const int n = (int)s.dominoes.size();
    const float e = s.restitution;

    // 从后往前算：后一块先移动，前一块再贴上去，这样每一步结束时接触都成立
    for (int i = n - 1; i >= 0; --i) {
        Domino& d = s.dominoes[i];
        if (d.state != DominoState::Falling && d.state != DominoState::Leaning) continue;
        Domino* next = (i + 1 < n) ? &s.dominoes[i + 1] : nullptr;

        // 已经靠稳、基本不动的骨牌：只要还贴着下一块，就不用再算
        // （否则每块靠着的骨牌每步都要做一次二分，越到后面越卡）
        if (d.state == DominoState::Leaning && std::fabs(d.omega) < 1e-2f && touching(s, i)) {
            d.omega = 0;
            continue;
        }

        // 1) 重力：半隐式欧拉，先更新角速度，再用新角速度更新倾角
        const float thetaPrev = d.theta;
        d.omega += gravityAlpha(d.theta) * dt;
        d.theta += d.omega * dt;

        if (d.theta <= 0) {                            // 推得太轻，弹回立住
            d.theta = 0; d.omega = 0; d.state = DominoState::Standing;
            continue;
        }

        if (next && touching(s, i)) {
            // 2) 第一次碰到下一块：冲量传递
            //    两块转动惯量相同、力臂近似相同，结果只与角速度差有关
            if (d.state == DominoState::Falling && d.omega > next->omega) {
                float dw = 0.5f * (1.0f + e) * (d.omega - next->omega);
                d.omega    -= dw;
                next->omega += dw;
                if (next->state == DominoState::Standing) next->state = DominoState::Falling;
                d.state = DominoState::Leaning;
            }
            // 3) 接触约束：退回到刚好贴着下一块的位置，不允许穿进去
            float t = solveContactAngle(s, i, thetaPrev, d.theta);
            d.omega = (t - thetaPrev) / dt;
        } else if (d.state == DominoState::Leaning) {
            // 原本靠着，现在没碰到：说明下一块倒得更快，暂时分开，继续自由倒
            d.state = DominoState::Falling;
        }

        if (d.theta >= PI / 2) {                       // 倒地（最后一块，或链条在这里断了）
            d.theta = PI / 2; d.omega = 0; d.state = DominoState::Fallen;
        }
    }
}

void physicsUpdate(Scene& s, float elapsed) {
    static float acc = 0;
    acc += elapsed;
    if (acc > 0.1f) acc = 0.1f;          // 防止卡顿后一次算太多步
    while (acc >= PHYS_DT) { step(s, PHYS_DT); acc -= PHYS_DT; }
}