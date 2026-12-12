#include "physics/physics.h"
#include "collision/collision.h"
#include <cmath>
#include <vector>

// ============================================================
// 核心③ 转动传递（直线版）
// 坐标：每块骨牌绕自己的前下棱转动，theta 为倾角（弧度），omega 为角速度
// 1) 重力：alpha = 3 g r sin(theta - phi0) / (H^2 + T^2)
// 2) 碰撞瞬间：冲量传递，恢复系数 e
// 3) 碰撞之后：前一块靠在后一块上（Leaning），倾角由几何关系决定
// 注：碰撞判断暂用直线几何（leanAngle），B 的 checkNext 做好后可替换
// ============================================================

static const float G = 981.0f;                 // 重力加速度，cm/s^2

// 单块骨牌在重力下的角加速度（绕前下棱）
static float gravityAlpha(float theta) {
    const float H = DOMINO_H, T = DOMINO_T;
    const float r = 0.5f * std::sqrt(H * H + T * T);   // 重心到前下棱的距离
    const float phi0 = std::atan(T / H);               // 竖直时重心偏后的角度
    return 3.0f * G * r * std::sin(theta - phi0) / (H * H + T * T);
}

// 后一块倾角为 phi 时，前一块顶棱恰好贴在后一块背面上的倾角
// 推导：后一块背面所在直线 z cos(phi) - y sin(phi) = s cos(phi) - T，
//       前一块顶棱 (H sin(theta), H cos(theta)) 代入得 H sin(theta - phi) = s cos(phi) - T
static float leanAngle(float spacing, float phi) {
    float k = (spacing * std::cos(phi) - DOMINO_T) / DOMINO_H;
    if (k > 1.0f) return 1e9f;          // 间距超过骨牌高度：永远碰不到，链条中断
    if (k < -1.0f) k = -1.0f;
    return phi + std::asin(k);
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

    for (int i = 0; i < n; ++i) {
        Domino& d = s.dominoes[i];
        Domino* next = (i + 1 < n) ? &s.dominoes[i + 1] : nullptr;

        if (d.state == DominoState::Falling) {
            // 半隐式欧拉：先更新角速度，再用新角速度更新倾角
            d.omega += gravityAlpha(d.theta) * dt;
            d.theta += d.omega * dt;

            if (d.theta <= 0) {                        // 推得太轻，弹回立住
                d.theta = 0; d.omega = 0; d.state = DominoState::Standing;
                continue;
            }

            if (next) {
                float limit = leanAngle(s.spacing, next->theta);
                if (d.theta >= limit && d.omega > next->omega) {
                    // 冲量传递：两块转动惯量和力臂相同，结果只与角速度差有关
                    float dw = 0.5f * (1.0f + e) * (d.omega - next->omega);
                    d.omega    -= dw;
                    next->omega += dw;
                    if (next->state == DominoState::Standing) next->state = DominoState::Falling;
                    d.theta = limit;
                    d.state = DominoState::Leaning;
                }
            }
            if (d.theta >= PI / 2) {                   // 最后一块或间距过大：倒地
                d.theta = PI / 2; d.omega = 0; d.state = DominoState::Fallen;
            }
        } else if (d.state == DominoState::Leaning && next) {
            // 接触约束：靠在后一块上，跟着它一起倒下
            float t = leanAngle(s.spacing, next->theta);
            d.omega = (t - d.theta) / dt;
            d.theta = t;
        }
    }

    // B 的碰撞检测接口保留，之后可用它替换 leanAngle 的直线判断
    std::vector<Contact> contacts;
    detectContacts(s, contacts);
    (void)contacts;
}

void physicsUpdate(Scene& s, float elapsed) {
    static float acc = 0;
    acc += elapsed;
    if (acc > 0.1f) acc = 0.1f;          // 防止卡顿后一次算太多步
    while (acc >= PHYS_DT) { step(s, PHYS_DT); acc -= PHYS_DT; }
}
