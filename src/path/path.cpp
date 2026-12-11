#include "path/path.h"
#include <cmath>

// TODO(D): 三次均匀 B 样条基函数
Vec3 bsplinePoint(const std::vector<Vec3>& P, int seg, float t) {
    (void)seg; (void)t;
    return P.empty() ? Vec3() : P[0];
}
Vec3 bsplineTangent(const std::vector<Vec3>& P, int seg, float t) {
    (void)P; (void)seg; (void)t;
    return Vec3(0, 0, 1);
}

// TODO(D): 改成真正的 B 样条采样。现在只是把控制点连成折线
void buildCurve(Scene& s) {
    s.curvePts = s.ctrlPts;
}

// TODO(D): 建弧长表，沿曲线按 spacing 取点，切矢求 yaw = atan2(tx, tz)
//          现在只在第一个和最后一个控制点之间摆一条直线
void placeDominoes(Scene& s) {
    s.dominoes.clear();
    if (s.ctrlPts.size() < 2) return;
    Vec3 a = s.ctrlPts.front(), b = s.ctrlPts.back();
    Vec3 dir = b - a;
    float len = length(dir);
    if (len < 1e-4f) return;
    dir = dir * (1.0f / len);
    float yaw = std::atan2(dir.x, dir.z);
    for (float u = 0; u <= len; u += s.spacing) {
        Domino d;
        d.pos = a + dir * u;
        d.yaw = yaw;
        s.dominoes.push_back(d);
    }
}
