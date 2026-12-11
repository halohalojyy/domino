#include "app/picking.h"
#include "render/render.h"
#include "common/gl.h"

// TODO(E): glGetDoublev 取 MODELVIEW/PROJECTION，glGetIntegerv 取 VIEWPORT，
//          gluUnProject 求 z=0 和 z=1 两点，得到射线（注意窗口 y 要翻转）
bool mouseRay(int x, int y, Vec3& o, Vec3& d) {
    (void)x; (void)y; (void)o; (void)d;
    return false;
}

bool rayHitGround(const Vec3& o, const Vec3& d, Vec3& hit) {
    if (std::fabs(d.y) < 1e-6f) return false;
    float t = -o.y / d.y;
    if (t < 0) return false;
    hit = o + d * t;
    return true;
}

// TODO(E): 用 dominoModelMatrix(d).inverseRigid() 把射线变到局部，和
//          [-W/2,W/2] x [0,H] x [-T/2,T/2] 做 slab 求交，取 t 最小的
int pickDomino(const Scene& s, const Vec3& o, const Vec3& d) {
    (void)s; (void)o; (void)d;
    return -1;
}

int pickCtrlPoint(const Scene& s, const Vec3& p, float radius) {
    int best = -1; float bestD = radius;
    for (int i = 0; i < (int)s.ctrlPts.size(); ++i) {
        float dd = length(s.ctrlPts[i] - p);
        if (dd < bestD) { bestD = dd; best = i; }
    }
    return best;
}
