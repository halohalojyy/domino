#include "collision/collision.h"
#include "render/render.h"
#include <cmath>
#include <algorithm>

// ============================================================
// 核心② 碰撞检测 —— 负责人 B
// 用 A 的模型矩阵把两块骨牌都变成世界坐标下的 OBB，再做 15 轴分离轴
// 检测（SAT），判断“整块板身”是否碰到下一块，而不只看顶部前棱的两个端点。
//
// 为什么改：旧版只测顶棱端点。当下一块已经接近躺平时，前一块的顶点还在
// 下一块上方，顶棱没进盒，但前一块的板身已经插进去了；物理约束因此
// 放行，最后两块出现穿插。改成整盒检测后，首次接触就能被抓住。
//
// 接触点取“前一块离后一块的盒子最近的顶点”，红点会落在真实接触处。
// depth 为两盒最小分离量的相反数（>0 表示已经压进去），C 可继续用它。
// CONTACT_EPS = 0.01 cm，允许 0.1 mm 的“刚好贴着”误差，避免数值抖动。
// ============================================================

static const float CONTACT_EPS = 0.01f;

struct BoxInfo {
    Vec3  c;        // 盒中心（世界坐标）
    Vec3  ax[3];    // 三条局部轴在世界坐标下的方向
    float h[3];     // 三条半边长
};

static BoxInfo boxInfo(const Domino& d) {
    Mat4 M = dominoModelMatrix(d);
    BoxInfo b;
    b.c = M.transformPoint(Vec3(0.0f, DOMINO_H * 0.5f, 0.0f));
    b.ax[0] = M.transformDir(Vec3(1, 0, 0));
    b.ax[1] = M.transformDir(Vec3(0, 1, 0));
    b.ax[2] = M.transformDir(Vec3(0, 0, 1));
    b.h[0] = DOMINO_W * 0.5f;
    b.h[1] = DOMINO_H * 0.5f;
    b.h[2] = DOMINO_T * 0.5f;
    return b;
}

// 两盒最小分离量：>0 表示分开，<=0 表示重叠
static float satSeparation(const BoxInfo& A, const BoxInfo& B) {
    Vec3 axes[15];
    int m = 0;
    for (int k = 0; k < 3; ++k) axes[m++] = A.ax[k];
    for (int k = 0; k < 3; ++k) axes[m++] = B.ax[k];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            Vec3 c = cross(A.ax[i], B.ax[j]);
            if (length(c) > 1e-5f) axes[m++] = c;   // 近平行的叉积略过
        }
    }

    const Vec3 t = B.c - A.c;
    float best = -1e9f;
    for (int k = 0; k < m; ++k) {
        const Vec3 L = axes[k] * (1.0f / length(axes[k]));
        float ra = 0.0f, rb = 0.0f;
        for (int i = 0; i < 3; ++i) {
            ra += A.h[i] * std::fabs(dot(L, A.ax[i]));
            rb += B.h[i] * std::fabs(dot(L, B.ax[i]));
        }
        const float sep = std::fabs(dot(L, t)) - (ra + rb);
        if (sep > best) best = sep;             // 找到分离轴就直接判分开
    }
    return best;
}

// 前一块 8 个顶点里，离后一块包围盒最近的那个（若已插进去则距离为 0）
static Vec3 nearestVertexOnNext(const Domino& a, const Domino& b) {
    const Mat4 Ma = dominoModelMatrix(a);
    const Mat4 MbInv = dominoModelMatrix(b).inverseRigid();
    const float hx = DOMINO_W * 0.5f, H = DOMINO_H, hz = DOMINO_T * 0.5f;

    float bestDist = 1e9f;
    Vec3 bestWorld = a.pos;
    for (int sx = -1; sx <= 1; sx += 2) {
        for (int sy = 0; sy <= 1; ++sy) {
            for (int sz = -1; sz <= 1; sz += 2) {
                const Vec3 world = Ma.transformPoint(Vec3(sx * hx, sy * H, sz * hz));
                const Vec3 local = MbInv.transformPoint(world);
                const Vec3 clamped(std::max(-hx, std::min(hx, local.x)),
                                   std::max(0.0f, std::min(H, local.y)),
                                   std::max(-hz, std::min(hz, local.z)));
                const float dist = length(local - clamped);
                if (dist < bestDist) { bestDist = dist; bestWorld = world; }
            }
        }
    }
    return bestWorld;
}

// 只判断第 i 块是否碰到第 i+1 块，不求接触点（物理的二分法会频繁调用，要快）
bool touchesNext(const Scene& s, int i) {
    if (i < 0 || i + 1 >= (int)s.dominoes.size()) return false;
    return satSeparation(boxInfo(s.dominoes[i]), boxInfo(s.dominoes[i + 1])) <= CONTACT_EPS;
}

bool checkNext(const Scene& s, int i, Contact& out) {
    if (i < 0 || i + 1 >= (int)s.dominoes.size()) return false;

    const Domino& a = s.dominoes[i];
    const Domino& b = s.dominoes[i + 1];
    const float sep = satSeparation(boxInfo(a), boxInfo(b));
    if (sep > CONTACT_EPS) return false;

    const Vec3 world = nearestVertexOnNext(a, b);
    out.from = i;
    out.to = i + 1;
    out.pointWorld = world;
    out.pointLocalTo = dominoModelMatrix(b).inverseRigid().transformPoint(world);
    out.depth = std::max(0.0f, -sep);
    return true;
}

void detectContacts(const Scene& s, std::vector<Contact>& out) {
    out.clear();
    for (int i = 0; i + 1 < (int)s.dominoes.size(); ++i) {
        Contact c;
        if (checkNext(s, i, c)) out.push_back(c);
    }
}