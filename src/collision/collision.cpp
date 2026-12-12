#include "collision/collision.h"
#include "render/render.h"
#include <cmath>

// ============================================================
// 核心② 碰撞检测 —— 负责人 B
// 思路（全部复用 A 的模型矩阵，保证"画面用的"和"碰撞算的"是同一套变换）：
//   1. 在骨牌 i 的局部系里，顶部前棱的两个端点是 (-W/2, H, T/2) 与 (W/2, H, T/2)。
//   2. 用 dominoModelMatrix(i) 把这两个端点变到世界坐标。
//   3. 用 dominoModelMatrix(i+1).inverseRigid() 把世界坐标变到 i+1 的局部系。
//   4. 判断局部点是否落在骨牌包围盒 [-W/2,W/2] × [0,H] × [-T/2,T/2] 内。
//   5. 接触点取两个端点里"穿得最深"的那个。穿透深度 depth 定义为端点沿
//      被碰骨牌局部 +z（倾倒方向）进入包围盒的量：刚接触时约 0，越深越大。
//      C 可用它做接触修正。
// 说明：逆变换只针对刚体变换（旋转+平移），inverseRigid() 已由公共库提供。
// ============================================================

static bool insideBox(const Vec3& p, float hx, float H, float hz) {
    // x/y 留一点容差：直线摆放时顶棱端点的 x 正好贴着 ±hx 边界
    const float EPS = 1e-2f;
    return p.x >= -hx - EPS && p.x <= hx + EPS &&
           p.y >= -EPS      && p.y <= H + EPS &&
           p.z >= -hz       && p.z <= hz;
}

bool checkNext(const Scene& s, int i, Contact& out) {
    if (i < 0 || i + 1 >= (int)s.dominoes.size()) return false;

    const Domino& a = s.dominoes[i];
    const Domino& b = s.dominoes[i + 1];

    const Mat4 Mfrom  = dominoModelMatrix(a);
    const Mat4 MtoInv = dominoModelMatrix(b).inverseRigid();

    const float hx = DOMINO_W * 0.5f;
    const float Hh = DOMINO_H;
    const float hz = DOMINO_T * 0.5f;

    // 顶部前棱两端点（骨牌自身局部坐标）
    const Vec3 topFront[2] = {
        Vec3(-hx, Hh, hz),
        Vec3( hx, Hh, hz)
    };

    bool hit = false;
    float bestDepth = -1.0f;
    Vec3 bestWorld, bestLocal;

    for (const Vec3& tip : topFront) {
        const Vec3 world = Mfrom.transformPoint(tip);   // 局部(i) -> 世界
        const Vec3 local = MtoInv.transformPoint(world); // 世界 -> 局部(i+1)

        if (!insideBox(local, hx, Hh, hz)) continue;

        // 穿透深度：顶棱从被碰骨牌的背面(-hz)沿 +z 进入，刚接触时为 0
        const float depth = local.z + hz;
        if (depth < 0.0f) continue;                      // 浮点边界保护

        if (!hit || depth > bestDepth) {
            hit = true;
            bestDepth = depth;
            bestWorld = world;
            bestLocal = local;
        }
    }

    if (!hit) return false;

    out.from = i;
    out.to = i + 1;
    out.pointWorld = bestWorld;
    out.pointLocalTo = bestLocal;
    out.depth = bestDepth;
    return true;
}

void detectContacts(const Scene& s, std::vector<Contact>& out) {
    out.clear();
    for (int i = 0; i + 1 < (int)s.dominoes.size(); ++i) {
        Contact c;
        if (checkNext(s, i, c)) out.push_back(c);
    }
}
