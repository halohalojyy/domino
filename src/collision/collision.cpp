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

// ============================================================
// 接触倾角 contactTilt（给物理用的解析版碰撞几何）
// 前一块绕自己的前下棱转动，顶棱上一点的轨迹是一段圆弧；
// 后一块背面是一张平面。点到平面的带符号距离 = A + B cosθ + C sinθ，
// 令它等于 0 可以直接解出 θ，不需要反复试。直线平地时它就是 van Leeuwen
// 论文里的约束 h·sin(θi − θi+1) = (s+d)·cos θi+1 − d。
// 所有方向都取自骨牌的“底座坐标系”（含 yaw 和地形坡度 slope），所以斜坡、台阶、曲线通用。
// ============================================================
static const float NO_CONTACT = 1e9f;

// 骨牌底座坐标系：转轴（前下棱中点）P，以及右 r、上 u、前 f 三个方向（倾角为 0 时）
// 与 A 的模型矩阵 T(pos)·Ry(yaw)·Rx(slope)·T(棱)·… 一致，这里直接用三角函数写出来，
// 不做矩阵乘法——物理每步要调用几百次，Debug 模式下矩阵乘法太慢
struct BaseFrame { Vec3 P, r, u, f; };
static BaseFrame baseFrame(const Domino& d) {
    const float cy = std::cos(d.yaw), sy = std::sin(d.yaw);
    const float cb = std::cos(d.slope), sb = std::sin(d.slope);
    BaseFrame F;
    F.r = Vec3(cy, 0.0f, -sy);
    F.u = Vec3(sy * sb, cb, cy * sb);
    F.f = Vec3(sy * cb, -sb, cy * cb);
    F.P = d.pos + F.f * (DOMINO_T * 0.5f);
    return F;
}

// 倾角为 phi 时骨牌背面的几何（全部相对转轴 P）：
//   背面上局部高度 y、侧向 x 的点：P + r·x + u·(y·cosφ + T·sinφ) + f·(y·sinφ − T·cosφ)
//   背面朝外的法向：n = u·sinφ − f·cosφ
struct Tilted {
    BaseFrame F; float c, s;
    Vec3 back(float x, float y) const {          // 背面上的点
        return F.P + F.r * x + F.u * (y * c + DOMINO_T * s) + F.f * (y * s - DOMINO_T * c);
    }
    Vec3 backNormal() const { return F.u * s - F.f * c; }
    // 世界点 → 背面局部坐标（x：侧向，y：沿背面的高度）
    void toBackLocal(const Vec3& X, float& lx, float& ly) const {
        const Vec3 d = X - F.P;
        const float du = dot(d, F.u), df = dot(d, F.f);
        lx = dot(d, F.r);
        ly = du * c + df * s;                    // 反向转回未倾倒的局部 y
    }
};
static Tilted tilted(const Domino& d, float phi) {
    Tilted t; t.F = baseFrame(d); t.c = std::cos(phi); t.s = std::sin(phi);
    return t;
}

// 两块骨牌底座朝向几乎相同（直线平地）时，接触一定先发生在棱的两端；否则沿棱多取点
static int edgeSamples(const BaseFrame& A, const BaseFrame& B) {
    return (dot(A.f, B.f) > 0.9999995f && dot(A.u, B.u) > 0.9999995f) ? 2 : 5;
}

float contactGap(const Scene& s, int i, float thI, float thN, float* slide) {
    if (i < 0 || i + 1 >= (int)s.dominoes.size()) return NO_CONTACT;
    const float hx = DOMINO_W * 0.5f, H = DOMINO_H, EPS = 1e-3f;
    const BaseFrame A = baseFrame(s.dominoes[i]);
    const Tilted B = tilted(s.dominoes[i + 1], thN);
    const Vec3 Q = B.back(0.0f, 0.0f);
    const Vec3 n = B.backNormal();
    const int NS = edgeSamples(A, B.F);
    float best = NO_CONTACT, bestSlide = 0.0f;
    const float c = std::cos(thI), sn = std::sin(thI);
    for (int k = 0; k < NS; ++k) {
        const float xk = -hx + 2.0f * hx * k / (NS - 1);
        // ① 顶棱上的点 → 到 i+1 背面的距离；要求落在背面范围内
        const Vec3 E = A.P + A.r * xk + A.u * (H * c) + A.f * (H * sn);
        float lx, ly; B.toBackLocal(E, lx, ly);
        if (lx >= -hx - EPS && lx <= hx + EPS && ly >= -EPS && ly <= H + EPS) {
            const float g = dot(n, E - Q);
            if (g < best) { best = g; bestSlide = ly; }
        }
        // ② i+1 背面的底棱、顶棱上的点 → 到 i 前表面的距离；要求落在前表面范围内
        //    底棱：后一块倒得很低时翘起来；顶棱：下台阶时后一块比前一块矮，前一块的前表面先撞到它
        for (int e = 0; e < 2; ++e) {
            const Vec3 X = B.back(xk, e == 0 ? 0.0f : H);
            const Vec3 d = X - A.P;
            const float dz = dot(d, A.f), dy = dot(d, A.u), dx = dot(d, A.r);
            const float along = dz * sn + dy * c;            // 沿 i 前表面的高度
            if (dy > 1e-4f && along >= -EPS && along <= H + EPS && std::fabs(dx) <= hx + EPS) {
                const float g = dz * c - dy * sn;           // 到 i 前表面的距离
                if (g < best) { best = g; bestSlide = along; }
            }
        }
    }
    if (slide) *slide = bestSlide;
    return best;
}

float contactTilt(const Scene& s, int i, float phiNext) {
    if (i < 0 || i + 1 >= (int)s.dominoes.size()) return NO_CONTACT;
    const float hx = DOMINO_W * 0.5f, H = DOMINO_H, EPS = 1e-3f;
    const float LIMIT = PI * 0.5f + 1e-3f;          // 最多倒到平躺在自己的底座平面上

    const BaseFrame A = baseFrame(s.dominoes[i]);
    const Tilted B = tilted(s.dominoes[i + 1], phiNext);
    const Vec3 Q = B.back(0.0f, 0.0f);              // 后一块背面上的一点
    const Vec3 n = B.backNormal();                  // 背面朝外的法向（指向前一块）
    const int NS = edgeSamples(A, B.F);
    const float nu = H * dot(n, A.u), nf = H * dot(n, A.f);

    float best = NO_CONTACT;
    for (int k = 0; k < NS; ++k) {
        const float xk = -hx + 2.0f * hx * k / (NS - 1);

        // ① 前一块顶棱上的点 碰到 后一块背面：解 A + B cosθ + C sinθ = 0
        const Vec3 base = A.P + A.r * xk;
        const float Ac = dot(n, base - Q);
        if (Ac + nu > 0.0f) {                            // 竖直时在背面外侧，才可能“碰上”
            const float R0 = std::sqrt(nu * nu + nf * nf);
            if (R0 > 1e-9f && std::fabs(Ac) <= R0) {
                const float delta = std::atan2(nf, nu);
                const float acc = std::acos(-Ac / R0);
                const float roots[2] = { delta - acc, delta + acc };
                for (float t : roots) {
                    while (t < 0.0f) t += 2.0f * PI;
                    while (t >= 2.0f * PI) t -= 2.0f * PI;
                    if (t > LIMIT || t >= best) continue;
                    const Vec3 E = base + A.u * (H * std::cos(t)) + A.f * (H * std::sin(t));
                    float lx, ly; B.toBackLocal(E, lx, ly);  // 接触点必须落在背面范围内
                    if (lx < -hx - EPS || lx > hx + EPS || ly < -EPS || ly > H + EPS) continue;
                    best = t;
                }
            }
        }

        // ② 后一块背面的底棱或顶棱 碰到 前一块前表面
        //    底棱：后一块倒得很低时会翘起来；顶棱：下台阶时后一块更矮，前一块的前表面先撞到它的顶
        for (int e = 0; e < 2; ++e) {
            const Vec3 X = B.back(xk, e == 0 ? 0.0f : H);
            const Vec3 d = X - A.P;
            const float dz = dot(d, A.f), dy = dot(d, A.u), dx = dot(d, A.r);
            if (dy > 1e-4f && dz >= 0.0f) {
                const float t = std::atan2(dz, dy);      // 前表面转到正好经过这个点
                if (t <= LIMIT && t < best && std::sqrt(dz * dz + dy * dy) <= H + EPS && std::fabs(dx) <= hx + EPS)
                    best = t;
            }
        }
    }
    return best;
}
// ============================================================
// 可视化查询 contactVisual：给 A 画接触法向箭头/标注接触类型用
// 复用 contactGap 的几何，找“最紧”的那个接触点并记录法向与类型；
// 纯只读，不参与物理，也不修改 Contact 结构。
// ============================================================
ContactVisual contactVisual(const Scene& s, int i) {
    ContactVisual out;
    if (i < 0 || i + 1 >= (int)s.dominoes.size()) return out;
    const float hx = DOMINO_W * 0.5f, H = DOMINO_H, EPS = 1e-3f;
    const BaseFrame A = baseFrame(s.dominoes[i]);
    const float thI = s.dominoes[i].theta, thN = s.dominoes[i + 1].theta;
    const Tilted B = tilted(s.dominoes[i + 1], thN);
    const Vec3 Q = B.back(0.0f, 0.0f);
    const Vec3 nBack = B.backNormal();                                  // 后一块背面外法向（指向前一块）
    const Vec3 nFront = A.f * std::cos(thI) - A.u * std::sin(thI);      // 前一块前表面外法向（指向后一块）
    const int NS = edgeSamples(A, B.F);
    const float c = std::cos(thI), sn = std::sin(thI);

    for (int k = 0; k < NS; ++k) {
        const float xk = -hx + 2.0f * hx * k / (NS - 1);
        // ① 前一块顶棱 → 后一块背面
        const Vec3 E = A.P + A.r * xk + A.u * (H * c) + A.f * (H * sn);
        float lx, ly; B.toBackLocal(E, lx, ly);
        if (lx >= -hx - EPS && lx <= hx + EPS && ly >= -EPS && ly <= H + EPS) {
            const float g = dot(nBack, E - Q);
            if (g < out.gap) { out.gap = g; out.point = E; out.normal = nBack; out.kind = ContactKind::TopToBack; }
        }
        // ② 后一块背面底棱/顶棱 → 前一块前表面
        for (int e = 0; e < 2; ++e) {
            const Vec3 X = B.back(xk, e == 0 ? 0.0f : H);
            const Vec3 d = X - A.P;
            const float dz = dot(d, A.f), dy = dot(d, A.u), dx = dot(d, A.r);
            const float along = dz * sn + dy * c;
            if (dy > 1e-4f && along >= -EPS && along <= H + EPS && std::fabs(dx) <= hx + EPS) {
                const float g = dz * c - dy * sn;
                if (g < out.gap) {
                    out.gap = g; out.point = X; out.normal = nFront;
                    out.kind = e == 0 ? ContactKind::BottomToFront : ContactKind::RimToFront;
                }
            }
        }
    }
    return out;
}
