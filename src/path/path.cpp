#include "path/path.h"
#include <cmath>
#include <algorithm>
#include <vector>

// 任务 D：路径与摆放
// bsplinePoint / bsplineTangent 求曲线点与切矢；buildCurve 生成绘制折线；
// placeDominoes 建弧长表并按 spacing 等距摆骨牌，切矢定朝向 yaw。
// 关键点：参数 u 均匀 != 实际距离均匀，所以必须先建弧长表再取点。

namespace {

constexpr int SAMPLES_PER_SEG = 48;    // 每段采样数，越大曲线和弧长表越准
constexpr int MAX_DOMINOES = 20000;    // 摆放数量上限，防止 spacing 异常时爆内存

// 三次均匀 B 样条基函数：P(t) = B0*Q0 + B1*Q1 + B2*Q2 + B3*Q3
// 四个基函数之和恒为 1，曲线必落在控制点凸包内
inline float basis0(float t) { const float u = 1.0f - t; return u * u * u / 6.0f; }
inline float basis1(float t) { return (3.0f * t * t * t - 6.0f * t * t + 4.0f) / 6.0f; }
inline float basis2(float t) { return (-3.0f * t * t * t + 3.0f * t * t + 3.0f * t + 1.0f) / 6.0f; }
inline float basis3(float t) { return t * t * t / 6.0f; }

// 基函数的导数，切矢 = 一阶导数，方向即曲线走向
inline float dbasis0(float t) { const float u = 1.0f - t; return -0.5f * u * u; }
inline float dbasis1(float t) { return 1.5f * t * t - 2.0f * t; }
inline float dbasis2(float t) { return -1.5f * t * t + t + 0.5f; }
inline float dbasis3(float t) { return 0.5f * t * t; }

// 端点处理：首尾控制点各重复两遍。均匀三次 B 样条 t=0 取 (Q0+4Q1+Q2)/6，
// 三个点相同时结果就是 P0，于是曲线严格经过起点，终点同理
std::vector<Vec3> extendControlPoints(const std::vector<Vec3>& P) {
    std::vector<Vec3> Q;
    if (P.size() < 2) return Q;
    Q.reserve(P.size() + 4);
    Q.push_back(P.front());
    Q.push_back(P.front());
    for (size_t i = 0; i < P.size(); ++i) Q.push_back(P[i]);
    Q.push_back(P.back());
    Q.push_back(P.back());
    return Q;
}

// 扩展后 n+4 个点组成 n+1 段，段索引 seg ∈ [0, n]
inline int segmentCount(const std::vector<Vec3>& Q) {
    return static_cast<int>(Q.size()) - 3;
}

inline int clampSeg(int seg, int nSeg) {
    return std::max(0, std::min(seg, nSeg - 1));
}

inline float clamp01(float t) {
    return std::max(0.0f, std::min(t, 1.0f));
}

// 第 seg 段、段内参数 t 处的点
Vec3 evalSegment(const std::vector<Vec3>& Q, int seg, float t) {
    const int nSeg = segmentCount(Q);
    if (nSeg <= 0) return Vec3();
    seg = clampSeg(seg, nSeg);
    t = clamp01(t);
    return Q[seg]     * basis0(t)
         + Q[seg + 1] * basis1(t)
         + Q[seg + 2] * basis2(t)
         + Q[seg + 3] * basis3(t);
}

// 第 seg 段、参数 t 处的切矢（未归一化）
Vec3 evalSegmentTangent(const std::vector<Vec3>& Q, int seg, float t) {
    const int nSeg = segmentCount(Q);
    if (nSeg <= 0) return Vec3(0, 0, 1);
    seg = clampSeg(seg, nSeg);
    t = clamp01(t);
    return Q[seg]     * dbasis0(t)
         + Q[seg + 1] * dbasis1(t)
         + Q[seg + 2] * dbasis2(t)
         + Q[seg + 3] * dbasis3(t);
}

// 全局参数 u = seg + t，范围 [0, 段数]，让整条曲线只用一个 float 表示
Vec3 evalGlobal(const std::vector<Vec3>& Q, float u) {
    const int nSeg = segmentCount(Q);
    if (nSeg <= 0) return Vec3();
    if (u <= 0.0f) return evalSegment(Q, 0, 0.0f);
    if (u >= static_cast<float>(nSeg)) return evalSegment(Q, nSeg - 1, 1.0f);
    const int seg = static_cast<int>(std::floor(u));
    return evalSegment(Q, seg, u - static_cast<float>(seg));
}

// 弧长表：cum[i] 是起点到第 i 个采样点的累计弦长，u[i] 是对应的全局参数
struct ArcTable {
    std::vector<Vec3>  pts;
    std::vector<float> cum;
    std::vector<float> u;
    float total = 0.0f;

    bool empty() const { return pts.size() < 2; }
};

// 沿全局参数均匀采样并累加弦长（采样足够密时弦长可当弧长用）
ArcTable buildArcTable(const std::vector<Vec3>& ctrl) {
    ArcTable tb;
    if (ctrl.size() < 2) return tb;

    const std::vector<Vec3> Q = extendControlPoints(ctrl);
    const int nSeg = segmentCount(Q);
    const int steps = nSeg * SAMPLES_PER_SEG;
    if (steps <= 0) return tb;

    tb.pts.reserve(steps + 1);
    tb.cum.reserve(steps + 1);
    tb.u.reserve(steps + 1);

    tb.pts.push_back(evalGlobal(Q, 0.0f));
    tb.cum.push_back(0.0f);
    tb.u.push_back(0.0f);

    float s = 0.0f;
    for (int i = 1; i <= steps; ++i) {
        const float uu = static_cast<float>(nSeg) * static_cast<float>(i) / static_cast<float>(steps);
        const Vec3 p = evalGlobal(Q, uu);
        s += length(p - tb.pts.back());
        tb.pts.push_back(p);
        tb.cum.push_back(s);
        tb.u.push_back(uu);
    }
    tb.total = s;
    return tb;
}

// 按弧长反查参数：二分找到所在采样区间，再在 u 上线性插值
float paramAtArcLength(const ArcTable& tb, float sArc) {
    if (tb.empty()) return 0.0f;
    if (sArc <= 0.0f) return tb.u.front();
    if (sArc >= tb.total) return tb.u.back();

    int lo = 0, hi = static_cast<int>(tb.cum.size()) - 1;
    while (lo < hi) {
        const int mid = (lo + hi) / 2;
        if (tb.cum[mid] < sArc) lo = mid + 1;
        else hi = mid;
    }
    const int k = lo;
    if (k <= 0) return tb.u.front();

    const float segLen = tb.cum[k] - tb.cum[k - 1];
    const float alpha = (segLen > 1e-8f) ? (sArc - tb.cum[k - 1]) / segLen : 0.0f;
    return tb.u[k - 1] + (tb.u[k] - tb.u[k - 1]) * alpha;
}

}

// 第 seg 段、参数 t 的点；控制点不足 2 个时退化为原点（或唯一那个点）
Vec3 bsplinePoint(const std::vector<Vec3>& P, int seg, float t) {
    if (P.size() < 2) return P.empty() ? Vec3() : P[0];
    const std::vector<Vec3> Q = extendControlPoints(P);
    return evalSegment(Q, seg, t);
}

// 第 seg 段、参数 t 的切矢；朝向 yaw 由它算出
Vec3 bsplineTangent(const std::vector<Vec3>& P, int seg, float t) {
    if (P.size() < 2) return Vec3(0, 0, 1);

    const std::vector<Vec3> Q = extendControlPoints(P);
    const int nSeg = segmentCount(Q);
    if (nSeg <= 0) return Vec3(0, 0, 1);

    seg = clampSeg(seg, nSeg);
    t = clamp01(t);

    const Vec3 d = evalSegmentTangent(Q, seg, t);
    if (length(d) > 1e-6f) return d;

    // 端点处三个控制点重合，一阶二阶导数都是 0，方向退化；
    // 改用"往前一小步的弦"当方向，只影响首尾各一块骨牌的朝向
    const float u = static_cast<float>(seg) + t;
    const float hs[3] = {0.25f, 0.1f, 0.4f};
    for (int i = 0; i < 3; ++i) {
        const float h = hs[i];
        const float uNext = std::min(u + h, static_cast<float>(nSeg));
        if (uNext - u > 1e-6f) {
            const Vec3 chord = evalGlobal(Q, uNext) - evalGlobal(Q, u);
            if (length(chord) > 1e-6f) return chord;
        }
        const float uPrev = std::max(u - h, 0.0f);
        if (u - uPrev > 1e-6f) {
            const Vec3 chord = evalGlobal(Q, u) - evalGlobal(Q, uPrev);
            if (length(chord) > 1e-6f) return chord;
        }
    }
    return Vec3(0, 0, 1);
}

// ---- 地形摆放与摆放模式用到的常量与状态 ----
namespace {

// 摆放模式是 D 自己的状态：Scene 是五个人共用的“合同”，不该由 D 往里加字段
PathPlacement g_placement = PathPlacement::Curve;
float         g_worstTurn = 0.0f;   // 相邻两块最大朝向差，供急弯提示

// 台阶：骨牌底座不能跨在边沿上。台阶边沿沿世界 x 方向延伸，
// 所以要用底座“沿 x 方向的真实半宽”，它随 yaw 变化：
//   直线沿 ±x 时 = T/2 = 0.375 cm（和 docs 里的 T/2 完全一致）
//   路径沿 ±z 时 = W/2 = 1.2  cm（此时底座的宽边横在边沿上，得更靠里）
inline float halfExtentX(float yaw) {
    return 0.5f * (DOMINO_T * std::fabs(std::sin(yaw)) + DOMINO_W * std::fabs(std::cos(yaw)));
}

constexpr float EDGE_CLEAR   = 0.2f;                     // 底座边沿到台阶边沿的余量
constexpr float EDGE_PUSH    = 0.05f;                    // 每次沿弧长往前挪 0.5 mm
constexpr int   EDGE_MAX_TRY = 40;                       // 最多挪 2 cm，到点就放过，防止死循环

// 渐进稀疏的终点：6 cm 已经超过几何上限 H + T ≈ 5.55 cm，链条必定断开
constexpr float SPARSE_END = 6.0f;

// 第 k 块骨牌的目标中心距（沿坡面的 3D 距离，不是水平距离）
// 直线 / 曲线：恒等于 spacing；渐进稀疏：随已走弧长从 spacing 线性增到 6 cm
float stepAt(float sArc, float total, float base) {
    if (g_placement != PathPlacement::ProgressiveSparse) return base;
    if (total <= 1e-4f) return base;
    const float end = std::max(base, SPARSE_END);
    const float f = std::max(0.0f, std::min(sArc / total, 1.0f));
    return base + (end - base) * f;
}

}  // namespace

void pathSetPlacement(PathPlacement m) { g_placement = m; }
PathPlacement pathGetPlacement() { return g_placement; }
float pathWorstTurn() { return g_worstTurn; }

// 生成 curvePts：曲线折线，供 render 的 drawPath 绘制
// 注意：这里保持 y = 0，高度由 A 的 drawPath 自己加 terrainHeight，
//       如果这里也加一次，坡上会看到两条线（一条浮在空中）
void buildCurve(Scene& s) {
    s.curvePts.clear();
    if (s.ctrlPts.size() < 2) return;

    const ArcTable tb = buildArcTable(s.ctrlPts);
    s.curvePts = tb.pts;
}

// 沿路径摆骨牌：位置 = 弧长查表 + 地形高度，朝向 = 切矢，坡度 = 地形坡度
// 三个要点：
//   1) 参数 u 等分 != 距离等分，所以位置一律走弧长表反查；
//   2) 坡面上“间距”指 3D 距离，水平方向只能前进 spacing·cos(坡度)；
//   3) 台阶上底座不能跨边沿，离太近就沿弧长往前挪一点。
void placeDominoes(Scene& s) {
    s.dominoes.clear();
    g_worstTurn = 0.0f;
    if (s.ctrlPts.size() < 2) return;

    // 直线模式不走向曲线：只留首尾两个控制点，B 样条退化成直线，后面的流程完全复用
    std::vector<Vec3> ctrl = s.ctrlPts;
    if (g_placement == PathPlacement::Straight) {
        ctrl.clear();
        ctrl.push_back(s.ctrlPts.front());
        ctrl.push_back(s.ctrlPts.back());
    }

    const ArcTable tb = buildArcTable(ctrl);
    if (tb.empty() || tb.total <= 1e-4f) return;   // 退化曲线（首尾重合）不摆

    const std::vector<Vec3> Q = extendControlPoints(ctrl);

    float base = s.spacing;
    if (!(base > 1e-3f)) base = 3.0f;    // spacing 非法时退回默认值，避免死循环

    float sArc = 0.0f;                   // 沿曲线的水平弧长（弧长表是在 xz 平面上量的）
    for (int guard = 0; guard < MAX_DOMINOES && sArc <= tb.total + 1e-4f; ++guard) {

        // 1) 弧长 -> 参数 -> 点与切矢
        float u = paramAtArcLength(tb, sArc);
        int seg = static_cast<int>(std::floor(u));
        float t = u - static_cast<float>(seg);

        Vec3 p = evalGlobal(Q, u);
        Vec3 tan = bsplineTangent(ctrl, seg, t);
        float yaw = std::atan2(tan.x, tan.z);   // 局部 +z 对准路径走向，倒的方向才顺

        // 2) 台阶：底座跨在边沿上会一半悬空，所以离边沿太近就往前挪
        for (int k = 0; k < EDGE_MAX_TRY; ++k) {
            const float needX = halfExtentX(yaw) + EDGE_CLEAR;   // 随朝向变化的真实余量
            if (terrainDistToStepEdge(s.terrain, p.x) >= needX) break;
            if (sArc >= tb.total) break;          // 已经到终点，不挪了
            sArc += EDGE_PUSH;
            u = paramAtArcLength(tb, sArc);
            seg = static_cast<int>(std::floor(u));
            t = u - static_cast<float>(seg);
            p = evalGlobal(Q, u);
            tan = bsplineTangent(ctrl, seg, t);
            yaw = std::atan2(tan.x, tan.z);
        }
        if (sArc > tb.total + 1e-4f) break;

        // 3) 落位：高度贴地，坡度沿前进方向量（前方下坡为正）
        Domino d;
        d.pos = Vec3(p.x, terrainHeight(s.terrain, p.x, p.z), p.z);
        d.slope = terrainSlopeAlong(s.terrain, d.pos, tan);
        d.yaw = yaw;

        d.theta = 0.0f;
        d.omega = 0.0f;
        d.state = DominoState::Standing;
        d.selected = false;

        s.dominoes.push_back(d);

        // 4) 前进：坡面上要保证 3D 间距 = step，水平只能走 step·cos(坡度)
        const float step = stepAt(sArc, tb.total, base);
        float cosS = std::cos(d.slope);
        if (!(cosS > 0.5f)) cosS = 0.5f;      // 极端/非法坡度兜底，避免步长变成 0 死循环
        sArc += step * cosS;
    }

    // 急弯提示：统计相邻两块的最大朝向差（弧度），E 可以显示在 HUD 上
    for (size_t i = 1; i < s.dominoes.size(); ++i) {
        float dy = s.dominoes[i].yaw - s.dominoes[i - 1].yaw;
        while (dy > PI) dy -= 2.0f * PI;
        while (dy < -PI) dy += 2.0f * PI;
        g_worstTurn = std::max(g_worstTurn, std::fabs(dy));
    }
}