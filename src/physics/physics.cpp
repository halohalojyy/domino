#include "physics/physics.h"
#include "collision/collision.h"
#include <cmath>
#include <vector>

// ============================================================
// 核心③ 转动传递    负责人：C
//
// 模型：van Leeuwen, "The domino effect", Am. J. Phys. 78 (2010) 721；arXiv:physics/0401018
//   · 每块骨牌只绕前下棱转动、不在地面上打滑；θ 相对骨牌底座（坡面）计算；
//   · 撞上下一块后不弹开，一直推着它（完全非弹性），形成一列互相倚靠的“列车”；
//     整列只有一个自由度：车头（最前面正在倒的那块）的倾角 θ；
//   · 列车里第 j 块的倾角由几何约束决定 θ_j = g(θ_{j+1})（B 的 contactTilt）；
//     w_j = dθ_j/dθ 是第 j 块相对车头的转速比；
//   · 受力：相邻两块之间有法向力 F 和摩擦力 μF（论文中 μ ≈ 0.2）。对每块骨牌写转动方程
//       I·α_j = τ_j + Σ F_k·G_k            （τ_j 重力力矩，G_k 由接触几何求出的力臂）
//     其中 α_j = w_j·α + w_j'·ω²。从列尾逐块消去 F，最后在车头得到 α —— 论文 (26)(46) 式；
//     μ = 0 时这与拉格朗日方程 I·Ieff·α + ½·I·Ieff'·ω² = m·Σ w_j τ_j 完全等价；
//   · 车头撞上下一块：同一组方程把 α 换成碰后转速、把力换成冲量，求出碰后整列转速
//     （μ = 0 时就是论文 (35) 式：有效角动量守恒）；
// 地形：重力力矩按骨牌底座的坡度 β 计算，τ/m = g·[H/2·sin(θ+β) − T/2·cos(θ+β)]。
// ============================================================

static const float G = 981.0f;                       // 重力加速度，cm/s^2（尺寸单位是厘米）
static const float I_UNIT = (DOMINO_H * DOMINO_H + DOMINO_T * DOMINO_T) / 3.0f;  // I/m，绕前下棱
static const float NO_CONTACT = 1e8f;
static const float DTH = 5e-3f;                      // 数值微分的角度增量：要求两次导数，太小会被 float 舍入误差淹没
static const float W_EPS = 1e-3f;                    // 转速比小于它的骨牌已经靠稳，不再参与计算
static const int   MAX_LINKS = 24;

// ---------- 测量（传播速度） ----------
static float g_time = 0;
static std::vector<float> g_hitTime;                 // 每块骨牌被撞到的时刻
static int g_front = -1;

// 单块骨牌的重力力矩 / m（绕前下棱，β 为底座坡度，前方下坡为正）
static float gravityTorque(float th, float beta) {
    return G * (0.5f * DOMINO_H * std::sin(th + beta) - 0.5f * DOMINO_T * std::cos(th + beta));
}

// 给定车头倾角 th，按约束逐块算出身后倚靠骨牌的倾角（out[0] 是车头）
static int composeTrain(const Scene& s, int head, float th, float* out) {
    out[0] = th;
    int L = 1;
    for (int j = head - 1; j >= 0 && L < MAX_LINKS; --j) {
        if (s.dominoes[j].state != DominoState::Leaning) break;
        float t = contactTilt(s, j, out[L - 1]);
        if (t >= NO_CONTACT) break;
        out[L++] = t;
    }
    return L;
}

struct Train {
    int   head = 0, len = 1;           // 车头下标；参与计算的骨牌数（第 j 块是 head - j）
    float theta[MAX_LINKS];            // 各块倾角
    float w[MAX_LINKS];                // 转速比 dθ_j/dθ
    float dw[MAX_LINKS];               // 转速比对 θ 的导数 w_j'
};

static Train buildTrain(const Scene& s, int head, float th) {
    float a[5][MAX_LINKS];
    int L = MAX_LINKS;
    for (int k = 0; k < 5; ++k) {
        int n = composeTrain(s, head, th + (k - 2) * DTH, a[k]);
        if (n < L) L = n;
    }
    Train t; t.head = head; t.len = 0;
    for (int j = 0; j < L; ++j) {
        float wm = (a[2][j] - a[0][j]) / (2 * DTH);
        float w0 = (a[3][j] - a[1][j]) / (2 * DTH);
        float wp = (a[4][j] - a[2][j]) / (2 * DTH);
        if (j > 0 && std::fabs(w0) < W_EPS) break;      // 后面的骨牌几乎不动：已经靠稳
        t.theta[j] = a[2][j];
        t.w[j]  = (j == 0) ? 1.0f : w0;
        t.dw[j] = (j == 0) ? 0.0f : (wp - wm) / (2 * DTH);
        t.len = j + 1;
    }
    return t;
}

// 第 k 个接触（后块 head-k 压在前块 head-k+1 上）的力臂系数：
//   法向力 F 对后块的广义力 = F·Gr，对前块 = F·Gf；摩擦按相对滑动方向 sgn 计入
struct ContactCoef { float Gr = 0, Gf = 0; };
static ContactCoef contactCoef(const Scene& s, int rear, float thR, float thF,
                               float omR, float omF, float mu) {
    float sl0, sl1, sl2, sl3;
    float Dr = (contactGap(s, rear, thR + DTH, thF, &sl0) - contactGap(s, rear, thR - DTH, thF, &sl1)) / (2 * DTH);
    float Df = (contactGap(s, rear, thR, thF + DTH, &sl2) - contactGap(s, rear, thR, thF - DTH, &sl3)) / (2 * DTH);
    float Sr = (sl0 - sl1) / (2 * DTH), Sf = (sl2 - sl3) / (2 * DTH);
    float slideRate = Sr * omR + Sf * omF;               // 接触点的相对滑动速度
    // 滑动方向：几乎不滑时摩擦方向在 ±1 之间平滑过渡（静摩擦的近似），避免数值来回跳
    float sgn = std::tanh(slideRate / 0.5f);
    ContactCoef c;
    c.Gr = Dr - mu * sgn * Sr;
    c.Gf = Df - mu * sgn * Sf;
    return c;
}

// 解整列的转动方程。对第 j 块：I·(w_j·X + c_j) − b_j = F_j·Gr_j + F_{j+1}·Gf_{j+1}
//   动力学：X = 车头角加速度 α，c_j = w_j'·ω²，b_j = 重力力矩 τ_j
//   碰撞：  X = 碰后车头转速，  c_j = −碰前转速，b_j = 0（F 为冲量）
// 从列尾开始逐块把 F 表示成 p + q·X，在车头处解出 X。返回 X，F 存入 forces
static float solveTrain(const Train& t, const ContactCoef* coef, const float* c, const float* b, float* forces) {
    float p[MAX_LINKS + 1], q[MAX_LINKS + 1];
    int last = t.len - 1;
    p[t.len] = 0; q[t.len] = 0;                          // 列尾后面没有力
    for (int j = last; j >= 1; --j) {
        float Gr = coef[j].Gr;
        float Gf = (j + 1 <= last) ? coef[j + 1].Gf : 0.0f;
        if (std::fabs(Gr) < 1e-6f) { p[j] = 0; q[j] = 0; continue; }
        // F_j = (I·(w_j X + c_j) − b_j − F_{j+1}·Gf_{j+1}) / Gr_j
        p[j] = (I_UNIT * c[j] - b[j] - p[j + 1] * Gf) / Gr;
        q[j] = (I_UNIT * t.w[j] - q[j + 1] * Gf) / Gr;
    }
    float Gf1 = (t.len > 1) ? coef[1].Gf : 0.0f;
    // 车头：I·(X + c_0) − b_0 − F_1·Gf_1 = 0
    float A0 = I_UNIT * c[0] - b[0] - p[1] * Gf1;
    float A1 = I_UNIT - q[1] * Gf1;
    float X = (std::fabs(A1) > 1e-9f) ? -A0 / A1 : 0.0f;
    if (forces) for (int j = 1; j <= last; ++j) forces[j] = p[j] + q[j] * X;
    return X;
}

static void fillCoef(const Scene& s, const Train& t, float omegaHead, float mu, ContactCoef* coef) {
    for (int j = 1; j < t.len; ++j) {
        int rear = t.head - j;
        coef[j] = contactCoef(s, rear, t.theta[j], t.theta[j - 1],
                              t.w[j] * omegaHead, t.w[j - 1] * omegaHead, mu);
    }
}

void physicsReset(Scene& s) {
    for (auto& d : s.dominoes) { d.theta = 0; d.omega = 0; d.state = DominoState::Standing; }
    g_time = 0;
    g_hitTime.assign(s.dominoes.size(), -1.0f);
    g_front = -1;
}

void pushDomino(Scene& s, int i, float omega0) {
    if (i < 0 || i >= (int)s.dominoes.size()) return;
    if (g_hitTime.size() != s.dominoes.size()) g_hitTime.assign(s.dominoes.size(), -1.0f);
    auto& d = s.dominoes[i];
    if (d.state == DominoState::Standing) {
        d.state = DominoState::Falling;
        if (g_hitTime[i] < 0) g_hitTime[i] = g_time;
        if (i > g_front) g_front = i;
    }
    if (d.state == DominoState::Falling) d.omega += omega0;
}

// 车头 h 撞上第 h+1 块：合并成一列，用冲量方程求碰后整列转速
static void collide(Scene& s, int h) {
    Domino& head = s.dominoes[h];
    // 前方列车的车头：next 自己（站着或正在倒），或 next 倚靠的更前面那块
    int f = h + 1;
    while (f + 1 < (int)s.dominoes.size() && s.dominoes[f].state == DominoState::Leaning) ++f;
    Domino& frontHead = s.dominoes[f];

    head.theta = contactTilt(s, h, s.dominoes[h + 1].theta);   // 刚好贴上
    head.state = DominoState::Leaning;
    if (g_hitTime[h + 1] < 0) g_hitTime[h + 1] = g_time;
    if (h + 1 > g_front) g_front = h + 1;

    if (frontHead.state == DominoState::Fallen) {        // 撞上已经停下的一列：整列停住
        for (int j = h; j >= 0 && s.dominoes[j].state == DominoState::Leaning; --j) s.dominoes[j].omega = 0;
        return;
    }
    if (frontHead.state == DominoState::Standing) frontHead.state = DominoState::Falling;

    // 新列车（车头 f），碰前各块转速就是它们现在存的 omega
    Train t = buildTrain(s, f, frontHead.theta);
    float c[MAX_LINKS], b[MAX_LINKS];
    for (int j = 0; j < t.len; ++j) { c[j] = -s.dominoes[f - j].omega; b[j] = 0.0f; }
    ContactCoef coef[MAX_LINKS];
    // 先不计摩擦求一次碰后转速，用它判断各接触点的滑动方向，再计入摩擦重新求
    fillCoef(s, t, 0.0f, 0.0f, coef);
    float X = solveTrain(t, coef, c, b, nullptr);
    fillCoef(s, t, X, s.friction, coef);
    X = solveTrain(t, coef, c, b, nullptr);
    if (X < 0.0f) X = 0.0f;
    for (int j = 0; j < t.len; ++j) s.dominoes[f - j].omega = t.w[j] * X;
}

static void step(Scene& s, float dt) {
    const int n = (int)s.dominoes.size();
    if ((int)g_hitTime.size() != n) g_hitTime.assign(n, -1.0f);
    g_time += dt;

    for (int h = n - 1; h >= 0; --h) {
        Domino& d = s.dominoes[h];
        if (d.state != DominoState::Falling) continue;    // 只有车头是独立运动的

        // 1) 整列转动方程，求车头角加速度（含重力、倚靠骨牌的推力、摩擦）
        Train t = buildTrain(s, h, d.theta);
        float c[MAX_LINKS], b[MAX_LINKS];
        for (int j = 0; j < t.len; ++j) {
            c[j] = t.dw[j] * d.omega * d.omega;
            b[j] = gravityTorque(t.theta[j], s.dominoes[h - j].slope);
        }
        ContactCoef coef[MAX_LINKS];
        fillCoef(s, t, d.omega, s.friction, coef);
        float alpha = solveTrain(t, coef, c, b, nullptr);

        // 2) 半隐式欧拉
        d.omega += alpha * dt;
        d.theta += d.omega * dt;
        if (d.theta <= 0.0f) {                            // 推得太轻：倒回来立住
            d.theta = 0; d.omega = 0; d.state = DominoState::Standing;
        } else if (d.theta >= PI * 0.5f) {                // 车头平躺（最后一块，或者够不着下一块）
            d.theta = PI * 0.5f; d.omega = 0; d.state = DominoState::Fallen;
        }

        // 3) 身后倚靠的骨牌按约束跟上（论文模型：列车一旦形成就保持接触）
        float a[MAX_LINKS];
        int L = composeTrain(s, h, d.theta, a);
        int used = (t.len < L) ? t.len : L;
        for (int j = 1; j < used; ++j) {
            Domino& bdom = s.dominoes[h - j];
            bdom.theta = a[j];
            bdom.omega = t.w[j] * d.omega;
        }

        // 4) 车头撞上下一块
        if (d.state == DominoState::Falling && h + 1 < n) {
            float limit = contactTilt(s, h, s.dominoes[h + 1].theta);
            if (limit < NO_CONTACT && d.theta >= limit) collide(s, h);
        }
    }
}

void physicsUpdate(Scene& s, float elapsed) {
    static float acc = 0;
    acc += elapsed;
    if (acc > 0.1f) acc = 0.1f;          // 防止卡顿后一次算太多步
    while (acc >= PHYS_DT) { step(s, PHYS_DT); acc -= PHYS_DT; }
}

float physicsTime() { return g_time; }
int   physicsFrontIndex() { return g_front; }

// 传播速度：最近 5 块被撞到的骨牌，用它们之间的距离除以所用时间
float physicsWaveSpeed(const Scene& s) {
    int f = g_front;
    if (f < 5 || f >= (int)g_hitTime.size() || g_hitTime[f] < 0 || g_hitTime[f - 5] < 0) return 0.0f;
    float dist = 0;
    for (int j = f - 5; j < f; ++j) dist += length(s.dominoes[j + 1].pos - s.dominoes[j].pos);
    float dtime = g_hitTime[f] - g_hitTime[f - 5];
    return dtime > 1e-6f ? dist / dtime : 0.0f;
}
