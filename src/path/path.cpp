#include "path/path.h"
#include <cmath>
#include <algorithm>
#include <vector>

namespace {

constexpr int SAMPLES_PER_SEG = 48;
constexpr int MAX_DOMINOES = 20000;

inline float basis0(float t) { const float u = 1.0f - t; return u * u * u / 6.0f; }
inline float basis1(float t) { return (3.0f * t * t * t - 6.0f * t * t + 4.0f) / 6.0f; }
inline float basis2(float t) { return (-3.0f * t * t * t + 3.0f * t * t + 3.0f * t + 1.0f) / 6.0f; }
inline float basis3(float t) { return t * t * t / 6.0f; }

inline float dbasis0(float t) { const float u = 1.0f - t; return -0.5f * u * u; }
inline float dbasis1(float t) { return 1.5f * t * t - 2.0f * t; }
inline float dbasis2(float t) { return -1.5f * t * t + t + 0.5f; }
inline float dbasis3(float t) { return 0.5f * t * t; }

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

inline int segmentCount(const std::vector<Vec3>& Q) {
    return static_cast<int>(Q.size()) - 3;
}

inline int clampSeg(int seg, int nSeg) {
    return std::max(0, std::min(seg, nSeg - 1));
}

inline float clamp01(float t) {
    return std::max(0.0f, std::min(t, 1.0f));
}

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

Vec3 evalGlobal(const std::vector<Vec3>& Q, float u) {
    const int nSeg = segmentCount(Q);
    if (nSeg <= 0) return Vec3();
    if (u <= 0.0f) return evalSegment(Q, 0, 0.0f);
    if (u >= static_cast<float>(nSeg)) return evalSegment(Q, nSeg - 1, 1.0f);
    const int seg = static_cast<int>(std::floor(u));
    return evalSegment(Q, seg, u - static_cast<float>(seg));
}

struct ArcTable {
    std::vector<Vec3>  pts;
    std::vector<float> cum;
    std::vector<float> u;
    float total = 0.0f;

    bool empty() const { return pts.size() < 2; }
};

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

Vec3 bsplinePoint(const std::vector<Vec3>& P, int seg, float t) {
    if (P.size() < 2) return P.empty() ? Vec3() : P[0];
    const std::vector<Vec3> Q = extendControlPoints(P);
    return evalSegment(Q, seg, t);
}

Vec3 bsplineTangent(const std::vector<Vec3>& P, int seg, float t) {
    if (P.size() < 2) return Vec3(0, 0, 1);

    const std::vector<Vec3> Q = extendControlPoints(P);
    const int nSeg = segmentCount(Q);
    if (nSeg <= 0) return Vec3(0, 0, 1);

    seg = clampSeg(seg, nSeg);
    t = clamp01(t);

    const Vec3 d = evalSegmentTangent(Q, seg, t);
    if (length(d) > 1e-6f) return d;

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

void buildCurve(Scene& s) {
    s.curvePts.clear();
    if (s.ctrlPts.size() < 2) return;

    const ArcTable tb = buildArcTable(s.ctrlPts);
    s.curvePts = tb.pts;
}

void placeDominoes(Scene& s) {
    s.dominoes.clear();
    if (s.ctrlPts.size() < 2) return;

    const ArcTable tb = buildArcTable(s.ctrlPts);
    if (tb.empty() || tb.total <= 1e-4f) return;

    const std::vector<Vec3> Q = extendControlPoints(s.ctrlPts);

    float step = s.spacing;
    if (!(step > 1e-3f)) step = 3.0f;

    for (float sArc = 0.0f; sArc <= tb.total + 1e-4f; sArc += step) {
        const float u = paramAtArcLength(tb, sArc);

        const int seg = static_cast<int>(std::floor(u));
        const float t = u - static_cast<float>(seg);

        Domino d;
        d.pos = evalGlobal(Q, u);
        d.pos.y = 0.0f;

        const Vec3 tan = bsplineTangent(s.ctrlPts, seg, t);
        d.yaw = std::atan2(tan.x, tan.z);

        d.theta = 0.0f;
        d.omega = 0.0f;
        d.state = DominoState::Standing;
        d.selected = false;

        s.dominoes.push_back(d);
        if (static_cast<int>(s.dominoes.size()) >= MAX_DOMINOES) break;
    }
}