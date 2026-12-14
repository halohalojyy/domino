#include "common/terrain.h"
#include <cmath>

float terrainHeight(const Terrain& t, float x, float z) {
    (void)z;
    switch (t.type) {
    case TerrainType::Slope:  return -std::tan(t.slopeDeg * PI / 180.0f) * x;
    case TerrainType::Hills:  return t.amplitude * std::sin(2.0f * PI * x / t.wavelength);
    case TerrainType::Stairs: return -t.stepHeight * std::floor(x / t.stepLength);
    default:                  return 0.0f;
    }
}

float terrainSlopeAlong(const Terrain& t, const Vec3& p, const Vec3& dir) {
    if (t.type == TerrainType::Flat || t.type == TerrainType::Stairs) return 0.0f;
    Vec3 d(dir.x, 0.0f, dir.z);
    float len = length(d);
    if (len < 1e-6f) return 0.0f;
    d = d * (1.0f / len);
    const float e = 0.01f;
    float dh = terrainHeight(t, p.x + d.x * e, p.z + d.z * e) - terrainHeight(t, p.x - d.x * e, p.z - d.z * e);
    return -std::atan(dh / (2.0f * e));          // 高度沿前进方向下降 → 下坡 → 正
}

float terrainDistToStepEdge(const Terrain& t, float x) {
    if (t.type != TerrainType::Stairs) return 1e9f;
    float r = std::fmod(x, t.stepLength);
    if (r < 0) r += t.stepLength;
    return std::fmin(r, t.stepLength - r);
}
