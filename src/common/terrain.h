#pragma once
// ============================================================
// 地形：高度场 + 坡度    维护：C（公共文件）
// D 用它决定骨牌的高度 pos.y 和底座坡度 slope；A 用它画地面
// 约定：地形沿世界 x 方向变化（斜坡、起伏、台阶都沿 x 方向），z 方向不变
// ============================================================
#include "vecmath.h"

enum class TerrainType { Flat, Slope, Hills, Stairs };

struct Terrain {
    TerrainType type = TerrainType::Flat;
    float slopeDeg   = 10.0f;   // Slope：坡度（度），沿 +x 方向下降为正
    float amplitude  = 2.0f;    // Hills：起伏幅度（厘米）
    float wavelength = 40.0f;   // Hills：起伏波长（厘米）
    float stepHeight = 1.0f;    // Stairs：每级台阶的高度（厘米），沿 +x 方向下降为正
    float stepLength = 12.0f;   // Stairs：每级台阶的长度（厘米）
};

// 点 (x, z) 处的地面高度
float terrainHeight(const Terrain& t, float x, float z);

// 沿水平方向 dir（只用 x、z 分量）的坡度角：前方下坡为正（弧度）。台阶的踏面是平的，返回 0
float terrainSlopeAlong(const Terrain& t, const Vec3& p, const Vec3& dir);

// 台阶：点 x 到最近台阶边沿的水平距离（厘米）；其他地形返回一个很大的数
// D 摆放时用它避免骨牌底座跨在台阶边沿上（底座厚 T，至少要离边沿 T/2）
float terrainDistToStepEdge(const Terrain& t, float x);
