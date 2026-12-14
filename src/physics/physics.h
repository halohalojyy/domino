#pragma once
// ============================================================
// 核心 ③ 转动传递    负责人：C
// 模型：van Leeuwen, "The domino effect", Am. J. Phys. 78 (2010) 721
// 只改 src/physics/ 下的文件
// ============================================================
#include "common/domino.h"

constexpr float PHYS_DT = 0.001f;   // 固定步长 1 ms

void physicsReset(Scene& s);                       // 全部扶正、角速度清零
void pushDomino(Scene& s, int i, float omega0);    // 推一下第 i 块，给初始角速度（弧度/秒）
void physicsUpdate(Scene& s, float elapsed);       // 推进 elapsed 秒（内部按 PHYS_DT 分步）

// 测量值（给 HUD 显示、做实验用）
float physicsWaveSpeed(const Scene& s);   // 最近几次碰撞测得的传播速度，cm/s；还没传起来时为 0
int   physicsFrontIndex();     // 目前倒到第几块（最前面被撞到的骨牌下标），没开始为 -1
float physicsTime();           // 推倒后经过的仿真时间，秒
