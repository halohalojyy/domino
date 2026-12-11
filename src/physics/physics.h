#pragma once
// ============================================================
// 核心 ③ 转动传递    负责人：C
// 只改 src/physics/ 下的文件
// ============================================================
#include "common/domino.h"

constexpr float PHYS_DT = 0.001f;   // 固定步长 1 ms

void physicsReset(Scene& s);                       // 全部扶正、角速度清零
void pushDomino(Scene& s, int i, float omega0);    // 推一下第 i 块，给初始角速度
void physicsUpdate(Scene& s, float elapsed);       // 推进 elapsed 秒（内部按 PHYS_DT 分步）
