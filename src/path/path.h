#pragma once
// ============================================================
// 路径与摆放    负责人：D
// 只改 src/path/ 下的文件
// ============================================================
#include <vector>
#include "common/domino.h"

// 三次均匀 B 样条：第 seg 段、段内参数 t∈[0,1] 的点和切矢
Vec3 bsplinePoint(const std::vector<Vec3>& P, int seg, float t);
Vec3 bsplineTangent(const std::vector<Vec3>& P, int seg, float t);

void buildCurve(Scene& s);       // 由 ctrlPts 生成 curvePts（采样折线，用于绘制）
void placeDominoes(Scene& s);    // 按弧长等间距 s.spacing 摆骨牌，设置 pos 和 yaw
