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

// 摆放模式：决定骨牌摆在哪儿（几何部分，只属于 D）
enum class PathPlacement {
    Straight,           // 首尾控制点连成直线，等距摆
    Curve,              // 沿 B 样条等弧长摆（默认，原来的行为）
    ProgressiveSparse   // 间距从 spacing 逐渐增大到 6 cm，用来演示链条在哪断开
};

void pathSetPlacement(PathPlacement m);   // E 接按键时调用，改完要 rebuild()
PathPlacement pathGetPlacement();
float pathWorstTurn();                    // 相邻两块最大朝向差（弧度），急弯提示用

void buildCurve(Scene& s);       // 由 ctrlPts 生成 curvePts（采样折线，用于绘制）
void placeDominoes(Scene& s);    // 按弧长等间距摆骨牌：设 pos（含地形高度）、yaw、slope
