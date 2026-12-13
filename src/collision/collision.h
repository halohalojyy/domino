#pragma once
// ============================================================
// 核心 ② 碰撞检测    负责人：B
// 只改 src/collision/ 下的文件
// ============================================================
#include <vector>
#include "common/domino.h"

struct Contact {
    int   from = -1;      // 正在倒的骨牌
    int   to   = -1;      // 被碰到的骨牌（一般是 from+1）
    Vec3  pointWorld;     // 接触点世界坐标
    Vec3  pointLocalTo;   // 接触点在 to 局部坐标系下的坐标
    float depth = 0;      // 穿透深度（>0 表示已经穿进去了，C 用来修正）
};

// 第 i 块的顶部前棱是否碰到第 i+1 块；碰到则填 out 并返回 true
// 做法：dominoModelMatrix(i) 求顶棱端点世界坐标 -> dominoModelMatrix(i+1).inverseRigid() 变到局部 -> 和轴对齐包围盒比较
bool checkNext(const Scene& s, int i, Contact& out);

// 只判断是否接触、不求接触点，比 checkNext 快，给物理的接触约束（二分法）用
bool touchesNext(const Scene& s, int i);

// 找出这一时刻所有接触（选做：分叉路径时用均匀网格只查附近的骨牌）
void detectContacts(const Scene& s, std::vector<Contact>& out);

// 调试/演示用：把当前所有接触点画成红点（放在 collision_draw.cpp，E 在 main 里加一行调用）
void drawContacts(const Scene& s);