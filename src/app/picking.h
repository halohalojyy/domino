#pragma once
// 拾取：光线投射    负责人：E
#include "common/domino.h"

// 由鼠标像素坐标得到世界空间射线（必须在 applyCamera 之后调用，用 gluUnProject）
bool mouseRay(int x, int y, Vec3& origin, Vec3& dir);
// 射线与地面 y=0 求交（放控制点用）
bool rayHitGround(const Vec3& o, const Vec3& d, Vec3& hit);
// 射线变换到每块骨牌局部坐标系，与包围盒求交（slab 法），返回最近一块的下标，没有返回 -1
int  pickDomino(const Scene& s, const Vec3& o, const Vec3& d);
// 编辑模式：离点 p 最近且距离 < radius 的控制点下标
int  pickCtrlPoint(const Scene& s, const Vec3& p, float radius);
