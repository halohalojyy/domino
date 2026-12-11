#pragma once
// ============================================================
// 核心 ① 姿态变换与绘制    负责人：A
// 只改 src/render/ 下的文件
// ============================================================
#include "common/domino.h"

// 骨牌的模型矩阵（CPU 端计算，B 的碰撞、E 的拾取都要用它）
// 目标：M = T(pos) · Ry(yaw) · T(棱) · Rx(theta) · T(-棱)，棱 = (0, 0, T/2)
Mat4 dominoModelMatrix(const Domino& d);

void renderInit();                     // 深度测试、背面剔除、光照等一次性设置
void drawScene(const Scene& scene);    // 画地面、曲线、控制点、全部骨牌
