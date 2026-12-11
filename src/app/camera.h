#pragma once
// 观察：投影切换与相机漫游    负责人：E
#include "common/domino.h"

struct Camera {
    float yawDeg = 30, pitchDeg = 35, dist = 70;   // 透视模式下绕 target 的轨道相机
    Vec3  target = Vec3(0, 0, 0);
    float orthoHalf = 40;                           // 正投影半宽（滚轮缩放）
};

// 根据 scene.mode 设置投影矩阵和观察矩阵
void applyCamera(const Scene& s, const Camera& cam, int winW, int winH);
