#pragma once
// ============================================================
// 骨牌与场景的公共数据结构 —— 五个模块之间唯一的“合同”
// 负责人：E（联调）。改字段 = 改接口，必须先在群里说，大家同意后由 E 修改
// ============================================================
#include <vector>
#include "vecmath.h"
#include "terrain.h"

// 骨牌尺寸（单位：厘米），参考真实骨牌 4.8 x 2.4 x 0.75
constexpr float DOMINO_H = 4.8f;   // 高，局部 y
constexpr float DOMINO_W = 2.4f;   // 宽，局部 x
constexpr float DOMINO_T = 0.75f;  // 厚，局部 z

// ---- 局部坐标系约定（所有人都按这个来！）----
// 原点：骨牌底面中心；+y 向上；+z 是“向前倒”的方向；+x 是侧面
// 倾倒轴：前下棱，即过点 (0, 0, +T/2)、方向为 x 轴的直线
// theta > 0 表示向 +z 方向倾倒；theta = 0 竖直；约 PI/2 躺平
// yaw：绕世界 y 轴的转角，局部 +z 转到世界方向 (sin yaw, 0, cos yaw)
//      已知切线 (tx, tz) 时 yaw = atan2(tx, tz)

enum class DominoState { Standing, Falling, Leaning, Fallen };
// Standing 静止竖立；Falling 正在自由倒；Leaning 靠在下一块上；Fallen 已躺地

struct Domino {
    Vec3  pos;              // 底面中心的世界坐标（y = 0 在地面上）
    float yaw = 0;          // 朝向（弧度）
    float slope = 0;        // 底座坡度角（弧度），由 D 按地形算出；平地为 0
    float theta = 0;        // 倾角（弧度）  —— 由 C 的物理更新
    float omega = 0;        // 角速度（弧度/秒）
    DominoState state = DominoState::Standing;
    bool  selected = false; // 被拾取高亮 —— 由 E 设置，A 绘制
};

enum class ViewMode { Edit, Watch };  // Edit：俯视正投影编辑曲线；Watch：透视漫游

struct Scene {
    std::vector<Vec3>   ctrlPts;    // B 样条控制点（y = 0），D 和 E 使用
    std::vector<Vec3>   curvePts;   // 采样后的曲线折线，供绘制（D 生成，A 画）
    std::vector<Domino> dominoes;   // 沿路径的骨牌，下标即排列顺序
    float spacing   = 3.0f;         // 相邻骨牌间距（沿弧长）
    float friction  = 0.2f;         // 骨牌之间的摩擦系数 μ
    float restitution = 0.0f;       // 已不使用
    Terrain terrain;                // 地形
    float timeScale = 1.0f;         // 慢放倍率
    bool  running   = false;        // 是否在播放
    ViewMode mode   = ViewMode::Edit;
    int   selectedCtrl = -1;        // 正在拖动的控制点
};
