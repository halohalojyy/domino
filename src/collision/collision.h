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

// 接触倾角：第 i+1 块倾角为 phiNext 时，第 i 块倒到多少度会刚好碰到它（弧度）
// 用于物理的“倚靠约束” θ_i = g(θ_{i+1})。碰不到（例如间距太大、急转弯）返回一个大于 π 的数
// 两种接触都考虑：① i 的顶部前棱碰到 i+1 的背面；② i+1 背面的底棱或顶棱碰到 i 的前表面
// （底棱：后一块快躺平时翘起；顶棱：下台阶时后一块更矮）
float contactTilt(const Scene& s, int i, float phiNext);

// 接触间隙：第 i 块倾角 thI、第 i+1 块倾角 thN 时，两块之间最近的距离（厘米，<0 表示穿进去）
// slide 输出接触点沿被压表面的位置（厘米）。物理用它的导数求法向力的力臂和摩擦的力臂
float contactGap(const Scene& s, int i, float thI, float thN, float* slide);
// ===== 给 A 画接触箭头用的只读可视化查询（不参与物理、不改 Contact 结构）=====
// 接触类型：顶棱压背面 / 后一块底棱翘起顶前表面 / 下台阶时后一块顶棱顶前表面
enum class ContactKind { None = 0, TopToBack, BottomToFront, RimToFront };

struct ContactVisual {
    ContactKind kind = ContactKind::None;
    Vec3  point;                // 接触点世界坐标
    Vec3  normal;               // 接触面外法向（世界坐标，已是单位向量）
    float gap = 1e9f;           // 有向间隙：<0 穿进去，>0 还没碰上
};
// 第 i 块与第 i+1 块之间“最紧”的接触信息；和 contactGap 用同一套几何，判定一致
ContactVisual contactVisual(const Scene& s, int i);


// 找出这一时刻所有接触（选做：分叉路径时用均匀网格只查附近的骨牌）
void detectContacts(const Scene& s, std::vector<Contact>& out);

// 调试/演示用：把当前所有接触点画成红点（放在 collision_draw.cpp，E 在 main 里加一行调用）
void drawContacts(const Scene& s);
