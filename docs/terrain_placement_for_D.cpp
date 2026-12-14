// ============================================================
// 给 D 的参考：按地形摆放骨牌（只示意地形相关的几行，B 样条和弧长表按你现有的写法）
// 需要 #include "common/terrain.h"（domino.h 已经包含）
// ============================================================
//
// 在 placeDominoes 里，按弧长取到第 k 块骨牌的水平位置 p（x, z）和切线方向 dir 之后：
//
//     Domino d;
//     d.pos   = Vec3(p.x, terrainHeight(s.terrain, p.x, p.z), p.z);   // 高度贴地
//     d.yaw   = std::atan2(dir.x, dir.z);                              // 和原来一样
//     d.slope = terrainSlopeAlong(s.terrain, d.pos, dir);             // 底座坡度：前方下坡为正
//     s.dominoes.push_back(d);
//
// 1) 沿坡面的间距要等于 spacing：取下一块时，水平方向前进 spacing * cos(d.slope)
//    （坡度只有几度时差别很小，但这样传播速度和平地才可比）
//
// 2) 台阶：骨牌底座不能跨在台阶边沿上（底座厚 T = 0.75 cm）
//        while (terrainDistToStepEdge(s.terrain, p.x) < DOMINO_T * 0.5f + 0.2f) {
//            u += 0.05f;            // 沿弧长往前挪一点
//            p = curvePointAt(u);   // 你的“按弧长取点”函数
//        }
//
// 3) 坡度限制：下坡超过约 8.9°（atan(T/H)）骨牌自己立不住。斜坡 slopeDeg 建议 ≤ 8，
//    起伏地形的最大坡度 = atan(2π·amplitude / wavelength)，也要 ≤ 8°（例如 amplitude 0.8、wavelength 40 约 7°）
//
// 4) 改了地形、间距或模式之后：重新摆放 → physicsReset(scene)
