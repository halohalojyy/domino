#include "physics/physics.h"
#include "collision/collision.h"
#include <vector>

void physicsReset(Scene& s) {
    for (auto& d : s.dominoes) { d.theta = 0; d.omega = 0; d.state = DominoState::Standing; }
}

void pushDomino(Scene& s, int i, float omega0) {
    if (i < 0 || i >= (int)s.dominoes.size()) return;
    s.dominoes[i].omega = omega0;
    s.dominoes[i].state = DominoState::Falling;
}

// TODO(C): 现在只是匀速转、倒到 90° 停住，没有重力、没有传递
//          要做：重力力矩 + 半隐式欧拉；detectContacts 后做冲量传递（恢复系数 e）；
//          之后用几何约束让前一块靠在后一块上（Leaning）
static void step(Scene& s, float dt) {
    for (auto& d : s.dominoes) {
        if (d.state != DominoState::Falling) continue;
        d.theta += d.omega * dt;
        if (d.theta >= PI / 2) { d.theta = PI / 2; d.omega = 0; d.state = DominoState::Fallen; }
    }
    std::vector<Contact> contacts;
    detectContacts(s, contacts);
    (void)contacts;
}

void physicsUpdate(Scene& s, float elapsed) {
    static float acc = 0;
    acc += elapsed;
    if (acc > 0.1f) acc = 0.1f;          // 防止卡顿后一次算太多步
    while (acc >= PHYS_DT) { step(s, PHYS_DT); acc -= PHYS_DT; }
}
