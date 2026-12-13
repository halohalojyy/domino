#include "collision/collision.h"
#include "common/gl.h"

// ============================================================
// 接触点可视化 —— 负责人 B
// 由 E 在 main.cpp 的 display() 里、drawScene(g_scene) 之后加一行：
//     drawContacts(g_scene);
// 红点会画在最前面（临时关深度测试），方便中期演示时看清。
// ============================================================
void drawContacts(const Scene& s) {
    std::vector<Contact> contacts;
    detectContacts(s, contacts);
    if (contacts.empty()) return;

    glPushAttrib(GL_ENABLE_BIT | GL_POINT_BIT);
    glDisable(GL_LIGHTING);          // 让红点颜色不受场景光照影响
    glDisable(GL_DEPTH_TEST);        // 接触点在骨牌内部，关深度测试才看得见
    glColor3f(1.0f, 0.1f, 0.1f);
    glPointSize(9.0f);
    glBegin(GL_POINTS);
    for (const Contact& c : contacts) {
        glVertex3f(c.pointWorld.x, c.pointWorld.y, c.pointWorld.z);
    }
    glEnd();
    glPopAttrib();
}
