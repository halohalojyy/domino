#include "render/render.h"
#include "common/gl.h"

// TODO(A): 补上绕前下棱倾倒的三项：T(棱) · Rx(theta) · T(-棱)
//          现在只有位置和朝向，所以骨牌“倒”不下去（倾角变了但画面不变）
Mat4 dominoModelMatrix(const Domino& d) {
    return Mat4::translate(d.pos) * Mat4::rotateY(d.yaw);
}

void renderInit() {
    glClearColor(0.93f, 0.93f, 0.90f, 1.f);
    glEnable(GL_DEPTH_TEST);   // Z-buffer
    // TODO(A): 背面剔除 glEnable(GL_CULL_FACE)，并保证自己画的盒子面朝外（逆时针）
    // TODO(A): 简单光照，否则骨牌各面同色看不出立体感
}

static void drawGround() {
    glColor3f(0.75f, 0.75f, 0.72f);
    glBegin(GL_LINES);
    for (int i = -50; i <= 50; i += 5) {
        glVertex3f((float)i, 0, -50); glVertex3f((float)i, 0, 50);
        glVertex3f(-50, 0, (float)i); glVertex3f(50, 0, (float)i);
    }
    glEnd();
}

static void drawPath(const Scene& s) {
    glColor3f(0.2f, 0.4f, 0.8f);
    glBegin(GL_LINE_STRIP);
    for (auto& p : s.curvePts) glVertex3f(p.x, 0.02f, p.z);
    glEnd();
    if (s.mode == ViewMode::Edit) {
        glPointSize(8);
        glBegin(GL_POINTS);
        for (size_t i = 0; i < s.ctrlPts.size(); ++i) {
            if ((int)i == s.selectedCtrl) glColor3f(1, 0.4f, 0); else glColor3f(0.8f, 0.1f, 0.1f);
            glVertex3f(s.ctrlPts[i].x, 0.05f, s.ctrlPts[i].z);
        }
        glEnd();
    }
}

// TODO(A): 用自己写的六个面（带法向）替换 glutSolidCube，便于背面剔除和光照
static void drawDomino(const Domino& d) {
    glPushMatrix();
    glMultMatrixf(dominoModelMatrix(d).m);   // 与碰撞用的是同一个矩阵，保证画面和计算一致
    glTranslatef(0, DOMINO_H / 2, 0);
    glScalef(DOMINO_W, DOMINO_H, DOMINO_T);
    if (d.selected) glColor3f(1.f, 0.55f, 0.1f); else glColor3f(0.15f, 0.15f, 0.18f);
    glutSolidCube(1.0);
    glColor3f(0.9f, 0.9f, 0.9f);
    glutWireCube(1.0);
    glPopMatrix();
}

void drawScene(const Scene& s) {
    drawGround();
    drawPath(s);
    for (auto& d : s.dominoes) drawDomino(d);
}
