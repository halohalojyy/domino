// ============================================================
// 程序入口、GLUT 回调、模块组装    负责人：E
// 其他人不要直接改这个文件；需要加按键/调试开关，在群里告诉 E
// ============================================================
#include "common/gl.h"
#include "common/domino.h"
#include "render/render.h"
#include "physics/physics.h"
#include "path/path.h"
#include "collision/collision.h"   // B: 碰撞接触点可视化（组长授权接入）
#include "app/camera.h"
#include "app/picking.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>

static Scene  g_scene;
static Camera g_cam;
static int    g_w = 1280, g_h = 800;
static int    g_lastTime = 0;
static int    g_mouseBtn = -1, g_mx = 0, g_my = 0;

static void rebuild() {          // 控制点变了 -> 重新生成曲线和骨牌
    buildCurve(g_scene);
    placeDominoes(g_scene);
    physicsReset(g_scene);
}

static void drawText(int x, int y, const char* s) {
    glRasterPos2i(x, y);
    for (; *s; ++s) glutBitmapCharacter(GLUT_BITMAP_9_BY_15, *s);
}

static void drawHUD() {
    glMatrixMode(GL_PROJECTION); glPushMatrix(); glLoadIdentity();
    gluOrtho2D(0, g_w, 0, g_h);
    glMatrixMode(GL_MODELVIEW); glPushMatrix(); glLoadIdentity();
    glDisable(GL_DEPTH_TEST);
    glColor3f(0.1f, 0.1f, 0.1f);
    char buf[256];
    std::snprintf(buf, sizeof buf, "[%s]  dominoes: %d  speed x%.2f  %s",
                  g_scene.mode == ViewMode::Edit ? "EDIT" : "WATCH",
                  (int)g_scene.dominoes.size(), g_scene.timeScale,
                  g_scene.running ? "RUNNING" : "PAUSED");
    drawText(10, g_h - 20, buf);
    drawText(10, 12, "Tab mode | P push | Space run/pause | R reset | [ ] speed | C clear | Esc quit");
    glEnable(GL_DEPTH_TEST);
    glPopMatrix(); glMatrixMode(GL_PROJECTION); glPopMatrix(); glMatrixMode(GL_MODELVIEW);
}

static void display() {
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    applyCamera(g_scene, g_cam, g_w, g_h);
    drawScene(g_scene);
    drawContacts(g_scene);   // B: 画出碰撞接触点红点（组长授权接入）
    drawHUD();
    glutSwapBuffers();             // 双缓冲
}

static void reshape(int w, int h) { g_w = w; g_h = h; glViewport(0, 0, w, h); }

static void idle() {
    int now = glutGet(GLUT_ELAPSED_TIME);
    float dt = (now - g_lastTime) / 1000.0f;
    g_lastTime = now;
    if (g_scene.running) physicsUpdate(g_scene, dt * g_scene.timeScale);
    glutPostRedisplay();
}

static void keyboard(unsigned char key, int, int) {
    switch (key) {
    case 27: std::exit(0);
    case '\t': g_scene.mode = g_scene.mode == ViewMode::Edit ? ViewMode::Watch : ViewMode::Edit; break;
    case ' ': g_scene.running = !g_scene.running; break;
    case 'p': case 'P': pushDomino(g_scene, 0, 3.0f); g_scene.running = true; break;
    case 'r': case 'R': physicsReset(g_scene); g_scene.running = false; break;
    case '[': g_scene.timeScale *= 0.5f; break;
    case ']': g_scene.timeScale *= 2.0f; if (g_scene.timeScale > 1) g_scene.timeScale = 1; break;
    case 'c': case 'C': g_scene.ctrlPts.clear(); rebuild(); break;
    }
}

static void mouse(int btn, int st, int x, int y) {
    g_mouseBtn = (st == GLUT_DOWN) ? btn : -1;
    g_mx = x; g_my = y;
    if (st != GLUT_DOWN) { g_scene.selectedCtrl = -1; return; }

    // 滚轮（freeglut 把滚轮报告为按钮 3/4）
    if (btn == 3 || btn == 4) {
        float k = (btn == 3) ? 0.9f : 1.1f;
        g_cam.dist *= k; g_cam.orthoHalf *= k;
        return;
    }

    applyCamera(g_scene, g_cam, g_w, g_h);
    Vec3 o, d;
    if (!mouseRay(x, y, o, d)) return;          // E 实现 mouseRay 之前，点击无效

    if (g_scene.mode == ViewMode::Edit && btn == GLUT_LEFT_BUTTON) {
        Vec3 hit;
        if (!rayHitGround(o, d, hit)) return;
        int k = pickCtrlPoint(g_scene, hit, 1.5f);
        if (k >= 0) g_scene.selectedCtrl = k;   // 选中已有控制点，开始拖动
        else { g_scene.ctrlPts.push_back(hit); rebuild(); }
    } else if (g_scene.mode == ViewMode::Watch && btn == GLUT_LEFT_BUTTON) {
        int k = pickDomino(g_scene, o, d);
        for (auto& dm : g_scene.dominoes) dm.selected = false;
        if (k >= 0) { g_scene.dominoes[k].selected = true; pushDomino(g_scene, k, 1.5f); g_scene.running = true; }
    }
}

static void motion(int x, int y) {
    if (g_scene.mode == ViewMode::Edit && g_scene.selectedCtrl >= 0) {
        applyCamera(g_scene, g_cam, g_w, g_h);
        Vec3 o, d, hit;
        if (mouseRay(x, y, o, d) && rayHitGround(o, d, hit)) {
            g_scene.ctrlPts[g_scene.selectedCtrl] = hit;
            rebuild();
        }
    } else if (g_scene.mode == ViewMode::Watch && g_mouseBtn == GLUT_RIGHT_BUTTON) {
        g_cam.yawDeg   -= (x - g_mx) * 0.4f;
        g_cam.pitchDeg += (y - g_my) * 0.4f;
        if (g_cam.pitchDeg > 89) g_cam.pitchDeg = 89;
        if (g_cam.pitchDeg < 5)  g_cam.pitchDeg = 5;
    }
    g_mx = x; g_my = y;
}

int main(int argc, char** argv) {
    glutInit(&argc, argv);
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH);
    glutInitWindowSize(g_w, g_h);
    glutCreateWindow("Domino - curve layout simulation");
    renderInit();

    // 默认一条路径，打开就能看到骨牌
    g_scene.ctrlPts = { {-30, 0, 0}, {-10, 0, 10}, {10, 0, -10}, {30, 0, 0} };
    rebuild();

    // 冒烟测试：不开窗口，检查各模块能跑通（CI/命令行用）
    if (argc > 1 && std::strcmp(argv[1], "--selftest") == 0) {
        pushDomino(g_scene, 0, 1.5f);
        for (int i = 0; i < 3000; ++i) physicsUpdate(g_scene, 0.001f);
        std::printf("dominoes=%d first.theta=%.3f\n", (int)g_scene.dominoes.size(), g_scene.dominoes[0].theta);
        return 0;
    }

    glutDisplayFunc(display);
    glutReshapeFunc(reshape);
    glutIdleFunc(idle);
    glutKeyboardFunc(keyboard);
    glutMouseFunc(mouse);
    glutMotionFunc(motion);
    g_lastTime = glutGet(GLUT_ELAPSED_TIME);
    glutMainLoop();
    return 0;
}
