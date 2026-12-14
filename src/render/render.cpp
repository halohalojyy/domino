#include "render/render.h"
#include "common/gl.h"
#include "collision/collision.h"
#include <cmath>
#include <cstdio>

Mat4 dominoModelMatrix(const Domino& d) {
    // 骨牌局部 +z 是倾倒方向。先在未旋转的局部坐标中绕前下棱
    // (0, 0, T/2) 倾斜，再进行朝向和世界位置变换。
    const Vec3 pivot(0.0f, 0.0f, DOMINO_T * 0.5f);
    return Mat4::translate(d.pos)
         * Mat4::rotateY(d.yaw)
         * Mat4::rotateX(d.slope)      // 底座贴合坡面（平地 slope = 0，与原来完全相同）
         * Mat4::translate(pivot)
         * Mat4::rotateX(d.theta)
         * Mat4::translate(-pivot);
}

void renderInit() {
    glClearColor(0.93f, 0.93f, 0.90f, 1.f);
    glEnable(GL_DEPTH_TEST);

    // drawDominoFaces 中每个面的顶点都从盒子外侧看为逆时针。
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    glFrontFace(GL_CCW);

    // 骨牌使用非均匀缩放，变换后的法向必须重新归一化。
    glEnable(GL_NORMALIZE);
    glShadeModel(GL_SMOOTH);

    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    glEnable(GL_COLOR_MATERIAL);
    glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);

    const GLfloat sceneAmbient[] = {0.34f, 0.34f, 0.34f, 1.0f};
    const GLfloat lightDiffuse[] = {1.0f, 0.97f, 0.90f, 1.0f};
    const GLfloat lightSpecular[] = {0.35f, 0.35f, 0.35f, 1.0f};
    // 从镜头一侧的左上方照向骨牌，使顶面、前面和侧面有明显亮度差。
    const GLfloat lightDirection[] = {0.45f, 0.85f, 0.65f, 0.0f};
    const GLfloat materialSpecular[] = {0.30f, 0.30f, 0.30f, 1.0f};

    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, sceneAmbient);
    glLightfv(GL_LIGHT0, GL_DIFFUSE, lightDiffuse);
    glLightfv(GL_LIGHT0, GL_SPECULAR, lightSpecular);
    glLightfv(GL_LIGHT0, GL_POSITION, lightDirection);
    glMaterialfv(GL_FRONT, GL_SPECULAR, materialSpecular);
    glMaterialf(GL_FRONT, GL_SHININESS, 24.0f);
}

// 地面：平地画网格；其他地形画带光照的实心表面，再叠一层贴着地面的网格线
// 地形只沿 x 方向变化，所以每一条 x 方向的窄带都是一个平面四边形
static void terrainNormal(const Terrain& t, float x0, float x1, float& nx, float& ny) {
    float dh = terrainHeight(t, x1, 0) - terrainHeight(t, x0, 0);
    float dx = x1 - x0, len = std::sqrt(dh * dh + dx * dx);
    nx = -dh / len; ny = dx / len;
}

static void drawGround(const Terrain& t) {
    const float R = 50.0f;
    if (t.type != TerrainType::Flat) {
        glEnable(GL_LIGHTING);
        glColor3f(0.82f, 0.80f, 0.74f);
        glBegin(GL_QUADS);
        if (t.type == TerrainType::Stairs) {
            // 台阶：每级踏面是水平面，两级之间加一个竖直的立面
            float x0 = std::floor(-R / t.stepLength) * t.stepLength;
            for (float x = x0; x < R; x += t.stepLength) {
                float xa = std::fmax(x, -R), xb = std::fmin(x + t.stepLength, R);
                float y = terrainHeight(t, xa + 1e-3f, 0);
                glNormal3f(0, 1, 0);
                glVertex3f(xa, y, R); glVertex3f(xb, y, R); glVertex3f(xb, y, -R); glVertex3f(xa, y, -R);
                float y2 = terrainHeight(t, xb + 1e-3f, 0);   // 下一级的高度
                if (xb < R) {
                    glNormal3f(y2 < y ? 1.0f : -1.0f, 0, 0);
                    glVertex3f(xb, y, -R); glVertex3f(xb, y, R); glVertex3f(xb, y2, R); glVertex3f(xb, y2, -R);
                }
            }
        } else {
            const float dx = 0.5f;
            for (float x = -R; x < R; x += dx) {
                float y0 = terrainHeight(t, x, 0), y1 = terrainHeight(t, x + dx, 0);
                float nx, ny; terrainNormal(t, x, x + dx, nx, ny);
                glNormal3f(nx, ny, 0);
                glVertex3f(x, y0, R); glVertex3f(x + dx, y1, R); glVertex3f(x + dx, y1, -R); glVertex3f(x, y0, -R);
            }
        }
        glEnd();
        glDisable(GL_LIGHTING);
    }
    // 网格线（略高于地面，避免和地面闪烁）
    glColor3f(0.68f, 0.68f, 0.64f);
    glBegin(GL_LINES);
    for (int i = -50; i <= 50; i += 5) {
        float xi = (float)i;
        glVertex3f(xi, terrainHeight(t, xi + 1e-3f, 0) + 0.02f, -R);
        glVertex3f(xi, terrainHeight(t, xi + 1e-3f, 0) + 0.02f,  R);
        for (float x = -R; x < R; x += 0.5f) {                 // 沿 x 方向的线贴着地形
            glVertex3f(x,        terrainHeight(t, x, 0) + 0.02f,        xi);
            glVertex3f(x + 0.5f, terrainHeight(t, x + 0.5f, 0) + 0.02f, xi);
        }
    }
    glEnd();
}

static void drawPath(const Scene& s) {
    glColor3f(0.2f, 0.4f, 0.8f);
    glBegin(GL_LINE_STRIP);
    for (auto& p : s.curvePts) glVertex3f(p.x, terrainHeight(s.terrain, p.x, p.z) + 0.05f, p.z);
    glEnd();
    if (s.mode == ViewMode::Edit) {
        glPointSize(8);
        glBegin(GL_POINTS);
        for (size_t i = 0; i < s.ctrlPts.size(); ++i) {
            if ((int)i == s.selectedCtrl) glColor3f(1, 0.4f, 0); else glColor3f(0.8f, 0.1f, 0.1f);
            glVertex3f(s.ctrlPts[i].x, terrainHeight(s.terrain, s.ctrlPts[i].x, s.ctrlPts[i].z) + 0.1f, s.ctrlPts[i].z);
        }
        glEnd();
    }
}

// 局部坐标中的骨牌盒：底面中心为原点，范围为
// [-W/2, W/2] x [0, H] x [-T/2, T/2]。
static void drawDominoFaces() {
    const float x = DOMINO_W * 0.5f;
    const float y = DOMINO_H;
    const float z = DOMINO_T * 0.5f;

    glBegin(GL_QUADS);

    // 底面，法向 -y
    glNormal3f(0.0f, -1.0f, 0.0f);
    glVertex3f(-x, 0.0f, -z);
    glVertex3f( x, 0.0f, -z);
    glVertex3f( x, 0.0f,  z);
    glVertex3f(-x, 0.0f,  z);

    // 顶面，法向 +y
    glNormal3f(0.0f, 1.0f, 0.0f);
    glVertex3f(-x, y, -z);
    glVertex3f(-x, y,  z);
    glVertex3f( x, y,  z);
    glVertex3f( x, y, -z);

    // 前面，法向 +z（骨牌倾倒方向）
    glNormal3f(0.0f, 0.0f, 1.0f);
    glVertex3f(-x, 0.0f, z);
    glVertex3f( x, 0.0f, z);
    glVertex3f( x, y,    z);
    glVertex3f(-x, y,    z);

    // 后面，法向 -z
    glNormal3f(0.0f, 0.0f, -1.0f);
    glVertex3f( x, 0.0f, -z);
    glVertex3f(-x, 0.0f, -z);
    glVertex3f(-x, y,    -z);
    glVertex3f( x, y,    -z);

    // 右面，法向 +x
    glNormal3f(1.0f, 0.0f, 0.0f);
    glVertex3f(x, 0.0f,  z);
    glVertex3f(x, 0.0f, -z);
    glVertex3f(x, y,    -z);
    glVertex3f(x, y,     z);

    // 左面，法向 -x
    glNormal3f(-1.0f, 0.0f, 0.0f);
    glVertex3f(-x, 0.0f, -z);
    glVertex3f(-x, 0.0f,  z);
    glVertex3f(-x, y,     z);
    glVertex3f(-x, y,    -z);

    glEnd();
}

static void drawDominoEdges() {
    const float x = DOMINO_W * 0.5f;
    const float y = DOMINO_H;
    const float z = DOMINO_T * 0.5f;

    glBegin(GL_LINES);

    // 底框
    glVertex3f(-x, 0.0f, -z); glVertex3f( x, 0.0f, -z);
    glVertex3f( x, 0.0f, -z); glVertex3f( x, 0.0f,  z);
    glVertex3f( x, 0.0f,  z); glVertex3f(-x, 0.0f,  z);
    glVertex3f(-x, 0.0f,  z); glVertex3f(-x, 0.0f, -z);

    // 顶框
    glVertex3f(-x, y, -z); glVertex3f( x, y, -z);
    glVertex3f( x, y, -z); glVertex3f( x, y,  z);
    glVertex3f( x, y,  z); glVertex3f(-x, y,  z);
    glVertex3f(-x, y,  z); glVertex3f(-x, y, -z);

    // 四条竖棱
    glVertex3f(-x, 0.0f, -z); glVertex3f(-x, y, -z);
    glVertex3f( x, 0.0f, -z); glVertex3f( x, y, -z);
    glVertex3f( x, 0.0f,  z); glVertex3f( x, y,  z);
    glVertex3f(-x, 0.0f,  z); glVertex3f(-x, y,  z);

    glEnd();
}

static void dominoStateColor(DominoState state) {
    switch (state) {
    case DominoState::Standing:
        glColor3f(0.42f, 0.48f, 0.58f);   // 蓝灰
        break;
    case DominoState::Falling:
        glColor3f(0.95f, 0.48f, 0.18f);   // 暖橙：当前车头
        break;
    case DominoState::Leaning:
        glColor3f(0.25f, 0.62f, 0.54f);   // 青绿：倚靠中的列车
        break;
    case DominoState::Fallen:
        glColor3f(0.62f, 0.62f, 0.60f);   // 浅灰：已倒地
        break;
    }
}

static void drawDomino(const Domino& d, bool cannotReachNext) {
    glPushMatrix();
    glMultMatrixf(dominoModelMatrix(d).m);   // 与碰撞用的是同一个矩阵，保证画面和计算一致

    dominoStateColor(d.state);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.0f, 1.0f);
    drawDominoFaces();
    glDisable(GL_POLYGON_OFFSET_FILL);

    glDisable(GL_LIGHTING);
    glLineWidth(d.selected ? 2.5f : 1.25f);
    if (cannotReachNext) glColor3f(0.86f, 0.20f, 0.16f);
    else if (d.selected) glColor3f(1.0f, 0.78f, 0.28f);
    else                 glColor3f(0.9f, 0.9f, 0.9f);
    drawDominoEdges();
    glLineWidth(1.0f);
    glEnable(GL_LIGHTING);

    glPopMatrix();
}

static void drawSceneText(float x, float y, float z, const char* text) {
    glRasterPos3f(x, y, z);
    for (const char* p = text; *p; ++p) {
        glutBitmapCharacter(GLUT_BITMAP_9_BY_15, *p);
    }
}

// 间距线画在两个底座中心之间。数字显示世界空间中心距；
// “够不着”直接使用 B 的解析接触接口，避免 A 自己重新判断碰撞。
static void drawSpacingHints(const Scene& s, const std::vector<unsigned char>& cannotReach) {
    if (s.dominoes.size() < 2) return;

    glPushAttrib(GL_ENABLE_BIT | GL_LINE_BIT | GL_CURRENT_BIT | GL_DEPTH_BUFFER_BIT);
    glDisable(GL_LIGHTING);
    glDisable(GL_DEPTH_TEST);
    glLineWidth(1.25f);

    for (int i = 0; i + 1 < (int)s.dominoes.size(); ++i) {
        const Vec3 a = s.dominoes[i].pos;
        const Vec3 b = s.dominoes[i + 1].pos;
        const float centerDistance = length(b - a);
        const bool unreachable = cannotReach[i] != 0;
        const bool critical = !unreachable && centerDistance >= (DOMINO_H + DOMINO_T) * 0.95f;

        if (unreachable)     glColor3f(0.86f, 0.20f, 0.16f);
        else if (critical)   glColor3f(0.82f, 0.58f, 0.16f);
        else                 glColor3f(0.24f, 0.58f, 0.45f);

        const float lineY = std::fmax(a.y, b.y) + 0.12f;
        glBegin(GL_LINES);
        glVertex3f(a.x, lineY, a.z);
        glVertex3f(b.x, lineY, b.z);
        glEnd();

        char label[32];
        std::snprintf(label, sizeof(label), unreachable ? "%.1f!" : "%.1f", centerDistance);
        const float labelY = lineY + 0.28f + (i % 2 ? 0.18f : 0.0f);
        drawSceneText((a.x + b.x) * 0.5f, labelY, (a.z + b.z) * 0.5f, label);
    }

    glPopAttrib();
}

void drawScene(const Scene& s) {
    glDisable(GL_LIGHTING);
    drawGround(s.terrain);
    drawPath(s);
    glEnable(GL_LIGHTING);

    std::vector<unsigned char> cannotReach;
    if (s.dominoes.size() > 1) {
        cannotReach.resize(s.dominoes.size() - 1, 0);
        for (int i = 0; i + 1 < (int)s.dominoes.size(); ++i) {
            cannotReach[i] = contactTilt(s, i, 0.0f) > PI ? 1 : 0;
        }
    }

    for (size_t i = 0; i < s.dominoes.size(); ++i) {
        const bool noNextContact = i < cannotReach.size() && cannotReach[i] != 0;
        drawDomino(s.dominoes[i], noNextContact);
    }
    drawSpacingHints(s, cannotReach);
}
