#include "render/render.h"
#include "common/gl.h"

Mat4 dominoModelMatrix(const Domino& d) {
    // 骨牌局部 +z 是倾倒方向。先在未旋转的局部坐标中绕前下棱
    // (0, 0, T/2) 倾斜，再进行朝向和世界位置变换。
    const Vec3 pivot(0.0f, 0.0f, DOMINO_T * 0.5f);
    return Mat4::translate(d.pos)
         * Mat4::rotateY(d.yaw)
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

static void drawDomino(const Domino& d) {
    glPushMatrix();
    glMultMatrixf(dominoModelMatrix(d).m);   // 与碰撞用的是同一个矩阵，保证画面和计算一致

    if (d.selected) glColor3f(1.0f, 0.52f, 0.10f);
    else             glColor3f(0.42f, 0.48f, 0.58f);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.0f, 1.0f);
    drawDominoFaces();
    glDisable(GL_POLYGON_OFFSET_FILL);

    glDisable(GL_LIGHTING);
    glLineWidth(1.25f);
    glColor3f(0.9f, 0.9f, 0.9f);
    drawDominoEdges();
    glEnable(GL_LIGHTING);

    glPopMatrix();
}

void drawScene(const Scene& s) {
    glDisable(GL_LIGHTING);
    drawGround();
    drawPath(s);
    glEnable(GL_LIGHTING);
    for (auto& d : s.dominoes) drawDomino(d);
}
