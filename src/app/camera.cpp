#include "app/camera.h"
#include "common/gl.h"
#include <cmath>

// TODO(E): Edit 模式改用 glOrtho 俯视（相机在正上方，看 -y），路径不变形
//          Watch 模式用下面的透视；鼠标拖动改 yawDeg/pitchDeg，滚轮改 dist
void applyCamera(const Scene& s, const Camera& c, int w, int h) {
    (void)s;
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluPerspective(45.0, (double)w / (h > 0 ? h : 1), 0.5, 500.0);

    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    float yr = c.yawDeg * PI / 180, pr = c.pitchDeg * PI / 180;
    Vec3 eye = c.target + Vec3(c.dist * std::cos(pr) * std::sin(yr),
                               c.dist * std::sin(pr),
                               c.dist * std::cos(pr) * std::cos(yr));
    gluLookAt(eye.x, eye.y, eye.z, c.target.x, c.target.y, c.target.z, 0, 1, 0);
}
