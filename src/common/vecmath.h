#pragma once
// ============================================================
// 公共数学库（负责人：A；改动前在群里说一声，改完马上合并到 main）
// Mat4 采用列主序，与 OpenGL 一致：可直接 glMultMatrixf(M.m)
// ============================================================
#include <cmath>

constexpr float PI = 3.14159265358979f;

struct Vec3 {
    float x = 0, y = 0, z = 0;
    Vec3() = default;
    Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
    Vec3 operator+(const Vec3& b) const { return {x + b.x, y + b.y, z + b.z}; }
    Vec3 operator-(const Vec3& b) const { return {x - b.x, y - b.y, z - b.z}; }
    Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    Vec3 operator-() const { return {-x, -y, -z}; }
};
inline float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float length(const Vec3& a) { return std::sqrt(dot(a, a)); }
inline Vec3 normalize(const Vec3& a) { float l = length(a); return l > 1e-8f ? a * (1.0f / l) : Vec3(); }

struct Mat4 {
    float m[16];  // 列主序：m[col*4 + row]
    Mat4() { for (int i = 0; i < 16; ++i) m[i] = (i % 5 == 0) ? 1.f : 0.f; }
    float& at(int row, int col) { return m[col * 4 + row]; }
    float at(int row, int col) const { return m[col * 4 + row]; }

    Mat4 operator*(const Mat4& b) const {
        Mat4 r;
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j) {
                float s = 0;
                for (int k = 0; k < 4; ++k) s += at(i, k) * b.at(k, j);
                r.at(i, j) = s;
            }
        return r;
    }
    Vec3 transformPoint(const Vec3& p) const {   // w = 1
        return {at(0,0)*p.x + at(0,1)*p.y + at(0,2)*p.z + at(0,3),
                at(1,0)*p.x + at(1,1)*p.y + at(1,2)*p.z + at(1,3),
                at(2,0)*p.x + at(2,1)*p.y + at(2,2)*p.z + at(2,3)};
    }
    Vec3 transformDir(const Vec3& d) const {     // w = 0，不受平移影响
        return {at(0,0)*d.x + at(0,1)*d.y + at(0,2)*d.z,
                at(1,0)*d.x + at(1,1)*d.y + at(1,2)*d.z,
                at(2,0)*d.x + at(2,1)*d.y + at(2,2)*d.z};
    }

    static Mat4 translate(const Vec3& t) { Mat4 r; r.at(0,3) = t.x; r.at(1,3) = t.y; r.at(2,3) = t.z; return r; }
    // 角度均为弧度
    static Mat4 rotateX(float a) { Mat4 r; float c = std::cos(a), s = std::sin(a);
        r.at(1,1) = c; r.at(1,2) = -s; r.at(2,1) = s; r.at(2,2) = c; return r; }
    static Mat4 rotateY(float a) { Mat4 r; float c = std::cos(a), s = std::sin(a);
        r.at(0,0) = c; r.at(0,2) = s; r.at(2,0) = -s; r.at(2,2) = c; return r; }

    // 刚体变换（只含旋转+平移）的逆：[R t]^-1 = [R^T  -R^T t]
    Mat4 inverseRigid() const {
        Mat4 r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) r.at(i, j) = at(j, i);
        Vec3 t(at(0,3), at(1,3), at(2,3));
        Vec3 nt = -r.transformDir(t);
        r.at(0,3) = nt.x; r.at(1,3) = nt.y; r.at(2,3) = nt.z;
        return r;
    }
};
