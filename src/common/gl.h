#pragma once
// 统一的 OpenGL/GLUT 头文件入口：所有模块只 include 这个，避免 Windows 下头文件顺序问题
#ifdef _WIN32
#include <windows.h>
#endif
#ifdef __APPLE__
#include <GLUT/glut.h>
#else
#include <GL/glut.h>
#endif
