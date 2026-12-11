# 多米诺：基于曲线布置的多米诺骨牌三维交互仿真系统

C++17 / OpenGL（固定管线）/ freeglut / CMake

## 目录 = 分工（每人只改自己的文件夹）

| 文件夹 | 负责人 | 内容 |
|---|---|---|
| `src/render/` | A | 核心① 姿态变换（模型矩阵）、骨牌绘制、背面剔除、光照 |
| `src/collision/` | B | 核心② 碰撞检测（坐标系变换 + 包围盒） |
| `src/physics/` | C | 核心③ 转动传递（倾角、冲量、接触约束） |
| `src/path/` | D | B 样条、弧长表、按间距摆放、切矢朝向 |
| `src/app/` | E | 主程序、相机/投影切换、拾取、界面、联调 |
| `src/common/` | E 维护 | 公共数据结构 `domino.h`、数学库 `vecmath.h` —— 改之前先在群里说 |
| `CMakeLists.txt` | E 维护 | 一般不用改（新增 .cpp 会被自动收录） |

模块之间只通过 `src/common/domino.h` 里的 `Scene` / `Domino` 和各模块 `.h` 里的函数交流。
每个 `.cpp` 里的 `TODO(你的字母)` 就是你的任务。现在的版本是“桩代码”：能编译、能运行、能看到骨牌，但还倒不下去。

## 编译运行（Windows + Visual Studio 2022）

1. 安装 VS2022 时勾选“使用 C++ 的桌面开发”（自带 CMake）。
2. 准备 freeglut（二选一，E 做好后提交到仓库，其他人就不用管了）：
   - 下载 freeglut MSVC 预编译包，解压成 `third_party/freeglut/{include,lib,bin}`；
   - 或者用 vcpkg：`vcpkg install freeglut`。
3. VS2022 →“打开本地文件夹”选仓库根目录 → 等 CMake 配置完 → 启动项选 `domino.exe` → 运行。

Linux：`sudo apt install freeglut3-dev`，然后 `cmake -S . -B build && cmake --build build && ./build/domino`。

冒烟测试（不开窗口，只检查模块能跑通）：`domino --selftest`

## 操作

| 按键 | 作用 |
|---|---|
| Tab | 编辑模式 / 观看模式 切换 |
| 编辑模式左键 | 点地面加控制点；按住已有控制点拖动 |
| 观看模式左键 | 拾取骨牌并推倒 |
| 观看模式右键拖动 / 滚轮 | 绕场景旋转 / 缩放 |
| P | 推倒第一块 |
| Space | 播放 / 暂停 |
| R | 重置（全部扶正） |
| `[` `]` | 慢放 / 恢复速度 |
| C | 清空控制点 |

## 坐标约定（写代码前必读）

见 `src/common/domino.h` 顶部注释：骨牌局部原点在底面中心，+y 向上，+z 是向前倒的方向，
倾倒轴是前下棱 `(0,0,T/2)`，`theta>0` 向前倒；`yaw = atan2(tx, tz)`。

协作流程见 [docs/CONTRIBUTING.md](docs/CONTRIBUTING.md)。
