# 用 GitHub Desktop 协作（五人版）

## 一、第一次设置

**E（仓库管理员）做一次：**
1. 解压骨架到一个文件夹，例如 `D:\domino`。
2. GitHub Desktop → File → Add local repository → 选这个文件夹 → 提示不是仓库时点 **create a repository** → Create。
3. 左下角写提交说明 `初始化骨架` → Commit to main → 右上角 **Publish repository**（可勾选 Private）。
4. 打开 GitHub 网页上的仓库 → Settings → Collaborators → 把其余四人加进来。
5. （推荐）Settings → Branches → 给 `main` 加规则：Require a pull request before merging。这样谁都不能直接往 main 推，必须走 PR。

**其他四人：**
1. 接受邮件邀请。
2. GitHub Desktop → File → Clone repository → 选这个仓库 → Clone。
3. Current branch → **New branch**，按下面名字建自己的分支，然后 Publish branch：

| 成员 | 分支名 |
|---|---|
| A | `a-render` |
| B | `b-collision` |
| C | `c-physics` |
| D | `d-path` |
| E | `e-app` |

## 二、每天的循环

```
开工前：同步 main 到自己的分支
  └─ Current branch 选自己的分支 → Branch 菜单 → Update from main
写代码：只改自己的文件夹，能编译再提交
  └─ 小步提交：Commit to <自己的分支> → Push origin
做完一个功能：合并进 main
  └─ Branch 菜单 → Create Pull Request → 网页上写清楚做了什么 → E 检查能编译 → Merge
```

提交说明格式：`[模块] 做了什么`，例如 `[render] 补上绕前下棱倾倒的矩阵`、`[path] 弧长表`。

## 三、五条规矩

1. **只改自己的文件夹。** 这样五个人几乎不会产生冲突。
2. **`src/common/` 和 `main.cpp` 归 E。** 要加字段、加按键、加调试开关，在群里说，E 改完合并，大家 Update from main。
3. **推送前必须能编译。** main 永远保持能运行的状态，中期和结题随时能演示。
4. **不提交构建产物。** `.gitignore` 已经排除了 `build/ out/ .vs/`；GitHub Desktop 左侧出现这些文件说明哪里不对，别勾。
5. **每天 22:00 前合并一次。** 第二天大家都从最新的 main 开始。

## 四、遇到冲突怎么办

GitHub Desktop 会提示 “conflicts”。点 **Open in Visual Studio**，文件里会出现：
```
<<<<<<< HEAD
你的代码
=======
别人的代码
>>>>>>> main
```
保留正确的部分、删掉这三行标记 → 保存 → 回到 GitHub Desktop 点 Continue merge。
冲突在别人的文件里就别自己改，叫那个人来处理。

## 五、模块依赖顺序

```
A 的 dominoModelMatrix（倾倒矩阵）  ← 最先合并，B、C、E 都要用
   ├─ B 碰撞检测  ← 用 A 的矩阵和它的逆
   │    └─ C 转动传递  ← 用 B 的 Contact
   └─ E 拾取        ← 用 A 的矩阵把射线变到局部
D 路径摆放  ← 独立，可以一开始就并行做
```
