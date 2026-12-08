# AEROBOT-Z

**交互式双臂仓储机器人仿真 · C++ / Bullet Physics / OpenGL**

AEROBOT-Z 将移动底盘、双机械臂、升降平台和伸缩导轨放进同一个三维仓库。操作者可以键盘驾驶底盘，切换机械臂，调整机构的作业范围，并尝试用夹爪拾取货箱。仓库里的货架、货箱和工业道具为操作提供了空间参照。

*An interactive warehouse robotics simulation combining a mobile base, two articulated arms, a lift and an extendable rail in a real-time rigid-body scene.*

![AEROBOT-Z 双臂机器人与仓库场景](screenshots/warehouse.png)

## 仿真怎么实现

- **机构与约束。** Bullet 管理刚体、碰撞和关节。机械臂使用铰链驱动，平台通过六自由度约束限制并驱动竖直运动，导轨使用滑块约束实现伸缩与滑移。
- **货箱交互。** 当选中的夹爪闭合且靠近可抓取货箱时，程序临时创建点对点约束。释放时移除约束，货箱继续参与重力和碰撞求解。
- **物理与画面同步。** 主循环处理输入、步进物理世界，再将刚体位姿转换为 OpenGL 模型矩阵。GLSL 实现 Phong 光照，HUD 显示操作提示和运行状态，三次 Bézier 曲线驱动自动巡览镜头。

输入映射见[操作手册](CONTROLS.md)。[查看升降与导轨展开画面](screenshots/lift-and-rail.png) · [查看原始概念草图](screenshots/concept-sketch.png) · [查看原始系统图](screenshots/system-diagram.png)

## 在 Windows 上运行

需要 Windows x64、Visual Studio 2022 的「使用 C++ 的桌面开发」工作负载、CMake 3.21 或更新版本、Git，以及支持 OpenGL 3.3 兼容功能的显卡驱动。首次配置时，vcpkg 会联网安装清单中的依赖。

在仓库根目录打开 PowerShell。已有 vcpkg 时，将 `VCPKG_ROOT` 设置为现有安装路径，然后执行最后一条命令。首次安装可运行以下命令，在仓库旁边准备 vcpkg。

```powershell
git clone --branch 2025.12.12 https://github.com/microsoft/vcpkg.git ..\vcpkg
& ..\vcpkg\bootstrap-vcpkg.bat -disableMetrics
$env:VCPKG_ROOT = (Resolve-Path ..\vcpkg).Path
.\build_and_run.bat
```

脚本配置并编译 Release 版本，然后从 `build` 目录启动。若手动运行已编译的程序，请使用同一个工作目录，让程序能找到地面纹理。

```powershell
Set-Location build
.\Release\aerobot_z_test.exe
```

首次体验可按方向键移动底盘，按 `R` 升高平台，按 `=` 展开导轨，再按 `V` 启动巡览。

## 仓库内容

| 路径 | 用途 |
| --- | --- |
| `aerobot_z_opengl_agv_working.cpp` | 场景、机构、物理循环、输入及渲染 |
| `CMakeLists.txt`、`vcpkg.json`、`build_and_run.bat` | 构建配置、依赖清单和 Windows 启动脚本 |
| `textures/` | 运行时加载的地面纹理 |
| `screenshots/` | 仿真截图、概念草图与系统图 |
| `aerobot_z.bullet` | 原交付包保留的 Bullet 快照。当前场景由代码创建。 |

## 项目出处

原项目为 **CST305 Computer Graphics** 课程作品，报告署名 **Liu Zehang**。概念草图与系统图取自原报告。两张三维截图截自仓库版，其中总览隐藏了 HUD。仓库版使用重新制作的地面纹理。第三方头文件的许可见 [stb_image.h](stb_image.h) 文件末尾。
