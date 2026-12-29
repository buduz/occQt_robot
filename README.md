# occQt_robot

基于 Qt Widgets、Open CASCADE Technology（OCCT）和 Eigen 的六轴工业机器人仿真程序。项目从 [eryar 的 occQt](https://github.com/eryar/occQt) 扩展而来，内置 ABB IRB120 和 ROKAE XB7 两种机械臂、两种末端工具和六个工件。

![软件界面与主要功能](assets/软件功能介绍.png)

## 试跑一条路径

1. 在 **文件 → 导入模型 → 机器人** 中选择 **ABB_IRB120**。
2. 选择 **测试 → init**，将模型置于示例姿态。随后点击 **路径规划 → 设置起点**。
3. 打开 **视图 → 示教器**，把关节 1 调到 `0.45°`，点击 **路径规划 → 设置终点**。
4. 打开 **路径规划 → 路径规划**，选择 RRT，点击 **开始路径规划**。在这个无障碍物的短路径示例中，可将目标偏置概率设为 100%，让采样始终朝向终点。
5. 关闭规划对话框，黄色优化路径会保留。点击 **仿真路径**，模型会恢复到起点关节角并沿规划结果运动。重新设置起点会清除上一条路径。

拖动鼠标中键旋转视图，按住 Ctrl 拖动中键平移，滚轮缩放。左键点选或框选，按 Ctrl 切换选择。也可以从 **视图 → 结构图** 选择模型和连杆。

## 构建

使用支持 C++11 的编译器、Qt 5.9 或以上的 Qt 5（Core、Gui、Widgets、Network）和 OCCT 7.7。仓库已包含 Eigen 3.4.0。桌面程序需要 OpenGL，Linux 使用 X11/GLX。本次验证环境为 Ubuntu 20.04、GCC 11、Qt 5.12.8、OCCT 7.7.0。

### CMake

使用 CMake 3.16 或以上版本。在仓库根目录执行以下命令，将路径换成本机 SDK 根目录。系统已能找到 OCCT 时可以省略 `-DCASROOT`。

```sh
cmake -S . -B build -DCASROOT=/path/to/opencascade-7.7.0 -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 4
./build/occQt
```

- 安装了多套 Qt 时，用 `-DCMAKE_PREFIX_PATH=/path/to/Qt/5.x/kit` 选择与编译器匹配的一套。切换套件时请使用新的构建目录。
- 使用非标准 OCCT 布局时，可单独传入 `-DOCCT_INCLUDE_DIR=...` 和 `-DOCCT_LIB_DIR=...`，分别指向含 `Standard_Version.hxx` 和 `TKernel` 的目录。
- Windows 可在 Qt Creator 打开 `CMakeLists.txt`，选择与 OCCT 架构及 ABI 匹配的 MSVC 64 位套件。使用 Visual Studio 多配置生成器时，构建命令需加 `--config Release`，程序位于 `build/Release/occQt.exe`。运行时将对应 Qt、OCCT 和依赖库的 DLL 目录加入 `PATH`，避免混用两套 Qt。

### qmake / Qt Creator

仍可直接打开 [occQt.pro](occQt.pro)。在项目构建环境中设置 `CASROOT`，也可在 qmake 参数中指定 `OCCT_INCLUDE_DIR` 和 `OCCT_LIB_DIR`。工程默认查找 Windows SDK 的 `inc` 和 `win64/vc14/lib`，或 Linux SDK 的 `include/opencascade` 和 `lib`。

```sh
mkdir build-qmake
cd build-qmake
qmake ../occQt.pro CASROOT=/path/to/opencascade-7.7.0
make -j4
```

自定义 Linux SDK 需确保动态链接器能找到其共享库，可在启动前将 SDK 的 `lib` 目录加入 `LD_LIBRARY_PATH`。Windows 下可用对应 MSVC 环境的 `nmake`。

## 模型、工件与焊缝

程序优先使用环境变量 `OCCQT_ROBOT_DIR` 指定的模型目录，其次查找可执行文件旁的 `Robot/`，最后使用编译时的源码目录下的 `Robot/`。环境变量应直接指向含 `ABB/` 和 `ROKAE/` 的目录。发布程序时将整个 `Robot/` 放在可执行文件旁，图标已通过 `occqt.qrc` 编入程序。

- **模型导入和导出**。通过 **基本建模** 创建图元，或通过 **文件 → 导入模型 → 其它** 加载 STL、STEP。按原项目约定，`.step` 工件从毫米转换为米，`.stp` 保留本程序导出的场景数值。导入外部文件后请核对尺寸。导出机器人会生成从 `_link_0.stp` 到 `_link_6.stp` 的七个文件。
- **工件位姿**。确认工件预览时，勾选“保存位姿到工件配置文件”会更新该工件的 `robot_config.json`。只想试验时可取消勾选。
- **焊缝规划**。导入 STEP 工件后打开 **视图 → 焊接信息**，选择起止顶点并添加焊缝。也可以从工件 01 或 05 读取已有焊接信息。只设置一个安全起点时，规划器按焊缝顺序生成进场、直线焊接、转场和返回路线。写入焊接任务会更新当前工件的 STEP 文件。该扩展使用项目自定义的 `WELDTASK` 等实体。

## 仿真与通信边界

规划固定起点的工具姿态，使用离散采样检查关节限位和几何相交。优化后的路径按不超过 5 mm 的间隔复核，检查范围为连杆 2 至 6、工具与工件或障碍物之间的相交。未覆盖机座、首连杆、自碰撞、连续碰撞、速度及加速度约束。仿真结果不能单独作为实机运行依据。

**点位信息传输** 为原 XB7 实验环境保留了 TCP 服务，需手动开始监听。客户端发送 `begin` 或 `end` 请求下一个点，服务端按 `x,y,z` 返回毫米值，以回车结束。Y 轴保留原来的 −13 mm 补偿，Z 轴叠加界面设置的偏移。路径失效时会断开现有传输。协议没有身份认证或加密，仅在隔离的实验网络内使用，连接设备前请核对坐标系和偏移量。

## 测试与开发

```sh
# 无需 OCCT 或显示器的四组核心测试
cmake -S . -B build-core -DOCCQT_BUILD_APP=OFF
cmake --build build-core --parallel 4
(cd build-core && ctest --output-on-failure)

# 已配置完整 SDK 时，再检查模型文件和图形界面
cmake -S . -B build -DOCCQT_GUI_TESTS=ON
cmake --build build --parallel 4
(cd build && ctest --output-on-failure)
```

默认桌面构建包含模型集成测试。界面测试需可用的 OpenGL 显示器，无桌面的 Linux 可在构建目录执行 `LIBGL_ALWAYS_SOFTWARE=1 xvfb-run -a ctest --output-on-failure`。测试不连接实体机器人，配置和 STEP 写入测试使用临时副本。

| 目录 | 职责 |
| --- | --- |
| [src/app](src/app) | 主窗口、场景生命周期、示教点和仿真流程 |
| [src/robot](src/robot) | DH 正逆解、姿态插值、关节限位和连杆显示 |
| [src/io](src/io) | 模型定位、配置校验、STL 和 STEP 读写 |
| [src/modeling](src/modeling) 和 [src/view](src/view) | 图元预览、几何示例、OCCT 视口及选择 |
| [src/ui](src/ui) | 关节、基座和工件位姿编辑 |
| [src/planning](src/planning) | RRT、路径简化、碰撞检查适配和规划窗口 |
| [src/welding](src/welding) | STEP 顶点、焊缝任务读写和编辑窗口 |
| [src/network](src/network) | 点位传输协议及 TCP 服务窗口 |
| [tests](tests) | 核心算法、模型、协议和界面回归测试 |

代码遵循 [.clang-format](.clang-format)。文件名使用 `snake_case`，类型使用 `PascalCase`，函数和变量使用 `camelCase`。新建源文件时请同步更新 CMake 目标。qmake 会扫描已列出的模块目录，新增模块目录需加入 `occQt.pro`。修改后可运行 `clang-format -i src/*/*.cpp src/*/*.h tests/*.cpp`，请保持第三方 Eigen 源码不变。

## 项目来源

感谢 [eryar / occQt](https://github.com/eryar/occQt) 提供 Qt 与 OCCT 集成示例，以及 [ARTE](https://github.com/4rtur1t0/ARTE) 提供机器人模型和设计参数。可查看[原始软件框架图](assets/软件框架图.png)或[项目许可证](LICENSE)。历史 Windows 压缩包保留在旧提交 [6ffd9b3](https://github.com/buduz/occQt_robot/tree/6ffd9b3)，其中的程序对应旧版源码。
