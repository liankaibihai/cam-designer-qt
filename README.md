# Cam Designer Qt

C++20 和 Qt 6 编写的凸轮与小车轨迹设计软件。支持路线编辑、AI 训练、凸轮正算与反推，以及 CAD 坐标导出。

## 架构概览

- `core/`（静态库 `cam_core`，计算使用 C++20，工程读写使用 Qt Core）：
  - `types.*`: 工程数据结构（`CamProject`、`Checkpoint`、`RouteParams`、`AiOptions`、`ForwardResult`、`ReverseAutoDenseResult`）、12 项 B2 默认权重、单字段交互校验与 60°→45° 罗盘吸附（`snap_vc_angle_to_compass`）、全工程 Linter。
  - `curve.*`: `extrapolation_order`、端点线性外推滑动 Bézier 轨迹生成（`generate_route_curve`）与等距重采样。
  - `kinematics_cam.*`: 5 种车型运动学推杆反解与圆弧转角换算、推程曲线与闭合重插值、理论/斜推包络/实际滚子凸轮轮廓计算。
  - `geometry_checks.*`: 能量范数、三点外接圆曲率、极角/空间网格自交检测、单调打卡点匹配。
  - `forward_scoring.*`: 正向评估流水线、传动比自动 1.03 倍抬升重试、12 项 B2 软评分与 5 项相对几何守卫。
  - `ai_optimizer.*`: 多线程并行局部搜索与动量/Laplacian 平滑/脉冲扰动优化器（支持进度回调与原子取消）。
  - `reverse_export.*`: 由理论凸轮反推转向角（含五型），支持锁定角序列重放、ICR 闭环物理反推仿真及高密度自动加密、10 类轮廓 × 8 种 CAD/表格/脚本格式导出。
  - `route_editing.*`: 传感器补偿两阶段路线初始化、插点/删点、智能打卡点提交判定、边界受限交互拖拽会话（含 Undo/Rollback）。
  - `project_io.*` & `app_controller.*`: `.cam` (v0/v1)、MATLAB v5 `.mat`（可选 `libmatio`）读写、AI 检查点自动存盘 `data_temp/`、单级 Undo 状态机、4 桶参数编辑路由与异步反推 Epoch 防串帧机制。
- `tests/` 包含独立几何、评分、训练调度和工程格式回归。
- `gui/`（桌面应用 `cam_designer`）：
  - `TrackCanvasWidget`: Y 轴朝上毫米世界坐标交互画布，支持滚轮缩放、拖拽平移、控制点实时拖拽与车辆运动动画。
  - `CamProfileWidget`: 基圆、理论/实际凸轮轮廓、自交标注与滚子接触动画渲染。
  - `MainWindow` + `camx_io`：V2 单窗口，顶部四组参数和按钮，左侧点表与消息框，中央场地图，右侧前轮转角与凸轮图。聚焦轮位、传感器、主动轮直径或发车角度会联动小车参考图。支持 `.cam/.camx/.mat` 工程、后台优化、反推与 CAD 导出。

## AI 路线搜索

「短路线」默认开启。软件沿传感器轨迹按顺序核对启用的打卡点，在整段直线、局部拉直和单个控制点移动之间比较主动轮里程。每轮用同一采样密度验收路线，普通缩短步骤要求累计转弯量和凸轮自交数都不增加，凸轮最大压力角也须在当前上限内。预览、检查点和主工程使用同一条已验收路线。

工程只记录打卡坐标和权重。每个点各自的启动偏差都是上限，起点和终点按实际传感器位置分别核对。短路线模式取启动时各打卡距离的中位数作为本次搜索的参考精度，超出此值的中间点会随改善进一步收紧上限。为了补到偏远目标，传感器校正可以增加必要里程、转弯或压力角，此时最大超出量至少减半，凸轮自交数仍须保持或减少。取消勾选「短路线」可使用原版综合评分搜索。

每扫过一遍内部控制点，短路线模式还会尝试联合移动。它用双向微小位移估算里程、各打卡位置、转弯量和压力角随形状的变化，同时调整相邻控制点。当前路线经过完整一轮局部拉直仍无变化时，搜索再尝试更疏和更密的分组。

候选路线还要按每段双倍采样复核打卡顺序、逐点偏差、凸轮自交数和最大压力角。加密采样遵循工程采样数上限，两种密度各自记录起始精度和凸轮约束。在同一条路线、相同步长下，搜索会复用已经被淘汰的方向。控制点改变后会重新计算。状态栏中的「路线最近更新」记录上一次实际改变控制点的轮次。选择在局部最优处停止时，搜索会先尝试当前路线的各组联合移动和局部拉直方向。

## AI 训练线程

点击「AI 设计」前，可在「训练参数」标题旁选择工作线程数。默认的「自动线程」从当前进程可用的逻辑处理器数起步，上限为本轮候选数。它用正常训练轮次比较几个线程数下的候选计算耗时，再在快的一档附近细测。初筛每档取三次测量的中位数，按每段采样数校正轮间负载。目标达到 240 轮且初筛选了较少线程时，在采样密度升高后用剩余测速预算与满线程复核，每档测七次。状态栏显示当轮使用的线程数，测速时另有标记。每次训练独立选择。少于 18 轮时直接使用起始线程数。

手动输入可固定当前窗口的线程数。也可以设置环境变量 `CAM_AI_WORKERS` 为有效线程数，在界面选「自动线程」时使用该固定值。测速期间训练正常推进，候选数、轮数和工程文件格式与手动模式相同。

同一次训练复用工作线程，空闲线程从共享队列领取下一个候选。零位移候选共享同一份评分，计算过的 Bézier 窗口和五型包络区段也可复用。原版评分模式按原候选表顺序更新梯度。短路线模式从本轮实际接受的控制点位移更新梯度。

## 工程格式

普通 CAM 使用 UTF-8，CAMX 使用 JSON，MAT 使用 MATLAB v5。原版 CAMENC1 工程使用带认证的 AES-256-GCM 封装。打开此类工程前，将环境变量 `CAM_PACKAGE_KEY_FILE` 设为持有人提供的 32 字节二进制主密钥文件路径。成功导入后，保存 CAM 和 AI 检查点都会保留该工程的封装。每次写入使用新的盐和 nonce，读取时校验认证标签。明文工程可直接使用。

## 构建环境要求

- CMake `>= 3.20` + Ninja
- 支持 C++20 的编译器（已验证：`MSYS2 UCRT64 GCC 16.2.0`）
- `Qt 6`（`Core`, `Concurrent`, `Gui`, `Widgets`，已验证 `Qt 6.12.0`）
- OpenSSL 的 `Crypto` 开发库
- JsonCpp 开发库（CAMX 读取区分整数与小数，使用其 CMake 配置包）
- 可选：`libmatio`（启用后支持 `.mat` 导入与导出）

## 使用 CMake Preset 构建

在 MSYS2 UCRT64 环境中加入 GCC、CMake、Ninja 以及 Qt 和其他依赖的安装路径，然后在仓库根目录构建。

```powershell
cmake --preset ucrt64-release
cmake --build --preset ucrt64-release
```

若依赖安装在独立前缀，可在配置时通过 `-DCMAKE_PREFIX_PATH=<安装前缀>` 指定。

## 运行测试与桌面应用

```powershell
# 1. 运行几何与工程格式回归测试
ctest --test-dir build --output-on-failure

# 2. 启动 Qt 桌面应用
.\build\cam_designer.exe

# 3. 为自己已有的工程运行离屏冒烟检查
$env:QT_QPA_PLATFORM = "offscreen"
.\build\cam_designer.exe --smoke "C:\path\to\project.cam"
```

启动后可用「创建」从打卡点生成路线，或用「导入」载入自己的 CAM、CAMX、MAT 工程。

## Windows 独立部署打包

若需在未将 UCRT64 加入系统 `PATH` 的环境中运行 `cam_designer.exe`，可使用 Qt 自带的 `windeployqt` 拷贝依赖 DLL 与平台插件：

```powershell
windeployqt --release --no-translations .\build\cam_designer.exe
```

将构建时使用的 OpenSSL Crypto DLL（本 SDK 为 `libcrypto-4-x64.dll`）及 MinGW 运行时库 `libstdc++-6.dll`、`libgcc_s_seh-1.dll`、`libwinpthread-1.dll` 放在可执行文件同级目录或系统 `PATH` 中。启用 MAT 时，同样部署 `libmatio-14.dll` 和它的依赖。
