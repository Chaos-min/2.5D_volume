# 2.5D Volume — 两期点云形变与方量分析

基于 [Point Cloud Library (PCL)](https://pointclouds.org/) 的 **2.5D 栅格化形变分析**工具，用于对比两期点云数据，计算指定区域内的 **挖方量（沉降）**、**填方量（上升）** 与 **净体积变化**，并支持交互式三维可视化。

适用于矿山方量核算、边坡监测、填挖方统计、地表沉降分析等场景。

---

## 目录

- [功能特性](#功能特性)
- [工作原理](#工作原理)
- [环境要求](#环境要求)
- [依赖项](#依赖项)
- [项目结构](#项目结构)
- [获取源码](#获取源码)
- [编译与构建](#编译与构建)
- [运行](#运行)
- [参数配置](#参数配置)
- [输入数据要求](#输入数据要求)
- [输出说明](#输出说明)
- [常见问题](#常见问题)
- [参考](#参考)

---

## 功能特性

| 功能 | 说明 |
|------|------|
| ROI 区域裁剪 | 通过三维包围盒（CropBox）提取感兴趣区域 |
| 2.5D 高程栅格 | 将点云投影到 XY 平面，按栅格统计平均高程 |
| 方量计算 | 逐格对比两期高程差，累计挖方 / 填方 / 净方量 |
| 结果可视化 | 叠加显示两期点云，并在窗口中展示计算结果 |

---

## 工作原理

```
第一期点云 ──┐
             ├──► ROI 裁剪 ──► 构建高程栅格 ──► 逐格高程差 × 栅格面积 ──► 方量结果
第二期点云 ──┘
```

1. **加载数据**：读取两期 `.pcd` 格式点云（`PointXYZ`）。
2. **ROI 提取**：按用户设定的 X/Y/Z 范围裁剪点云。
3. **栅格化**：在 ROI 的 XY 平面上按分辨率划分网格，每个格元取该格内点的 **平均 Z 值** 作为高程。
4. **体积积分**：对两期均有有效数据的格元，计算  
   `ΔV = (Z₂ - Z₁) × 栅格面积`  
   - `ΔV < 0` → 计入 **挖方量**（地表沉降）  
   - `ΔV > 0` → 计入 **填方量**（地表抬升）  
   - 累加得到 **净体积变化**
5. **可视化**：灰色显示第一期点云，第二期按高程着色，并标注方量统计结果。

> **2.5D 方法说明**：该方法假设地形可在 XY 平面上做单层高程表达（每个格元只有一个代表高程），计算效率高，适合开阔地表场景；对垂直立面、复杂悬空结构需选用其他方法。

---

## 环境要求

| 项目 | 要求 |
|------|------|
| 操作系统 | Windows 10 / 11（64 位） |
| 编译器 | Visual Studio 2022（Platform Toolset **v143**） |
| 架构 | **x64**（推荐；Win32 配置未链接 PCL） |
| 显卡 | 支持 OpenGL 的独立/集成显卡（可视化模块需要） |
| PCL 安装路径 | 默认 `D:\Program Files\PCL 1.14.0`（可在属性表中修改） |

---

## 依赖项

本项目通过 Visual Studio 属性表（`.props`）引入 PCL 及其第三方库，核心依赖如下：

| 依赖 | 版本 | 用途 |
|------|------|------|
| [PCL](https://pointclouds.org/) | 1.14.0 | 点云 I/O、滤波、可视化 |
| [Eigen3](https://eigen.tuxfamily.org/) | 随 PCL 附带 | 矩阵运算 |
| [Boost](https://www.boost.org/) | 1.84 | PCL 基础库 |
| [VTK](https://vtk.org/) | 9.3 | PCL 可视化后端 |
| [FLANN](https://github.com/flann-lib/flann) | 随 PCL 附带 | 快速近邻搜索 |
| [Qhull](http://www.qhull.org/) | 随 PCL 附带 | 凸包/几何计算 |

### PCL 使用的模块

- `pcl_io` — 加载 PCD 文件
- `pcl_filters` — ROI 裁剪（CropBox）
- `pcl_visualization` — 三维结果显示
- `pcl_common` — 点云基础类型与变换

### 属性表文件

项目 x64 配置引用同级目录下的 PCL 属性表（需与仓库目录结构保持一致）：

```
repos/
├── 2.5D_volume/          ← 本项目
│   └── 2.5D_volume.vcxproj
└── configs_pcl/
    └── configs_pcl/
        ├── PCL114_Debug_x64.props
        └── PCL114_Release_x64.props
```

若 PCL 安装路径不是 `D:\Program Files\PCL 1.14.0`，请编辑上述 `.props` 文件中的 `IncludePath` 与 `LibraryPath`。

---

## 项目结构

```
2.5D_volume/
├── main.cpp                 # 主程序：DeformationAnalyzer 类与入口
├── 2.5D_volume.sln          # Visual Studio 解决方案
├── 2.5D_volume.vcxproj      # 工程文件
├── 2.5D_volume.vcxproj.filters
└── README.md                # 本文档
```

---

## 获取源码

```powershell
git clone <your-repo-url>
cd 2.5D_volume
```

确保 `configs_pcl` 属性表目录与项目处于预期的相对路径，或自行修改 `2.5D_volume.vcxproj` 中的 `Import` 路径。

---

## 编译与构建

### 方式一：Visual Studio（推荐）

1. 安装 [Visual Studio 2022](https://visualstudio.microsoft.com/)，勾选 **「使用 C++ 的桌面开发」** 工作负载。
2. 安装 [PCL 1.14.0 All-in-One Installer（Windows x64）](https://github.com/PointCloudLibrary/pcl/releases)，安装时勾选 **Add PCL to system PATH**。
3. 确认 `configs_pcl` 属性表中的路径与本地 PCL 安装路径一致。
4. 双击打开 `2.5D_volume.sln`。
5. 顶部工具栏选择：
   - 配置：**Debug** 或 **Release**
   - 平台：**x64**
6. 菜单 **生成 → 生成解决方案**（快捷键 `Ctrl+Shift+B`）。

编译成功后，可执行文件位于：

```
2.5D_volume/x64/Debug/2.5D_volume.exe      # Debug
2.5D_volume/x64/Release/2.5D_volume.exe  # Release
```

### 方式二：MSBuild 命令行

在 **「x64 Native Tools Command Prompt for VS 2022」** 中执行：

```powershell
cd c:\Users\Lenovo\source\repos\2.5D_volume

# Debug 构建
msbuild 2.5D_volume.sln /p:Configuration=Debug /p:Platform=x64

# Release 构建
msbuild 2.5D_volume.sln /p:Configuration=Release /p:Platform=x64
```

### 运行时 DLL

PCL All-in-One 安装包通常会将 `bin` 目录加入系统 PATH。若运行时提示缺少 DLL，请将以下目录加入 PATH 或复制 DLL 至 exe 同目录：

```
D:\Program Files\PCL 1.14.0\bin
D:\Program Files\PCL 1.14.0\3rdParty\VTK\bin
D:\Program Files\PCL 1.14.0\3rdParty\Boost\lib
```

---

## 运行

### 1. 准备点云数据

准备两期 `.pcd` 文件，点类型为 `PointXYZ`（每行包含 x y z 坐标）。

### 2. 修改参数

在 `main.cpp` 的 **参数设置区域** 中配置 ROI、栅格分辨率与文件路径（详见 [参数配置](#参数配置)），然后重新编译。

### 3. 启动程序

```powershell
cd 2.5D_volume\x64\Debug
.\2.5D_volume.exe
```

或在 Visual Studio 中按 `F5` 调试运行。

### 4. 查看结果

- **控制台**：输出 ROI 点数、网格信息、有效格元数及方量统计。
- **可视化窗口**：叠加显示两期点云，左上角标注挖方量 / 填方量 / 净变化；关闭窗口后程序退出。

---

## 参数配置

在 `main.cpp` 中修改以下参数：

```cpp
// 1. ROI 区域（单位：米）
DeformationAnalyzer::ROIParams roi(
    50.0f, 150.0f,   // X 范围 [min_x, max_x]
    30.0f, 120.0f,   // Y 范围 [min_y, max_y]
    -5.0f, 40.0f     // Z 范围 [min_z, max_z]
);

// 2. 栅格分辨率（米）
double grid_resolution = 2.0;

// 3. 点云文件路径
std::string cloud1_path = "D:/pointcloud_data/period1_ground.pcd";
std::string cloud2_path = "D:/pointcloud_data/period2_ground.pcd";
```

| 参数 | 说明 | 建议 |
|------|------|------|
| ROI 范围 | 分析区域的三维包围盒 | 应覆盖完整工区，Z 范围略大于地表高程 |
| `grid_resolution` | XY 平面栅格边长（米） | 点密度高可用 0.5–1 m；大范围快速估算可用 2–5 m |
| 点云路径 | 两期 PCD 文件 | 建议使用正斜杠 `/` 或双反斜杠 `\\` |

---

## 输入数据要求

- **格式**：PCD（二进制或 ASCII 均可）
- **点类型**：`pcl::PointXYZ`（仅 x, y, z）
- **坐标系**：两期点云须处于 **同一坐标系**（同一投影与高程基准）
- **配准**：若两期扫描位置存在偏差，应事先完成点云配准
- **密度**：ROI 内每格建议至少 1 个点；格内无点的区域不参与计算

---

## 输出说明

程序运行后，控制台与可视化窗口均会显示：

| 输出项 | 含义 | 单位 |
|--------|------|------|
| 挖方量（沉降） | 高程降低区域的体积累计 | m³ |
| 填方量（上升） | 高程升高区域的体积累计 | m³ |
| 净体积变化 | 填方量 − 挖方量（代数和） | m³ |
| 有效计算网格数 | 两期均有数据的格元数量 | 个 |

示例输出：

```
ROI提取完成: 输入点数=1250000, 输出点数=856432
网格划分: 50 x 45, 分辨率: 2m
有效计算网格数: 1823

=== 形变分析结果 ===
挖方量(沉降): 1234.56 立方米
填方量(上升): 567.89 立方米
净体积变化: -666.67 立方米
```

---

## 常见问题

### 编译错误：FLANN / `override` 相关语法错误

**原因**：工程默认开启了严格符合模式（`ConformanceMode`），与 PCL 1.14 附带的 FLANN 头文件存在兼容性问题。

**解决**：x64 配置已通过 `PCL114_*_x64.props` 设置 `ConformanceMode=false`。请确认：

- 使用 **x64** 平台而非 Win32
- 属性表已正确导入（检查项目属性 → 常规 → 平台工具集与属性表）

### 警告 C4819：代码页无法表示字符

**原因**：PCL / Eigen / VTK 头文件编码与系统代码页（GBK 936）不一致。

**影响**：仅为警告，一般不影响编译与运行。可在项目属性 → C/C++ → 命令行中添加 `/utf-8` 以减少警告。

### 运行时找不到 DLL

将 PCL 及 VTK 的 `bin` 目录加入系统 PATH，或将所需 DLL 复制到 exe 所在目录。

### 无法加载 PCD 文件

- 检查文件路径是否正确、文件是否存在
- 确认 PCD 为 `PointXYZ` 类型
- 路径中含空格时使用引号或改用不含空格的路径

### 有效网格数为 0 或结果明显异常

- 检查 ROI 是否覆盖实际点云范围
- 确认两期点云坐标系一致且已配准
- 适当减小 `grid_resolution` 或扩大 ROI
- 检查 Z 范围是否将地表点过滤掉

### 可视化窗口无法显示

- 确认显卡驱动已更新
- 远程桌面环境下 OpenGL 支持可能受限，建议在本地运行

---

## 参考

- [PCL 官方文档](https://pointclouds.org/documentation/)
- [PCL 安装指南（Windows）](https://pcl.readthedocs.io/projects/tutorials/en/latest/compiling_pcl_windows.html)
- [PCL Visualizer 教程](https://pcl.readthedocs.io/projects/tutorials/en/latest/basic_structures.html)

---

## 许可证

请根据项目实际情况补充许可证信息。
