# lidar_cam_eval

LiDAR–相机外参手动标定与可视化工具。将点云投影到相机图像上，通过交互式微调外参，直观评估 LiDAR 与相机之间的对齐效果。

基于 **Qt5** 图形界面与 **OpenCV**，投影计算在后台线程执行，支持单帧与多帧批量浏览。

## 功能

- 加载单张图像 + 单个 PCD，或按文件名 stem 批量匹配目录中的图像与点云
- 两种投影着色模式：**强度**（intensity）、**距离**（depth）
- 实时调整 `cam2lidar` 外参（ZYX 欧拉角 + 平移，单位：deg / m）
- 同时显示 1–16 帧网格视图，便于跨帧一致性检查
- 可缩放图像视图（滚轮/按钮），支持粗调（×10 步长）
- 导出外参为 **4×4 变换矩阵** 或 **欧拉角 + 平移** 文本

## 依赖

| 组件 | 版本要求 |
|------|----------|
| CMake | ≥ 3.16 |
| C++ 编译器 | C++17 |
| Qt5 | Widgets、Concurrent |
| OpenCV | core、imgproc、imgcodecs、calib3d |

Ubuntu / Debian 示例：

```bash
sudo apt install cmake g++ qtbase5-dev libopencv-dev
```

## 构建

```bash
cmake -S . -B build
cmake --build build -j$(nproc)
```

可执行文件输出到 `lib/lidar_cam_eval`。

也可使用项目根目录下的便捷脚本（构建后运行）：

```bash
./run_calib.zsh
```

> 若脚本中的可执行文件名与 `CMakeLists.txt` 不一致，请直接使用 `./lib/lidar_cam_eval`。

## 运行

```bash
./lib/lidar_cam_eval --config config/camera.yaml
```

命令行参数：

| 选项 | 说明 | 默认值 |
|------|------|--------|
| `-c`, `--config` | 相机配置文件路径 | `config/camera.yaml` |
| `-h`, `--help` | 显示帮助 | — |

启动后会自动尝试加载 `data/image` 与 `data/pcd` 中**同名**的图像–点云对（不含扩展名的文件名需一致，例如 `0000000000.png` 与 `0000000000.pcd`）。

## 数据准备

### 目录结构

```
data/
├── image/          # 相机图像（png / jpg / jpeg / bmp）
│   ├── 0000000000.png
│   └── ...
└── pcd/            # LiDAR 点云（ASCII PCD）
    ├── 0000000000.pcd
    └── ...
```

仓库中已包含 `data/pcd/` 示例点云；请将对应图像放入 `data/image/`，文件名 stem 与 PCD 一一对应。

### PCD 格式

- 仅支持 **ASCII** 编码的 PCD 文件
- 需包含 `x`、`y`、`z` 字段；强度字段支持 `intensity` 或 `i`（缺失时强度投影退化为 0）

## 配置文件

默认配置文件为 `config/camera.yaml`（JSON 兼容格式）：

```json
{
  "camera_matrix": [
    [fx, 0.0, cx],
    [0.0, fy, cy],
    [0.0, 0.0, 1.0]
  ],
  "dist_coeffs": [k1, k2, p1, p2, k5],
  "default_extrinsics": {
    "frame": "cam2lidar",
    "euler_order": "zyx",
    "angles_deg": [yaw, pitch, roll],
    "translation_m": [x, y, z]
  },
  "projection": {
    "min_camera_z_m": 0.1,
    "point_radius_px": 2,
    "max_points": 120000
  }
}
```

| 字段 | 说明 |
|------|------|
| `camera_matrix` | 3×3 相机内参矩阵 |
| `dist_coeffs` | 畸变系数（OpenCV 5 参数） |
| `default_extrinsics.frame` | 固定为 `cam2lidar` |
| `default_extrinsics.euler_order` | 固定为 `zyx`（Yaw→Pitch→Roll） |
| `default_extrinsics.angles_deg` | 初始旋转角 [Yaw Z, Pitch Y, Roll X]，单位度 |
| `default_extrinsics.translation_m` | 初始平移 [X, Y, Z]，单位米 |
| `projection.min_camera_z_m` | 相机坐标系下最小深度，低于此值的点不投影 |
| `projection.point_radius_px` | 投影点半径（像素） |
| `projection.max_points` | 单帧最大投影点数（超出时均匀下采样） |

## 使用流程

1. **选择数据模式**：单帧或批量目录模式
2. **加载数据**：选择图像/PCD 文件或目录；批量模式下按 stem 自动配对
3. **切换投影模式**：在「强度」与「距离」之间切换，观察对齐效果
4. **微调外参**：修改 Yaw / Pitch / Roll 与 X / Y / Z；点击输入框后可使用 spinbox 箭头细调，或「±×10」按钮粗调
5. **多帧对比**（批量模式）：调整「同时显示张数」，用「上一组 / 下一组」浏览
6. **保存结果**：选择矩阵或欧拉角格式，点击「保存外参」

## 外参输出格式

### 4×4 矩阵（默认）

```
# Transformation Matrix 4x4 (cam2lidar)
# Euler order: zyx, angles unit: deg, translation unit: m
r00 r01 r02 tx
r10 r11 r12 ty
r20 r21 r22 tz
0   0   0   1
```

### 欧拉角 + 平移

```
# Extrinsics (cam2lidar)
# Euler order: zyx, angles unit: deg, translation unit: m
yaw:   -90.00
pitch: 0.00
roll:  -90.00
x:     0.102
y:     0.050
z:     -0.320
```

## 坐标系约定

- 外参表示 **相机坐标系 → LiDAR 坐标系** 的刚体变换（`cam2lidar`）
- 旋转采用 **ZYX** 固定轴顺序：先绕 Z（Yaw），再绕 Y（Pitch），最后绕 X（Roll）
- 点云在 LiDAR 坐标系下读取，经 `cam2lidar` 的逆变换映射到相机坐标系后，再用内参投影到图像平面

## 项目结构

```
.
├── CMakeLists.txt
├── config/
│   └── camera.yaml       # 相机内参与默认外参
├── data/
│   ├── image/            # 图像数据（需自行准备）
│   └── pcd/              # 点云数据
├── lib/                  # 构建产物（lidar_cam_eval）
├── run_calib.zsh         # 构建并运行脚本
└── src/
    ├── main.cpp
    ├── evalWindow.cpp/h  # 主窗口 UI
    ├── Config.cpp/h      # 配置加载
    ├── PcdReader.cpp/h   # ASCII PCD 读取
    ├── Projection.cpp/h  # 点云投影与外参保存
    ├── ZoomableImageView.cpp/h
    └── Types.h           # 公共类型定义
```
