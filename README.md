# 标定工具

基于 Flask 的通用雷达与 GNSS 标定 Web 工具，集成泊位坐标系建立、大机姿态标定、多帧 PCD 点云选点迭代标定以及 TCP/UDP 串口 GNSS 实时读取功能。

## 功能

### 1. 泊位坐标系建立
- 通过四个参考点（P0、Px、Py、Pz）的经纬度坐标计算 WGS84 → 泊位坐标系的 4×4 齐次变换矩阵。
- 支持手动输入或通过 **TCP/UDP 串口读取**实时获取并多选求均值填入各参考点坐标。
- 自动输出完整双精度 Python 列表格式矩阵，可直接复制到其他页面使用。

### 2. 大机姿态标定
- **回转数据分析**：通过不同回转角度下的 GNSS 数据拟合 2D 圆，得到回转中心 (X, Y) 和回转半径。
- **俯仰数据分析**：通过不同俯仰角度下的 GNSS 数据拟合 3D 空间圆（PCA 降维），得到俯仰中心 Z。
- **动态天线数量**：支持用户自选天线数量（`Ant1 ~ AntN`，默认 4 个），自由指定 XY 计算天线和多个 Z 计算天线。
- **灵活数据源**：支持局部坐标/经纬度 CSV 文件上传，也支持通过 **TCP/UDP 串口序列采集**直接生成数据参与拟合（并可导出 CSV）。

### 3. 雷达自动标定
- **PCD 点云选点迭代标定（新版）**：
  - 浏览器本地加载并叠加多帧 `.pcd` 点云（Three.js 离线渲染），支持按高度 Z / 反射强度 / 帧着色。
  - 在 3D 场景中交互拾取 GNSS 天线对应的雷达点，配对填写或通过 **串口读取** 获取经纬度与海拔 `B, L, H`（全局共用高程差 `undo`）。
  - 结合泊位变换矩阵、目标坐标系（旋转中心 / 臂架 / 溜筒）与机构姿态参数，迭代求解刚体变换矩阵：每轮自动剔除误差最大的 1 个离群点并复算，直至所有保留点误差均满足阈值。
- **CSV/TXT 文件上传（旧版保留）**：支持直接上传成对 GNSS 与雷达坐标文件进行单轮 SVD 配准求解。

### 4. TCP/UDP 串口 GNSS 实时读取（适配 Render 云端部署）
- 支持 `$GPGGA`（兼 `$GNGGA` 等 `*GGA`）和 `#BESTPOSA` 报文实时校验与解析，自动识别 RTK 固定解。
- 支持 **TCP 客户端**、**UDP 监听** 和 **TCP 服务端** 三种串口服务器工作模式，支持暂停/继续刷新、单选或多选求均值填入、可选同步更新高程差 `undo`。
- 提供零依赖单文件本地桥接脚本 `gnss_bridge.py`（网页内可一键下载），在 Render 云端部署时可通过本地桥接读取现场内网串口设备。

## 项目结构

```text
calibration_tool/
├── app.py                              # Flask 主入口，页面路由、标定接口与串口流 API
├── gnss_bridge.py                      # 零依赖 TCP/UDP 串口本地桥接脚本（Render 现场代理）
├── core/
│   ├── __init__.py                     # 模块导出
│   ├── parser.py                       # 坐标文件解析（局部坐标 / 经纬度）
│   ├── transform.py                    # 坐标系变换（罗德里格斯旋转、WGS84 转换、泊位建系）
│   ├── solver.py                       # SVD 刚体变换求解与迭代误差剔除
│   ├── calibrator.py                   # 大机姿态标定（2D/3D 圆拟合、动态多天线支持）
│   └── gnss_stream.py                  # $GPGGA / #BESTPOSA 解析与 TCP/UDP 流管理
├── templates/
│   ├── index.html                      # 雷达自动标定页面（PCD 选点 + 旧版上传）
│   ├── local_axis_setup.html           # 泊位坐标系建立页面
│   ├── posture_calib.html              # 大机姿态标定页面
│   └── partials/gnss_stream_modal.html # 通用串口读取弹窗组件
├── static/
│   ├── style.css                       # 全局样式
│   ├── pcd_calib.js                    # Three.js 多帧 PCD 渲染与交互选点逻辑
│   ├── gnss_stream.js                  # 串口流读取与多选弹窗前端逻辑
│   └── vendor/                         # Three.js 离线静态依赖
├── tests/
│   ├── test_parser.py                  # 坐标解析测试
│   ├── test_solver.py                  # SVD 与迭代剔除求解测试
│   ├── test_transform.py               # 坐标变换测试
│   ├── test_calibrator.py              # 多天线姿态标定测试
│   ├── test_gnss_stream.py             # GNSS 解析与 TCP/UDP 流测试
│   └── test_integration.py             # 集成与接口测试
├── requirements.txt                    # Python 依赖
├── Procfile                            # Render / Gunicorn 单进程多线程启动配置
└── README.md                           # 项目说明
```

## 快速开始

### 环境要求

- Python 3.8+

### 安装与本地运行

```bash
pip install -r requirements.txt
python app.py
```

浏览器访问 `http://localhost:5000`

### 现场本地桥接（Render 云端部署配套）

若应用部署在 Render 等云端平台，在现场操作员电脑运行本地桥接脚本（仅依赖 Python 标准库）：

```bash
python gnss_bridge.py
```

在无 Python 环境的 Windows 电脑上，可直接使用 GitHub Releases 自动构建发布的单文件 `.exe`：

- **固定下载地址**：`https://github.com/yuehan1228/calibration_tool/releases/latest/download/gnss_bridge.exe`
- **自动打包触发**（[`.github/workflows/release-gnss-bridge.yml`](.github/workflows/release-gnss-bridge.yml)）：
  - 推送 `v*` 版本标签（如 `git tag v1.0.0 && git push origin v1.0.0`）自动创建对应版本 Release；
  - 修改 `gnss_bridge.py` 推送到 `master` 分支自动更新 `gnss-bridge-latest` Release；
  - 或在 GitHub 仓库 **Actions → Build and Release GNSS Bridge (.exe) → Run workflow** 手动触发。

也可在本机 Windows 环境下手动打包：

```bash
pip install pyinstaller
pyinstaller --onefile --console --name gnss_bridge gnss_bridge.py
```

## 运行测试

```bash
pytest tests/ -v
```

## 部署

已配置 [Procfile](Procfile) 以单进程多线程模式运行 Gunicorn（保证服务端直连模式状态共享）：

```bash
gunicorn -w 1 --threads 8 app:app
```

## License

MIT
