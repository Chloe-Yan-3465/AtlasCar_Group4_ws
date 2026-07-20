# AI_car 🚗

智能小车项目，在Atlas 200I DK A2开发板上实现图像识别与自动驾驶控制，支持前向摄像头实时推理.

## 📋 目录

- [概述](#概述)
- [功能](#功能)
- [目录结构](#目录结构)
- [环境需求](#环境需求)
- [安装与部署](#安装与部署)
- [使用方法](#使用方法)
  - [视频推理](#视频推理)
  - [摄像头推理](#摄像头推理)
- [训练与模型](#训练与模型)
- [日志与调试](#日志与调试)
- [测试](#测试)
- [贡献指南](#贡献指南)
- [许可证](#许可证)

---

## 🌟 概述

`AI_car` 是一个用于智能小车的视频/图像识别和自动控制系统。  
通过载入模型（如 YOLOv5 / Lanenet 等），实时处理前方摄像头的图像，识别道路与障碍，并发送控制指令（转向、加减速）给车载底盘。

---

## 功能

- 使用深度学习模型进行目标检测和分类
- 实时视频流处理（本地摄像头输入）
- 控制底盘硬件（GPIO / PWM / 串口 / I2C）
- 记录运行日志，支持参数调试和调整
---

## 📁 目录结构

    ---
    AI_car/
    ├── camera.py # 摄像头采集与预处理逻辑
    ├── main.py # 核心控制入口：推理 + 控制流程
    ├── src/ # 具体模块（推理、控制、工具等）
    ├── weights/ # 预训练模型文件（.pt / .onnx）
    ├── logs/ # 日志输出目录
    ├── test_om/ # 推理脚本测试样例
    └── .vscode/ # 编辑器配置
    ---

## 🧩 环境需求

- 操作系统：Linux（建议 Raspberry Pi OS / Ubuntu 20.04+）
- Python 版本：3.7 以上
- 依赖库：`opencv-python`、`torch` / `onnxruntime`、`numpy`、昇腾开发板环境相关依赖

推荐使用 `conda` 创建干净的 Python 环境。

---

## 🛠 安装与部署

1. 克隆仓库：
   ```bash
   git clone https://github.com/11xiaoyi11/AI_car.git
   cd AI_car
   ```
2. 创建并激活虚拟环境：
   ```bash
   conda create -n supercar python=3.8
   conda activate supercar
   pip install -r requirements.txt
   ```
3. 准备模型：
   下载或训练对应模型文件，放入 weights/ 目录 (代码仓中提供了可用的.om类型的权重文件, 可以直接在Atlas 200I DK A2开发板上使用)
   修改 main.py 中模型路径等配置

## 🚀 使用方法
   `实时推理`  
   直接运行自动驾驶小车：
    ```bash
    python main.py --mode easy
    ```

## 🧠 训练与模型
   如果你需要训练模型，建议使用：  
  
   YOLOv5 官方训练流程  
  
   使用自定义数据集训练获取.pt模型, 转化导出 .onnx 模型, 再使用昇腾act转换工具导出Atlas 200I DK A2开发板推理所需的 .om 模型  
   
   训练好后将模型复制到 weights/, 并在 src/scenes/LANENET.py 和 src/scenes/helper.py 中修改模型路径

## 📝 日志与调试
日志记录在 logs/ 中，按照运行时间或配置参数分文件保存  

可调整 --verbose, --log-level 控制输出详细程度

## ✅ 测试
使用 test_om/ 中脚本测试模型推理正确性

可按需添加 unittest 或 pytest 自动化测试用例

## 🤝 贡献指南
Fork 本仓库并创建新分支 (feature/xxx 或 bugfix/xxx)

提交 PR，并描述改动内容与原因

CI 检查通过后我会尽快合并，欢迎讨论改进建议！


