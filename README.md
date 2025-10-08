# Hikvision Camera ROS2 Driver

基于海康威视MVS SDK的ROS2相机驱动包，支持海康威视工业相机的图像采集和参数控制。

## 功能特性

- ✅ 自动发现和连接海康威视相机（支持IP地址和序列号）
- ✅ 稳定的图像数据采集和发布
- ✅ 相机参数动态配置（曝光、增益、帧率、像素格式）
- ✅ 断线自动重连
- ✅ 完整的诊断信息
- ✅ 服务接口控制
- ✅ 支持多种像素格式（Mono8, RGB8, BGR8）

## 系统要求

- Ubuntu 22.04 (Jammy)
- ROS2 Humble
- 海康威视MVS SDK (>= 4.0.0)

## 安装依赖

### 1. 安装MVS SDK

从海康机器人官网下载并安装MVS SDK：
```bash
# 下载MVS安装包
wget https://www.hikrobotics.com/cn/machinevision/service/download -O mvs_installer.tar.gz

# 解压并安装（具体步骤参考MVS文档）
tar -xzf mvs_installer.tar.gz
cd MVS
sudo ./install.sh
