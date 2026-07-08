# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 项目概述

水泵预测性维护系统，三端协作架构：

```
STM32 主控端 (PUMP-1/)  ←──SPI全双工──→  ESP32S3 联网端 (ESP32S3/)  ←──MQTT──→  网页仪表盘 (index.html/)
  传感器+FFT+LCD+继电器                   WiFi+协议转换+云通信                     实时监控+远程控制
```

## 三端定位

| 端 | 目录 | 硬件/技术 |
|---|---|---|
| **主控端** | `PUMP-1/` | STM32F407ZG + RT-Thread v5.2.1 + SCons/GCC |
| **联网端** | `ESP32S3/` | ESP32-S3 N16R8 + ESP-IDF + PlatformIO |
| **网页端** | `index.html/` | 单文件 HTML + MQTT.js + ECharts 5.5 |

## 重要规则

- **禁止自动 git 操作**: 绝不自动 commit/push/merge，等待用户明确指令
- **禁止修改 rt-thread/**: 特别是 `cpuport.c:428` HardFault while(1)
- **禁止修改之前提交的代码**: 未经用户明确指令不得回退/修改
- **中文优先**: 所有对话思考用中文，git commit 消息用中文

## 构建命令

```bash
# 主控端 (PUMP-1/)
cd PUMP-1 && scons          # 编译
cd PUMP-1 && scons -c       # 清理

# 联网端 (ESP32S3/)
cd ESP32S3 && pio run              # 编译
cd ESP32S3 && pio run -t upload    # 烧录
cd ESP32S3 && pio device monitor   # 串口监控 (115200)

# 网页端 — 直接用浏览器打开 index.html/index.html
```

## 通信协议

三端通过两层链路通信：

1. **SPI (主控↔联网)**: 64 字节定长帧, SPI 全双工, 帧头 0xAA55/0xA55B/0xA55C/0xA55A
2. **MQTT (联网↔网页)**: broker.emqx.io, 主题 `/pump/status|control|threshold|wificonfig`

## 关键硬件注意事项

- LVGL 字体: 官网生成器 v9 格式需手动删 `.static_bitmap` 才能用于 v8.3.11
- INA219 CAL 寄存器易失: 继电器瞬态导致归零，检查 CAL 而非 CONFIG
- 最终显示问题的根因是硬件连接不良，非软件 bug

## Git 远程仓库

- **GitHub**: https://github.com/chen-zhi-liang-4/water-pump-monitor
- **SSH 远程**: `git@github.com:chen-zhi-liang-4/water-pump-monitor.git`
- **SSH 密钥**: `~/.ssh/id_ed25519` (已配置 GitHub)
- **推送命令**: `git push`（SSH 免密，不受 HTTPS 阻断影响）

详细架构参见 `memory/` 目录下的三份记忆文档。
