# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 仓库概览

水泵预测性维护系统的**网页端**仪表盘。单文件 HTML（`index.html`），无构建工具，浏览器直接打开。

- 当前分支：`touch1`
- 依赖全部通过 CDN 加载（MQTT.js、ECharts、Font Awesome）

> 跨项目架构见工作区根目录 `CLAUDE.md`。

## 运行方式

直接在浏览器中打开 `index.html` 即可。无需构建、无需本地服务器。

## 依赖（CDN）

| 库 | 版本 | 用途 |
|----|------|------|
| MQTT.js | 4.3.7 | MQTT over WSS 通信 |
| ECharts | 5.5.0 | 图表渲染 |
| Font Awesome | 6.4.0 | 图标 |

MQTT.js 有双 CDN 回退（unpkg → jsdelivr）。

## 功能模块

### 认证

SHA-256 密码保护（`verifyPassword()`），hash 硬编码校验。输入密码后解锁全功能面板。

### MQTT 通信

- Broker：`broker.emqx.io`，WSS 端口 8084
- 订阅：`/pump/status` — 接收传感器 JSON + 设备状态
- 发布：`/pump/control`（启停）、`/pump/threshold`（阈值）、`/pump/wificonfig`（WiFi 凭据）

### 图表（ECharts，各保留 50 个数据点）

1. **状态仪表盘** — 泵运行状态 + 在线/离线指示
2. **振动波形** — 加速度平方和实时曲线
3. **电流波形** — 电流 mA 实时曲线
4. **温度波形** — 温度 °C 实时曲线

### 面板

- 实时传感器数值卡片（振动、温度、电流、电压、功率、运行时间）
- 报警阈值配置（振动/温度/电流）
- FFT 故障诊断配置（转速范围）
- WiFi 凭据配置
- 远程启停按钮

### 设计

工业暗色主题 + 玻璃拟态风格（CSS 自定义属性 `--bg-deep`, `--bg-surface`, `--bg-card` 等）。响应式布局，支持移动端安全区域。

## 关键实现细节

- `online: false` 时显示离线覆盖层
- `pump_state` bit7 = 复位通知，自动重置启停按钮状态
- 图表使用 `requestAnimationFrame` 节流更新
- CSS 变量集中定义在 `:root`，修改主题色只需改变量

## Git Policy

- **绝不**主动 commit/push/merge，等待用户明确指令
- commit message 使用中文
