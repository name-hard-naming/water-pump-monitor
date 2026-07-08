# 水泵预测性维护系统

基于 STM32 + ESP32-S3 的三端协作水泵实时监控与故障预判系统，支持 FFT 振动频谱分析、多传感器数据融合、LCD 本地显示、MQTT 远程监控。

## 系统架构

```
┌─────────────────────┐      SPI 全双工 64B       ┌──────────────────┐      MQTT       ┌──────────────────┐
│   STM32F407ZG 主控   │◄────────────────────────►│  ESP32-S3 联网端  │◄──────────────►│  网页仪表盘       │
│                     │                           │                  │               │                  │
│  · 传感器采集+FFT    │                           │  · WiFi + MQTT    │               │  · 实时数据看板    │
│  · LCD 本地显示      │                           │  · 协议转换中继    │               │  · ECharts 图表    │
│  · 继电器控制        │                           │  · 云端命令下发    │               │  · 远程启停控制    │
│  · 蜂鸣器报警        │                           │                  │               │  · 参数在线配置    │
└─────────────────────┘                           └──────────────────┘               └──────────────────┘
```

## 目录结构

```
water-pump-monitor/
├── README.md
├── PUMP-1/                  # 主控端 — STM32F407ZG + RT-Thread
│   ├── applications/        #   主程序、FFT 诊断、SPI 协议、LCD UI
│   ├── cubemx/              #   STM32CubeMX 工程文件 (.ioc + HAL 驱动)
│   ├── drivers/             #   传感器驱动 (MPU6050/DS18B20/INA219)
│   ├── libraries/           #   HAL 库、CMSIS-DSP
│   ├── rt-thread/           #   RT-Thread v5.2.1 RTOS
│   ├── packages/            #   软件包 (LVGL v8.3.11 等)
│   ├── SConstruct           #   SCons 构建入口
│   └── rtconfig.h           #   RT-Thread 配置
├── ESP32S3/                 # 联网端 — ESP32-S3 + ESP-IDF
│   ├── src/main.c           #   全部业务逻辑 (~1300 行)
│   ├── platformio.ini       #   PlatformIO 构建配置
│   ├── lib/                 #   私有库
│   └── include/             #   头文件
└── index.html/              # 网页端 — 单文件仪表盘
    └── index.html           #   全部前端代码 (MQTT.js + ECharts)
```

## 硬件平台

### 主控端 PUMP-1

| 组件 | 型号/参数 |
|------|----------|
| MCU | STM32F407ZG (Cortex-M4, 168MHz, FPU) |
| RTOS | RT-Thread v5.2.1 |
| 加速度 | MPU6050 (I2C, ±8g) |
| 温度 | DS18B20 (OneWire) |
| 电参数 | INA219 (软件 I2C, 电压+电流+功率) |
| 显示 | ILI9341 2.8" LCD (320×240, SPI) |
| 触摸 | FT6336G |
| 执行 | 继电器 (PF3) + 蜂鸣器 (PWM) |
| 看门狗 | IWDG 3s, 独立硬件看门狗线程 |

### 联网端 ESP32S3

| 组件 | 型号/参数 |
|------|----------|
| MCU | ESP32-S3 (240MHz, 16MB Flash, 8MB PSRAM) |
| 框架 | ESP-IDF + FreeRTOS |
| 构建 | PlatformIO |
| 通信 | WiFi STA + MQTT |

## 构建命令

### 主控端 (PUMP-1)

```bash
cd PUMP-1
scons              # 编译
scons -c           # 清理
```

工具链: ARM GNU Toolchain (`arm-none-eabi-gcc`)

### 联网端 (ESP32S3)

```bash
cd ESP32S3
pio run                 # 编译
pio run -t upload       # 烧录
pio device monitor      # 串口监控 (115200)
```

### 网页端 (index.html)

直接用浏览器打开 `index.html/index.html` 即可。

## 通信协议

### SPI 链路 (主控 ↔ 联网)

64 字节定长帧，SPI 全双工，主控端为 Master。

| 帧头 | 类型 | 方向 | 内容 |
|------|------|------|------|
| `0xAA55` | 传感器帧 | 主→从 | 加速度/温度/电参数/报警/故障/阈值 |
| `0xA55B` | FFT 频谱帧 | 主→从 | 30bin × 4 chunk = 120bin 全频谱 |
| `0xA55C` | 诊断配置帧 | 主→从 | 12 参数 `pump_diag_config_t` |
| `0xA55A` | WiFi 配置帧 | 双向 | SSID + 密码中继 |

### MQTT 链路 (联网 ↔ 网页)

Broker: `broker.emqx.io:1883` (TCP) / `:8084` (WebSocket)

| 主题 | 方向 | 用途 |
|------|------|------|
| `/pump/status` | 上报 | 传感器数据 + FFT 频谱 + 诊断配置 (JSON) |
| `/pump/control` | 下发 | 远程启停命令 `{"cmd":"start"/"stop"}` |
| `/pump/threshold` | 下发 | 报警阈值 + 全部 12 个 FFT 诊断参数 |
| `/pump/wificonfig` | 下发 | WiFi 凭据配置 |

## FFT 振动诊断

- **参数**: 512 点 FFT, 400Hz 采样, ~0.78 Hz/bin 分辨率
- **频段**: 0–200 Hz, 120 bins 频谱显示
- **故障类型**:

| 故障 | 判断逻辑 | 默认阈值 |
|------|---------|---------|
| 不平衡 | 2X/1X 幅度比 < 0.25 | 0.25 |
| 不对中 | 2X/1X 幅度比 > 0.70 | 0.70 |
| 汽蚀 | 非谐波能量占比 > 0.30 | 0.30 |
| 轴承故障 | 高频 (>5×1X) 异常峰 | 倍数 5.0, 幅比 0.15 |
| 传感器异常 | 总能量 < 阈值 | 80,000,000 |

全部 12 个诊断参数支持运行时三端修改（LCD 本地 / 网页远程 / SPI 同步）。

## 网页仪表盘功能

- 🔐 SHA-256 登录认证 (1s 冷却防暴力破解)
- 📊 实时 KPI 指标卡 (温度/电流/振动/运行时间)
- 📈 ECharts 图表 (三轴加速度 + 电流 + 温度 + FFT 频谱)
- 🎛️ 远程启停控制
- ⚙️ 在线参数配置 (报警阈值 / FFT 诊断 / WiFi)
- 🔔 故障统计与维修建议
- 📱 响应式布局 (移动端适配)

## 技术栈

| 端 | 语言 | 框架/RTOS | 构建工具 |
|----|------|-----------|---------|
| 主控端 | C | RT-Thread 5.2.1, LVGL 8.3.11 | SCons + GCC |
| 联网端 | C | ESP-IDF, FreeRTOS | PlatformIO |
| 网页端 | HTML/JS | MQTT.js 4.3.7, ECharts 5.5.0 | 无 (单文件) |

## 注意事项

- 主控端 `rt-thread/` 目录为 RTOS 内核源码，请勿修改
- LVGL 字体: 在线生成器输出 v9 格式，需手动删除 `.static_bitmap` 字段兼容 v8.3.11
- INA219 CAL 寄存器为易失性，继电器动作可能导致归零
- 网页端诊断参数字段名和编码规则需与 STM32/ESP32 严格一致
