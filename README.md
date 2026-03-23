# 钢丝缺陷检测系统

基于 ESP32-S3 的钢丝缺陷在线检测系统，通过 6 个线性霍尔传感器环绕钢丝排列，实时检测断线和局部缺陷。

## 硬件清单

| 组件 | 型号/规格 | 数量 | 说明 |
|------|----------|------|------|
| 主控 | ESP32-S3-DevKitC-1 | 1 | N8R8 或以上 |
| 霍尔传感器 | 线性霍尔 (49E/SS495A) | 6 | 60度均匀环绕钢丝 |
| LED | WS2812 全彩 | 6 | 每颗对应一个传感器，串联 |
| 蜂鸣器 | 无源蜂鸣器 | 1 | 声音报警 |
| 电阻 | 10kΩ | 6 | 霍尔传感器上拉 |
| 电容 | 100nF | 6 | 霍尔信号滤波 |

## 引脚分配

```
GPIO 4~9   →  6x 线性霍尔传感器 (ADC1_CH3~CH8)
GPIO 48    →  WS2812 全彩LED x6 (RMT, 串联)
GPIO 10    →  无源蜂鸣器 (LEDC PWM)
```

## 传感器布局

6 个霍尔传感器以 60 度间隔环绕钢丝排列：

```
              S0 (0°)
         S5(300°)   S1(60°)
              |钢丝|
         S4(240°)   S2(120°)
              S3 (180°)
```

## 检测原理

钢丝是铁磁体，会集中和扭曲周围磁场。完好钢丝使各传感器读数对称；断线或局部缺陷会破坏对称性。

- **断线检测**：所有传感器读数低于基线 40%，连续 3 次确认
- **缺陷检测**：单传感器偏差超过 20%，相邻传感器同步变化，连续 3 次确认，加权计算缺陷方位角

## LED 状态指示

6 颗 WS2812 灯珠串联，每颗对应一个霍尔传感器，独立显示该传感器的状态：

### 正常模式

颜色随偏差值**平滑渐变**，无突变：

```
偏差  0% → 🟢 纯绿  (正常)
偏差 25% → 🟡 黄色  (轻微偏差)
偏差 50% → 🟠 橙色  (中等偏差)
偏差 75% → 🔴 橙红  (严重偏差)
偏差100% → 🔴 纯红  (最大偏差)
```

### 报警模式

| 状态 | LED 表现 | 蜂鸣器 |
|------|---------|--------|
| 校准中 | 全部蓝色常亮 | 静音 |
| 正常 | 每颗独立显示偏差颜色 | 静音 |
| 断线 | 全部紫色闪烁 | 持续 2kHz |
| 缺陷 | 缺陷灯珠红色闪烁，其余绿色 | 间歇 1.5kHz |

## 开发环境

- **ESP-IDF**: v5.1 及以上
- **目标芯片**: ESP32-S3
- **Python**: 3.8+ (ESP-IDF 依赖)

## 编译与烧录

```bash
# 克隆项目
git clone https://github.com/MrJelly-Y/wire_defect_detector.git
cd wire_defect_detector

# 设置 ESP-IDF 环境 (根据你的安装方式)
. $HOME/esp/esp-idf/export.sh

# 编译
idf.py build

# 烧录 (根据实际串口修改)
idf.py -p /dev/ttyUSB0 flash

# 查看日志
idf.py -p /dev/ttyUSB0 monitor
```

## 串口命令

| 命令 | 功能 |
|------|------|
| `c` | 重新校准（约 3 秒） |

## 算法参数调优

在 `main/detection.h` 中可调整检测灵敏度：

```c
#define DET_BREAK_RATIO         0.40f  // 断线判定比例 (越小越灵敏)
#define DET_DEFECT_THRESHOLD    0.20f  // 缺陷偏差阈值 (越小越灵敏)
#define DET_ADJ_CONFIRM         0.25f  // 相邻确认系数
#define DET_EMA_ALPHA           0.25f  // EMA滤波系数 (越大响应越快)
#define DET_CONFIRM_COUNT       3      // 连续确认次数 (越小响应越快)
```

## 项目结构

```
wire_defect_detector/
├── CMakeLists.txt          # 项目构建配置
├── sdkconfig.defaults      # SDK 默认配置
├── README.md
└── main/
    ├── CMakeLists.txt      # 组件构建配置
    ├── main.c              # 主程序入口
    ├── hall_sensor.h / .c  # 霍尔传感器驱动 (6路 ADC)
    ├── ws2812_led.h / .c   # WS2812 LED 驱动 (6颗级联)
    ├── buzzer.h / .c       # 蜂鸣器驱动 (LEDC PWM)
    └── detection.h / .c    # 缺陷检测算法
```

## 许可证

MIT License
