# ESP32-S3 + MCP2515 CAN 总线通信示例

两组 ESP32-S3 + MCP2515 模块通过 CAN 总线进行通信，包含发送端、接收端和单机回环自测三个独立工程。

---

## 目录结构

```
├── can_sender/
│   └── can_sender.ino        # 发送端：定期发送心跳帧和数据帧
├── can_receiver/
│   └── can_receiver.ino      # 接收端：硬件过滤 + 软件校验，解析消息
├── can_loopback_test/
│   └── can_loopback_test.ino # 回环自测：单块模块验证 SPI 通信
└── README.md
```

---

## 硬件清单

| 器件 | 数量 | 备注 |
|---|---|---|
| ESP32-S3 开发板 | 2 | 任意带足够 GPIO 的型号 |
| MCP2515 CAN 模块 | 2 | 晶振必须为 **8MHz** |
| 杜邦线若干 | — | SPI + 电源接线 |
| 双绞线或普通导线 | 1 对 | 连接两模块的 CANH / CANL |
| 120Ω 终端电阻 | 2 | 接在总线两端（部分模块已板载） |

---

## 接线说明

### SPI 接线（每组独立，两组相同）

| MCP2515 引脚 | ESP32-S3 GPIO | 说明 |
|---|---|---|
| VCC | 3.3V 或 5V | **务必核实模块电压要求** |
| GND | GND | 公共地 |
| SCK | GPIO 12 | SPI 时钟 |
| MOSI (SI) | GPIO 11 | SPI 主机输出 |
| MISO (SO) | GPIO 13 | SPI 主机输入 |
| CS | GPIO 10 | SPI 片选，低电平有效 |
| INT | GPIO 9 | 中断输出，接收端强烈建议连接 |

### CAN 总线接线

```
模块 A                          模块 B
MCP2515 CANH ─────────────── MCP2515 CANH
MCP2515 CANL ─────────────── MCP2515 CANL

[120Ω]                          [120Ω]
CANH──┤├──CANL              CANH──┤├──CANL
  (总线两端各一个终端电阻)
```

> **注意**：若模块板载了终端电阻（通常通过跳线帽控制），只需在总线两端各启用一个，中间节点不要加。

---

## 软件环境

### Arduino IDE 配置

1. 安装 ESP32 板包
   - 打开 **文件 → 首选项**，在"附加开发板管理器网址"中添加：
     ```
     https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
     ```
   - 打开 **工具 → 开发板 → 开发板管理器**，搜索 `esp32`，安装 **Espressif Systems** 版本（建议 ≥ 2.0）。

2. 安装 MCP2515 库
   - 打开 **工具 → 管理库**，搜索 `mcp2515`，安装 **arduino-mcp2515 by autowp**。
   - 注意：不要安装同名的其他版本，务必选 **autowp** 作者的版本，头文件为 `mcp2515.h`。

3. 选择开发板
   - **工具 → 开发板 → ESP32S3 Dev Module**（或对应你手头的具体型号）。

---

## 工程说明

### 1. 发送端 `can_sender.ino`

**功能**：定期向 CAN 总线发送两种消息。

| 参数 | 值 |
|---|---|
| 心跳消息 ID | `0x100` |
| 数据消息 ID | `0x101` |
| 心跳发送间隔 | 1 秒 |
| 数据发送间隔 | 5 秒 |
| CAN 波特率 | 500 kbps |

**初始化流程**：

```cpp
SPI.begin(SCK, MISO, MOSI, CS);  // ESP32-S3 必须显式指定引脚
mcp2515.reset();
mcp2515.setBitrate(CAN_500KBPS, MCP_8MHZ);
mcp2515.setNormalMode();
```

**发送方式**（使用 `can_frame` 结构体）：

```cpp
struct can_frame frame;
frame.can_id  = 0x100;      // 标准 11-bit ID
frame.can_dlc = 8;          // 数据长度
frame.data[0] = 0xAB;       // 魔术字节
// ... 填充其余字节
mcp2515.sendMessage(&frame);
```

**帧格式**

心跳帧（ID=0x100，DLC=8）：

```
字节  内容
[0]   0xAB — 魔术字节（协议标识，用于与噪音区分）
[1]   0x01 — 消息类型（心跳）
[2]   counter[31:24]
[3]   counter[23:16]
[4]   counter[15:8]
[5]   counter[7:0]   — 递增计数器，大端序
[6]   0x00 — 保留
[7]   0x00 — 保留
```

数据帧（ID=0x101，DLC=8）：

```
字节  内容
[0]   0xAB — 魔术字节
[1]   0x02 — 消息类型（数据）
[2]   tempRaw[15:8]
[3]   tempRaw[7:0]   — 温度 × 100，int16 大端序（如 2537 = 25.37°C）
[4-7] 0x00 — 保留
```

**串口输出示例**（115200 baud）：

```
=== CAN 发送端初始化 ===
MCP2515 初始化成功！
开始发送 CAN 消息...

[TX OK ] ID=0x100  心跳  计数=0
[TX OK ] ID=0x100  心跳  计数=1
[TX OK ] ID=0x101  数据  温度=25.37°C
[TX OK ] ID=0x100  心跳  计数=2
```

---

### 2. 接收端 `can_receiver.ino`

**功能**：只处理来自发送端的合法消息，拒绝噪音和无关帧。

**双重过滤机制**

| 层级 | 方式 | 说明 |
|---|---|---|
| 第一层 | MCP2515 硬件过滤器 | 在芯片内部拦截，不符合 ID 的帧连 SPI 读取都不会发生 |
| 第二层 | 软件校验魔术字节 | 防止其他设备恰好使用相同 ID 但不同协议的帧干扰 |

**硬件过滤器配置**（autowp 库 API）：

```cpp
mcp2515.setFilterMask(MCP2515::MASK0, false, 0x7FE);
mcp2515.setFilterMask(MCP2515::MASK1, false, 0x7FE);
mcp2515.setFilter(MCP2515::RXF0, false, 0x100);
// RXF1 ~ RXF5 相同
```

**硬件过滤器原理**

MCP2515 过滤规则：`(incoming_ID & Mask) == (Filter & Mask)` 时接受该帧。

```
目标 ID：0x100 和 0x101
  0x100 = 0b100_0000_0000
  0x101 = 0b100_0000_0001  ← 仅 bit0 不同

设 Mask = 0x7FE（bit0=0，不参与比较）：
  0x100 & 0x7FE = 0x100 == Filter(0x100) ✓ 接受
  0x101 & 0x7FE = 0x100 == Filter(0x100) ✓ 接受
  0x102 & 0x7FE = 0x102 ≠  Filter(0x100) ✗ 拒绝
```

一个 mask+filter 对即可同时放行 `0x100` 和 `0x101`，RXB0 和 RXB1 均配置相同规则作为冗余。

**INT 中断**

接收端将 MCP2515 的 INT 引脚（GPIO 9）配置为下降沿中断。有新帧到达时，MCP2515 拉低 INT，ESP32-S3 进入中断服务函数设置标志位，主循环读取并处理帧。相比纯轮询，延迟更低、CPU 占用更少。

**串口输出示例**：

```
=== CAN 接收端初始化 ===
MCP2515 初始化成功！
监听 ID: 0x100 (心跳)  0x101 (数据)

[RX] ID=0x100  DLC=8  Data: AB 01 00 00 00 00 00 00
  -> 心跳  计数=0
[RX] ID=0x100  DLC=8  Data: AB 01 00 00 00 01 00 00
  -> 心跳  计数=1
[RX] ID=0x101  DLC=8  Data: AB 02 09 E9 00 00 00 00
  -> 数据  温度=25.37°C
```

---

### 3. 回环自测 `can_loopback_test.ino`

**用途**：在接入 CAN 总线之前，先用单块模块验证 ESP32-S3 与 MCP2515 之间的 SPI 通信是否正常。

**原理**：MCP2515 的 Loopback 模式会将自己发出的帧立即写回到内部接收缓冲区，不需要外部总线，也不需要连接 CANH / CANL。

**测试内容**

每秒发送一帧，自动接收并校验：

| 检查项 | 说明 |
|---|---|
| ID 是否一致 | 期望 `0x100` |
| 数据长度是否为 8 | DLC 校验 |
| 每字节内容是否完全一致 | 全帧比对 |
| 异或校验 | `byte[7] == byte[2]^byte[3]^byte[4]^byte[5]` |

**串口输出示例**：

```
==============================
  MCP2515 回环自测 (Loopback)
==============================
MCP2515 初始化成功，进入回环模式。
每秒发送一帧并验证回环结果...

[#0000] PASS — 回环帧完全一致
  统计: 发送=1    通过=1    失败=0    成功率=100.0%

[#0001] PASS — 回环帧完全一致
  统计: 发送=2    通过=2    失败=0    成功率=100.0%
```

若出现 FAIL，常见原因：

| 现象 | 可能原因 |
|---|---|
| MCP2515 初始化失败循环 | SPI 接线错误；CS/SCK/MOSI/MISO 引脚接反 |
| 发送失败（错误码非 0） | 模块供电不足；SPI 速率过高 |
| 超时未收到回环帧 | `setLoopbackMode()` 未生效；库版本问题 |
| 数据不一致 | MISO/MOSI 接反；接触不良 |

---

## 调试顺序

```
步骤 1  两块模块分别烧录回环测试，串口确认成功率 100%
           ↓ 通过
步骤 2  一块烧录发送端，一块烧录接收端
        连接 CANH / CANL，确认终端电阻在位
           ↓
步骤 3  同时打开两块的串口监视器（115200 baud）
        发送端应看到 [TX OK]，接收端应看到解析后的消息
           ↓ 通过
步骤 4  拔掉或短接 CANH/CANL 观察错误输出，确认总线异常检测正常
```

---

## 常见问题

**Q：波特率可以改成其他值吗？**
A：可以，将两端代码中的 `CAN_500KBPS` 改为相同的值即可（如 `CAN_250KBPS`、`CAN_1000KBPS`）。两端必须完全一致。

**Q：晶振不是 8MHz 怎么办？**
A：将 `MCP_8MHZ` 改为对应值，库支持 `MCP_8MHZ`、`MCP_16MHZ`、`MCP_20MHZ`。

**Q：接收端不想用中断，纯轮询可以吗？**
A：可以。删除中断配置和标志位相关代码，`loop()` 直接改为：
```cpp
struct can_frame frame;
while (mcp2515.readMessage(&frame) == MCP2515::ERROR_OK) {
    processFrame(frame);
}
```
性能略低但不影响功能。

**Q：想扩展更多消息 ID，过滤器如何修改？**
A：若新 ID 与 `0x100`/`0x101` 位模式差异较大，需要重新计算 Mask 和 Filter。MCP2515 RXB0 有 2 个 filter，RXB1 有 4 个 filter，最多可精确匹配 6 个不同 ID（每个缓冲区共用同一个 Mask）。

**Q：VS Code 提示 `SPI.h` / `mcp2515.h` 找不到？**
A：这是 IntelliSense 的 includePath 未配置 Arduino 库路径所致，不影响实际编译。请在 Arduino IDE 或 arduino-cli 中编译和上传，或配置 `.vscode/c_cpp_properties.json` 中的 `includePath`。
