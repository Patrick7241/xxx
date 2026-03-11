/**
 * CAN 接收端 (Receiver)
 * 硬件: ESP32-S3 + MCP2515 (晶振 8MHz)
 * 库:   arduino-mcp2515 by autowp
 *       Arduino Library Manager 搜索 "mcp2515"，选 autowp 版本
 *
 * SPI 接线:
 *   SCK  -> GPIO 12
 *   MOSI -> GPIO 11
 *   MISO -> GPIO 13
 *   CS   -> GPIO 10
 *   INT  -> GPIO 9   (中断引脚，强烈建议连接)
 *
 * 功能:
 *   - MCP2515 硬件过滤器只放行 ID=0x100 和 ID=0x101
 *   - 软件层校验魔术字节 0xAB，拒绝噪音帧
 *   - 使用 INT 脚中断驱动接收，比轮询延迟更低
 */

#include <SPI.h>
#include <mcp2515.h>

// ─── 引脚定义 ────────────────────────────────────────────────
#define PIN_SPI_SCK   12
#define PIN_SPI_MISO  13
#define PIN_SPI_MOSI  11
#define PIN_CAN_CS    10
#define PIN_CAN_INT   9

// ─── CAN 消息 ID（与发送端一致）────────────────────────────
#define CAN_ID_HEARTBEAT  0x100
#define CAN_ID_DATA       0x101

// ─── 协议约定（与发送端一致）────────────────────────────────
#define MSG_MAGIC          0xAB
#define MSG_TYPE_HEARTBEAT 0x01
#define MSG_TYPE_DATA      0x02

MCP2515 mcp2515(PIN_CAN_CS);

volatile bool g_canMsgReady = false;

void IRAM_ATTR onCanInterrupt() {
    g_canMsgReady = true;
}

// ─── 硬件过滤器说明 ──────────────────────────────────────────
// MCP2515 判断逻辑：(incoming_ID & Mask) == (Filter & Mask) => 接受
//
// 目标 ID：0x100 和 0x101，仅 bit0 不同
//   设 Mask = 0x7FE（bit0 不参与比较）：
//   0x100 & 0x7FE = 0x100 == Filter(0x100)  ✓
//   0x101 & 0x7FE = 0x100 == Filter(0x100)  ✓
//   0x102 & 0x7FE = 0x102 ≠  Filter(0x100)  ✗
//
// RXB0 (MASK0 + RXF0/RXF1) 和 RXB1 (MASK1 + RXF2~5) 均配置相同规则。
// ─────────────────────────────────────────────────────────────
void setupFilters() {
    // setFilterMask(mask编号, 是否扩展帧, 掩码值)
    mcp2515.setFilterMask(MCP2515::MASK0, false, 0x7FE);
    mcp2515.setFilterMask(MCP2515::MASK1, false, 0x7FE);

    // setFilter(filter编号, 是否扩展帧, 过滤值)
    mcp2515.setFilter(MCP2515::RXF0, false, 0x100);
    mcp2515.setFilter(MCP2515::RXF1, false, 0x100);
    mcp2515.setFilter(MCP2515::RXF2, false, 0x100);
    mcp2515.setFilter(MCP2515::RXF3, false, 0x100);
    mcp2515.setFilter(MCP2515::RXF4, false, 0x100);
    mcp2515.setFilter(MCP2515::RXF5, false, 0x100);
}

void setup() {
    Serial.begin(115200);
    while (!Serial) delay(10);

    SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_CAN_CS);

    Serial.println("\n=== CAN 接收端初始化 ===");

    mcp2515.reset();

    if (mcp2515.setBitrate(CAN_500KBPS, MCP_8MHZ) != MCP2515::ERROR_OK) {
        Serial.println("setBitrate 失败，请检查接线和晶振频率");
        while (true) delay(1000);
    }

    // 过滤器必须在 setNormalMode() 之前配置
    setupFilters();

    mcp2515.setNormalMode();

    // INT 引脚：低电平表示 MCP2515 有消息待读，配置下降沿中断
    pinMode(PIN_CAN_INT, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PIN_CAN_INT), onCanInterrupt, FALLING);

    Serial.println("MCP2515 初始化成功！");
    Serial.printf("监听 ID: 0x%03X (心跳)  0x%03X (数据)\n\n",
                  CAN_ID_HEARTBEAT, CAN_ID_DATA);
}

// ─── 帧解析：心跳 ────────────────────────────────────────────
void parseHeartbeat(const struct can_frame& frame) {
    if (frame.can_dlc < 6) {
        Serial.println("  [解析错误] 心跳帧长度不足");
        return;
    }
    uint32_t counter = ((uint32_t)frame.data[2] << 24) |
                       ((uint32_t)frame.data[3] << 16) |
                       ((uint32_t)frame.data[4] << 8)  |
                       frame.data[5];
    Serial.printf("  -> 心跳  计数=%lu\n", counter);
}

// ─── 帧解析：数据 ────────────────────────────────────────────
void parseData(const struct can_frame& frame) {
    if (frame.can_dlc < 4) {
        Serial.println("  [解析错误] 数据帧长度不足");
        return;
    }
    int16_t tempRaw = ((int16_t)frame.data[2] << 8) | frame.data[3];
    float temp = tempRaw / 100.0f;
    Serial.printf("  -> 数据  温度=%.2f°C\n", temp);
}

// ─── 处理一帧 ────────────────────────────────────────────────
void processFrame(const struct can_frame& frame) {
    // 打印原始帧
    Serial.printf("[RX] ID=0x%03X  DLC=%d  Data:",
                  (unsigned int)frame.can_id, frame.can_dlc);
    for (int i = 0; i < frame.can_dlc; i++) {
        Serial.printf(" %02X", frame.data[i]);
    }
    Serial.println();

    // ── 软件层：校验魔术字节 ────────────────────────────────
    // 硬件过滤器已拦截大多数无关帧；此处再做软件校验，
    // 防止其他设备恰好使用相同 ID 的帧干扰。
    if (frame.can_dlc < 2 || frame.data[0] != MSG_MAGIC) {
        Serial.printf("  [忽略] 魔术字节不符 (收到 0x%02X，期望 0x%02X)\n",
                      frame.can_dlc > 0 ? frame.data[0] : 0xFF, MSG_MAGIC);
        return;
    }

    // ── 根据 ID 路由解析 ─────────────────────────────────────
    switch (frame.can_id) {
        case CAN_ID_HEARTBEAT: parseHeartbeat(frame); break;
        case CAN_ID_DATA:      parseData(frame);      break;
        default:
            Serial.printf("  [警告] 未预期的 ID=0x%03X\n",
                          (unsigned int)frame.can_id);
            break;
    }
}

void loop() {
    // INT 中断触发 或 直接轮询（双重保险）
    if (g_canMsgReady || digitalRead(PIN_CAN_INT) == LOW) {
        g_canMsgReady = false;

        struct can_frame frame;
        // 一次循环尽量读空缓冲区，避免积压
        while (mcp2515.readMessage(&frame) == MCP2515::ERROR_OK) {
            processFrame(frame);
        }
    }
}
