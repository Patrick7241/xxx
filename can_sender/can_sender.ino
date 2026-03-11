/**
 * CAN 发送端 (Sender)
 * 硬件: ESP32-S3 + MCP2515 (晶振 8MHz)
 * 库:   arduino-mcp2515 by autowp
 *       Arduino Library Manager 搜索 "mcp2515"，选 autowp 版本
 *
 * SPI 接线:
 *   SCK  -> GPIO 12
 *   MOSI -> GPIO 11
 *   MISO -> GPIO 13
 *   CS   -> GPIO 10
 *
 * 功能:
 *   - 每 1 秒发送一条心跳消息 (ID=0x100)
 *   - 每 5 秒发送一条数据消息 (ID=0x101，含模拟温度)
 *   - 每帧 data[0] 固定为魔术字节 0xAB，接收端以此区分噪音帧
 */

#include <SPI.h>
#include <mcp2515.h>

// ─── 引脚定义 ────────────────────────────────────────────────
#define PIN_SPI_SCK   12
#define PIN_SPI_MISO  13
#define PIN_SPI_MOSI  11
#define PIN_CAN_CS    10

// ─── CAN 消息 ID ─────────────────────────────────────────────
#define CAN_ID_HEARTBEAT  0x100
#define CAN_ID_DATA       0x101

// ─── 协议约定 ────────────────────────────────────────────────
#define MSG_MAGIC          0xAB   // 帧头魔术字节，用于与噪音区分
#define MSG_TYPE_HEARTBEAT 0x01
#define MSG_TYPE_DATA      0x02

MCP2515 mcp2515(PIN_CAN_CS);

void setup() {
    Serial.begin(115200);
    while (!Serial) delay(10);

    // ESP32-S3 必须在 mcp2515 初始化前显式指定 SPI 引脚
    SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_CAN_CS);

    Serial.println("\n=== CAN 发送端初始化 ===");

    mcp2515.reset();

    // setBitrate(波特率, 晶振频率)
    // 两端必须完全一致；晶振 8MHz 对应 MCP_8MHZ
    if (mcp2515.setBitrate(CAN_500KBPS, MCP_8MHZ) != MCP2515::ERROR_OK) {
        Serial.println("setBitrate 失败，请检查接线和晶振频率");
        while (true) delay(1000);
    }

    // 发送端不需要过滤器，直接进入正常工作模式
    mcp2515.setNormalMode();

    Serial.println("MCP2515 初始化成功！");
    Serial.println("开始发送 CAN 消息...\n");
}

void loop() {
    static uint32_t counter       = 0;
    static uint32_t lastHeartbeat = 0;
    static uint32_t lastData      = 0;

    uint32_t now = millis();

    // ── 每 1 秒：心跳帧 ────────────────────────────────────────
    // 帧格式 (DLC=8):
    //   data[0]   : 0xAB — 魔术字节
    //   data[1]   : 0x01 — 消息类型（心跳）
    //   data[2-5] : counter，大端序
    //   data[6-7] : 0x00 — 保留
    if (now - lastHeartbeat >= 1000) {
        lastHeartbeat = now;

        struct can_frame frame;
        frame.can_id  = CAN_ID_HEARTBEAT;   // 标准 11-bit ID
        frame.can_dlc = 8;
        frame.data[0] = MSG_MAGIC;
        frame.data[1] = MSG_TYPE_HEARTBEAT;
        frame.data[2] = (uint8_t)(counter >> 24);
        frame.data[3] = (uint8_t)(counter >> 16);
        frame.data[4] = (uint8_t)(counter >> 8);
        frame.data[5] = (uint8_t)(counter);
        frame.data[6] = 0x00;
        frame.data[7] = 0x00;

        MCP2515::ERROR err = mcp2515.sendMessage(&frame);
        if (err == MCP2515::ERROR_OK) {
            Serial.printf("[TX OK ] ID=0x%03X  心跳  计数=%lu\n",
                          CAN_ID_HEARTBEAT, counter);
        } else {
            Serial.printf("[TX ERR] ID=0x%03X  心跳  错误码=%d\n",
                          CAN_ID_HEARTBEAT, (int)err);
        }
        counter++;
    }

    // ── 每 5 秒：数据帧（含模拟温度）──────────────────────────
    // 帧格式 (DLC=8):
    //   data[0]   : 0xAB — 魔术字节
    //   data[1]   : 0x02 — 消息类型（数据）
    //   data[2-3] : 温度 × 100，int16 大端序（如 2537 = 25.37°C）
    //   data[4-7] : 0x00 — 保留
    if (now - lastData >= 5000) {
        lastData = now;

        float temp = 25.0f + (float)(random(-500, 500)) / 100.0f;
        int16_t tempRaw = (int16_t)(temp * 100.0f);

        struct can_frame frame;
        frame.can_id  = CAN_ID_DATA;
        frame.can_dlc = 8;
        frame.data[0] = MSG_MAGIC;
        frame.data[1] = MSG_TYPE_DATA;
        frame.data[2] = (uint8_t)((tempRaw >> 8) & 0xFF);
        frame.data[3] = (uint8_t)(tempRaw & 0xFF);
        frame.data[4] = 0x00;
        frame.data[5] = 0x00;
        frame.data[6] = 0x00;
        frame.data[7] = 0x00;

        MCP2515::ERROR err = mcp2515.sendMessage(&frame);
        if (err == MCP2515::ERROR_OK) {
            Serial.printf("[TX OK ] ID=0x%03X  数据  温度=%.2f°C\n",
                          CAN_ID_DATA, temp);
        } else {
            Serial.printf("[TX ERR] ID=0x%03X  数据  错误码=%d\n",
                          CAN_ID_DATA, (int)err);
        }
    }
}
