/**
 * MCP2515 回环自测 (Loopback Test)
 * 硬件: ESP32-S3 + 单块 MCP2515 (晶振 8MHz)
 * 库:   arduino-mcp2515 by autowp
 *       Arduino Library Manager 搜索 "mcp2515"，选 autowp 版本
 *
 * SPI 接线:
 *   SCK  -> GPIO 12
 *   MOSI -> GPIO 11
 *   MISO -> GPIO 13
 *   CS   -> GPIO 10
 *   INT  -> 可不接（本测试使用轮询）
 *
 * 用途:
 *   在接入 CAN 总线之前，单独验证 ESP32-S3 <-> MCP2515 SPI 通信是否正常。
 *   Loopback 模式下 MCP2515 将自发的帧立即写回接收缓冲区，
 *   无需外部总线，CANH/CANL 无需连接。
 *
 * 测试逻辑:
 *   每秒构造一帧并发送，轮询等待回环帧，逐字节比对后输出结果与统计。
 */

#include <SPI.h>
#include <mcp2515.h>

// ─── 引脚定义 ────────────────────────────────────────────────
#define PIN_SPI_SCK   12
#define PIN_SPI_MISO  13
#define PIN_SPI_MOSI  11
#define PIN_CAN_CS    10

// ─── 测试参数 ────────────────────────────────────────────────
#define TEST_CAN_ID      0x100
#define TEST_DLC         8
#define MSG_MAGIC        0xAB
#define RECV_TIMEOUT_MS  50     // 等待回环帧的超时毫秒数

MCP2515 mcp2515(PIN_CAN_CS);

// ─── 统计 ────────────────────────────────────────────────────
uint32_t g_sentTotal = 0;
uint32_t g_passTotal = 0;
uint32_t g_failTotal = 0;

void printStats() {
    float rate = (g_sentTotal > 0)
                 ? (g_passTotal * 100.0f / g_sentTotal)
                 : 0.0f;
    Serial.printf("  统计: 发送=%-4lu  通过=%-4lu  失败=%-4lu  成功率=%.1f%%\n\n",
                  g_sentTotal, g_passTotal, g_failTotal, rate);
}

// ─── 构造测试帧 ──────────────────────────────────────────────
// 格式 (DLC=8):
//   data[0] : MSG_MAGIC (0xAB)
//   data[1] : 0xAA — 固定测试标记
//   data[2-5]: counter，大端序
//   data[6] : 0x55 — 固定尾部标记
//   data[7] : data[2]^data[3]^data[4]^data[5] — 异或校验
void buildFrame(struct can_frame& frame, uint32_t counter) {
    frame.can_id  = TEST_CAN_ID;
    frame.can_dlc = TEST_DLC;
    frame.data[0] = MSG_MAGIC;
    frame.data[1] = 0xAA;
    frame.data[2] = (uint8_t)(counter >> 24);
    frame.data[3] = (uint8_t)(counter >> 16);
    frame.data[4] = (uint8_t)(counter >> 8);
    frame.data[5] = (uint8_t)(counter);
    frame.data[6] = 0x55;
    frame.data[7] = frame.data[2] ^ frame.data[3] ^ frame.data[4] ^ frame.data[5];
}

void setup() {
    Serial.begin(115200);
    while (!Serial) delay(10);

    SPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_CAN_CS);

    Serial.println("\n==============================");
    Serial.println("  MCP2515 回环自测 (Loopback)");
    Serial.println("==============================");

    mcp2515.reset();

    if (mcp2515.setBitrate(CAN_500KBPS, MCP_8MHZ) != MCP2515::ERROR_OK) {
        Serial.println("setBitrate 失败，请检查接线和晶振频率");
        while (true) delay(1000);
    }

    // ← 关键：切换为回环模式
    // 此模式下 TX 帧直接写入 RX 缓冲区，无需外部总线
    mcp2515.setLoopbackMode();

    Serial.println("MCP2515 初始化成功，进入回环模式。");
    Serial.println("每秒发送一帧并验证回环结果...\n");
}

void loop() {
    static uint32_t counter      = 0;
    static uint32_t lastTestTime = 0;

    if (millis() - lastTestTime < 1000) return;
    lastTestTime = millis();

    // ── 构造并发送 ────────────────────────────────────────────
    struct can_frame sentFrame;
    buildFrame(sentFrame, counter);

    MCP2515::ERROR sendErr = mcp2515.sendMessage(&sentFrame);
    g_sentTotal++;

    if (sendErr != MCP2515::ERROR_OK) {
        g_failTotal++;
        Serial.printf("[#%04lu] FAIL — 发送失败  错误码=%d\n",
                      counter, (int)sendErr);
        printStats();
        counter++;
        return;
    }

    // ── 等待回环帧（带超时）──────────────────────────────────
    struct can_frame recvFrame;
    bool received = false;
    uint32_t deadline = millis() + RECV_TIMEOUT_MS;

    while (millis() < deadline) {
        if (mcp2515.readMessage(&recvFrame) == MCP2515::ERROR_OK) {
            received = true;
            break;
        }
        delay(1);
    }

    if (!received) {
        g_failTotal++;
        Serial.printf("[#%04lu] FAIL — 超时未收到回环帧\n", counter);
        printStats();
        counter++;
        return;
    }

    // ── 校验 ─────────────────────────────────────────────────
    bool idOk  = (recvFrame.can_id  == sentFrame.can_id);
    bool dlcOk = (recvFrame.can_dlc == sentFrame.can_dlc);

    bool dataOk = dlcOk;
    if (dlcOk) {
        for (int i = 0; i < TEST_DLC; i++) {
            if (recvFrame.data[i] != sentFrame.data[i]) {
                dataOk = false;
                break;
            }
        }
    }

    uint8_t expectChk = sentFrame.data[2] ^ sentFrame.data[3]
                      ^ sentFrame.data[4] ^ sentFrame.data[5];
    bool checksumOk = (recvFrame.can_dlc >= 8) &&
                      (recvFrame.data[7] == expectChk);

    bool allOk = idOk && dlcOk && dataOk && checksumOk;

    if (allOk) {
        g_passTotal++;
        Serial.printf("[#%04lu] PASS — 回环帧完全一致\n", counter);
    } else {
        g_failTotal++;
        Serial.printf("[#%04lu] FAIL\n", counter);

        if (!idOk)
            Serial.printf("         ID 不匹配    期望=0x%03X  收到=0x%03X\n",
                          TEST_CAN_ID, (unsigned int)recvFrame.can_id);
        if (!dlcOk)
            Serial.printf("         DLC 不匹配   期望=%d  收到=%d\n",
                          TEST_DLC, recvFrame.can_dlc);
        if (!dataOk) {
            Serial.print("         数据不匹配\n         发送:");
            for (int i = 0; i < TEST_DLC; i++)
                Serial.printf(" %02X", sentFrame.data[i]);
            Serial.print("\n         收到:");
            for (int i = 0; i < recvFrame.can_dlc; i++)
                Serial.printf(" %02X", recvFrame.data[i]);
            Serial.println();
        }
        if (!checksumOk)
            Serial.printf("         校验失败     期望=%02X  收到=%02X\n",
                          expectChk,
                          recvFrame.can_dlc >= 8 ? recvFrame.data[7] : 0xFF);
    }

    printStats();
    counter++;
}
