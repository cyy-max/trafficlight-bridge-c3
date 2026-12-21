// ============================================================================
// TrafficLight_ESP32_C3_GC9A01.ino — 实时红绿灯 · 1.28" GC9A01 圆形屏
// ----------------------------------------------------------------------------
// 硬件：ESP32-C3 Super Mini + 1.28 寸 GC9A01 圆屏 (240x240 SPI)
//   直插排针（同一排连续 7 孔，无需飞线）：
//   rst->GPIO0   cs->GPIO1   dc->GPIO2   sda->GPIO3   scl->GPIO4   vcc->3.3V   gnd->GND
//   （ESP32 上排从 GPIO0 端起：0,1,2,3,4,3.3,G,5V —— 最边上 5V 空着不用，切勿接屏幕）
//
// 功能：
//   BLE 外设广播 "Traffic Light"，手机 App 连接后通过 FFE1 写 JSON。
//   屏幕复刻参考界面（矢量绘制，无需位图）：
//     · 顶部：单个大圆灯（红/黄/绿），只显示当前灯色，带光晕，更大更醒目
//     · 中部：青色双斜线划分三条车道，实心L形转弯箭头（左转/直行/右转），推荐=黄色高亮，其余=暗灰
//     · 底部：倒计时数字，颜色跟随当前灯色
//   规则：灯色严格按协议原始灯色显示（红灯/绿灯最后 3 秒不再自动变黄，只有真实黄灯才显示黄色）
//         无红绿灯数据 (lamp=0) -> 顶部直接绿灯、不读秒，导航车道箭头照常高亮
//         BLE 断开 / 超时 (>5s) -> 灭灯待机
//
// BLE UUID（与三灯版、App 完全一致）：
//   Service : 0000FFE0-0000-1000-8000-00805F9B34FB
//   Char    : 0000FFE1-0000-1000-8000-00805F9B34FB  (WRITE / WRITE_NR)
// 广播名  : Traffic Light
// JSON 协议（App -> ESP32，三灯版完全兼容）：
//   {"v":3,"ts":...,"lamp":1,"tl_s":5,"tl_status":2,"nav":1,"rec":2}
//   lamp : 0=灭 1=红 2=黄 3=绿
//   tl_s : 倒计时秒 (-1 无)
//   rec  : 推荐箭头位掩码 (bit0=左 bit1=直 bit2=右, 0=无) —— 圆屏用
//          例: 1=左 2=直 4=右 3=直左 6=直右
//
// 来电 / 微信提醒（App -> ESP32，独立消息，无 lamp 字段）：
//   {"alert":"call","on":1,"num":"13800138000"}  来电响铃：全屏电话图标+号码，5秒后自动消失
//   {"alert":"call","on":0}                       接通/挂断：立即恢复红绿灯（仅显示满最小时间后生效）
//   {"alert":"wxc","on":1}                        微信语音/视频通话：全屏微信图标，5秒后自动消失
//   {"alert":"wxc","on":0}                        微信通话结束：立即恢复红绿灯
//   {"alert":"wx","on":1}                         微信普通消息：红绿灯右上角小微信图标+红色角标1，闪烁2秒
//   提醒期间红绿灯数据照常接收；全屏提醒不显示红绿灯，角标提醒叠加在红绿灯上。
//
// 显示模式（App -> ESP32，FFE1）：
//   {"mode":2}  进入电子相册模式（停止显示红绿灯）
//   {"mode":1}  回到红绿灯领航模式
// 相册图片（App -> ESP32，FFE2，仅圆屏款）：
//   'N' 'P' | ver(1) | type(0x20) | w(2) | h(2) | seq(2) | total(2) | len(2) | payload
//   payload = RGB565 小端逐行，每块≤480B；收齐后整屏显示。
//
// 依赖：LovyanGFX + ArduinoJson (v6/v7 均可) + ESP32 BLE Arduino（板卡自带）
// 串口：115200
// ============================================================================

#include <Arduino.h>
#include <LovyanGFX.hpp>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEService.h>
#include <BLECharacteristic.h>
#include <BLEAdvertising.h>
#include <BLE2902.h>
#include <Update.h>
#include <ArduinoJson.h>
#include <Wire.h>
#include <DHT20.h>
// 车道箭头改为 LovyanGFX 矢量绘制，不再需要 arrow_icons.h 位图

// ---------------------------------------------------------------------------
// 屏幕引脚与面板配置（GC9A01 240x240）
// ---------------------------------------------------------------------------
// 直插布局：屏幕排针 rst/cs/dc/sda/scl/vcc/gnd
//           对应 ESP32 上排 GPIO0/1/2/3/4/3.3V/GND（同一排连续 7 孔），最边上 5V 不用
static constexpr int PIN_LCD_SCLK = 4;  // scl -> GPIO4
static constexpr int PIN_LCD_MOSI = 3;  // sda -> GPIO3
static constexpr int PIN_LCD_CS   = 1;  // cs  -> GPIO1
static constexpr int PIN_LCD_DC   = 2;  // dc  -> GPIO2
static constexpr int PIN_LCD_RST  = 0;  // rst -> GPIO0

// DHT20 温湿度与蜂鸣器（沿用 TflLamp 最终版可用引脚：SDA=GPIO6 / SCL=GPIO7 / 蜂鸣器=GPIO20）
static constexpr int PIN_DHT_SDA = 6;
static constexpr int PIN_DHT_SCL = 7;
static constexpr int PIN_BUZZER  = 20;   // 蜂鸣器保留，可不接
// 离线语音模块 DY-SV17F（IO独立模式0，低电平脉冲触发一次）
static constexpr int PIN_VOICE_GREEN = 5;   // IO0 -> 00001.wav 绿灯最后3秒
static constexpr int PIN_VOICE_RED   = 10;  // IO1 -> 00002.wav 红灯最后3秒

static constexpr uint32_t LCD_FREQ_WRITE = 40000000UL;
static constexpr uint32_t LCD_FREQ_READ  = 16000000UL;

class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_GC9A01 _panel;
  lgfx::Bus_SPI      _bus;
public:
  LGFX() {
    {
      auto cfg = _bus.config();
      cfg.spi_host    = SPI2_HOST;
      cfg.spi_mode    = 0;
      cfg.freq_write  = LCD_FREQ_WRITE;
      cfg.freq_read   = LCD_FREQ_READ;
      cfg.spi_3wire   = false;
      cfg.use_lock    = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk    = PIN_LCD_SCLK;
      cfg.pin_mosi    = PIN_LCD_MOSI;
      cfg.pin_miso    = -1;
      cfg.pin_dc      = PIN_LCD_DC;
      _bus.config(cfg);
      _panel.setBus(&_bus);
    }
    {
      auto cfg = _panel.config();
      cfg.pin_cs           = PIN_LCD_CS;
      cfg.pin_rst          = PIN_LCD_RST;
      cfg.pin_busy         = -1;
      cfg.panel_width      = 240;
      cfg.panel_height     = 240;
      cfg.memory_width     = 240;
      cfg.memory_height    = 240;
      cfg.offset_x         = 0;
      cfg.offset_y         = 0;
      cfg.offset_rotation  = 0;
      cfg.dummy_read_pixel = 8;
      cfg.dummy_read_bits  = 1;
      cfg.readable         = false;
      cfg.invert           = true;    // 该 GC9A01 模块需 invert=true：否则黑底变白底、黄色变蓝色
      cfg.rgb_order        = false;
      cfg.dlen_16bit       = false;
      cfg.bus_shared       = true;
      _panel.config(cfg);
    }
    setPanel(&_panel);
  }
};
static LGFX tft;

// ---------------------------------------------------------------------------
// 配色 (RGB565)
// ---------------------------------------------------------------------------
static constexpr uint16_t C_BG      = 0x0000;  // 纯黑
static constexpr uint16_t C_RED     = 0xF800;
static constexpr uint16_t C_GREEN   = 0x07E0;
static constexpr uint16_t C_YELLOW  = 0xFFE0;
static constexpr uint16_t C_GRAY    = 0x4208;  // 暗灰（未推荐箭头）
static constexpr uint16_t C_GRAY_D  = 0x2104;  // 更暗灰（待机圆章）
static constexpr uint16_t C_WHITE   = 0xFFFF;
static constexpr uint16_t C_DIM     = 0x18E3;

// 参考界面配色
static constexpr uint16_t C_NAVY    = 0x0126;  // 深蓝背景（上）
static constexpr uint16_t C_NAVY_D  = 0x0008;  // 更深蓝（下/边）
static constexpr uint16_t C_CYAN    = 0x07EF;  // 青色车道分隔线
static constexpr uint16_t C_NUMP    = 0xDF20;  // 黄绿倒计时数字
static constexpr uint16_t C_ARROW_HI= 0xFFE0;  // 推荐箭头 黄色高亮
static constexpr uint16_t C_ARROW_LO= 0x741F;  // 未推荐箭头 暗灰蓝

// ---------------------------------------------------------------------------
// 状态与协议
// ---------------------------------------------------------------------------
enum Lamp : int8_t { LAMP_OFF = 0, LAMP_RED = 1, LAMP_YELLOW = 2, LAMP_GREEN = 3 };

static constexpr unsigned long DATA_TIMEOUT_MS = 2000;   // 断开或停发 2 秒 -> 无信号温湿度页
static constexpr unsigned long DHT_READ_INTERVAL_MS = 2000;
// 车道引导独立有效期：比灯态 5 秒长，与 App LANE_STALE_MS 一致。
// 无红绿灯数据的路段车道依然高亮；App 断开发数据后 15 秒自动熄灭。
static constexpr unsigned long LANE_HOLD_MS = 15000;
// 待机：绿灯常亮（无闪烁/无呼吸，避免 SPI 小屏全屏重绘导致的频闪）

static volatile int8_t  g_lamp    = LAMP_OFF;   // 高德原始灯色
static volatile int32_t g_seconds = -1;
static volatile int8_t  g_rec     = 0;          // 推荐箭头掩码（车道引导）
static volatile int8_t  g_nav     = 0;
static volatile unsigned long g_lastUpdateMs = 0;   // 最近一帧红绿灯/导航数据
static volatile unsigned long g_laneMs     = 0;     // 最近一帧显式携带 rec 的时间
static volatile bool g_connected  = false;

// DHT20 温湿度：只在无信号/断开页面读取（红绿灯界面不读、不显示）
static DHT20 dht20(&Wire);
static bool g_dhtInited = false;
static float g_temp = NAN;
static float g_humi = NAN;
static bool g_dhtOk = false;
static unsigned long g_lastDhtRead = 0;
static bool g_tempPageActive = false;

// 蜂鸣器（MH-FMD 低电平触发有源模块，GPIO20）
static unsigned long g_lastBeep = 0;

// 来电 / 微信提醒状态
enum AlertKind : int8_t {
  ALERT_NONE  = 0,
  ALERT_CALL  = 1,   // 电话来电：全屏电话图标+号码
  ALERT_WXC   = 2,   // 微信语音/视频通话：全屏微信图标
  ALERT_WXMSG = 3    // 微信普通消息：右上角小角标闪烁（非全屏）
};
static volatile int8_t  g_alertKind    = ALERT_NONE;
static volatile unsigned long g_alertStartMs = 0;    // 提醒开始时间（用于最小显示时间保护/闪烁计时）
static volatile unsigned long g_alertUntilMs = 0;    // 全屏提醒到期自动恢复
static char g_alertNum[24] = "";                     // 来电号码（仅来电用）

static constexpr unsigned long FULL_SHOW_MS     = 5000;  // 来电/微信通话全屏显示 5 秒后自动消失
static constexpr unsigned long MIN_SHOW_MS      = 700;   // 全屏提醒最短显示，防止注册瞬间 IDLE 误清除
static constexpr unsigned long WXMSG_SHOW_MS    = 2000;  // 微信普通消息角标闪烁 2 秒
static constexpr unsigned long WXMSG_BLINK_MS   = 200;   // 角标闪烁周期（亮/灭各 200ms）

static constexpr const char* BLE_NAME = "Traffic Light";
static BLEUUID kServiceUuid("0000ffe0-0000-1000-8000-00805f9b34fb");
static BLEUUID kCharUuid("0000ffe1-0000-1000-8000-00805f9b34fb");
static BLEUUID kPhotoUuid("0000ffe2-0000-1000-8000-00805f9b34fb");  // 相册图片通道

// ---------- BLE OTA 配置（与 TflLamp 升级 App 使用同一套 OTA 服务） ----------
#define OTA_SERVICE_UUID "6E4F0001-7A2B-4C3D-9E8F-1A2B3C4D5E6F"
#define OTA_CTRL_UUID    "6E4F0002-7A2B-4C3D-9E8F-1A2B3C4D5E6F"
#define OTA_DATA_UUID    "6E4F0003-7A2B-4C3D-9E8F-1A2B3C4D5E6F"
#define OTA_SLOT_MAX_SIZE 0x180000UL

// BLE 接收缓冲
static portMUX_TYPE g_rxMux = portMUX_INITIALIZER_UNLOCKED;
static constexpr int kJsonMsgMax = 256;
static char g_rxBuffer[kJsonMsgMax + 1];
static volatile bool g_rxReady = false;
static char g_rxCopy[kJsonMsgMax + 1];

// ---------------------------------------------------------------------------
// 电子相册：FFE2 接收 'NP' 分块 RGB565 图片，**边收边推**（流式写屏）
//   包格式(小端): 'N' 'P' | ver | type(0x20) | w(2) | h(2) | seq(2) | total(2) | len(2) | payload
//   payload = RGB565 小端、逐行排列，每块最大 480 字节 = 240 像素
//
//   关键取舍（与 SuperDisplay 一致）：C3 无 PSRAM，不缓存整幅图。
//   BLE 回调只把数据拷进环形队列，loop() 逐包取出，按 seq 推算像素位置直接
//   pushImage 写屏。零整图内存、边传边显示；丢一包只留局部旧内容，不会整图黑屏。
// ---------------------------------------------------------------------------
static constexpr int LCD_W = 240;
static constexpr int LCD_H = 240;
static constexpr uint16_t kPhotoChunkBytes  = 480;
static constexpr uint16_t kPhotoChunkPixels = kPhotoChunkBytes / 2;  // 240

// FFE2 接收环形队列（回调只入队，loop 处理）
static constexpr int kBinSlots = 16;
static constexpr int kBinMax   = 512;   // 单包最大 14+480=494 < 512
struct PhotoPkt { uint8_t data[kBinMax]; uint16_t len = 0; };
static PhotoPkt   g_binQ[kBinSlots];
static volatile uint8_t g_binHead = 0, g_binTail = 0;
static portMUX_TYPE g_binMux = portMUX_INITIALIZER_UNLOCKED;

// 流式接收状态
static volatile bool g_albumMode = false;                      // true=相册模式（不显示红绿灯）
static volatile bool g_albumPhotoShown = false;                // 相册画面当前是否在屏上
static bool     g_photoBusy = false;                           // 正在接收一张图
static uint16_t g_photoW = 0, g_photoH = 0, g_photoTotal = 0, g_photoGot = 0;
static unsigned long g_photoLastMs = 0;                        // 最后分包时间（10s 无新包视为中断）
static uint16_t g_photoLine[kPhotoChunkPixels];                // 单行推送缓冲

// ---------------------------------------------------------------------------
// 时钟码表模式 (mode=3)：显示当前时间 + 车速
//   {"mode":3}                       进入时钟码表
//   {"mode":3,"clk":"HH:MM:SS","spd":88,"src":1}  每秒刷新（src 1=高德 2=GPS 0=无）
// ---------------------------------------------------------------------------
static volatile bool g_clockMode = false;                      // true=时钟码表模式
static char g_clockText[16] = "00:00:00";                      // 当前时间字符串
static volatile int  g_speedKmh = 0;                            // 车速 km/h
static volatile uint8_t g_speedSrc = 0;                         // 车速来源
static volatile unsigned long g_clockDataMs = 0;                // 最后收到时间数据时刻
static volatile bool g_clockRedraw = true;                      // 需要重绘
static int8_t g_drawClockSec = -1;                              // 已绘制的秒（未使用，预留）
static int g_clockLastSpd = -1;                                 // 已绘制的车速
static uint8_t g_clockLastSrc = 255;                            // 已绘制的车速来源
static char g_clockLastText[16] = "";                           // 已绘制的时间文本
static bool g_clockFull = true;                                 // 下次需要整屏重绘（进入模式/提醒结束）

// 显示缓存：只在状态变化时重绘
static int8_t  g_drawLamp = -1;
static int32_t g_drawSec  = -12345;
static int8_t  g_drawRec  = -1;
static int8_t  g_drawTimeout = -1;
static int8_t  g_drawBadge = -1;   // 微信角标显示状态缓存（-1=未初始化）
static int8_t  g_badgeShown = -1;  // 微信角标当前是否画在屏上（-1=从未画过）

// ---------------------------------------------------------------------------
// BLE OTA（与 TflLamp 升级 App 相同协议）
// ---------------------------------------------------------------------------
static bool g_otaActive = false;
static uint32_t g_otaTotal = 0;
static uint32_t g_otaRecv = 0;
static uint32_t g_otaExpectedCrc = 0;
static uint32_t g_otaCrc = 0;
static unsigned long g_otaRebootAt = 0;
static BLECharacteristic *g_otaCtrlChar = nullptr;

static uint32_t otaCrc32Update(uint32_t crc, const uint8_t *data, size_t len) {
  crc = ~crc;
  while (len--) {
    crc ^= *data++;
    for (int i = 0; i < 8; ++i)
      crc = (crc >> 1) ^ (0xEDB88320UL & (uint32_t)(-(int32_t)(crc & 1U)));
  }
  return ~crc;
}

static void otaNotify(uint8_t type, uint8_t status, uint32_t a = 0, uint32_t b = 0) {
  if (!g_otaCtrlChar) return;
  uint8_t buf[10];
  buf[0] = type;
  buf[1] = status;
  buf[2] = (uint8_t)(a); buf[3] = (uint8_t)(a >> 8);
  buf[4] = (uint8_t)(a >> 16); buf[5] = (uint8_t)(a >> 24);
  buf[6] = (uint8_t)(b); buf[7] = (uint8_t)(b >> 8);
  buf[8] = (uint8_t)(b >> 16); buf[9] = (uint8_t)(b >> 24);
  g_otaCtrlChar->setValue(buf, 10);
  g_otaCtrlChar->notify();
  Serial.printf("[OTA] notify type=%02X status=%u a=%lu b=%lu\n", type, status, (unsigned long)a, (unsigned long)b);
}

static void otaFail(uint8_t code) {
  Update.abort();
  g_otaActive = false;
  otaNotify(0x83, code, g_otaRecv, g_otaTotal);
  Serial.printf("[OTA] FAIL code=%u recv=%lu total=%lu\n", code, (unsigned long)g_otaRecv, (unsigned long)g_otaTotal);
}

class OtaCtrlCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pChar) override {
    std::string v = pChar->getValue();
    if (v.empty()) return;
    const uint8_t *d = (const uint8_t *)v.data();
    size_t n = v.size();
    uint8_t cmd = d[0];

    if (cmd == 0x01) {                       // START: 01 + total(4 LE) + crc32(4 LE)
      if (n < 9) { otaNotify(0x83, 1, 0, 0); return; }
      if (g_otaActive) { otaNotify(0x83, 2, g_otaRecv, g_otaTotal); return; }
      uint32_t total = (uint32_t)d[1] | ((uint32_t)d[2] << 8) | ((uint32_t)d[3] << 16) | ((uint32_t)d[4] << 24);
      uint32_t crc   = (uint32_t)d[5] | ((uint32_t)d[6] << 8) | ((uint32_t)d[7] << 16) | ((uint32_t)d[8] << 24);
      if (total < 1024 || total > OTA_SLOT_MAX_SIZE) { otaNotify(0x83, 3, total, OTA_SLOT_MAX_SIZE); return; }
      g_otaTotal = total;
      g_otaExpectedCrc = crc;
      g_otaRecv = 0;
      g_otaCrc = 0;
      g_otaRebootAt = 0;
      if (!Update.begin(total, U_FLASH)) {
        g_otaActive = false;
        otaNotify(0x83, 4, Update.getError(), total);
        Serial.printf("[OTA] Update.begin failed err=%u\n", Update.getError());
        return;
      }
      g_otaActive = true;
      Serial.printf("[OTA] START total=%lu crc=%08lX\n", (unsigned long)total, (unsigned long)crc);
      otaNotify(0x81, 0, total, OTA_SLOT_MAX_SIZE);
    } else if (cmd == 0x02) {                // END
      if (!g_otaActive) { otaNotify(0x83, 5, g_otaRecv, g_otaTotal); return; }
      if (g_otaRecv != g_otaTotal) { otaFail(6); return; }
      if (g_otaCrc != g_otaExpectedCrc) { otaFail(7); return; }
      if (!Update.end(true)) {
        Serial.printf("[OTA] Update.end failed err=%u\n", Update.getError());
        otaFail(8); return;
      }
      g_otaActive = false;
      Serial.println("[OTA] SUCCESS, reboot in 1.2s");
      otaNotify(0x82, 0, g_otaRecv, g_otaCrc);
      g_otaRebootAt = millis() + 1200;
    } else if (cmd == 0x03) {                // ABORT
      Update.abort();
      g_otaActive = false;
      g_otaRecv = 0; g_otaTotal = 0;
      otaNotify(0x84, 0, 0, 0);
      Serial.println("[OTA] ABORT");
    } else if (cmd == 0x04) {                // STATUS
      otaNotify(0x84, g_otaActive ? 1 : 0, g_otaRecv, g_otaTotal);
    }
  }
};

class OtaDataCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *pChar) override {
    std::string v = pChar->getValue();
    if (v.size() <= 4) return;
    if (!g_otaActive) { otaNotify(0x83, 9, 0, 0); return; }
    const uint8_t *d = (const uint8_t *)v.data();
    uint32_t off = (uint32_t)d[0] | ((uint32_t)d[1] << 8) | ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
    size_t len = v.size() - 4;
    if (off != g_otaRecv) { otaNotify(0x83, 10, g_otaRecv, off); return; }
    if (g_otaRecv + len > g_otaTotal) { otaFail(11); return; }
    if (Update.write((uint8_t *)(d + 4), len) != len) { otaFail(12); return; }
    g_otaCrc = otaCrc32Update(g_otaCrc, d + 4, len);
    g_otaRecv += len;
  }
};

// ---------------------------------------------------------------------------
// BLE 回调
// ---------------------------------------------------------------------------
class LightWriteCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pCh) override {
    const uint8_t* pData = pCh->getData();
    size_t len = (pData == nullptr) ? 0 : pCh->getLength();
    if (len == 0 || len > kJsonMsgMax) return;
    portENTER_CRITICAL(&g_rxMux);
    memcpy(g_rxBuffer, pData, len);
    g_rxBuffer[len] = '\0';
    g_rxReady = true;
    portEXIT_CRITICAL(&g_rxMux);
  }
};

// FFE2 相册图片写入回调：只把数据拷进环形队列，绝不解析/绘制（回调必须极短）
class PhotoWriteCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pCh) override {
    const uint8_t* p = pCh->getData();
    size_t len = (p == nullptr) ? 0 : pCh->getLength();
    if (len == 0 || len > kBinMax) return;
    portENTER_CRITICAL(&g_binMux);
    uint8_t next = (uint8_t)((g_binHead + 1) % kBinSlots);
    if (next == g_binTail) {
      // 队列满：丢弃（loop 会持续消费，正常不会发生）
    } else {
      memcpy(g_binQ[g_binHead].data, p, len);
      g_binQ[g_binHead].len = (uint16_t)len;
      g_binHead = next;
    }
    portEXIT_CRITICAL(&g_binMux);
  }
};

class ServerCb : public BLEServerCallbacks {
  void onConnect(BLEServer* pServer) override {
    (void)pServer;
    g_connected = true;
    Serial.println("[BLE] app connected");
  }
  void onDisconnect(BLEServer* pServer) override {
    (void)pServer;
    if (g_otaActive && g_otaRebootAt == 0) {
      Update.abort();
      g_otaActive = false;
      g_otaRecv = 0;
      g_otaTotal = 0;
      Serial.println("[OTA] disconnected -> aborted");
    }
    g_connected = false;
    Serial.println("[BLE] app disconnected, restart advertising");
    BLEDevice::startAdvertising();
  }
};
static LightWriteCb g_writeCb;
static PhotoWriteCb g_photoCb;
static ServerCb g_serverCb;

// ---------------------------------------------------------------------------
// JSON 解析
// ---------------------------------------------------------------------------
static void parseLightJson(const char* json) {
#if ARDUINOJSON_VERSION_MAJOR >= 7
  JsonDocument doc;
#else
  DynamicJsonDocument doc(256);
#endif
  DeserializationError err = deserializeJson(doc, json);
  if (err) return;

  // ---- 来电 / 微信提醒消息（无 lamp 字段，单独处理） ----
  if (!doc["alert"].isNull()) {
    const char* kind = doc["alert"] | "";
    int on = doc["on"] | 0;
    unsigned long now = millis();

    if (strcmp(kind, "call") == 0) {
      if (on) {
        // 来电响铃：全屏显示，5 秒后自动消失；重新来电会重新开始计时
        const char* num = doc["num"] | "";
        strncpy(g_alertNum, num, sizeof(g_alertNum) - 1);
        g_alertNum[sizeof(g_alertNum) - 1] = '\0';
        g_alertKind = ALERT_CALL;
        g_alertStartMs = now;
        g_alertUntilMs = now + FULL_SHOW_MS;
        Serial.printf("[ALERT] call ringing num=%s\n", g_alertNum);
      } else {
        // 接通/挂断：只有显示满 MIN_SHOW_MS 才允许提前清除，
        // 否则忽略（防止监听器刚注册时系统回调 IDLE 造成的误清除）
        if (g_alertKind == ALERT_CALL &&
            (long)(now - g_alertStartMs) >= (long)MIN_SHOW_MS) {
          g_alertKind = ALERT_NONE;
          Serial.println("[ALERT] call off (answered/hung up)");
        } else {
          Serial.println("[ALERT] call off ignored (too soon, keep showing)");
        }
      }
    } else if (strcmp(kind, "wxc") == 0) {
      if (on) {
        // 微信语音/视频通话：与电话一样全屏显示 5 秒
        g_alertKind = ALERT_WXC;
        g_alertStartMs = now;
        g_alertUntilMs = now + FULL_SHOW_MS;
        Serial.println("[ALERT] wechat call ringing");
      } else {
        if (g_alertKind == ALERT_WXC &&
            (long)(now - g_alertStartMs) >= (long)MIN_SHOW_MS) {
          g_alertKind = ALERT_NONE;
          Serial.println("[ALERT] wechat call off");
        }
      }
    } else if (strcmp(kind, "wx") == 0 && on) {
      // 微信普通消息：右上角小角标闪烁 2 秒（不打断正在显示的全屏来电/通话）
      if (g_alertKind == ALERT_NONE || g_alertKind == ALERT_WXMSG) {
        g_alertKind = ALERT_WXMSG;
        g_alertStartMs = now;
        Serial.println("[ALERT] wechat message badge");
      }
    }
    return;  // 提醒消息不改变红绿灯状态
  }

  // ---- 显示模式切换：mode=2 相册 / mode=3 时钟码表 / mode=1 或 0 回红绿灯领航 ----
  if (!doc["mode"].isNull()) {
    int mode = doc["mode"] | 0;
    bool newAlbum = (mode == 2);
    bool newClock = (mode == 3);

    // 时钟码表数据（与 mode=3 同帧下发）
    if (newClock) {
      const char* clk = doc["clk"] | "";
      if (clk && clk[0]) {
        strncpy(g_clockText, clk, sizeof(g_clockText) - 1);
        g_clockText[sizeof(g_clockText) - 1] = '\0';
      }
      g_speedKmh  = doc["spd"] | 0;
      if (g_speedKmh < 0) g_speedKmh = 0;
      if (g_speedKmh > 399) g_speedKmh = 399;
      g_speedSrc  = doc["src"] | 0;
      g_clockDataMs = millis();
      g_clockRedraw = true;
    }

    if (newAlbum) {
      // 每次推送图片先发 mode=2：新一次推送开始，清空环形队列与流式状态
      portENTER_CRITICAL(&g_binMux);
      g_binHead = 0; g_binTail = 0;
      portEXIT_CRITICAL(&g_binMux);
      g_photoBusy = false;
      g_photoW = 0; g_photoH = 0; g_photoTotal = 0; g_photoGot = 0;
      tft.setSwapBytes(true);
      tft.fillScreen(0x0000);  // 立即黑屏占位，避免上一张图/红绿灯残留
    }
    if (newAlbum != g_albumMode) {
      g_albumMode = newAlbum;
      // 让红绿灯缓存失效，退出相册后强制整屏重绘
      g_drawLamp = -1; g_drawSec = -12345; g_drawRec = -1; g_drawTimeout = -1; g_drawBadge = -1;
      Serial.printf("[MODE] %s\n", g_albumMode ? "ALBUM" : "TRAFFIC");
    }
    if (newClock != g_clockMode) {
      g_clockMode = newClock;
      g_clockRedraw = true;
      g_clockFull = true;               // 进入或退出时钟模式都先整屏重绘一次
      // 时钟码表与红绿灯缓存互斥，切换时全部失效
      g_drawLamp = -1; g_drawSec = -12345; g_drawRec = -1; g_drawTimeout = -1; g_drawBadge = -1;
      Serial.printf("[MODE] %s\n", g_clockMode ? "CLOCK" : "TRAFFIC");
    }
    g_albumPhotoShown = false;   // 相册模式下让 loop 重绘（占位或当前图）
    return;
  }

  if (!doc["lamp"].is<int>()) return;  // 忽略心跳（兼容 ArduinoJson v6/v7）

  int lamp = doc["lamp"] | 0;
  if (lamp < 0 || lamp > 3) lamp = 0;
  g_lamp    = (int8_t)lamp;
  g_seconds = doc["tl_s"] | -1;
  // 车道数据独立通道：只有帧里显式带 rec 才更新，避免心跳/提醒等
  // 不带车道字段的消息把已收到的车道引导洗掉（无红绿灯时尤其重要）。
  if (!doc["rec"].isNull()) {
    g_rec    = (int8_t)(doc["rec"] | 0);
    g_laneMs = millis();
  }
  g_nav     = (doc["nav"] | 0) ? 1 : 0;
  g_lastUpdateMs = millis();

  Serial.printf("[TL] lamp=%d sec=%ld rec=%d nav=%d\n",
                (int)g_lamp, (long)g_seconds, (int)g_rec, (int)g_nav);
}

// ---------------------------------------------------------------------------
// 显示：计算实际灯色
// ---------------------------------------------------------------------------
static int8_t effectiveLamp(bool timedOut) {
  if (timedOut) return LAMP_OFF;
  int8_t L = g_lamp;
  // 没有红绿灯数据（例如右转无信号灯）：当作绿灯放行，不读秒
  if (L == LAMP_OFF) return LAMP_GREEN;
  // 按协议原始灯色显示：红灯就是红、绿灯就是绿、只有真实黄灯才显示黄色
  // （原版 ino 有“红/绿最后 3 秒自动变黄”的规则，已去掉）
  return L;
}

static uint16_t lampColor(int8_t L) {
  switch (L) {
    case LAMP_RED:    return C_RED;
    case LAMP_YELLOW: return C_YELLOW;
    case LAMP_GREEN:  return C_GREEN;
    default:          return C_GRAY_D;
  }
}

// 发光圆：外圈光晕渐变 + 实心圆芯
static void glowCircle(int cx, int cy, int r, uint16_t color) {
  uint8_t cr = (color >> 11) & 0x1F;
  uint8_t cg = (color >> 5) & 0x3F;
  uint8_t cb = color & 0x1F;
  tft.fillCircle(cx, cy, r + 6,  tft.color565(cr / 5, cg / 5, cb / 5));
  tft.fillCircle(cx, cy, r + 3,  tft.color565(cr / 2, cg / 2, cb / 2));
  tft.fillCircle(cx, cy, r + 1,  color);
  tft.fillCircle(cx, cy, r,      color);
}

// 顶部大圆灯专用
//   glowColor : 光晕基色（固定为当前灯色的满亮度，保证光晕始终清晰可见）
//   coreColor : 灯芯颜色（待机时可带呼吸亮度）
//   设计要点：光晕分层向外递减，用插值从背景色过渡到 glowColor；
//             不画高光/深色描边小圆，避免灯芯上出现"黑点"。
static void glowCircleBig(int cx, int cy, int r, uint16_t glowColor, uint16_t coreColor) {
  uint8_t gr = (glowColor >> 11) & 0x1F;
  uint8_t gg = (glowColor >> 5) & 0x3F;
  uint8_t gb = glowColor & 0x1F;
  // 背景色（渐变背景在灯附近近似 0x0002~0x0007，取深蓝 0,2,6）
  const uint8_t br = 0, bg = 2, bb = 6;
  // 12 层光晕，由外向内：外圈几乎融进背景，内圈接近满亮灯色
  const int LAYERS = 12;
  for (int i = LAYERS; i >= 1; --i) {
    int rr = r + i * 5;                       // 最外 r+60
    int k = LAYERS - i + 1;                   // 1..12，内层更亮
    uint8_t f = (uint8_t)(k * 255 / LAYERS);  // 0..255 插值系数
    uint8_t cr = br + (uint8_t)((int)(gr - br) * f / 255);
    uint8_t cg = bg + (uint8_t)((int)(gg - bg) * f / 255);
    uint8_t cb = bb + (uint8_t)((int)(gb - bb) * f / 255);
    tft.fillCircle(cx, cy, rr, tft.color565(cr, cg, cb));
  }
  // 灯芯：呼吸亮度只作用于灯芯，光晕保持满亮绿不跟着变暗
  tft.fillCircle(cx, cy, r + 3, coreColor);
  tft.fillCircle(cx, cy, r,     coreColor);
  // 无高光圆、无深色描边：灯芯就是干净的纯色圆，中心不会再有黑点
}

// ---------------------------------------------------------------------------
// 参考界面风格：矢量绘制车道箭头（不再依赖位图）
//   左/右转忠实原图：实心 L 形转弯（竖杆向上 + 圆弧拐向左/右 + 饱满三角头）
//   dir: 0=左转 1=直行 2=右转；hi=推荐(黄色高亮) / 非推荐(暗灰蓝)
// ---------------------------------------------------------------------------
static void drawTurnArrow(int ax, int ay, bool left, uint16_t col) {
  const float sz = 44;
  float sgn = left ? 1.0f : -1.0f;
  int   r  = (int)(sz * 0.095f); if (r < 2) r = 2;  // 杆半径（粗杆，对齐原图）
  float R  = sz * 0.26f;              // 圆弧中心半径
  float vx = ax + sgn * sz * 0.20f;   // 竖杆中心 x
  float cyArc = ay - sz * 0.08f;      // 圆弧圆心 y
  float cxArc = vx - sgn * R;         // 圆弧圆心 x
  float yBot = ay + sz * 0.44f;       // 竖杆底

  // 竖直杆 + 底部圆角
  tft.fillRect((int)(vx - r), (int)cyArc, 2 * r + 1, (int)(yBot - cyArc), col);
  tft.fillCircle((int)vx, (int)yBot, r, col);
  // 90° 圆弧：a 0->90，圆点串平滑拐弯
  for (float a = 0; a <= 90.0f; a += 3.0f) {
    float rad = a * 0.017453292f;
    int px = (int)(cxArc + sgn * R * cosf(rad));
    int py = (int)(cyArc - R * sinf(rad));
    tft.fillCircle(px, py, r, col);
  }
  // 圆弧顶端 (cxArc, cyArc-R) 处接水平杆，指向左右
  float hy = cyArc - R;
  float neckX = ax - sgn * sz * 0.14f;
  int hx1 = (int)(neckX < cxArc ? neckX : cxArc);
  int hx2 = (int)(neckX < cxArc ? cxArc : neckX);
  tft.fillRect(hx1, (int)(hy - r), hx2 - hx1, 2 * r + 1, col);
  // 饱满三角头
  float tipX = ax - sgn * sz * 0.46f;
  float hh = sz * 0.16f;
  tft.fillTriangle((int)tipX, (int)hy,
                   (int)neckX, (int)(hy - hh),
                   (int)neckX, (int)(hy + hh), col);
}

static void drawArrowVec(int cx, int cy, int dir, bool hi) {
  uint16_t col = hi ? C_ARROW_HI : C_ARROW_LO;
  if (dir == 1) {                    // 直行：细长杆 + 修长三角头
    const int sz = 40;
    int sw = sz / 8;                 // 半杆宽
    int hw = sz * 3 / 8;             // 半头宽
    int hh = sz * 3 / 10;            // 头高
    int top = cy - sz / 2;
    int hb = top + hh;               // 头底 = 杆顶
    tft.fillTriangle(cx, top, cx - hw, hb, cx + hw, hb, col);   // 三角头
    tft.fillRect(cx - sw, hb, 2 * sw, cy + sz / 2 - hb, col);   // 细杆
  } else {                           // 左转 / 右转：圆弧平滑转弯
    drawTurnArrow(cx, cy, dir == 0, col);
  }
}

// 深蓝渐变背景：纵向逐行填充（上浅下深）
static inline uint16_t bgRowColor(int y) {
  uint8_t t = 6 - (uint8_t)((uint32_t)y * 6 / 240);  // 6..1 蓝色分量
  return tft.color565(0, 2, t + 1);
}
static void drawGradientBg() {
  for (int y = 0; y < 240; ++y) {
    tft.drawFastHLine(0, y, 240, bgRowColor(y));
  }
}
// 局部刷新用：只用渐变背景擦除一小块矩形，不整屏清屏
static void clearBgRect(int x, int y, int w, int h) {
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > LCD_W) w = LCD_W - x;
  if (y + h > LCD_H) h = LCD_H - y;
  if (w <= 0 || h <= 0) return;
  for (int yy = y; yy < y + h; ++yy) tft.drawFastHLine(x, yy, w, bgRowColor(yy));
}
// 局部刷新用：清空圆形内部（保留外围刻度），全部用背景渐变色擦除
static void clearBgCircle(int cx, int cy, int r) {
  for (int yy = cy - r; yy <= cy + r; ++yy) {
    if (yy < 0 || yy >= LCD_H) continue;
    int dy = yy - cy;
    int half = (int)sqrtf((float)(r * r - dy * dy));
    int x0 = cx - half, x1 = cx + half;
    if (x0 < 0) x0 = 0;
    if (x1 >= LCD_W) x1 = LCD_W - 1;
    if (x1 >= x0) tft.drawFastHLine(x0, yy, x1 - x0 + 1, bgRowColor(yy));
  }
}

// 相册占位画面（进入相册但还没收到图片时）
static void renderAlbumPlaceholder() {
  tft.fillScreen(0x0000);  // 纯黑等待，不显示任何文字
}

// 小工具：小端 RGB565 字节 -> uint16
static inline uint16_t photoRd16(const uint8_t* p) {
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

// 把一段连续 RGB565 小端字节推到 (x,y) 开始的一行
static void photoPushRun(int x, int y, int n, const uint8_t* src) {
  if (n <= 0 || y < 0 || y >= LCD_H) return;
  if (x < 0 || x >= LCD_W) return;
  if (x + n > LCD_W) n = LCD_W - x;
  if (n > kPhotoChunkPixels) n = kPhotoChunkPixels;
  for (int i = 0; i < n; ++i) {
    g_photoLine[i] = (uint16_t)((uint16_t)src[2 * i] | ((uint16_t)src[2 * i + 1] << 8));
  }
  tft.pushImage(x, y, n, 1, g_photoLine, true);
}

// 流式接收一个相册分包：按 seq 推算像素位置，直接写屏（不缓存整图）
static void photoFeed(const uint8_t* pkt, uint16_t len) {
  if (pkt == nullptr || len < 14) return;
  if (pkt[0] != 'N' || pkt[1] != 'P') return;
  if (pkt[2] != 1 || pkt[3] != 0x20) return;  // 只认 ver=1,type=0x20 相册包

  uint16_t w     = photoRd16(pkt + 4);
  uint16_t h     = photoRd16(pkt + 6);
  uint16_t seq   = photoRd16(pkt + 8);
  uint16_t total = photoRd16(pkt + 10);
  uint16_t plen  = photoRd16(pkt + 12);

  if ((uint32_t)len < 14u + plen) return;
  if (w == 0 || h == 0 || w > LCD_W || h > LCD_H) return;
  if (total == 0 || plen == 0) return;

  if (seq == 0) {
    // 首包：开启新一轮接收，纯黑清屏并打开字节交换
    g_photoW = w; g_photoH = h; g_photoTotal = total; g_photoGot = 0;
    g_photoBusy = true;
    g_photoLastMs = millis();
    tft.setSwapBytes(true);
    tft.fillScreen(0x0000);
    Serial.printf("[PHOTO] start %ux%u %u chunk(s)\n", w, h, total);
  }
  if (!g_photoBusy) return;                 // 无首包就来中间包，丢弃
  if (w != g_photoW || h != g_photoH) return;

  const uint32_t totalPx = (uint32_t)g_photoW * g_photoH;
  uint32_t pixOff = (uint32_t)seq * kPhotoChunkPixels;
  if (pixOff >= totalPx) return;

  int npx = plen / 2;
  if (pixOff + (uint32_t)npx > totalPx) npx = (int)(totalPx - pixOff);

  // 一块可能跨行，按行拆成多次 pushImage
  int done = 0;
  while (done < npx) {
    const uint32_t pos = pixOff + (uint32_t)done;
    const int y = (int)(pos / g_photoW);
    const int x = (int)(pos % g_photoW);
    int run = (int)g_photoW - x;
    if (run > npx - done) run = npx - done;
    photoPushRun(x, y, run, pkt + 14 + done * 2);
    done += run;
  }
  g_photoGot++;
  g_photoLastMs = millis();
  if (seq == (uint16_t)(total - 1)) {
    g_photoBusy = false;
    g_albumPhotoShown = true;
    Serial.printf("[PHOTO] done %ux%u %u/%u chunks\n", w, h, g_photoGot, total);
  }
}

// 从环形队列取出所有包，逐个交给 photoFeed
static void photoPump() {
  while (true) {
    portENTER_CRITICAL(&g_binMux);
    if (g_binTail == g_binHead) { portEXIT_CRITICAL(&g_binMux); break; }
    uint16_t len = g_binQ[g_binTail].len;
    uint8_t buf[kBinMax];
    memcpy(buf, g_binQ[g_binTail].data, len);
    g_binTail = (uint8_t)((g_binTail + 1) % kBinSlots);
    portEXIT_CRITICAL(&g_binMux);
    // 用魔数区分：'NP'=相册图片；其它忽略（本固件 FFE2 只跑相册）
    if (len >= 2 && buf[0] == 'N' && buf[1] == 'P') photoFeed(buf, len);
  }
}

// ---------------------------------------------------------------------------
// 时钟码表：矢量仪表盘 + 大号车速 + 数字时间
// ---------------------------------------------------------------------------
static int clampClockSpeed(int spd) {
  if (spd < 0) spd = 0;
  if (spd > 200) spd = 200;
  return spd;
}

static void drawClockTicks(int spd) {
  const int cx = 120, cy = 118;
  const int R  = 88;
  spd = clampClockSpeed(spd);
  float ratio = spd / 200.0f;
  // 外圈刻度：从左下(-135°)顺时针扫 270° 到右下(135°)
  for (int i = 0; i <= 40; ++i) {
    float t = i / 40.0f;
    float ang = (-135.0f + t * 270.0f) * 3.14159265f / 180.0f;
    bool active = t <= ratio;
    uint16_t col = active
        ? (i > 34 ? C_RED : (i > 26 ? C_YELLOW : C_CYAN))
        : C_GRAY_D;
    int r1 = (i % 5 == 0) ? (R - 14) : (R - 8);
    int r2 = R + 2;
    int x1 = cx + (int)((float)r1 * sinf(ang));
    int y1 = cy - (int)((float)r1 * cosf(ang));
    int x2 = cx + (int)((float)r2 * sinf(ang));
    int y2 = cy - (int)((float)r2 * cosf(ang));
    tft.drawLine(x1, y1, x2, y2, col);
  }
}

static void drawClockInnerRings() {
  const int cx = 120, cy = 118, R = 88;
  tft.drawCircle(cx, cy, R - 18, C_NAVY);
  tft.drawCircle(cx, cy, R - 19, C_NAVY);
}

static void drawClockPointerSpeed(int spd) {
  const int cx = 120, cy = 118;
  const int R  = 88;
  spd = clampClockSpeed(spd);
  float ratio = spd / 200.0f;
  // 指针
  float ang = (-135.0f + ratio * 270.0f) * 3.14159265f / 180.0f;
  int px = cx + (int)((float)(R - 24) * sinf(ang));
  int py = cy - (int)((float)(R - 24) * cosf(ang));
  tft.drawLine(cx, cy, px, py, C_WHITE);
  tft.fillCircle(cx, cy, 5, C_WHITE);

  // 中心车速
  tft.setTextDatum(lgfx::textdatum_t::middle_center);
  tft.setFont(&lgfx::fonts::FreeSansBold24pt7b);
  tft.setTextColor(C_YELLOW);
  char spdBuf[8];
  snprintf(spdBuf, sizeof(spdBuf), "%d", spd);
  tft.drawString(spdBuf, cx, cy + 6);
  tft.setFont(&lgfx::fonts::FreeSansBold12pt7b);
  tft.setTextColor(C_DIM);
  tft.drawString("km/h", cx, cy + 34);
}

static void drawClockSource(uint8_t src) {
  tft.setTextDatum(lgfx::textdatum_t::middle_center);
  tft.setFont(&lgfx::fonts::FreeSansBold12pt7b);
  if (src == 1)      tft.setTextColor(C_CYAN);
  else if (src == 2) tft.setTextColor(C_GREEN);
  else               tft.setTextColor(C_GRAY);
  if (src == 1)      tft.drawString("AMAP", 120, 32);
  else if (src == 2) tft.drawString("GPS", 120, 32);
  else               tft.drawString("--", 120, 32);
}

static void drawClockTime(const char* txt) {
  tft.setTextDatum(lgfx::textdatum_t::middle_center);
  tft.setFont(&lgfx::fonts::FreeSansBold18pt7b);
  tft.setTextColor(C_WHITE);
  tft.drawString(txt, 120, 208);
}

static void renderClockScreen() {
  drawGradientBg();
  drawClockTicks(g_speedKmh);
  drawClockInnerRings();
  drawClockPointerSpeed(g_speedKmh);
  drawClockSource(g_speedSrc);

  // 底部：数字时间
  char clk[16];
  strncpy(clk, (const char*)g_clockText, sizeof(clk) - 1);
  clk[sizeof(clk) - 1] = '\0';
  drawClockTime(clk);

  g_clockLastSpd = clampClockSpeed(g_speedKmh);
  g_clockLastSrc = g_speedSrc;
  strncpy(g_clockLastText, clk, sizeof(g_clockLastText) - 1);
  g_clockLastText[sizeof(g_clockLastText) - 1] = '\0';
  g_clockFull = false;
  g_clockRedraw = false;
  Serial.printf("[CLOCK] %s %d km/h src=%d (full)\n", clk, g_clockLastSpd, (int)g_speedSrc);
}

// 时钟码表局部刷新：时间/车速/来源分别只刷自己的小区域，避免每秒整屏重绘频闪
static void updateClockScreen() {
  int spd = clampClockSpeed(g_speedKmh);
  char clk[16];
  strncpy(clk, (const char*)g_clockText, sizeof(clk) - 1);
  clk[sizeof(clk) - 1] = '\0';
  bool spdChg = (spd != g_clockLastSpd);
  bool srcChg = (g_speedSrc != g_clockLastSrc);
  bool clkChg = (strcmp(clk, g_clockLastText) != 0);
  if (!spdChg && !srcChg && !clkChg) { g_clockRedraw = false; return; }

  if (spdChg) {
    drawClockTicks(spd);              // 刻度颜色跟随车速：直接覆盖，不擦背景
    clearBgCircle(120, 118, 71);      // 只清表盘内部（不碰外圈刻度）
    drawClockInnerRings();
    drawClockPointerSpeed(spd);
    drawClockSource(g_speedSrc);      // 顶部刻度可能压在来源文字上，重画来源
    g_clockLastSpd = spd;
    g_clockLastSrc = g_speedSrc;
  }
  if (srcChg) {
    clearBgRect(60, 16, 120, 30);     // 顶部来源区域
    drawClockTicks(spd);              // 恢复被清掉的上方刻度
    drawClockInnerRings();
    drawClockSource(g_speedSrc);
    g_clockLastSrc = g_speedSrc;
  }
  if (clkChg) {
    clearBgRect(40, 186, 160, 44);    // 底部时间区域
    drawClockInnerRings();            // 恢复底部内圈弧线
    drawClockTime(clk);
    strncpy(g_clockLastText, clk, sizeof(g_clockLastText) - 1);
    g_clockLastText[sizeof(g_clockLastText) - 1] = '\0';
  }
  g_clockRedraw = false;
  Serial.printf("[CLOCK] %s %d km/h src=%d (partial)\n", clk, spd, (int)g_speedSrc);
}

// 倒计时局部刷新：先用与整屏一致的渐变擦掉旧数字，再画新数字。
// 只动这一小块，避免每秒因 sec 变化触发整屏重绘造成 SPI 频闪。
static void drawCountdown(int32_t sec, int8_t showLamp, bool timedOut) {
  const int x0 = 84, x1 = 156, y0 = 188, y1 = 239;
  clearBgRect(x0, y0, x1 - x0 + 1, y1 - y0 + 1);
  tft.setTextDatum(lgfx::textdatum_t::middle_center);
  tft.setFont(&lgfx::fonts::FreeSansBold24pt7b);
  if (timedOut || sec < 0) {
    tft.setTextColor(C_ARROW_LO);
    tft.drawString("--", 120, 214);
  } else {
    tft.setTextColor(lampColor(showLamp));
    char buf[8];
    snprintf(buf, sizeof(buf), "%ld", (long)sec);
    tft.drawString(buf, 120, 214);
  }
}

// ---------------------------------------------------------------------------
// 来电 / 微信提醒画面（全屏，覆盖红绿灯，结束后由 loop 恢复）
// ---------------------------------------------------------------------------

// 经典电话听筒矢量图（斜置，左下->右上），两端喇叭状听筒头 + 弧形握柄
static void drawPhoneHandset(int cx, int cy, uint16_t col) {
  uint8_t cr = (col >> 11) & 0x1F, cg = (col >> 5) & 0x3F, cb = col & 0x1F;
  // 高光色（比基色略亮），让听筒头有立体感
  uint16_t hi = tft.color565(
      cr + 8 > 31 ? 31 : cr + 8,
      cg + 8 > 63 ? 63 : cg + 8,
      cb + 8 > 31 ? 31 : cb + 8);
  // 弧形握柄：一串圆点从听筒左下连到右上，中段略下凹形成握持弧度
  for (int i = 0; i <= 26; ++i) {
    float t = (float)i / 26.0f;
    int px = (int)(cx - 32 + 64 * t);
    int py = (int)(cy + 28 - 56 * t + 6.0f * sinf(t * 3.14159f));
    tft.fillCircle(px, py, 9, col);
  }
  // 两端听筒头：大圆（喇叭外缘）+ 略小的亮色内圈（凹陷高光）
  tft.fillCircle(cx - 34, cy + 30, 19, col);
  tft.fillCircle(cx - 34, cy + 30, 12, hi);
  tft.fillCircle(cx + 34, cy - 30, 19, col);
  tft.fillCircle(cx + 34, cy - 30, 12, hi);
}

// 用与整屏一致的渐变色擦掉角标区域（无黑块残留）
static void clearWxBadgeArea() {
  const int x0 = 166, y0 = 44, w = 58, h = 50;
  for (int y = y0; y < y0 + h; ++y) {
    if (y < 0 || y >= 240) continue;
    uint8_t t = 6 - (uint8_t)((uint32_t)y * 6 / 240);
    tft.drawFastHLine(x0, y, w, tft.color565(0, 2, t + 1));
  }
}

// 微信普通消息角标：右侧小微信气泡 + 红色角标"1"，无底板（透明背景）
//   on=false 时用渐变背景擦除该区域（闪烁的"灭"状态），不闪整屏
static void drawWxBadge(bool on) {
  const int x0 = 166, y0 = 44;   // 位于大圆灯右侧
  if (!on) { clearWxBadgeArea(); return; }         // 灭：擦成背景色，无黑块
  const int bx = x0 + 28, by = y0 + 25;
  const uint16_t WXG = tft.color565(0x2E, 0xA4, 0x4F);  // 微信绿
  tft.fillCircle(bx - 2, by + 2, 13, WXG);                     // 绿色气泡
  tft.fillCircle(bx - 7, by + 3, 2, C_WHITE);                  // 两个"眼睛"
  tft.fillCircle(bx + 3, by + 3, 2, C_WHITE);
  tft.fillCircle(bx + 9, by - 9, 8, C_RED);                    // 红色角标
  tft.setTextDatum(lgfx::textdatum_t::middle_center);
  tft.setFont(&lgfx::fonts::FreeSansBold12pt7b);
  tft.setTextColor(C_WHITE);
  tft.drawString("1", bx + 9, by - 9);
}

// 微信图标：绿色圆底 + 两个白色对话气泡（省略细节，只保留识别度高的轮廓）
static void drawWechatIcon(int cx, int cy, uint16_t green) {
  tft.fillCircle(cx - 14, cy + 6, 40, green);            // 大泡
  tft.fillCircle(cx + 24, cy - 16, 30, green);           // 小泡
  // 气泡内的小眼睛（对话点）
  tft.fillCircle(cx - 26, cy - 2, 4, C_WHITE);
  tft.fillCircle(cx - 4,  cy - 2, 4, C_WHITE);
  tft.fillCircle(cx + 16, cy - 22, 3, C_WHITE);
  tft.fillCircle(cx + 32, cy - 22, 3, C_WHITE);
}

// 来电全屏：深蓝底 + 电话听筒 + 号码
static void renderCallScreen(const char* num) {
  drawGradientBg();
  // 听筒光晕
  uint8_t r=0x0A, g=0x30, b=0x0A;
  for (int i = 6; i >= 1; --i) {
    tft.fillCircle(120, 108, 30 + i * 7,
                   tft.color565(r / (i + 1) * 3, g / (i + 1) * 3, b / (i + 1) * 3));
  }
  drawPhoneHandset(120, 108, C_GREEN);

  // 号码（居中显示在听筒下方；去掉所有英文标题，避免顶部显示不全）
  if (num != nullptr && num[0] != '\0') {
    tft.setTextDatum(lgfx::textdatum_t::middle_center);
    tft.setFont(&lgfx::fonts::FreeSansBold18pt7b);
    tft.setTextColor(C_CYAN);
    char shown[16];
    strncpy(shown, num, sizeof(shown) - 1);
    shown[sizeof(shown) - 1] = '\0';
    tft.drawString(shown, 120, 188);
  }
}

// 微信通话全屏：深蓝底 + 微信图标 + 呼吸光晕（不显示任何消息内容）
static void renderWechatCallScreen(unsigned long nowMs) {
  drawGradientBg();
  const uint16_t WECHAT_GREEN = tft.color565(0x2E, 0xA4, 0x4F);  // 微信绿 RGB888->RGB565
  // 轻微呼吸光晕，让通话提醒更醒目（纯色呼吸，不动图标，避免频闪）
  uint8_t k = (uint8_t)(6 + 5 * (1 + sinf(nowMs / 320.0f)) / 2);
  for (int i = 8; i >= 1; --i) {
    tft.fillCircle(120, 120, 46 + i * 6,
                   tft.color565(0x2E / (i + 1) * k / 3,
                                0xA4 / (i + 1) * k / 12,
                                0x4F / (i + 1) * k / 6));
  }
  drawWechatIcon(120, 120, WECHAT_GREEN);
  // 去掉顶部英文标题，避免显示不全
}

// ---------------------------------------------------------------------------
// 整屏重绘：单个大圆灯 + 青色三车道 + 实心箭头 + 跟随灯色的倒计时
// ---------------------------------------------------------------------------
static void drawBigLamp(int8_t showLamp, bool timedOut) {
  // 顶部：单个大圆灯（只显示当前灯色，更大更醒目）
  // 待机：绿灯常亮（满亮绿 + 绿光晕），不闪不呼吸；在线时按当前灯色。
  uint16_t lampCol = timedOut ? C_GREEN : lampColor(showLamp);
  glowCircleBig(120, 56, 32, lampCol, lampCol);  // 光晕+灯芯同色，无高光无描边
}

static void drawLaneLines() {
  // 车道分隔区：上青线 + 下白线 + 两条青色斜线
  const int yTop = 104, yBot = 172;
  tft.drawFastHLine(26, yTop, 188, C_CYAN);
  tft.drawFastHLine(26, yBot, 188, C_WHITE);
  tft.drawLine(94, yTop, 66, yBot, C_CYAN);
  tft.drawLine(146, yTop, 174, yBot, C_CYAN);
}

static void drawLaneArrows(int8_t rec) {
  // 三个矢量箭头（推荐=黄色高亮，其余=暗灰蓝）
  const int cxs[3] = { 52, 120, 188 };  // 左/右箭头外移，三车道分布更均匀
  const int bits[3] = { 0x01, 0x02, 0x04 };  // 左,直,右
  for (int i = 0; i < 3; ++i) {
    drawArrowVec(cxs[i], 140, i, (rec & bits[i]) != 0);
  }
}

// 整屏重绘：只在进入红绿灯页 / 全屏提醒结束等必要时调用
static void renderScreen(int8_t showLamp, int32_t sec, int8_t rec, bool timedOut, bool showWxBadge = false) {
  drawGradientBg();
  drawBigLamp(showLamp, timedOut);
  drawLaneLines();
  drawLaneArrows(rec);
  // 底部倒计时（颜色跟随灯色；无信号 sec=-1 显示 --）
  drawCountdown(sec, showLamp, timedOut);
  // 微信普通消息角标（右侧小图标+红色1）
  if (showWxBadge) drawWxBadge(true);
  Serial.printf("[DRAW] lamp=%d sec=%ld rec=%d timeout=%d\n",
                (int)showLamp, (long)sec, (int)rec, timedOut ? 1 : 0);
}

// 红绿灯页面局部刷新：灯色/车道/倒计时/角标分别只刷新变化的那块，不再整屏重画
static void updateTrafficScreenPartial(int8_t oldLamp, int32_t oldSec, int8_t oldRec,
                                       int8_t newLamp, int32_t newSec, int8_t newRec,
                                       bool timedOut, bool badgeOn, bool badgeWasShown) {
  bool lampChg = (newLamp != oldLamp);
  bool recChg  = (newRec != oldRec);
  bool badgeChg = (badgeOn != badgeWasShown);
  if (lampChg) {
    // 灯芯/光晕最大范围：x 28..212, y 0..148；清掉这片后按原层次补画车道线和箭头
    clearBgRect(27, 0, 186, 149);
    if (badgeOn || badgeWasShown) {
      // 旧角标可能被灯色清屏切掉一半，先整块清干净，灯和角标随后按层次重画
      clearBgRect(166, 44, 58, 50);
    }
    drawBigLamp(newLamp, timedOut);
    drawLaneLines();
    drawLaneArrows(newRec);
  } else if (recChg) {
    // 箭头高亮/暗色只改颜色、形状和位置完全不变，直接覆盖重画即可；
    // 不擦背景，避免把箭头后方灯晕擦掉。
    drawLaneArrows(newRec);
  }
  if (newSec != oldSec || lampChg) {
    drawCountdown(newSec, newLamp, timedOut);
  }
  if (lampChg) {
    if (badgeOn) drawWxBadge(true);
  } else if (badgeChg) {
    drawWxBadge(badgeOn);
  }
  Serial.printf("[DRAW] partial lamp=%d sec=%ld rec=%d timeout=%d\n",
                (int)newLamp, (long)newSec, (int)newRec, timedOut ? 1 : 0);
}

// ---------------------------------------------------------------------------
// 蜂鸣器：拆掉模块后直接驱动两脚无源蜂鸣器（GPIO20，PWM 方波）
//   LEDC 输出 2.4kHz 方波驱动无源蜂鸣器；占空比 0 = 静音，50% = 发声。
//   蜂鸣规则（不再长鸣）：
//     绿灯最后 3 秒：滴滴，越接近 0 越快；
//     黄灯 3 秒：更快的滴滴；
//     红灯全程静音（红灯最后 3 秒也不响）；无信号/其它模式 -> 静音
//   注意：裸蜂鸣器电流较大时建议用 S8050/2N2222 三极管 + 1k 基极电阻驱动，不要长时间直灌 GPIO。
// ---------------------------------------------------------------------------
static constexpr int BUZZ_LEDC_CH = 0;
static constexpr uint32_t BUZZ_FREQ = 2400;   // 无源电磁蜂鸣器常用谐振频率 2~3kHz

static void buzzInit() {
  ledcSetup(BUZZ_LEDC_CH, BUZZ_FREQ, 10);     // 10 位分辨率
  ledcAttachPin(PIN_BUZZER, BUZZ_LEDC_CH);
  ledcWrite(BUZZ_LEDC_CH, 0);                 // 占空比 0 -> 静音
}
static void buzzTone(uint32_t freq) {
  if (freq == 0) {
    ledcWrite(BUZZ_LEDC_CH, 0);               // 停止：输出恒低
    return;
  }
  ledcSetup(BUZZ_LEDC_CH, freq, 10);
  ledcWrite(BUZZ_LEDC_CH, 512);               // 50% 占空比方波 -> 发声
}
static void buzzStop() { buzzTone(0); }

static void handleBuzzer(bool active) {
  if (!active) { buzzStop(); return; }

  // 只看协议原始灯色 g_lamp：绿末3秒按绿灯节奏，黄灯按黄灯节奏，红灯静音
  int sec = (int)g_seconds;
  if (sec < 1 || sec > 3) { buzzStop(); return; }

  unsigned long interval;
  if (g_lamp == LAMP_YELLOW) {
    interval = 100UL + (unsigned long)sec * 30UL;   // 黄灯3秒：3s≈190ms -> 1s≈130ms
  } else if (g_lamp == LAMP_GREEN) {
    interval = 200UL + (unsigned long)sec * 80UL;   // 绿灯最后3秒：3s≈440ms -> 1s≈280ms
  } else {
    buzzStop();   // 红灯（含最后3秒）静音；无灯数据也静音
    return;
  }

  if (millis() - g_lastBeep >= interval) {
    buzzTone(BUZZ_FREQ);
    delay(50);
    buzzStop();
    g_lastBeep = millis();
  }
}

// ---------------------------------------------------------------------------
// 离线语音模块 DY-SV17F（IO独立模式0，低电平脉冲触发一次）
//   GPIO5 -> IO0 播放 00001.wav（绿灯最后3秒）
//   GPIO10 -> IO1 播放 00002.wav（红灯最后3秒）
//   空闲高电平，触发时拉低 150ms 再恢复高电平；模块5V供电，与C3共地。
// ---------------------------------------------------------------------------
static constexpr unsigned long VOICE_PULSE_MS = 150;
static constexpr unsigned long VOICE_GAP_MS   = 3000;  // 留足一段语音播放时间，避免两段互相打断
static unsigned long g_voiceBusyUntil = 0;
static bool g_voiceGreenDone = false;
static bool g_voiceRedDone = false;
static bool g_voiceGreenPending = false;
static bool g_voiceRedPending = false;

static void voiceInit() {
  // 先写高电平再设为输出，避免上电瞬间产生误触发低脉冲
  digitalWrite(PIN_VOICE_GREEN, HIGH);
  pinMode(PIN_VOICE_GREEN, OUTPUT);
  digitalWrite(PIN_VOICE_RED, HIGH);
  pinMode(PIN_VOICE_RED, OUTPUT);
}

static void voicePulse(uint8_t pin) {
  digitalWrite(pin, LOW);
  delay(VOICE_PULSE_MS);
  digitalWrite(pin, HIGH);
}

static void handleVoice(bool active) {
  if (!active) {
    g_voiceGreenDone = false;
    g_voiceRedDone = false;
    g_voiceGreenPending = false;
    g_voiceRedPending = false;
    return;
  }

  int sec = (int)g_seconds;
  bool greenFinal = (g_lamp == LAMP_GREEN) && sec >= 1 && sec <= 3;
  bool redFinal   = (g_lamp == LAMP_RED)   && sec >= 1 && sec <= 3;

  if (!greenFinal) {
    g_voiceGreenDone = false;
    g_voiceGreenPending = false;
  } else if (!g_voiceGreenDone) {
    g_voiceGreenPending = true;
  }

  if (!redFinal) {
    g_voiceRedDone = false;
    g_voiceRedPending = false;
  } else if (!g_voiceRedDone) {
    g_voiceRedPending = true;
  }

  if (millis() < g_voiceBusyUntil) return;

  if (g_voiceGreenPending) {
    g_voiceGreenPending = false;
    g_voiceGreenDone = true;
    Serial.println("VOICE GREEN");
    voicePulse(PIN_VOICE_GREEN);
    g_voiceBusyUntil = millis() + VOICE_GAP_MS;
  } else if (g_voiceRedPending) {
    g_voiceRedPending = false;
    g_voiceRedDone = true;
    Serial.println("VOICE RED");
    voicePulse(PIN_VOICE_RED);
    g_voiceBusyUntil = millis() + VOICE_GAP_MS;
  }
}

// 蜂鸣器 + 语音一起处理（蜂鸣器保留，不接硬件即可）
static void handleAudioFeedback(bool active) {
  handleBuzzer(active);
  handleVoice(active);
}

// ---------------------------------------------------------------------------
// DHT20 温湿度页面（无信号/断开时显示；红绿灯界面期间不读取）
// ---------------------------------------------------------------------------
static uint16_t tempColor(float t) {
  if (isnan(t))        return C_CYAN;
  if (t < 10.0f)       return tft.color565(0, 128, 255);   // 冷 蓝
  if (t < 20.0f)       return tft.color565(0, 255, 255);   // 凉 青
  if (t < 27.0f)       return tft.color565(0, 255, 0);     // 舒适 绿
  if (t < 33.0f)       return tft.color565(255, 160, 0);   // 热 橙
  return tft.color565(255, 0, 0);                            // 高温 红
}

static uint16_t humiColor(float h) {
  if (isnan(h))        return C_CYAN;
  if (h < 30.0f)       return tft.color565(255, 140, 0);   // <30% 干燥 橙
  if (h < 40.0f)       return tft.color565(255, 220, 0);   // 30~39% 偏干 黄
  if (h <= 65.0f)      return tft.color565(0, 255, 0);     // 40~65% 舒适 绿
  if (h <= 79.0f)      return tft.color565(0, 220, 255);   // 66~79% 偏湿 青
  return tft.color565(80, 120, 255);                        // >=80% 潮湿 蓝
}

// 返回 true 表示本次循环实际尝试了一次读取
static bool updateDhtReading() {
  unsigned long now = millis();
  if (!g_dhtInited) {
    Wire.begin(PIN_DHT_SDA, PIN_DHT_SCL);
    Wire.setTimeOut(50);
    dht20.begin();
    g_dhtInited = true;
    g_lastDhtRead = 0;
  }
  if (g_lastDhtRead != 0 && now - g_lastDhtRead < DHT_READ_INTERVAL_MS) return false;
  g_lastDhtRead = now;

  bool ok = false;
  float t = NAN, h = NAN;
  if (dht20.read() == DHT20_OK) {
    t = dht20.getTemperature();
    h = dht20.getHumidity();
    ok = !isnan(t) && !isnan(h) && t > -40.0f && t < 85.0f && h >= 0.0f && h <= 100.0f;
  }
  if (ok) { g_temp = t; g_humi = h; g_dhtOk = true; }
  else    { g_temp = NAN; g_humi = NAN; g_dhtOk = false; }
  return true;
}

// 画一个水滴图标（纯图形扫描线绘制，不依赖 emoji 字体）
// 轮廓：上方两条切线收尖 + 下方圆弧饱满的水滴，固定水蓝色，不跟随湿度变色。
static void drawWaterDrop(int x, int y, int w, int h, uint16_t color) {
  const float R  = w * 0.5f;                 // 底部圆半径
  const float cx = x + R;
  const float cy = y + (h - R);              // 底部圆心（相对屏幕坐标）
  const float d  = h - R;                    // 顶点到底部圆心的距离
  const float tangentY = cy - (R * R) / d;   // 切点所在高度
  const float coneK = R / sqrtf(d * d - R * R);

  for (int py = y; py < y + h; ++py) {
    float hw = 0.0f;
    if (py <= tangentY) {
      hw = (py - y) * coneK;                 // 上半部：从尖端线性张开
    } else {
      float dy = py - cy;
      if (fabsf(dy) <= R) hw = sqrtf(R * R - dy * dy);  // 下半部：圆弧
    }
    if (hw < 0.35f) continue;
    int x0 = (int)lroundf(cx - hw);
    int x1 = (int)lroundf(cx + hw);
    if (x1 >= x0) tft.fillRect(x0, py, x1 - x0 + 1, 1, color);
  }
  // 水滴高光（小水滴用 1px 高光）
  int hr = (w >= 18) ? 2 : 1;
  tft.fillCircle((int)(cx - R * 0.38f), (int)(cy - R * 0.15f), hr, C_WHITE);
}

// 温湿度数值：局部擦除+重绘（不整屏清屏，避免闪屏）
static void drawTempHumValues(bool force) {
  static int lastTq = -9999, lastHq = -9999;
  static int8_t lastOk = -1;

  int tq = isnan(g_temp) ? -999 : (int)lroundf(g_temp * 10.0f);
  int hq = isnan(g_humi) ? -999 : (int)lroundf(g_humi * 10.0f);
  int8_t okNow = g_dhtOk ? 1 : 0;
  if (!force && okNow == lastOk && tq == lastTq && hq == lastHq) return;
  bool fullRedraw = (force || okNow != lastOk);
  bool tChanged = fullRedraw || (tq != lastTq);
  bool hChanged = fullRedraw || (hq != lastHq);
  lastOk = okNow; lastTq = tq; lastHq = hq;

  tft.setTextDatum(lgfx::textdatum_t::middle_center);

  if (!g_dhtOk) {
    tft.fillRect(12, 76, 216, 130, C_BG);
    tft.setFont(&lgfx::fonts::FreeSansBold18pt7b);
    tft.setTextColor(C_YELLOW, C_BG);
    tft.drawString("Sensor Err", 120, 136);
    return;
  }

  if (fullRedraw) {
    tft.fillRect(12, 76, 216, 130, C_BG);
  } else {
    // 只清本次变化的那一行，避免整块/整屏重绘闪屏，同时不会留下旧数字残影
    if (tChanged) tft.fillRect(18, 84, 204, 56, C_BG);
    if (hChanged) tft.fillRect(0, 142, 240, 56, C_BG);
  }

  tft.setFont(&lgfx::fonts::FreeSansBold24pt7b);
  char tbuf[16], hbuf[16];
  uint16_t tc = tempColor(g_temp);
  uint16_t hc = humiColor(g_humi);

  // 字库里没有 ° 字形（会显示成方框），这里只画数字和 C，度符号用矢量小圆环画在右上角
  if (isnan(g_temp)) snprintf(tbuf, sizeof(tbuf), "--.-");
  else               snprintf(tbuf, sizeof(tbuf), "%04.1f", g_temp);
  if (isnan(g_humi)) snprintf(hbuf, sizeof(hbuf), "--.-%%");
  else               snprintf(hbuf, sizeof(hbuf), "%04.1f%%", g_humi);

  // 两行数字各自以屏幕中心 x=120 居中（温度含 °C 单位，湿度含 %）；
  // 小水滴固定画在湿度数字左侧，不参与居中计算，避免把数字挤偏。
  const int RING_D = 8, GAP1 = 3, GAP2 = 2;   // 度符号圆环直径 8px
  if (tChanged) {
    int nw = (int)tft.textWidth(tbuf);
    int cw = (int)tft.textWidth("C");
    int totalW = nw + GAP1 + RING_D + GAP2 + cw;
    int tLeft = 120 - totalW / 2;
    tft.setTextColor(tc, C_BG);
    tft.drawString(tbuf, tLeft + nw / 2, 112);
    int ringCx = tLeft + nw + GAP1 + RING_D / 2;
    int ringCy = 101;                          // 位于数字右上角
    tft.fillCircle(ringCx, ringCy, 4, tc);     // 外圆
    tft.fillCircle(ringCx, ringCy, 2, C_BG);   // 挖空中心 -> 2px 粗圆环
    tft.drawString("C", tLeft + nw + GAP1 + RING_D + GAP2 + cw / 2, 112);
  }

  // 湿度：数字整体居中；水滴缩小为 14x22，固定水蓝色，放在数字左侧外面
  if (hChanged) {
    const int DROP_W = 14, DROP_H = 22, DROP_GAP = 5;
    const uint16_t C_WATER = tft.color565(0, 170, 255);   // 固定水蓝色，不跟随湿度颜色
    int hw = (int)tft.textWidth(hbuf);
    int hLeft = 120 - hw / 2;
    drawWaterDrop(hLeft - DROP_GAP - DROP_W, 170 - DROP_H / 2, DROP_W, DROP_H, C_WATER);
    tft.setTextColor(hc, C_BG);
    tft.drawString(hbuf, 120, 170);
  }
}
// 画粗线（多条 1px 线叠出厚度）
static void drawThickLine(int x0, int y0, int x1, int y1, int th, uint16_t color) {
  int half = th / 2;
  for (int i = -half; i <= half; ++i) {
    tft.drawLine(x0 + i, y0, x1 + i, y1, color);
    tft.drawLine(x0, y0 + i, x1, y1 + i, color);
  }
}

// 顶部蓝牙状态图标（矢量绘制，不依赖中文字体）：
//   蓝牙已连接   -> 亮蓝色蓝牙符号
//   蓝牙未连接   -> 灰色蓝牙符号 + 红色斜杠
static void drawBleStateIcon(bool connected, int cx = 120, int cy = 50) {
  const uint16_t C_BT_ON  = tft.color565(0, 190, 255);   // 已连接：亮蓝牙蓝
  const uint16_t C_BT_OFF = tft.color565(120, 120, 120); // 未连接：灰色
  const uint16_t C_OFF    = tft.color565(255, 60, 60);   // 断开：红色斜杠
  const uint16_t C_BT = connected ? C_BT_ON : C_BT_OFF;
  const int S = 15, W = 10;                              // 半高 15，半宽 10

  // 蓝牙符文：竖线 + 上/下两个三角折线
  drawThickLine(cx, cy - S, cx, cy + S, 2, C_BT);
  drawThickLine(cx, cy - S, cx + W, cy - S / 3, 2, C_BT);
  drawThickLine(cx + W, cy - S / 3, cx - W, cy + S / 3 + 2, 2, C_BT);
  drawThickLine(cx, cy + S, cx + W, cy + S / 3, 2, C_BT);
  drawThickLine(cx + W, cy + S / 3, cx - W, cy - S / 3 - 2, 2, C_BT);

  if (!connected) {
    // 红色斜杠：表示蓝牙未连接
    drawThickLine(cx - 17, cy - 16, cx + 17, cy + 16, 3, C_OFF);
  }
}

static void renderTempHumPage(bool full) {
  if (full) {
    tft.fillScreen(C_BG);
    // 顶部状态图标：根据蓝牙是否连接显示两种状态（替代原来的 NO SIGNAL 英文）
    drawBleStateIcon(g_connected, 120, 50);
  }
  drawTempHumValues(full);
}

// ---------------------------------------------------------------------------
// setup / loop
// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(100);

  tft.init();
  tft.setRotation(0);
  tft.fillScreen(C_BG);

  // 开机自检：注意 GC9A01 圆屏四角不可见，画一个居中圆点呼吸
  for (int r = 8; r <= 40; r += 8) {
    tft.fillCircle(120, 120, r, tft.color565(0, r * 3, r * 2));
    delay(60);
  }
  tft.fillScreen(C_BG);
  glowCircle(120, 120, 20, C_WHITE);
  delay(300);
  tft.fillScreen(C_BG);
  renderScreen(LAMP_OFF, -1, 0, true);  // 待机：绿灯常亮

  // 蜂鸣器初始化 + 上电自检短滴一声（低电平响）
  buzzInit();
  buzzStop();
  buzzTone(BUZZ_FREQ);
  delay(250);
  buzzStop();

  // 语音模块输出脚初始化（蜂鸣器保留，可不接）
  voiceInit();

  BLEDevice::init(BLE_NAME);
  BLEDevice::setMTU(517);   // FFE2 单包 494 字节，必须设大 MTU（与 App requestMtu 一致）
  BLEServer* pServer = BLEDevice::createServer();
  pServer->setCallbacks(&g_serverCb);

  BLEService* pService = pServer->createService(kServiceUuid);
  BLECharacteristic* pChar = pService->createCharacteristic(
      kCharUuid,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  pChar->setCallbacks(&g_writeCb);
  // FFE2：相册图片分块通道
  BLECharacteristic* pPhotoChar = pService->createCharacteristic(
      kPhotoUuid,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  pPhotoChar->setCallbacks(&g_photoCb);
  pService->start();

  // OTA 专用服务：蓝牙升级 App 通过该服务写入 app-only 固件
  BLEService* otaSvc = pServer->createService(OTA_SERVICE_UUID);
  BLECharacteristic* otaCtrl = otaSvc->createCharacteristic(
      OTA_CTRL_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY);
  otaCtrl->setCallbacks(new OtaCtrlCallbacks());
  otaCtrl->addDescriptor(new BLE2902());
  BLECharacteristic* otaData = otaSvc->createCharacteristic(
      OTA_DATA_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  otaData->setCallbacks(new OtaDataCallbacks());
  otaSvc->start();
  g_otaCtrlChar = otaCtrl;

  BLEAdvertising* pAdv = BLEDevice::getAdvertising();
  pAdv->addServiceUUID(kServiceUuid);
  pAdv->setScanResponse(true);
  pAdv->setMinPreferred(0x06);
  pAdv->setMinPreferred(0x12);
  BLEDevice::startAdvertising();

  Serial.println("[BLE] advertising as \"Traffic Light\"");
  Serial.println("[READY] waiting for navigation data...");
}

void loop() {
  unsigned long now = millis();

  // OTA 收完并校验通过：留时间把成功通知发给手机，然后重启进新固件
  if (g_otaRebootAt != 0 && (long)(now - g_otaRebootAt) >= 0) {
    delay(100);
    ESP.restart();
  }
  // OTA 进行中：让蜂鸣器安静，避免占用 Flash/时间影响写入
  if (g_otaActive || g_otaRebootAt != 0) {
    buzzStop();
    delay(5);
    return;
  }

  // 1) 取 BLE 数据
  if (g_rxReady) {
    portENTER_CRITICAL(&g_rxMux);
    strncpy(g_rxCopy, g_rxBuffer, kJsonMsgMax);
    g_rxCopy[kJsonMsgMax] = '\0';
    g_rxReady = false;
    portEXIT_CRITICAL(&g_rxMux);
    parseLightJson(g_rxCopy);
  }

  // 无红绿灯信号判定：蓝牙未连接/已断开、从未收到数据、超过 2 秒无新帧，
  // 或蓝牙虽已连接但 App 持续发送的是“无红绿灯数据”（lamp=0）——都进入温湿度页。
  // 收到 lamp=1/2/3 的有效红绿灯帧后立即切回红绿灯界面。
  bool timedOut = (!g_connected) || (g_lastUpdateMs == 0) ||
                  ((millis() - g_lastUpdateMs) > DATA_TIMEOUT_MS) ||
                  (g_lamp == LAMP_OFF);
  int8_t showLamp = effectiveLamp(timedOut);
  int32_t sec = timedOut ? -1 : (int32_t)g_seconds;
  // 车道高亮与红绿灯超时解耦：timedOut 只影响灯色/读秒，车道用自己的有效期。
  // 没有抓到红绿灯数据时(lamp=OFF) → 绿灯不读秒，但车道引导照常高亮。
  bool laneFresh = g_connected && (g_laneMs > 0) &&
                   ((millis() - g_laneMs) <= LANE_HOLD_MS);
  int8_t rec = laneFresh ? (int8_t)g_rec : 0;

  // 2) 全屏提醒（来电 call / 微信通话 wxc）：占用屏幕，红绿灯照收但不显示。
  //    g_fullDrawnKind 保证只画一次，避免 SPI 全屏重绘频闪。
  //    到期（5 秒）自动清除；来电/通话可提前结束（需显示满 MIN_SHOW_MS）。
  static int8_t g_fullDrawnKind = ALERT_NONE;
  int8_t alert = g_alertKind;

  // 全屏提醒到期自动恢复（5 秒兜底）
  if ((alert == ALERT_CALL || alert == ALERT_WXC) &&
      (long)(millis() - g_alertUntilMs) >= 0) {
    alert = ALERT_NONE;
    g_alertKind = ALERT_NONE;
    Serial.println("[ALERT] full screen timeout, restore traffic light");
  }

  bool isFull = (alert == ALERT_CALL || alert == ALERT_WXC);
  if (isFull) {
    handleAudioFeedback(false);
    if (g_fullDrawnKind != alert) {
      if (alert == ALERT_CALL) renderCallScreen(g_alertNum);
      else renderWechatCallScreen(millis());
      g_fullDrawnKind = alert;
      // 全屏覆盖期间让红绿灯缓存失效，结束时强制整屏重绘
      g_drawLamp = -1; g_drawSec = -12345; g_drawRec = -1; g_drawTimeout = -1; g_drawBadge = -1;
    }
    delay(20);
    return;  // 提醒期间不刷新红绿灯
  } else if (g_fullDrawnKind != ALERT_NONE) {
    // 全屏提醒刚结束：恢复到当前模式的画面
    g_fullDrawnKind = ALERT_NONE;
    if (g_albumMode) {
      g_tempPageActive = false;
      // 相册模式：流式图无法从屏幕读回，重画占位；若手机仍在推图，下一轮
      // photoPump 会逐包恢复画面
      renderAlbumPlaceholder();
      g_albumPhotoShown = true;
      handleAudioFeedback(false);
    } else if (g_clockMode) {
      g_tempPageActive = false;
      // 时钟码表模式：恢复码表画面
      g_clockFull = true;
      renderClockScreen();
      handleAudioFeedback(false);
    } else if (timedOut) {
      // 无信号：恢复温湿度页
      g_tempPageActive = true;
      g_lastDhtRead = 0;
      updateDhtReading();
      renderTempHumPage(true);
      g_drawLamp = -1; g_drawSec = -12345; g_drawRec = -1; g_drawTimeout = -1; g_drawBadge = -1; g_badgeShown = -1;
      handleAudioFeedback(false);
    } else {
      // 红绿灯领航模式：强制整屏重绘一次
      g_tempPageActive = false;
      renderScreen(showLamp, sec, rec, timedOut, false);
      g_drawLamp = showLamp; g_drawSec = sec; g_drawRec = rec; g_drawTimeout = (int8_t)timedOut; g_drawBadge = 0; g_badgeShown = 0;
      handleAudioFeedback(true);
    }
    delay(20);
    return;
  }

  // 2.5) 时钟码表模式：数据到达(每秒)时重绘，其余时间保持
  if (g_clockMode) {
    g_tempPageActive = false;
    handleAudioFeedback(false);
    if (g_clockRedraw) {
      if (g_clockFull) renderClockScreen();
      else updateClockScreen();
    }
    delay(20);
    return;
  }

  // 2.5) 相册模式：把 FFE2 队列里的分包流式写屏，不刷新红绿灯/角标
  if (g_albumMode) {
    g_tempPageActive = false;
    handleAudioFeedback(false);
    photoPump();  // 边收边推：收到一包就画一包，不等整图

    if (!g_albumPhotoShown && !g_photoBusy) {
      // 刚进入相册且没有图片在传：显示一次占位（避免频闪）
      renderAlbumPlaceholder();
      g_albumPhotoShown = true;
    }
    delay(10);  // 相册页保持高响应，尽快消化队列
    return;
  }

  // 2.8) 无红绿灯信号（蓝牙断开，或停发超过 2 秒）-> 温湿度页面
  //      红绿灯界面期间不读取 DHT20；只有进入本页面后才每 2 秒读一次。
  if (timedOut) {
    static bool lastBleShown = false;
    if (!g_tempPageActive) {
      g_tempPageActive = true;
      g_lastDhtRead = 0;          // 进入页面立即读第一次
      updateDhtReading();
      renderTempHumPage(true);
      lastBleShown = g_connected;
    } else {
      bool dhtUpdated = updateDhtReading();
      // 温湿度页期间蓝牙连接状态变化：只清顶部图标区域并重画，不清整屏
      if (g_connected != lastBleShown) {
        tft.fillRect(40, 26, 160, 46, C_BG);
        drawBleStateIcon(g_connected, 120, 50);
        lastBleShown = g_connected;
      }
      if (dhtUpdated) drawTempHumValues(false);   // 只局部刷新温湿度，不清整屏
    }
    handleAudioFeedback(false);
    // 让红绿灯缓存失效，收到新帧后强制整屏重绘回红绿灯界面
    g_drawLamp = -1; g_drawSec = -12345; g_drawRec = -1; g_drawTimeout = -1; g_drawBadge = -1; g_badgeShown = -1;
    delay(20);
    return;
  }

  // 从温湿度页恢复到红绿灯页：缓存全部失效，强制重绘一次
  if (g_tempPageActive) {
    g_tempPageActive = false;
    g_drawLamp = -1; g_drawSec = -12345; g_drawRec = -1; g_drawTimeout = -1; g_drawBadge = -1; g_badgeShown = -1;
  }

  handleAudioFeedback(true);

  // 3) 微信普通消息角标（wxmsg）：不占用屏幕，叠加在红绿灯右侧，闪烁 2 秒。
  //    角标到期自动清除，并用整屏重绘擦掉残留底板。
  bool badgeOn = (alert == ALERT_WXMSG) &&
                 (((millis() - g_alertStartMs) / WXMSG_BLINK_MS) % 2 == 0);

  bool badgeExpired = (g_alertKind == ALERT_WXMSG) &&
                      (long)(millis() - (g_alertStartMs + WXMSG_SHOW_MS)) >= 0;
  if (badgeExpired) {
    g_alertKind = ALERT_NONE;
    if (g_badgeShown >= 0) {            // 只局部擦角标并补回其下方的灯/车道/箭头，不整屏重绘
      g_badgeShown = -1;
      drawWxBadge(false);
      drawBigLamp(showLamp, timedOut);
      drawLaneLines();
      drawLaneArrows(rec);
      g_drawLamp = showLamp; g_drawSec = sec; g_drawRec = rec; g_drawTimeout = (int8_t)timedOut; g_drawBadge = 0;
      g_badgeShown = 0;
      Serial.println("[ALERT] wechat badge expired");
    }
    delay(20);
    return;
  }

  // 4) 红绿灯分级刷新：只有秒数变化 -> 只局部刷新倒计时（避免整屏重绘频闪）；
  //    灯色/车道/超时变化 -> 才整屏重绘。角标闪烁只刷角标小区域，绝不整屏重绘。
  bool layoutChanged = (showLamp != g_drawLamp || rec != g_drawRec ||
                        (int8_t)timedOut != g_drawTimeout);
  bool badgeChanged = (badgeOn != (g_badgeShown > 0));
  bool secChanged = (sec != g_drawSec);
  if (layoutChanged) {
    // 首次进入/恢复红绿灯页才整屏重绘；其余灯色/车道变化只刷新变化区域
    if (g_drawLamp < 0 || g_drawTimeout != (int8_t)timedOut) {
      renderScreen(showLamp, sec, rec, timedOut, badgeOn);
    } else {
      updateTrafficScreenPartial(g_drawLamp, g_drawSec, g_drawRec,
                                 showLamp, sec, rec, timedOut,
                                 badgeOn, g_badgeShown > 0);
    }
    g_drawLamp = showLamp;
    g_drawSec  = sec;
    g_drawRec  = rec;
    g_drawTimeout = (int8_t)timedOut;
    g_drawBadge = badgeOn ? 1 : 0;
    g_badgeShown = badgeOn ? 1 : 0;
  } else if (badgeChanged) {
    // 角标闪烁切换：亮=底板+图标，灭=只画底板，纯局部刷新不闪整屏
    drawWxBadge(badgeOn);
    g_badgeShown = badgeOn ? 1 : 0;
    g_drawBadge = badgeOn ? 1 : 0;
  } else if (secChanged) {
    drawCountdown(sec, showLamp, timedOut);  // 每秒只画数字小块，不闪
    g_drawSec = sec;
  }

  delay(20);
}
