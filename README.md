# trafficlight-bridge-c3

ESP32-C3 + GC9A01 圆屏高德桥接协议红绿灯固件，带语音唤醒、蜂鸣器、温湿度、电子相册和 BLE OTA。

## 编译

推送到 `main` 后 GitHub Actions 自动编译，产物：

- `TrafficLight_APP.bin`：蓝牙 OTA / 仅应用，地址 `0x10000`
- `TrafficLight_USB.bin`：USB 完整烧录，地址 `0x0`

## 协议

- BLE OTA 升级协议：[docs/BLE_OTA_PROTOCOL.md](docs/BLE_OTA_PROTOCOL.md)
- 数据通道：`0000FFE0-0000-1000-8000-00805F9B34FB` / `0000FFE1-…`，广播名 `Traffic Light`
