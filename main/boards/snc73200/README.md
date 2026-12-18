# snc73200 无屏板卡（ESP32-WROVER-E + SNC73200 / TOMX v3.1）

- 目标：ESP32 经典款（N8R8，8 MB Flash + 8 MB PSRAM），无 LCD/OLED，仅小智语音 + 73200 交互 + smarttoy 云端。
- 双芯链路：ESP32 作 SPI3 从机，引脚与 TomOne-V27 相同（MOSI 23 / MISO 19 / SCLK 18 / CS 5 / REQ 4）；BOOT 键 GPIO0。
- 音频：`TomSpiAudioCodec` + `TomSpiBridge` 走 TOMX v3.1 的 `0x5362`(SPK) / `0x5363`(MIC)，16 kHz 单声道双向；`0x4530` / `0x4540–42` / `0x5330–32` / `0x5340–42` 仍由原厂 73200 固件处理。
- smarttoy：`smarttoy_cloud/socket` 负责登录、packs/script.bin 同步、Socket.IO 活动推送、可选 ESP32 OTA（默认关闭）。

## 上机前必须

1. 73200 侧先刷带 **TOMX v3.1** 的镜像（见仓库根 `sonix/`）：
   ```sh
   python3 -B sonix/build.py --base <原始2MB备份.bin> --out <新镜像.bin>
   ```
   不刷 TOMX 时 0x5362/0x5363 不会工作，ESP32 侧会静音但不崩溃。
2. 编译并烧录 ESP32：
   ```sh
   python scripts/build.py snc73200 --language zh-CN
   # 或已有 sdkconfig（目标 esp32 / BOARD_TYPE_SNC73200）时：idf.py build
   ```

## 启动日志确认点

- `TomSpiBridge initialized on SPI3_HOST (headless, PSRAM audio rings ready)`
- `Sonix TOMX v3.1 ready!`（来自 `TomSpiBridge`；说明 73200 扩展已响应）
- `SmartToy`（登录 / sync 结果）与 `snc_diag`（每 15 s 堆/PSRAM/link/TOMX/under-run/mic miss/电量诊断）
- `73200 activity ch=...`（原厂 0x4530 文本命令观察）

## NVS 配置（命名空间 `smarttoy`，不设则用默认值）

| key | 默认 | 说明 |
| --- | --- | --- |
| `serial` / `password` | MAC 12 位 / 内置默认口令 | smarttoy 登录凭据（`password` 默认值需按实际账号覆盖） |
| `base_url` | `https://smarttoy-api.humanprogram.com` | 云端地址 |
| `allow_sonix_fw_update` | `0` | 是否允许推送 73200 `.sfw`；**默认禁止**，避免覆盖 TOMX v3.1 导致音频失效 |
| `allow_esp32_ota` | `0` | 是否允许 `/api/OSImages` 升级 ESP32 自身 |
| `character_id` / `profile_id` / `token` | 自动 | 登录后保存 |

## 备注

- 本板使用 headless 模式：不分配 V27 的 LCD/上传缓冲（约省 1.6 MB PSRAM）、不发 V27 开机音/空闲眼睛动画、不做低电自动关机。
- `sonix/` 下 73200 扩展源码来自 TomOne-V27（MIT，见 `sonix/LICENSE`）。
