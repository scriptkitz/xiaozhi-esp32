# snc73200 板卡（ESP32-WROVER-E + SNC73200 / TOMX v3.1，保留双屏直控）

- 目标：ESP32 经典款（N8R8，8 MB Flash + 8 MB PSRAM），小智语音 + 73200 交互 + smarttoy 云端；小智自身 UI 走 NoDisplay，但**保留 TomOne 的 0x5364 双屏直控扩展**（不是无屏阉割版）。
- 双芯链路：ESP32 作 SPI3 从机，引脚与 TomOne-V27 相同（MOSI 23 / MISO 19 / SCLK 18 / CS 5 / REQ 4）；BOOT 键 GPIO0。
- 音频：`TomSpiAudioCodec` + `TomSpiBridge` 走 TOMX v3.1 的 `0x5362`(SPK) / `0x5363`(MIC)，16 kHz 单声道双向；`0x4530` / `0x4540–42` / `0x5330–32` / `0x5340–42` 仍由原厂 73200 固件处理。
- 显示（TomOne 完整显示层已迁入：`TomIdleFace` + `0x5364` 双屏直控）：
  - **待机表盘**：停止交互 60 秒自动进入（NVS `tom_cfg/idle_face_s`，0=禁用）；左屏显示时间/日期/电量（冒号闪烁、4 秒翻页），右屏播放天气动画（6 类 × 6 帧，4fps）；夜间 23:00–07:00 自动 20% 低亮 + 半睁眼；任意活动/对话立即退出。
  - **信息屏**（双屏，最高优先级）：WiFi 配网二维码（进入配网模式自动显示，连接成功提示 `WIFI OK` + SSID 2.5s）、`ShowText(left,right,dur_ms)`、`ShowUserQr(payload,label,both,ms)`、`ShowToken(...)`、`ShowLowBatteryFlash(pct)`。
  - **唱歌眼（Radiant Starlight Stage）**：用户说“唱歌/放首歌/来首歌…”等关键词自动武装，24 帧 256×128 星光眼 JPEG 随输出音量 16.7fps 律动 + 背光节拍 + 耳朵摆动；告别语/正常对话自动解除；用户说“别唱/停止/诗/故事/天气…”的同一轮内助手文本音乐 cue 不会重新武装（`sing_turn_blocked_`）。
  - **本地语音二维码/口令快捷指令**：用户说“显示配对码 / 显示微信二维码 / 收款码 / 主页码 / 关闭二维码”等时不等云端，直接本地触发 `SYS:SHOW_TOKEN` / `SYS:SHOW_QR:1..3` / `SYS:SHOW_QR` / `SYS:HIDE_INFO`（带疑问句/否定句/多码歧义过滤，移植自 TomSync QR intent）。
  - **底层直控 API**：`TomSpiBridge::PushLcdSolid(left,right)`（左右各一 RGB565 纯色）、`PushLcdJpeg/PushLcdJpegEpoch`（256×128 JPEG，左半=左屏/右半=右屏，硬件解码）、`PushLcdFrame565(fb256x128, epoch)`（整帧 RGB565）、`SetLcdLiveMode(true/false)`、`BeginLcdFrameEpoch()`；退出 live 后 73200 恢复原厂 SAVI。
  - 小智自身无 LVGL 屏幕：`GetDisplay()` 返回 `Snc73200Display`（NoDisplay 派生，仅用于捕获 user/assistant 文本驱动唱歌眼触发与本地二维码指令，不渲染界面）。
- 显示相关 NVS（命名空间 `tom_cfg`，不设则默认）：`idle_face_s`（默认 60）、`idle_night`（默认 1）、天气缓存 `wx_lat_e4/wx_lon_e4/wx_city`。
- smarttoy：`smarttoy_cloud/socket` 负责登录、packs/script.bin 同步、Socket.IO 活动推送、可选 ESP32 OTA（默认关闭）。
- 复读机（TomRepeater，离线小玩具）：**长按 BOOT 键** 开/关；运行中**短按 BOOT** 也可退出（避免与小智抢 mic/speaker）；不走云，直接占用 73200 mic/speaker，VAD 录制最多 6 秒并 1.5× 变声回放，退出恢复小智与唤醒词。也可用 MCP `self.snc73200.repeater` 或 HTTP `/api/cmd?cmd=REPEATER:START|STOP` 触发。
- 本地 HTTP 控制接口（端口 **8080**，`snc73200_http.cc`）：鉴权用 `X-Tom-Token` 头或 `?k=<token>`；token 在首次启动生成并保存在 NVS `tom_auth/token`，启动日志 `LAN API ready on :8080 (token=...)` 可看到（也可 `SYS:SHOW_TOKEN` 显示在眼睛上）。
  - `GET /api/status`：电量/充电/电压/音量/亮度/TOMX/link/LCD live/表盘/信息屏/复读机/堆/PSRAM JSON。
  - `GET /api/cmd?cmd=<命令>`：走 `TomSpiBridge::ExecuteCommand`，如 `IDLE_FACE:SHOW|HIDE|WEATHER|DELAY:30|NIGHT:ON|OFF`、`REPEATER:START|STOP`、`SYS:SHOW_QR[:1..3]|SHOW_TOKEN|HIDE_INFO`、`SKIN:xxx`。
  - `GET /api/lcd/solid?l=<hex565>&r=<hex565>`、`POST /api/lcd/jpeg`（body 64..64999B 的 256×128 baseline JPEG，校验 SOF0/DHT/DQT 后推 73200 硬件解码）、`GET /api/lcd/exit`：单帧/纯色投屏；短按 BOOT 也可退出 live。
  - `GET /api/qr` / `POST /api/qr?slot=1..3&label=...&both=0&show=1`（body 1..200B QR 内容，或 `clear=1`）：3 个 NVS 常驻用户二维码槽，`show=1` 立即显示在双屏。
  - `POST /api/upload?name=xxx.(savi|mp3|mot)`（≤1.5MB，raw 或 multipart）：校验 SAVI/MP3/MOT 格式后经 `0x5330–0x5332` 写入 73200 的 6 号盘素材目录。上传期间启用 **Upload Turbo**（`WIFI_PS_NONE` + 暂停 WakeNet/MIC，先关闭进行中的语音通道，结束恢复并 FlushMic）。
  - `GET /api/mic_wav`：抓取 1.5 s 73200 MIC PCM（`0x5363`，16k/mono/s16）返回 `audio/wav`，用于上机验证 MIC 链路/增益。
- MCP 工具（`snc73200_mcp.cc`，注册 14 个 `self.snc73200.*`）：`get_status`、`repeater`、`idle_face`、`display_text`、`show_qr`、`show_qr_slot`、`sing_fx`、`set_eyes`、`lcd_solid`、`lcd_exit`、`set_brightness`、`set_volume`、`run_command`、`system_control`（show_token/show_qr/hide_info/wifi_config/lip_sync_on/lip_sync_off）。

## 上机前必须

1. 73200 侧先刷带 **TOMX v3.1** 的镜像（见仓库根 `sonix/`）：
   ```sh
   python3 -B sonix/build.py --base <原始2MB备份.bin> --out <新镜像.bin>
   ```
   不刷 TOMX 时 0x5362/0x5363 与 0x5364 都不会工作，ESP32 侧会静音但不崩溃。
2. 编译并烧录 ESP32：
   ```sh
   python scripts/build.py snc73200 --language zh-CN
   # 或已有 sdkconfig（目标 esp32 / BOARD_TYPE_SNC73200）时：idf.py build
   ```

## 启动日志确认点

- `TomSpiBridge initialized on SPI3_HOST (full, PSRAM audio rings ready)`（完整模式，LCD/上传缓冲已分配）
- `Sonix TOMX v3.1 ready!`（来自 `TomSpiBridge`；说明 73200 扩展已响应）
- `SmartToy`（登录 / sync 结果）与 `snc_diag`（每 15 s 堆/PSRAM/link/TOMX/under-run/mic miss/电量诊断）
- `73200 activity ch=...`（原厂 0x4530 文本命令观察）

## NVS 配置（命名空间 `smarttoy`，不设则用默认值）

| key | 默认 | 说明 |
| --- | --- | --- |
| `serial` / `password` | MAC 12 位 / 内置默认口令 | smarttoy 登录凭据（`password` 默认值需按实际账号覆盖） |
| `base_url` | `https://smarttoy-api.humanprogram.com` | 云端地址 |
| `allow_sonix_fw_update` | `0` | 是否允许推送 73200 `.sfw`；**默认禁止**，避免覆盖 TOMX v3.1 导致音频/LCD 失效 |
| `allow_esp32_ota` | `0` | 是否允许 `/api/OSImages` 升级 ESP32 自身 |
| `character_id` / `profile_id` / `token` | 自动 | 登录后保存 |

## 备注

- 本板为完整模式（`SetHeadlessMode` 默认关闭）：分配 LCD/上传缓冲（约 1.6 MB PSRAM）；IdleTaskLoop 启用（待机眼睛动画、表盘 tick、`say(_ka)` 20 分钟保活），但通过 `SetAutoOffBusyCallback([]{return true;})` 禁止自动关机。
- 迁入的 `tom_idle_face.{h,cc}`、`tom_weather_sprites.h`、`tom_sing_jpegs.h` 来自 TomOne-V27（MIT）；`qrcodegen.{c,h}` 为 Nayuki QR Code generator（MIT）拷贝到板卡目录顶层以被 `BOARD_SOURCES` glob 收录。
- 与 TomOne 原版的差异：`TomIdleFace` 原本调用 `TomSync`（1920 行本地伴侣/投屏/MCP 框架）的唱歌眼状态与输出电平，这里改为内置最小状态机（`FeedUserText/FeedAssistantText/ArmSingStage/FeedOutputPcmLevel`），由 `Snc73200Display::SetChatMessage` 与 `TomSpiAudioCodec::Write` 驱动；`HasServerTime()` 改为按系统时间年份判断（上游 `ota.cc` 已把服务器时间+时区偏移写入系统时钟）。
- 编译体积：`xiaozhi.bin` 2,272,928 B（0x22AEA0），app 分区 0x2F0000 余 26%。
- 上游框架小改：`main/application.{h,cc}` 新增 `Application::CloseAudioChannel()`（移植自 TomOne fork），供复读机/HTTP 投屏在非主循环线程关闭当前语音通道并回 Idle；`main/CMakeLists.txt` 的 PRIV_REQUIRES 增加 `esp_http_server`。
- 启动顺序：`Snc73200HttpInit()` 放在 `StartNetwork()` override 里（`WifiBoard::StartNetwork()` 的 `WifiManager::Initialize()` 已做 `esp_netif_init`），不要挪回板卡构造函数（会早于 lwIP 初始化导致 `:8080` 起不来）；`SYS:WIFI_CONFIG`（语音/MCP `system_control`）延迟 3 秒再 `EnterWifiConfigMode()`，让确认语说完。
- 显式关机（`POWER:OFF` / MCP `run_command`）走 Bridge 的 3 段式优雅关机流程（板卡已接 `SetPowerOffStateCallback/PreClean/Post` 回调，提前关闭语音通道、复读机、停 WakeNet）。
- 未移植：TomSync（原生 UART/UDP 伴侣协议）、Android 伴侣 App、TCP 视频投屏（8081）、`/api/toggle`、`/api/factory_reset`、UDP 低延迟音频；我们的环境不需要。
- 如需极简无屏模式，可在 `Initialize()` 前调用 `TomSpiBridge::SetHeadlessMode(true)`（会跳过 LCD/上传缓冲与 idle 动画，0x5364 直控被禁用）。
- `sonix/` 下 73200 扩展源码来自 TomOne-V27（MIT，见 `sonix/LICENSE`）。
