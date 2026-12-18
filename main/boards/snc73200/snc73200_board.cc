// SNC73200 board (ESP32-WROVER-E + Sonix 73200 / TOMX v3.1):
//   - Xiaozhi voice assistant (xiaozi cloud) + WakeNet
//   - 73200 audio via TOMX v3.1 (0x5362 SPK / 0x5363 MIC) using TomSpiBridge/TomSpiAudioCodec
//   - Original 73200 interactions (0x4530/0x5330/0x5340/0x4540 ...) via TomSpiBridge::RawXfer
//   - Full TomOne display layer (TomIdleFace + 0x5364 dual-LCD direct control), no LVGL UI
//   - Offline repeater (long-press BOOT), LAN HTTP API (:8080), 14 MCP tools
//   - smarttoy cloud module (login / content sync / Socket.IO / optional ESP32 OTA)

#include "wifi_board.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "display/display.h"
#include "smarttoy_cloud.h"
#include "snc73200_http.h"
#include "snc73200_mcp.h"
#include "sonix_link.h"
#include "tom_idle_face.h"
#include "tom_repeater.h"
#include "tom_spi_audio_codec.h"
#include "tom_spi_bridge.h"

#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_system.h>
#include <nvs_flash.h>
#include <ssid_manager.h>
#include <wifi_manager.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
#include <string>

#define TAG "Snc73200Board"

namespace {

/* 73200 -> ESP32 downlink command (0x4530): "<channel><text>". */
void OnSonixActivity(int ch, const char* text) {
    ESP_LOGI(TAG, "73200 activity ch=%d: %s", ch, text ? text : "");
}

/* 0x6464: 73200 asks ESP32 to restore factory defaults. */
void OnSonixFactoryReset() {
    ESP_LOGW(TAG, "73200 requested factory reset: erasing NVS and restarting");
    nvs_flash_erase();
    esp_restart();
}

/* Heartbeat status byte 15 == 1: 73200 says an update is available. */
void OnSonixUpdateAvailable() {
    smarttoy::RequestUpdateCheck(false);
}

/* Socket.IO downlink activityName -> startActivity(<name>) to 73200. */
void OnSmarttoyActivity(const std::string& name, const std::string& data) {
    ESP_LOGI(TAG, "smarttoy activity '%s' data='%s'", name.c_str(), data.c_str());
    if (!name.empty()) {
        sonix_start_activity(name.c_str());
    }
}

void OnSmarttoyProfile(const std::string& json) {
    ESP_LOGI(TAG, "smarttoy profile updated: %s", json.c_str());
}

void OnSmarttoyWifi(const std::string& ssid, const std::string& password) {
    ESP_LOGW(TAG, "smarttoy app pushed WiFi credentials for '%s'", ssid.c_str());
    SsidManager::GetInstance().AddSsid(ssid, password);
    auto& wifi = WifiManager::GetInstance();
    wifi.StopStation();
    vTaskDelay(pdMS_TO_TICKS(100));
    wifi.StartStation();
}

// 本地语音二维码/口令快捷指令（移植自 TomOne TomSync::OnUserText 的 QR intent 过滤逻辑）：
// 用户说“显示配对码 / 显示微信二维码 / 收款码 / 关闭二维码”等时不等云端 LLM，直接驱动眼睛；
// 疑问句、否定句、未明确说“显示/给我看”的提及一律忽略，避免误触发。
bool ContainsAny(const std::string& s, std::initializer_list<const char*> keys) {
    for (const char* k : keys) {
        if (s.find(k) != std::string::npos) return true;
    }
    return false;
}

void HandleVoiceQrIntent(const char* raw) {
    if (!raw || !raw[0]) return;
    std::string words;
    words.reserve(std::strlen(raw));
    for (const unsigned char* p = reinterpret_cast<const unsigned char*>(raw); *p; ++p) {
        if (std::isspace(*p)) continue;
        words.push_back(static_cast<char>(std::tolower(*p)));  // 仅 ASCII 小写；UTF-8 中文原样保留
    }
    const bool question = ContainsAny(words, {"?", "？", "什么", "怎么", "如何", "为什么", "吗", "哪", "能否",
                                              "是否", "介绍", "解释", "教程", "教我", "举例", "关于", "刚才", "刚刚"});
    const bool negative = ContainsAny(words, {"不", "别", "禁止", "无需", "拒绝", "取消", "不用", "没有", "勿"});
    for (const char* end : {"。", "！", "!", "."}) {
        const size_t elen = std::strlen(end);
        if (words.size() >= elen && words.compare(words.size() - elen, elen, end) == 0) {
            words.resize(words.size() - elen);
        }
    }
    bool bare = false;
    auto mentions = [&](std::initializer_list<const char*> keys) {
        bool found = false;
        for (const char* k : keys) {
            if (words == k) bare = true;
            if (words.find(k) != std::string::npos) found = true;
        }
        return found;
    };
    const bool pair = mentions({"配对码", "配队码", "配对密码", "配对二维码", "手机配对二维码", "扫码配对",
                                "手机配对", "app配对", "局域网口令", "连接密码", "口令", "token"});
    const bool pay = mentions({"收款码", "付款码", "支付宝码", "支付宝二维码", "微信收款", "二号二维码", "2号二维码"});
    const bool home = mentions({"主页二维码", "主页码", "抖音二维码", "抖音码", "b站二维码",
                                "名片二维码", "名片码", "三号二维码", "3号二维码"});
    const bool contact = mentions({"微信二维码", "微信码", "加好友二维码", "一号二维码", "1号二维码"});
    const bool generic = mentions({"二维码"});
    if (!(pair || pay || home || contact || generic)) return;

    const bool hide = ContainsAny(words, {"关闭", "关掉", "隐藏", "退出", "收起"});
    const bool show = bare || ContainsAny(words, {"显示", "打开", "展示", "出示", "亮出", "亮一下", "给我看",
                                                  "让我看", "调出", "呼出", "看token", "帮我扫码配对", "请扫码配对"});
    auto& bridge = TomSpiBridge::GetInstance();
    if (!negative && !question && hide) {
        ESP_LOGI(TAG, "voice QR intent: hide info");
        bridge.ExecuteCommand("SYS:HIDE_INFO");
        return;
    }
    if (negative || question || !show) return;
    if (pair + pay + home + contact > 1) return;  // 多个二维码同时提到，交给云端澄清
    if (pair || (generic && ContainsAny(words, {"配对", "配队"}))) {
        ESP_LOGI(TAG, "voice QR intent: show pairing token");
        bridge.ExecuteCommand("SYS:SHOW_TOKEN");
    } else if (pay) {
        ESP_LOGI(TAG, "voice QR intent: show slot 2 (payment)");
        bridge.ExecuteCommand("SYS:SHOW_QR:2");
    } else if (home) {
        ESP_LOGI(TAG, "voice QR intent: show slot 3 (homepage)");
        bridge.ExecuteCommand("SYS:SHOW_QR:3");
    } else if (contact) {
        ESP_LOGI(TAG, "voice QR intent: show slot 1 (contact)");
        bridge.ExecuteCommand("SYS:SHOW_QR:1");
    } else {
        ESP_LOGI(TAG, "voice QR intent: show first saved slot");
        bridge.ExecuteCommand("SYS:SHOW_QR");
    }
}

// 小智对话文本 → TomIdleFace 唱歌眼触发（原 TomOne 由 TomSync::OnUserText / OnAssistantText 完成）。
// 没有真实屏幕 UI，仅为捕获文本事件（role="user"/"assistant"）。
class Snc73200Display : public NoDisplay {
public:
    void SetChatMessage(const char* role, const char* content) override {
        if (!role || !content || !content[0]) return;
        if (std::strcmp(role, "user") == 0) {
            HandleVoiceQrIntent(content);
            TomIdleFace::GetInstance().FeedUserText(content);
        } else if (std::strcmp(role, "assistant") == 0) {
            TomIdleFace::GetInstance().FeedAssistantText(content);
        }
    }
};

}  // namespace

class Snc73200Board : public WifiBoard {
private:
    Button boot_button_;
    std::atomic<int64_t> pending_wifi_cfg_us_{0};  // 语音/MCP 触发配网的延后时刻（让确认 TTS 说完）

    void ToggleRepeater() {
        auto& rep = TomRepeater::GetInstance();
        if (rep.IsActive()) {
            rep.Stop();
            return;
        }
        g_snc_manual_lcd_hold.store(false);
        TomIdleFace::GetInstance().Exit(true);
        if (TomSpiBridge::GetInstance().IsLcdLiveMode()) {
            TomSpiBridge::GetInstance().SetLcdLiveMode(false);
            vTaskDelay(pdMS_TO_TICKS(80));
        }
        if (!rep.Start()) {
            ESP_LOGW(TAG, "Repeater start failed");
        }
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            // 复读机激活中：短按退出复读机，恢复小智与唤醒词（TomOne F2；避免与复读机抢 mic/speaker）
            if (TomRepeater::GetInstance().IsActive()) {
                TomRepeater::GetInstance().Stop();
                return;
            }
            // 手动 LCD（照片/纯色）显示中：短按退出 live，恢复眼睛
            if (g_snc_manual_lcd_hold.exchange(false)) {
                Snc73200ExitLcdLive();
                return;
            }
            app.ToggleChatState();
        });
        // 长按 BOOT：切换离线复读机（小玩具功能；也可用 MCP self.snc73200.repeater / /api/cmd?cmd=REPEATER:START）
        boot_button_.OnLongPress([this]() { ToggleRepeater(); });
    }

    static void DiagTask(void*) {
        auto& bridge = TomSpiBridge::GetInstance();
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(15000));
            ESP_LOGI(TAG,
                     "diag heap=%u int=%u psram=%u | link=%d tomx=%d ticks=%u tts_ur=%u "
                     "mic_miss=%u spk_q=%u mic_av=%u batt=%d%%",
                     (unsigned)esp_get_free_heap_size(),
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
                     bridge.IsSonixLinkOk() ? 1 : 0, bridge.IsExtReady() ? 1 : 0,
                     (unsigned)bridge.GetSonixTicks(), (unsigned)bridge.GetTtsUnderruns(),
                     (unsigned)bridge.GetMicPktMiss(), (unsigned)bridge.GetSpeakerQueued(),
                     (unsigned)bridge.GetMicAvailable(), bridge.GetCalibratedBatteryPct());
        }
    }

    void PollBoardTimers() {
        // 20ms tick from TomSpiBridge::IdleTaskLoop：驱动 TomIdleFace 待机表盘 / 天气动画 /
        // 信息屏 / 唱歌眼（原 TomOne 的 PollBoardTimers 同款入口）。
        auto& app = Application::GetInstance();
        // 离开 Idle（语音唤醒/对话）时清掉手动 LCD 保持，让屏幕回到正常眼睛
        if (g_snc_manual_lcd_hold.load() && app.GetDeviceState() != kDeviceStateIdle) {
            g_snc_manual_lcd_hold.store(false);
            TomSpiBridge::GetInstance().SetLcdLiveMode(false);
        }
        // 语音/MCP 触发的配网延迟 3 秒进入（照 TomOne pending_voice_wifi_cfg_us_），让云端确认语说完；
        // 通过 Application::Schedule 投递到主循环执行，避免在 tom_eye_fx 任务里做配网状态切换。
        const int64_t pending = pending_wifi_cfg_us_.load();
        if (pending > 0 && esp_timer_get_time() >= pending) {
            int64_t expected = pending;
            if (pending_wifi_cfg_us_.compare_exchange_strong(expected, 0)) {
                ESP_LOGI(TAG, "Delayed Wi-Fi config entry (voice/MCP request)");
                app.Schedule([this]() { EnterWifiConfigMode(); });
            }
        }
        TomIdleFace::GetInstance().Tick();
    }

    void InitializeSonixAndCloud() {
        auto& bridge = TomSpiBridge::GetInstance();
        auto& face = TomIdleFace::GetInstance();
        // 保留 TomOne 的完整 LCD 扩展能力：0x5364 双屏直控（PushLcdSolid / PushLcdJpeg /
        // PushLcdFrame565）、idle 眼睛动画与开机音均启用（headless 开关默认关闭）。

        // 73200 events (heartbeat piggyback / 0x6464 / update flag)
        bridge.SetSonixEventCallback([](int ch, const std::string& text) {
            OnSonixActivity(ch, text.c_str());
        });
        bridge.SetFactoryResetCallback([]() { OnSonixFactoryReset(); });
        bridge.SetUpdateAvailableCallback([]() { OnSonixUpdateAvailable(); });

        // ---- TomIdleFace（原 TomOne 显示层：双屏表盘/天气/QR/信息页/唱歌眼）----
        face.Initialize([]() { return g_snc_manual_lcd_hold.load(); });
        bridge.SetIdleTickCallback([this]() { PollBoardTimers(); });
        bridge.SetActivityCallback([]() { TomIdleFace::GetInstance().Exit(false); });
        bridge.SetNightCheckCallback([]() { return TomIdleFace::GetInstance().IsNightHoursNow(); });
        bridge.SetLowBattBlockedCallback([]() { return TomIdleFace::GetInstance().IsInfoActive(); });
        bridge.SetLowBattVisualCallback([](int pct) { TomIdleFace::GetInstance().ShowLowBatteryFlash(pct); });
        bridge.SetIdleFaceCallback([](const std::string& sub) -> bool {
            auto& f = TomIdleFace::GetInstance();
            if (sub == "SHOW" || sub == "ON") {
                return f.ShowNow();
            }
            if (sub == "HIDE" || sub == "OFF") {
                TomSpiBridge::GetInstance().NoteActivity();
                f.Exit(true);
                return true;
            }
            if (sub == "WEATHER") {
                if (f.IsInfoActive() || !f.ShowNow()) return false;
                f.SetWeatherOverride("AUTO");
                f.SetWeatherOverride("REFRESH");
                return true;
            }
            if (sub.rfind("DELAY:", 0) == 0) {
                int sec = std::clamp(std::atoi(sub.substr(6).c_str()), 0, 3600);
                f.SetDelaySeconds(static_cast<uint16_t>(sec));
                return true;
            }
            if (sub == "NIGHT:ON") {
                f.SetNightModeEnabled(true);
                return true;
            }
            if (sub == "NIGHT:OFF") {
                f.SetNightModeEnabled(false);
                return true;
            }
            return false;
        });

        // 复读机命令入口（ExecuteCommand("REPEATER:START|STOP") / MCP）
        bridge.SetRepeaterCallback([](const std::string& sub) -> bool {
            auto& rep = TomRepeater::GetInstance();
            if (sub == "START" || sub == "ON") {
                if (rep.IsActive()) return true;
                g_snc_manual_lcd_hold.store(false);
                TomIdleFace::GetInstance().Exit(true);
                return rep.Start();
            }
            if (sub == "STOP" || sub == "OFF" || sub == "EXIT") {
                rep.Stop();
                return true;
            }
            if (sub == "AUTO_ON") { TomRepeater::SetOfflineAutoEnabled(true); return true; }
            if (sub == "AUTO_OFF") { TomRepeater::SetOfflineAutoEnabled(false); return true; }
            return false;
        });

        // SYS: 系统动作（IDLE_FACE 之外的显示/配网控制）
        bridge.SetSysActionCallback([this](const std::string& sub) -> bool {
            auto& f = TomIdleFace::GetInstance();
            if (sub == "WIFI_CONFIG") {
                // 延迟 3 秒进入配网：给云端确认 TTS 留出播放时间（照 TomOne pending_voice_wifi_cfg_us_）
                pending_wifi_cfg_us_.store(esp_timer_get_time() + 3000000LL);
                return true;
            }
            if (sub == "SHOW_TOKEN") {
                std::string ip = WifiManager::GetInstance().GetIpAddress();
                f.ShowToken(Snc73200HttpToken(), 60000, ip);
                return true;
            }
            if (sub.rfind("SHOW_QR", 0) == 0) {
                int slot = 0;
                if (sub.size() == 9 && sub[7] == ':' && sub[8] >= '1' && sub[8] <= '3') {
                    slot = sub[8] - '0';
                }
                return Snc73200ShowQrSlot(slot);
            }
            if (sub == "HIDE_INFO" || sub == "HIDE_TOKEN" || sub == "HIDE_QR") {
                f.HideInfo();
                return true;
            }
            return false;
        });

        // 常供电：不让 Bridge 的 IdleTaskLoop 自动关机
        bridge.SetAutoOffBusyCallback([]() { return true; });
        // 显式 POWER:OFF（MCP run_command）时的 3 段式优雅关机回调（对齐 TomOne）
        bridge.SetPowerOffStateCallback([]() -> int {
            auto st = Application::GetInstance().GetDeviceState();
            if (st == kDeviceStateSpeaking || st == kDeviceStateNotifying) return 2;
            if (st == kDeviceStateListening || st == kDeviceStateConnecting) return 1;
            return 0;
        });
        bridge.SetPowerOffPreCleanCallback([]() {
            g_snc_manual_lcd_hold.store(false);
            TomIdleFace::GetInstance().Exit(true);
            TomIdleFace::GetInstance().HideInfo();
            if (TomRepeater::GetInstance().IsActive()) TomRepeater::GetInstance().Stop();
            auto& app = Application::GetInstance();
            app.CloseAudioChannel();
            app.GetAudioService().EnableVoiceProcessing(false);
            app.GetAudioService().EnableWakeWordDetection(false);
        });
        bridge.Initialize();

        smarttoy::Callbacks smart_cbs;
        smart_cbs.on_activity = OnSmarttoyActivity;
        smart_cbs.on_update_profile = OnSmarttoyProfile;
        smart_cbs.on_wifi_credentials = OnSmarttoyWifi;
        smarttoy::Init(smart_cbs);
        Snc73200RegisterMcpTools();
        xTaskCreate(DiagTask, "snc_diag", 4096, nullptr, 1, nullptr);
        ESP_LOGI(TAG, "SNC73200 SPI bridge + smarttoy + TomIdleFace + MCP ready "
                      "(LCD 0x5364 enabled, TOMX 0x5362/0x5363 audio, long-press BOOT = repeater; "
                      "HTTP :8080 starts with network)");
    }

public:
    Snc73200Board() : WifiBoard(), boot_button_(BOOT_BUTTON_GPIO) {
        InitializeButtons();
        InitializeSonixAndCloud();
    }

    void StartNetwork() override {
        WifiBoard::StartNetwork();
        // 注意：esp_netif_init()/esp_event_loop_create_default() 在 WifiBoard::StartNetwork() 内的
        // WifiManager::Initialize() 才执行；httpd_start 会建 lwIP socket，必须放到这之后
        // （之前放在板卡构造函数里会早于 netif 初始化，导致 :8080 起不来/异常）。
        Snc73200HttpInit();
    }

    void SetNetworkEventCallback(NetworkEventCallback callback) override {
        WifiBoard::SetNetworkEventCallback(
            [callback](NetworkEvent event, const std::string& data) {
                if (event == NetworkEvent::Connected) {
                    smarttoy::OnNetworkConnected(data);
                    TomIdleFace::GetInstance().ShowText("WIFI OK", data.c_str(), 2500);
                } else if (event == NetworkEvent::Disconnected) {
                    smarttoy::OnNetworkDisconnected();
                } else if (event == NetworkEvent::WifiConfigModeEnter) {
                    auto& wm = WifiManager::GetInstance();
                    TomIdleFace::GetInstance().ShowWifiConfig(wm.GetApSsid(), wm.GetApWebUrl());
                } else if (event == NetworkEvent::WifiConfigModeExit) {
                    TomIdleFace::GetInstance().HideInfo();
                }
                if (callback) {
                    callback(event, data);
                }
            });
    }

    AudioCodec* GetAudioCodec() override {
        static TomSpiAudioCodec audio_codec;
        return &audio_codec;
    }

    Display* GetDisplay() override {
        static Snc73200Display display;
        return &display;
    }

    bool GetBatteryLevel(int& level, bool& charging, bool& discharging) override {
        auto& bridge = TomSpiBridge::GetInstance();
        int pct = bridge.GetCalibratedBatteryPct();
        if (pct < 0) {
            return false;
        }
        level = pct;
        charging = bridge.GetCharging() > 0;
        discharging = !charging;
        return true;
    }

    /* GetBacklight() 不覆写：小智自身的背光/LVGL UI 不走 ESP32，屏幕由 73200 TOMX 0x5364 直控。 */
};

DECLARE_BOARD(Snc73200Board);
