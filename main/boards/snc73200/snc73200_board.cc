// SNC73200 no-display board:
//   - Xiaozhi voice assistant (xiaozi cloud) + WakeNet
//   - 73200 audio via TOMX v3.1 (0x5362 SPK / 0x5363 MIC) using TomSpiBridge/TomSpiAudioCodec
//   - Original 73200 interactions (0x4530/0x5330/0x5340/0x4540 ...) via TomSpiBridge::RawXfer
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
#include <cstdlib>
#include <cstring>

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

// 小智对话文本 → TomIdleFace 唱歌眼触发（原 TomOne 由 TomSync::OnUserText / OnAssistantText 完成）。
// 没有真实屏幕 UI，仅为捕获文本事件（role="user"/"assistant"）。
class Snc73200Display : public NoDisplay {
public:
    void SetChatMessage(const char* role, const char* content) override {
        if (!role || !content || !content[0]) return;
        if (std::strcmp(role, "user") == 0) {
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
                EnterWifiConfigMode();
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
        bridge.Initialize();

        smarttoy::Callbacks smart_cbs;
        smart_cbs.on_activity = OnSmarttoyActivity;
        smart_cbs.on_update_profile = OnSmarttoyProfile;
        smart_cbs.on_wifi_credentials = OnSmarttoyWifi;
        smarttoy::Init(smart_cbs);
        Snc73200HttpInit();
        Snc73200RegisterMcpTools();
        xTaskCreate(DiagTask, "snc_diag", 4096, nullptr, 1, nullptr);
        ESP_LOGI(TAG, "SNC73200 SPI bridge + smarttoy + TomIdleFace + HTTP(:8080) + MCP ready "
                      "(LCD 0x5364 enabled, TOMX 0x5362/0x5363 audio, long-press BOOT = repeater)");
    }

public:
    Snc73200Board() : WifiBoard(), boot_button_(BOOT_BUTTON_GPIO) {
        InitializeButtons();
        InitializeSonixAndCloud();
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
