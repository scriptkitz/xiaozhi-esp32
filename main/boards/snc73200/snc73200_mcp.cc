// 板级 MCP 工具（精简移植自 TomOne-V27 TomSync 的 self.tom.* 工具集，去掉 TomSync 依赖）
// 让云端 LLM 能通过 MCP 控制：复读机 / 待机表盘 / 双屏文字与二维码 / 唱歌眼 / 皮肤 / 亮度。

#include "snc73200_mcp.h"

#include "application.h"
#include "device_state.h"
#include "mcp_server.h"
#include "snc73200_http.h"
#include "tom_idle_face.h"
#include "tom_repeater.h"
#include "tom_spi_bridge.h"

#include <esp_heap_caps.h>
#include <esp_log.h>

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <string>

#define TAG "Snc73200Mcp"

namespace {

std::string ToUpper(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return s;
}

std::string BuildStatus() {
    auto& bridge = TomSpiBridge::GetInstance();
    auto& face = TomIdleFace::GetInstance();
    char buf[384];
    snprintf(buf, sizeof(buf),
             "bat=%d%% chg=%d link=%s tomx=%d lcd_live=%d idle_face=%d info=%d repeater=%d "
             "vol=%d bri=%d weather=\"%s\" free_heap=%u free_psram=%u",
             bridge.GetCalibratedBatteryPct(), bridge.GetCharging() ? 1 : 0,
             bridge.IsSonixLinkOk() ? "up" : "down", bridge.IsExtReady() ? 1 : 0,
             bridge.IsLcdLiveMode() ? 1 : 0, face.IsActive() ? 1 : 0,
             face.IsInfoActive() ? 1 : 0, TomRepeater::GetInstance().IsActive() ? 1 : 0,
             bridge.GetHardwareVolume(), bridge.GetBrightness(),
             face.GetWeatherSummary().c_str(),
             (unsigned)esp_get_free_heap_size(),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    return std::string(buf);
}

}  // namespace

void Snc73200RegisterMcpTools() {
    static bool registered = false;
    if (registered) return;
    registered = true;

    auto& mcp = McpServer::GetInstance();

    mcp.AddTool(
        "self.snc73200.get_status",
        "Get this SNC73200 robot toy's live hardware status: battery, charging, SPI TOMX link, "
        "LCD live mode, idle watchface, info screen, repeater, volume, brightness, weather summary, free heap/PSRAM.",
        PropertyList(),
        [](const PropertyList&) -> ReturnValue { return BuildStatus(); });

    mcp.AddTool(
        "self.snc73200.repeater",
        "Start/stop the offline Talking Tom repeater toy mode (no cloud; records mic, plays back pitch-shifted voice). "
        "Use when the user asks to play the repeater / record and imitate them.",
        PropertyList({Property("enable", kPropertyTypeBoolean)}),
        [](const PropertyList& p) -> ReturnValue {
            const bool en = p["enable"].value<bool>();
            auto& rep = TomRepeater::GetInstance();
            if (en) {
                if (rep.IsActive()) return std::string("repeater already active");
                g_snc_manual_lcd_hold.store(false);
                TomIdleFace::GetInstance().Exit(true);
                return rep.Start() ? std::string("repeater started, say something")
                                   : std::string("failed to start repeater");
            }
            rep.Stop();
            return std::string("repeater stopped");
        });

    mcp.AddTool(
        "self.snc73200.idle_face",
        "Control the dual-eye standby watchface: action = show | hide | weather | delay:<sec> | night_on | night_off | status.",
        PropertyList({Property("action", kPropertyTypeString).SetMaxLength(24)}),
        [](const PropertyList& p) -> ReturnValue {
            auto& face = TomIdleFace::GetInstance();
            std::string act = ToUpper(p["action"].value<std::string>());
            if (act == "SHOW" || act == "ON") return face.ShowNow() ? std::string("watchface shown") : std::string("watchface not allowed now");
            if (act == "HIDE" || act == "OFF") {
                TomSpiBridge::GetInstance().NoteActivity();
                face.Exit(true);
                return std::string("watchface hidden");
            }
            if (act == "WEATHER") {
                if (face.IsInfoActive() || !face.ShowNow()) return std::string("watchface not allowed now");
                face.SetWeatherOverride("AUTO");
                face.SetWeatherOverride("REFRESH");
                return std::string("weather refresh requested");
            }
            if (act.rfind("DELAY:", 0) == 0) {
                int sec = std::clamp(atoi(act.substr(6).c_str()), 0, 3600);
                face.SetDelaySeconds(static_cast<uint16_t>(sec));
                return std::string("auto watchface delay set to ") + std::to_string(sec) + "s";
            }
            if (act == "NIGHT_ON") { face.SetNightModeEnabled(true); return std::string("night dim on"); }
            if (act == "NIGHT_OFF") { face.SetNightModeEnabled(false); return std::string("night dim off"); }
            if (act == "STATUS") {
                char b[160];
                snprintf(b, sizeof(b), "active=%d info=%d delay=%us night=%d weather=%s",
                         face.IsActive() ? 1 : 0, face.IsInfoActive() ? 1 : 0,
                         (unsigned)face.GetDelaySeconds(), face.IsNightModeEnabled() ? 1 : 0,
                         face.GetWeatherSummary().c_str());
                return std::string(b);
            }
            return std::string("unknown action (use show/hide/weather/delay:N/night_on/night_off/status)");
        });

    mcp.AddTool(
        "self.snc73200.display_text",
        "Show a two-line text card on the dual 128x128 eyes (left eye line, right eye line) for duration_ms, then return to normal.",
        PropertyList({Property("left", kPropertyTypeString).SetMaxLength(40),
                      Property("right", kPropertyTypeString).SetMaxLength(40),
                      Property("duration_ms", kPropertyTypeInteger, 3000, 500, 60000)}),
        [](const PropertyList& p) -> ReturnValue {
            const std::string left = p["left"].value<std::string>();
            const std::string right = p["right"].value<std::string>();
            const int dur = p["duration_ms"].value<int>();
            g_snc_manual_lcd_hold.store(false);
            TomIdleFace::GetInstance().Exit(true);
            TomIdleFace::GetInstance().ShowText(left, right, dur);
            return std::string("text shown on eyes");
        });

    mcp.AddTool(
        "self.snc73200.show_qr",
        "Show a QR code on the dual eyes (max ~154 bytes payload). Empty text hides the current QR/info screen. "
        "both=true shows the QR on both eyes, otherwise left eye only. duration_ms=0 keeps it until dismissed.",
        PropertyList({Property("text", kPropertyTypeString).SetMaxLength(200),
                      Property("label", kPropertyTypeString, std::string("")).SetMaxLength(16),
                      Property("both", kPropertyTypeBoolean, false),
                      Property("duration_ms", kPropertyTypeInteger, 0, 0, 60000)}),
        [](const PropertyList& p) -> ReturnValue {
            const std::string text = p["text"].value<std::string>();
            auto& face = TomIdleFace::GetInstance();
            if (text.empty()) {
                face.HideInfo();
                return std::string("QR hidden");
            }
            if (!TomIdleFace::CanEncodeUserQr(text)) {
                return std::string("QR payload too long for 128x128 eye (max QR v7, ~154 bytes)");
            }
            const std::string label = p["label"].value<std::string>();
            const bool both = p["both"].value<bool>();
            const int dur = p["duration_ms"].value<int>();
            g_snc_manual_lcd_hold.store(false);
            face.Exit(true);
            face.ShowUserQr(text, label.empty() ? "SCAN ME" : label, both, dur);
            return std::string("QR shown on eyes");
        });

    mcp.AddTool(
        "self.snc73200.show_qr_slot",
        "Show one of the 3 saved persistent QR slots (NVS) on the eyes. slot=0 shows the first available slot.",
        PropertyList({Property("slot", kPropertyTypeInteger, 0, 0, 3)}),
        [](const PropertyList& p) -> ReturnValue {
            const int slot = p["slot"].value<int>();
            return Snc73200ShowQrSlot(slot) ? std::string("saved QR slot shown")
                                            : std::string("no saved QR in that slot (set one via POST /api/qr)");
        });

    mcp.AddTool(
        "self.snc73200.sing_fx",
        "Turn the Radiant Starlight Stage audio-reactive singing eyes ON/OFF for the next singing/music answer. "
        "Call with enable=true right before singing or playing music; it auto-disarms after the song.",
        PropertyList({Property("enable", kPropertyTypeBoolean)}),
        [](const PropertyList& p) -> ReturnValue {
            const bool en = p["enable"].value<bool>();
            TomIdleFace::GetInstance().ArmSingStage(en);
            return en ? std::string("singing eyes armed") : std::string("singing eyes disarmed");
        });

    mcp.AddTool(
        "self.snc73200.set_eyes",
        "Switch the dual-eye skin/animation. Pass a TomOne skin name such as sexy, factory, stop(alive), cute, playful, "
        "sleepy, drama, real_cat_green, pixar, dragon_fire, human_hazel, sharingan, matrix, galaxy, gold_coin, fire, "
        "disco, cyber_love, neon_cat, est666, focus, fishing, rich.",
        PropertyList({Property("style", kPropertyTypeString).SetMaxLength(32)}),
        [](const PropertyList& p) -> ReturnValue {
            std::string k = p["style"].value<std::string>();
            std::string key = ToUpper(k);
            if (key == "CUTE") key = "MODE:2";
            else if (key == "PLAYFUL") key = "MODE:3";
            else if (key == "SLEEPY") key = "MODE:4";
            else if (key == "DRAMA") key = "MODE:5";
            else key = "SKIN:" + key;
            bool ok = TomSpiBridge::GetInstance().ExecuteCommand(key);
            return ok ? (std::string("eye style command sent: ") + key)
                      : (std::string("eye style command rejected: ") + key);
        });

    mcp.AddTool(
        "self.snc73200.lcd_solid",
        "Fill the left and right eye screens with solid RGB565 colors (16-bit values 0..65535), entering LCD live mode.",
        PropertyList({Property("left", kPropertyTypeInteger, 0, 65535),
                      Property("right", kPropertyTypeInteger, 0, 65535)}),
        [](const PropertyList& p) -> ReturnValue {
            uint16_t l = static_cast<uint16_t>(p["left"].value<int>());
            uint16_t r = static_cast<uint16_t>(p["right"].value<int>());
            return Snc73200PushLcdSolid(l, r) ? std::string("solid colors pushed")
                                              : std::string("push failed (is TOMX v3.1 running on 73200?)");
        });

    mcp.AddTool(
        "self.snc73200.lcd_exit",
        "Exit LCD live mode (photo/solid/QR override) and return to normal eyes / original SAVI display.",
        PropertyList(),
        [](const PropertyList&) -> ReturnValue {
            Snc73200ExitLcdLive();
            return std::string("live LCD exited");
        });

    mcp.AddTool(
        "self.snc73200.set_brightness",
        "Set the 73200 LCD backlight brightness (0..100).",
        PropertyList({Property("brightness", kPropertyTypeInteger, 0, 100)}),
        [](const PropertyList& p) -> ReturnValue {
            int b = p["brightness"].value<int>();
            TomSpiBridge::GetInstance().SetBrightness(b);
            return std::string("brightness set to ") + std::to_string(b);
        });

    mcp.AddTool(
        "self.snc73200.set_volume",
        "Set the 73200 SNAUD01 hardware DAC speaker volume (0..100, 0 = mute).",
        PropertyList({Property("volume", kPropertyTypeInteger, 0, 100)}),
        [](const PropertyList& p) -> ReturnValue {
            const int v = std::clamp(p["volume"].value<int>(), 0, 100);
            TomSpiBridge::GetInstance().SetHardwareVolume(v);
            return "volume set to " + std::to_string(v);
        });

    mcp.AddTool(
        "self.snc73200.run_command",
        "Send a raw TomSpiBridge command to the 73200 body. Examples: SKIN:SEXY, MODE:2, LIP:ON, LIP:OFF, "
        "VOL:50, BRI:80, E:1 (ears high/mid/low), VOL:0, POWER:OFF, SYS:SHOW_TOKEN, SYS:SHOW_QR:1..3, "
        "SYS:HIDE_INFO, SYS:WIFI_CONFIG, IDLE_FACE:SHOW|HIDE|WEATHER, REPEATER:START|STOP.",
        PropertyList({Property("command", kPropertyTypeString).SetMaxLength(96)}),
        [](const PropertyList& p) -> ReturnValue {
            const std::string cmd = p["command"].value<std::string>();
            const bool ok = TomSpiBridge::GetInstance().ExecuteCommand(cmd);
            return ok ? (std::string("OK: ") + cmd) : (std::string("rejected: ") + cmd);
        });

    mcp.AddTool(
        "self.snc73200.system_control",
        "Control board system functions. action = show_token | show_qr | hide_info | wifi_config | "
        "lip_sync_on | lip_sync_off. For show_qr, optional slot = 1 (WeChat), 2 (payment), 3 (homepage), "
        "0 (first saved slot).",
        PropertyList({Property("action", kPropertyTypeString).SetMaxLength(24),
                      Property("slot", kPropertyTypeInteger, 0, 0, 3)}),
        [](const PropertyList& p) -> ReturnValue {
            const std::string act = ToUpper(p["action"].value<std::string>());
            auto& bridge = TomSpiBridge::GetInstance();
            if (act == "SHOW_TOKEN" || act == "TOKEN" || act == "PAIR_CODE" || act == "PAIRING_CODE") {
                return bridge.ExecuteCommand("SYS:SHOW_TOKEN")
                           ? std::string("pairing QR / LAN token shown on eyes (60s)")
                           : std::string("failed (token unavailable)");
            }
            if (act == "SHOW_QR" || act == "QR") {
                const int slot = p["slot"].value<int>();
                const std::string cmd = (slot >= 1 && slot <= 3) ? ("SYS:SHOW_QR:" + std::to_string(slot))
                                                                 : std::string("SYS:SHOW_QR");
                return bridge.ExecuteCommand(cmd)
                           ? (std::string("showing saved QR slot ") + std::to_string(slot))
                           : std::string("no saved QR in that slot (set one via POST /api/qr)");
            }
            if (act == "HIDE_INFO" || act == "HIDE_TOKEN" || act == "HIDE_QR" || act == "CLOSE") {
                return bridge.ExecuteCommand("SYS:HIDE_INFO") ? std::string("info screen hidden")
                                                              : std::string("failed");
            }
            if (act == "WIFI_CONFIG" || act == "WIFI" || act == "RECONFIG_WIFI") {
                return bridge.ExecuteCommand("SYS:WIFI_CONFIG") ? std::string("entering Wi-Fi config mode")
                                                                : std::string("failed");
            }
            if (act == "LIP_SYNC_ON" || act == "LIP_ON") {
                bridge.SetLipSyncEnabled(true);
                return std::string("lip sync on");
            }
            if (act == "LIP_SYNC_OFF" || act == "LIP_OFF") {
                bridge.SetLipSyncEnabled(false);
                return std::string("lip sync off");
            }
            return std::string("unknown action (use show_token/show_qr/hide_info/wifi_config/lip_sync_on/lip_sync_off)");
        });

    ESP_LOGI(TAG, "Registered 14 board MCP tools (self.snc73200.*)");
}
