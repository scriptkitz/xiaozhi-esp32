// SNC73200 no-display board:
//   - Xiaozhi voice assistant (xiaozi cloud) + WakeNet
//   - 73200 audio via TOMX v3.1 (0x5362 SPK / 0x5363 MIC) using TomSpiBridge/TomSpiAudioCodec
//   - Original 73200 interactions (0x4530/0x5330/0x5340/0x4540 ...) via TomSpiBridge::RawXfer
//   - smarttoy cloud module (login / content sync / Socket.IO / optional ESP32 OTA)

#include "wifi_board.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "smarttoy_cloud.h"
#include "sonix_link.h"
#include "tom_spi_audio_codec.h"
#include "tom_spi_bridge.h"

#include <esp_log.h>
#include <esp_system.h>
#include <nvs_flash.h>
#include <ssid_manager.h>
#include <wifi_manager.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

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

}  // namespace

class Snc73200Board : public WifiBoard {
private:
    Button boot_button_;

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        });
    }

    void InitializeSonixAndCloud() {
        auto& bridge = TomSpiBridge::GetInstance();

        // 73200 events (heartbeat piggyback / 0x6464 / update flag)
        bridge.SetSonixEventCallback([](int ch, const std::string& text) {
            OnSonixActivity(ch, text.c_str());
        });
        bridge.SetFactoryResetCallback([]() { OnSonixFactoryReset(); });
        bridge.SetUpdateAvailableCallback([]() { OnSonixUpdateAvailable(); });

        // 本板无屏/常供电：不让 Bridge 的空闲任务自动关机
        bridge.SetAutoOffBusyCallback([]() { return true; });
        bridge.Initialize();

        smarttoy::Callbacks smart_cbs;
        smart_cbs.on_activity = OnSmarttoyActivity;
        smart_cbs.on_update_profile = OnSmarttoyProfile;
        smart_cbs.on_wifi_credentials = OnSmarttoyWifi;
        smarttoy::Init(smart_cbs);
        ESP_LOGI(TAG, "SNC73200 SPI bridge + smarttoy ready (no display, TOMX 0x5362/0x5363 audio)");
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
                } else if (event == NetworkEvent::Disconnected) {
                    smarttoy::OnNetworkDisconnected();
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

    /* Intentionally do NOT override GetDisplay()/GetBacklight(): this board
     * has no LCD/OLED, so Board::GetDisplay() returns NoDisplay. */
};

DECLARE_BOARD(Snc73200Board);
