#include "wifi_board.h"
#include "sonix_audio_codec.h"
#include "sonix_link.h"
#include "smarttoy_cloud.h"
#include "application.h"
#include "button.h"
#include "config.h"

#include <esp_log.h>
#include <esp_system.h>
#include <nvs_flash.h>
#include <ssid_manager.h>
#include <wifi_manager.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#define TAG "Snc73200Board"

namespace {

/* 73200 -> ESP32 downlink command (0x4530): "<channel><text>".
 * Original firmware ran these through its script/activity engine; keep it
 * observable so the SPI link behaviour stays visible in logs. */
void OnSonixActivity(int ch, const char* text) {
    ESP_LOGI(TAG, "73200 activity ch=%d: %s", ch, text ? text : "");
}

/* 0x6464: 73200 asks ESP32 to restore factory defaults. */
void OnSonixFactoryReset() {
    ESP_LOGW(TAG, "73200 requested factory reset: erasing NVS and restarting");
    nvs_flash_erase();
    esp_restart();
}

/* Heartbeat status byte +15 == 1: 73200 says an update is available.
 * The original firmware started its OTA/content task here; the smarttoy
 * cloud module debounces repeated requests and re-checks the cloud. */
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

/* Socket.IO downlink updateProfileJson. The socket module has already stored
 * the JSON in NVS (smarttoy/profiles_json); nothing else is required for now. */
void OnSmarttoyProfile(const std::string& json) {
    ESP_LOGI(TAG, "smarttoy profile updated: %s", json.c_str());
}

/* Socket.IO downlink ssid + password: same effect as the original firmware's
 * wifi reconfiguration, using xiaozhi's SSID manager + station restart. */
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

    void InitializeSonix() {
        esp_err_t err = sonix_link_init();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "sonix_link_init failed: %s", esp_err_to_name(err));
            return;
        }
        sonix_callbacks_t cbs = {};
        cbs.on_activity = OnSonixActivity;
        cbs.on_factory_reset = OnSonixFactoryReset;
        cbs.on_update_available = OnSonixUpdateAvailable;
        sonix_set_callbacks(&cbs);
        sonix_start_tasks();

        smarttoy::Callbacks smart_cbs;
        smart_cbs.on_activity = OnSmarttoyActivity;
        smart_cbs.on_update_profile = OnSmarttoyProfile;
        smart_cbs.on_wifi_credentials = OnSmarttoyWifi;
        smarttoy::Init(smart_cbs);
        ESP_LOGI(TAG, "SNC73200 SPI link ready (no display, audio bridge via 0x4580/0x4581)");
    }

public:
    Snc73200Board() : WifiBoard(), boot_button_(BOOT_BUTTON_GPIO) {
        InitializeButtons();
        InitializeSonix();
    }

    /* Forward network events to the smarttoy cloud module (login / content
     * sync / Socket.IO reconnect) while keeping Application's callback. */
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
        static SonixAudioCodec audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE);
        return &audio_codec;
    }

    /* Intentionally do NOT override GetDisplay()/GetBacklight(): this board
     * has no LCD/OLED, so Board::GetDisplay() returns NoDisplay. */
};

DECLARE_BOARD(Snc73200Board);
