#include "wifi_board.h"
#include "sonix_audio_codec.h"
#include "sonix_link.h"
#include "application.h"
#include "button.h"
#include "config.h"

#include <esp_log.h>
#include <esp_system.h>
#include <nvs_flash.h>

#define TAG "Snc73200Board"

namespace {

/* 73200 -> ESP32 downlink command (0x4530): "<channel><text>".
 * Original firmware ran these through its script/activity engine; for now
 * log them so the SPI link behaviour stays observable. */
void OnSonixActivity(int ch, const char* text) {
    ESP_LOGI(TAG, "73200 activity ch=%d: %s", ch, text);
}

/* 0x6464: 73200 asks ESP32 to restore factory defaults. */
void OnSonixFactoryReset() {
    ESP_LOGW(TAG, "73200 requested factory reset: erasing NVS and restarting");
    nvs_flash_erase();
    esp_restart();
}

/* Heartbeat status byte +15 == 1: 73200 says an update is available.
 * The original firmware started its OTA/content task here. */
void OnSonixUpdateAvailable() {
    ESP_LOGW(TAG, "73200 reports update available (cloud update task hook)");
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
        ESP_LOGI(TAG, "SNC73200 SPI link ready (no display, audio bridge via 0x4580/0x4581)");
    }

public:
    Snc73200Board() : WifiBoard(), boot_button_(BOOT_BUTTON_GPIO) {
        InitializeButtons();
        InitializeSonix();
    }

    AudioCodec* GetAudioCodec() override {
        static SonixAudioCodec audio_codec(AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE);
        return &audio_codec;
    }

    /* Intentionally do NOT override GetDisplay()/GetBacklight(): this board
     * has no LCD/OLED, so Board::GetDisplay() returns NoDisplay. */
};

DECLARE_BOARD(Snc73200Board);
