#include "tom_repeater.h"
#include "application.h"
#include "board.h"
#include "tom_idle_face.h"
#include "tom_spi_bridge.h"

#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <nvs.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#define TAG "TomRepeater"

namespace {
constexpr size_t kSampleRate      = 16000;
constexpr size_t kFrameSamples    = 320;    // 20ms @ 16kHz (exact 1 cycle of 50Hz!)
constexpr size_t kPreFrames       = 10;     // 200ms pre-roll
constexpr size_t kPreSamples      = kPreFrames * kFrameSamples;  // 3,200 samples
constexpr size_t kMaxRecSamples   = 96000;  // 6.0s @ 16kHz (192 KB PSRAM)
constexpr size_t kMinRecSamples   = 4800;   // 0.3s minimum utterance
constexpr int    kStartFrames     = 3;      // 60ms continuous above threshold to trigger
constexpr int    kEndSilentFrames = 30;     // 600ms silence to finish utterance
constexpr size_t kOutChunkSamples = 1600;   // 100ms resampled push chunk
constexpr float  kPitchRatio      = 1.50f;  // Classic Talking Tom 1.5x squeaky voice
}  // namespace

bool TomRepeater::IsOfflineAutoEnabled() {
    nvs_handle_t h = 0;
    uint8_t v = 0;
    if (nvs_open("tom_cfg", NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, "offline_rep", &v);
        nvs_close(h);
    }
    return v != 0;
}

void TomRepeater::SetOfflineAutoEnabled(bool en) {
    nvs_handle_t h = 0;
    if (nvs_open("tom_cfg", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "offline_rep", en ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
    ESP_LOGI(TAG, "Offline auto-repeater NVS flag set to %d", (int)en);
}

bool TomRepeater::Start() {
    if (active_.load()) {
        return true;
    }

    auto& bridge = TomSpiBridge::GetInstance();
    auto& face = TomIdleFace::GetInstance();
    if (face.IsActive() || face.IsSingEyeActive()) {
        face.Exit(true);
        for (int i = 0; i < 6 && bridge.IsLcdLiveMode(); ++i) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
    if (bridge.IsLcdLiveMode()) {
        ESP_LOGW(TAG, "Cannot start repeater while live LCD cast is active");
        return false;
    }

    stop_req_.store(false);
    active_.store(true);
    bridge.SetRepeaterActive(true);

    // Close any open AI server audio channel cleanly on the main loop and return to Idle
    auto& app = Application::GetInstance();
    app.CloseAudioChannel();

    BaseType_t ok = xTaskCreatePinnedToCore(
        TaskEntry, "tom_repeater", 4096, this, 4, &task_handle_, 0);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "Failed to create tom_repeater task!");
        active_.store(false);
        bridge.SetRepeaterActive(false);
        return false;
    }
    ESP_LOGI(TAG, "Offline Talking Tom Repeater started!");
    return true;
}

void TomRepeater::Stop() {
    if (!active_.load() && task_handle_ == nullptr) {
        return;
    }
    ESP_LOGI(TAG, "Stopping Offline Talking Tom Repeater...");
    stop_req_.store(true);
    for (int i = 0; i < 60 && task_handle_ != nullptr; ++i) {
        vTaskDelay(pdMS_TO_TICKS(15));
    }

    auto& bridge = TomSpiBridge::GetInstance();
    bridge.StopSpeakerStream();
    bridge.SetRepeaterActive(false);
    active_.store(false);

    // Restore natural living blink eyes and relaxed ears
    bridge.ExecuteCommand("SKIN:STOP");
    bridge.SendTomExt(0x03, 2);

    // Restore AI idle state & WakeNet cleanly on the Application main loop
    // （上游 xiaozhi 没有 Board::ShouldSuppressWakeWord；本板没有 cast/OTA 互斥，直接恢复 Idle+唤醒词）
    Application::GetInstance().Schedule([]() {
        auto& a = Application::GetInstance();
        if (a.GetDeviceState() != kDeviceStateWifiConfiguring) {
            a.SetDeviceState(kDeviceStateIdle);
            a.GetAudioService().EnableWakeWordDetection(true);
        }
    });
    ESP_LOGI(TAG, "Offline Talking Tom Repeater exited, AI & WakeNet restored");
}

void TomRepeater::TaskEntry(void* arg) {
    auto* self = static_cast<TomRepeater*>(arg);
    self->TaskLoop();
    self->task_handle_ = nullptr;
    self->active_.store(false);
    vTaskDelete(nullptr);
}

void TomRepeater::PlayPitchShifted(const int16_t* src, size_t count, float pitch_ratio) {
    if (!src || count < 64) return;

    // 1) Measure peak amplitude & apply safe normalization to -3 dBFS (~22500) without clipping
    int32_t peak = 0;
    for (size_t i = 0; i < count; ++i) {
        int32_t a = src[i] < 0 ? -static_cast<int32_t>(src[i]) : static_cast<int32_t>(src[i]);
        if (a > peak) peak = a;
    }
    if (peak < 320) {
        ESP_LOGI(TAG, "Repeater clip peak too low (%ld), ignoring", (long)peak);
        return;
    }
    float gain = std::clamp(22500.0f / static_cast<float>(peak), 0.5f, 4.5f);

    int16_t* chunk = static_cast<int16_t*>(
        heap_caps_malloc(kOutChunkSamples * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!chunk) return;

    const size_t out_len = static_cast<size_t>(static_cast<float>(count - 1) / pitch_ratio);
    const size_t fade_len = std::min<size_t>(160, out_len / 6);  // 10ms click-free fade-in/out
    auto& bridge = TomSpiBridge::GetInstance();

    // Perk ears & start streaming 16kHz pitch-shifted audio with Sonix hardware lip-sync ON!
    // Pushing at fixed 16kHz via ESP32 linear interpolation completely avoids Sonix 0x5362 rate-switch races!
    bridge.SendTomExt(0x03, 3);

    size_t out_idx = 0;
    while (out_idx < out_len && !stop_req_.load()) {
        size_t n = std::min(kOutChunkSamples, out_len - out_idx);
        for (size_t k = 0; k < n; ++k) {
            size_t j = out_idx + k;
            float pos = static_cast<float>(j) * pitch_ratio;
            size_t i0 = static_cast<size_t>(pos);
            if (i0 + 1 >= count) i0 = count - 2;
            float frac = pos - static_cast<float>(i0);
            float sample = (static_cast<float>(src[i0]) * (1.0f - frac) +
                            static_cast<float>(src[i0 + 1]) * frac) * gain;
            if (j < fade_len) {
                sample *= static_cast<float>(j) / static_cast<float>(fade_len);
            } else if (j + fade_len >= out_len) {
                sample *= static_cast<float>(out_len - 1 - j) / static_cast<float>(fade_len);
            }
            if (sample > 32767.0f) sample = 32767.0f;
            else if (sample < -32768.0f) sample = -32768.0f;
            chunk[k] = static_cast<int16_t>(sample);
        }

        size_t off = 0;
        while (off < n && !stop_req_.load()) {
            if (bridge.GetSpeakerQueued() > 14000) {
                vTaskDelay(pdMS_TO_TICKS(15));
                continue;
            }
            int pushed = bridge.PushSpeakerPcm(chunk + off, static_cast<int>(n - off), bridge.IsLipSyncEnabled());
            off += static_cast<size_t>(pushed);
            if (off < n) vTaskDelay(pdMS_TO_TICKS(10));
        }
        out_idx += n;
    }

    free(chunk);

    if (stop_req_.load()) {
        bridge.StopSpeakerStream();
        return;
    }

    rep_count_.fetch_add(1);
    ESP_LOGI(TAG, "Repeater played #%lu (in=%.2fs -> out=%.2fs, peak=%ld, gain=%.2fx)",
             (unsigned long)rep_count_.load(),
             static_cast<float>(count) / static_cast<float>(kSampleRate),
             static_cast<float>(out_len) / static_cast<float>(kSampleRate),
             (long)peak, gain);

    // Wait briefly (60ms) so at least 2 SPI exchanges update Sonix's spk_used/spk_active
    // before polling for complete hardware playback drain!
    vTaskDelay(pdMS_TO_TICKS(60));
    int64_t wait_deadline = esp_timer_get_time() + 5000000LL;
    while (!stop_req_.load() && esp_timer_get_time() < wait_deadline) {
        bridge.FlushMicPcm();
        if (bridge.GetSpeakerQueued() == 0 && !bridge.IsSonixSpeakerBusy()) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(25));
    }

    // Close jaw cleanly and show a fun pure-eye reaction (zero audio track, zero jaw twitch!)
    if (!stop_req_.load()) {
        bridge.ExecuteCommand("SPEAK_END");
        static const char* kPureEyeReacts[] = {"WINK", "LEFT_S", "RIGHT_S", "UP_S", "BLINK"};
        static const char* kSexyEyeReacts[] = {"SEXY_WINK", "SEXY_GLANCE_L", "SEXY_GLANCE_R", "SEXY_FLIRT", "SEXY_LOVE"};
        const char* pick = bridge.IsSexyDefaultEyes()
            ? kSexyEyeReacts[esp_random() % (sizeof(kSexyEyeReacts) / sizeof(kSexyEyeReacts[0]))]
            : kPureEyeReacts[esp_random() % (sizeof(kPureEyeReacts) / sizeof(kPureEyeReacts[0]))];
        char cmd[48];
        snprintf(cmd, sizeof(cmd), "animate(%s,1,0.0)", pick);
        bridge.SendSonixText(cmd);

        // [F2.4] Mandatory 450ms post-playback echo & reverb mute guard -> NEVER repeats itself!
        int64_t guard_until = esp_timer_get_time() + 450000LL;
        while (!stop_req_.load() && esp_timer_get_time() < guard_until) {
            bridge.FlushMicPcm();
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        bridge.SendSonixText(bridge.IsSexyDefaultEyes() ? "animate(SEXY_BLINK,1,0.0)" : "animate(PUPPY_EYES,1,0.0)");
        bridge.SendTomExt(0x03, 3);
    }
}

void TomRepeater::TaskLoop() {
    auto& app = Application::GetInstance();
    auto& bridge = TomSpiBridge::GetInstance();

    // Wait briefly for CloseAudioChannel -> Idle transition + HandleStateChangedEvent (max 900ms)
    for (int i = 0; i < 40 && !stop_req_.load(); ++i) {
        if (app.GetDeviceState() == kDeviceStateIdle) break;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (stop_req_.load()) return;
    vTaskDelay(pdMS_TO_TICKS(100));

    // [U5] Allocate all large audio buffers in PSRAM BEFORE disabling WakeWord/VoiceProcessing,
    // so an OOM failure never leaves wake word permanently disabled!
    int16_t* rec_buf = static_cast<int16_t*>(
        heap_caps_malloc(kMaxRecSamples * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    int16_t* pre_buf = static_cast<int16_t*>(
        heap_caps_malloc(kPreSamples * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    int16_t* frame = static_cast<int16_t*>(
        heap_caps_malloc(kFrameSamples * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    float* hum_tpl = static_cast<float*>(
        heap_caps_calloc(kFrameSamples, sizeof(float), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));

    if (!rec_buf || !pre_buf || !frame || !hum_tpl || stop_req_.load()) {
        if (!stop_req_.load()) {
            ESP_LOGE(TAG, "Failed to allocate PSRAM buffers for TomRepeater!");
        }
        free(rec_buf);
        free(pre_buf);
        free(frame);
        free(hum_tpl);
        bridge.SetRepeaterActive(false);
        return;
    }

    // Take exclusive ownership of Sonix mic DMA serialized on Application main loop
    // (guarantees ordering AFTER Idle's HandleStateChangedEvent re-enables wake word!)
    app.Schedule([]() {
        auto& a = Application::GetInstance();
        a.GetAudioService().EnableWakeWordDetection(false);
        a.GetAudioService().EnableVoiceProcessing(false);
    });
    vTaskDelay(pdMS_TO_TICKS(100));

    // Listening posture: puppy eyes + perked ears
    bridge.SendSonixText("animate(PUPPY_EYES,2,0.0)");
    bridge.SendTomExt(0x03, 3);
    bridge.FlushMicPcm();
    bridge.SetMicEnabled(true);

    // 2-stage 2nd-order Butterworth High-Pass Filter (fc=220Hz @ 16kHz), unity 1.0x gain (no clipping!)
    constexpr float b0 =  0.940737f;
    constexpr float b1 = -1.881475f;
    constexpr float b2 =  0.940737f;
    constexpr float a1 = -1.877960f;
    constexpr float a2 =  0.884990f;
    float s1_x1 = 0.0f, s1_x2 = 0.0f, s1_y1 = 0.0f, s1_y2 = 0.0f;
    float s2_x1 = 0.0f, s2_x2 = 0.0f, s2_y1 = 0.0f, s2_y2 = 0.0f;

    float floor_rms = 160.0f;
    float last_frame_rms = 0.0f;
    int warmup_frames = 15;  // 300ms initial hum/floor settle
    bool recording = false;
    size_t rec_len = 0;
    size_t pre_write_frame = 0;
    size_t pre_filled_frames = 0;
    int speech_frames = 0;
    int silence_frames = 0;
    int64_t last_mic_keepalive_us = esp_timer_get_time();

    while (!stop_req_.load()) {
        // Belt-and-suspenders keepalive against any external audio power timeout or wake re-enable
        int64_t now_us = esp_timer_get_time();
        if (now_us - last_mic_keepalive_us >= 2000000LL) {
            last_mic_keepalive_us = now_us;
            if (app.GetAudioService().IsWakeWordRunning()) {
                app.GetAudioService().EnableWakeWordDetection(false);
            }
            if (!bridge.IsMicEnabled()) {
                bridge.SetMicEnabled(true);
            }
        }

        // Wait for one 20ms frame (320 samples) from Sonix mic ring
        if (bridge.GetMicAvailable() < kFrameSamples) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        int got = bridge.ReadMicPcm(frame, kFrameSamples);
        if (got < static_cast<int>(kFrameSamples)) {
            continue;
        }

        // 50Hz synchronous hum cancellation + 220Hz HPF (unity gain -> clean playback!)
        bool update_hum = (!recording && last_frame_rms < std::max(500.0f, floor_rms * 2.2f));
        double sum_sq = 0.0;
        for (size_t i = 0; i < kFrameSamples; ++i) {
            float raw_x = static_cast<float>(frame[i]);
            float c = raw_x - hum_tpl[i];
            if (update_hum) {
                hum_tpl[i] = hum_tpl[i] * 0.86f + raw_x * 0.14f;
            } else {
                hum_tpl[i] = hum_tpl[i] * 0.99f + raw_x * 0.01f;
            }
            float y1 = b0 * c + b1 * s1_x1 + b2 * s1_x2 - a1 * s1_y1 - a2 * s1_y2;
            s1_x2 = s1_x1; s1_x1 = c; s1_y2 = s1_y1; s1_y1 = y1;
            float y2 = b0 * y1 + b1 * s2_x1 + b2 * s2_x2 - a1 * s2_y1 - a2 * s2_y2;
            s2_x2 = s2_x1; s2_x1 = y1; s2_y2 = s2_y1; s2_y1 = y2;

            if (y2 > 32767.0f) y2 = 32767.0f;
            else if (y2 < -32768.0f) y2 = -32768.0f;
            frame[i] = static_cast<int16_t>(y2);
            sum_sq += static_cast<double>(y2) * static_cast<double>(y2);
        }
        float rms = static_cast<float>(sqrt(sum_sq / static_cast<double>(kFrameSamples)));
        last_frame_rms = rms;

        if (warmup_frames > 0) {
            floor_rms = floor_rms * 0.80f + rms * 0.20f;
            floor_rms = std::clamp(floor_rms, 40.0f, 1200.0f);
            warmup_frames--;
            continue;
        }

        if (!recording) {
            // Store frame in 200ms circular pre-roll buffer
            memcpy(pre_buf + pre_write_frame * kFrameSamples, frame, kFrameSamples * sizeof(int16_t));
            pre_write_frame = (pre_write_frame + 1) % kPreFrames;
            if (pre_filled_frames < kPreFrames) pre_filled_frames++;

            float start_th = std::max(400.0f, floor_rms * 3.0f);
            if (rms >= start_th) {
                if (++speech_frames >= kStartFrames) {
                    recording = true;
                    rec_len = 0;
                    silence_frames = 0;
                    // Copy pre-roll chronologically so the very first syllable is preserved!
                    size_t start_slot = (pre_filled_frames == kPreFrames) ? pre_write_frame : 0;
                    for (size_t f = 0; f < pre_filled_frames; ++f) {
                        size_t slot = (start_slot + f) % kPreFrames;
                        memcpy(rec_buf + rec_len, pre_buf + slot * kFrameSamples,
                               kFrameSamples * sizeof(int16_t));
                        rec_len += kFrameSamples;
                    }
                    ESP_LOGI(TAG, "Repeater VAD triggered (rms=%.0f, floor=%.0f, th=%.0f)",
                             rms, floor_rms, start_th);
                }
            } else {
                speech_frames = 0;
                // Update noise floor only on confirmed non-speech frames
                if (rms < floor_rms) {
                    floor_rms = floor_rms * 0.85f + rms * 0.15f;
                } else {
                    floor_rms = floor_rms * 0.96f + rms * 0.04f;
                }
                floor_rms = std::clamp(floor_rms, 40.0f, 1200.0f);
            }
        } else {
            // Append live speech frame up to 6.0s cap
            if (rec_len + kFrameSamples <= kMaxRecSamples) {
                memcpy(rec_buf + rec_len, frame, kFrameSamples * sizeof(int16_t));
                rec_len += kFrameSamples;
            }
            float cont_th = std::max(260.0f, floor_rms * 2.0f);
            if (rms < cont_th) {
                silence_frames++;
            } else {
                silence_frames = 0;
            }

            if (silence_frames >= kEndSilentFrames || rec_len >= kMaxRecSamples) {
                recording = false;
                // Trim excess trailing silence (keep ~80ms natural tail)
                if (silence_frames > 4) {
                    size_t trim = static_cast<size_t>(silence_frames - 4) * kFrameSamples;
                    if (rec_len > trim) rec_len -= trim;
                    else rec_len = 0;
                }

                if (rec_len >= kMinRecSamples) {
                    PlayPitchShifted(rec_buf, rec_len, kPitchRatio);
                } else {
                    ESP_LOGD(TAG, "Repeater discarded short sound (%u samples)", (unsigned)rec_len);
                }

                // Reset VAD & pre-roll completely after playback + 450ms echo guard
                rec_len = 0;
                speech_frames = 0;
                silence_frames = 0;
                pre_write_frame = 0;
                pre_filled_frames = 0;
                warmup_frames = 10;  // 200ms fresh settle after echo guard
                s1_x1 = s1_x2 = s1_y1 = s1_y2 = 0.0f;
                s2_x1 = s2_x2 = s2_y1 = s2_y2 = 0.0f;
            }
        }
    }

    free(rec_buf);
    free(pre_buf);
    free(frame);
    free(hum_tpl);
}
