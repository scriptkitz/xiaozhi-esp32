#include "tom_spi_audio_codec.h"
#include "application.h"
#include "board.h"
#include "tom_spi_bridge.h"
#include "tom_idle_face.h"

#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <algorithm>
#include <cmath>
#include <cstring>

#define TAG "TomSpiAudio"

TomSpiAudioCodec::TomSpiAudioCodec() {
    duplex_ = true;
    input_reference_ = false;
    input_sample_rate_ = 16000;
    output_sample_rate_ = 16000;
    input_channels_ = 1;
    output_channels_ = 1;
    output_volume_ = 85;
}

void TomSpiAudioCodec::Start() {
    AudioCodec::Start();
    TomSpiBridge::GetInstance().Initialize();
    ESP_LOGI(TAG, "TomSpiAudioCodec started (16kHz mono internal SPI -> Sonix SNAUD01)");
}

void TomSpiAudioCodec::SetOutputVolume(int volume) {
    const int v = std::clamp(volume, 0, 100);
    AudioCodec::SetOutputVolume(v);
    TomSpiBridge::GetInstance().ExecuteCommand("VOL:" + std::to_string(v));
}

void TomSpiAudioCodec::EnableInput(bool enable) {
    if (enable == input_enabled_) return;
    AudioCodec::EnableInput(enable);
    // [F2.1] Do NOT turn off Sonix mic DMA while offline repeater owns the microphone
    // (AudioService's audio_power_timer_ fires EnableInput(false) after idle timeout!)
    if (!enable && TomSpiBridge::GetInstance().IsRepeaterActive()) {
        return;
    }
    TomSpiBridge::GetInstance().SetMicEnabled(enable);
}

void TomSpiAudioCodec::EnableOutput(bool enable) {
    if (enable == output_enabled_) return;
    AudioCodec::EnableOutput(enable);
    spk_playing_.store(enable);
    // NOTE: Do NOT set last_tx_us_ here and do NOT gate Read() on spk_playing_,
    // because AudioService keeps output_enabled_=true forever in duplex mode!
}

int TomSpiAudioCodec::Read(int16_t* dest, int samples) {
    if (!dest || samples <= 0) return 0;

    auto& bridge = TomSpiBridge::GetInstance();
    int64_t now = esp_timer_get_time();

    // [A1-4 + D2 + exact TTS/popup split] Real hardware speaker-tail echo guard:
    // popup.ogg is 480ms (7,680 samples), so distinguish TTS vs listening beep by exact state!
    // - Real TTS (last_tx_was_tts_ == true): full Sonix speaker-tail guard (+350ms room reverb, cap 4.0s) -> ZERO self-talk even after long stories!
    // - Listening beep (last_tx_was_tts_ == false): short 220ms beep guard ONLY -> user's first word after "嘟" is NEVER swallowed!
    static int64_t spk_idle_since = 0;
    bool spk_busy = bridge.GetSpeakerQueued() > 0 || bridge.IsSonixSpeakerBusy();
    if (spk_busy) {
        spk_idle_since = 0;
    } else if (spk_idle_since == 0) {
        spk_idle_since = now;
    }

    int64_t lt = last_tx_us_.load();
    bool is_tts = last_tx_was_tts_.load();
    int64_t guard_us = is_tts ? 290000LL : 220000LL;
    bool time_guard = (lt > 0 && (now - lt < guard_us));
    bool tail_guard = is_tts && lt > 0 && (now - lt < 4000000LL) &&
                      (spk_busy || (now - spk_idle_since < 350000LL));

    if (time_guard || tail_guard) {
        bridge.FlushMicPcm();
        memset(dest, 0, (size_t)samples * sizeof(int16_t));
        vTaskDelay(pdMS_TO_TICKS(std::max(1, samples / 16)));
        return samples;
    }

    // Drop only truly huge stale backlog (>750ms)
    if (bridge.GetMicAvailable() > 12000) {
        bridge.FlushMicPcm();
        bridge.IncMicFlushes();
    }

    // Wait up to frame_ms + 55ms for live 16kHz PCM from Sonix SNAUD01 onboard mic
    // (NOTE: CONFIG_FREERTOS_HZ=100 so vTaskDelay(1) = 10ms)
    int64_t deadline = now + ((int64_t)samples * 1000000LL / 16000LL) + 55000LL;
    bool waited = false;
    while ((int)bridge.GetMicAvailable() < samples && esp_timer_get_time() < deadline) {
        vTaskDelay(1);
        waited = true;
    }

    int got = bridge.ReadMicPcm(dest, samples);

    // Stage 1: Exact 50.000 Hz (320-sample @ 16kHz) synchronous periodic hum canceller!
    // Eliminates 50/100/150/200/250/350/400/450/550/650Hz USB-charger AC harmonics simultaneously
    // while freezing adaptation during strong voice bursts so human speech is 100% untouched.
    static float hum_tpl[320] = {0.0f};
    static int hum_pos = 0;
    static float post_floor_rms = 140.0f;
    static float gate_gain = 1.0f;

    // Stage 2: 2-stage 2nd-order Butterworth High-Pass Filter (fc=220Hz @ 16kHz) + 2.0x (+6dB) voice gain
    constexpr float b0 =  0.940737f;
    constexpr float b1 = -1.881475f;
    constexpr float b2 =  0.940737f;
    constexpr float a1 = -1.877960f;
    constexpr float a2 =  0.884990f;
    static float s1_x1 = 0.0f, s1_x2 = 0.0f, s1_y1 = 0.0f, s1_y2 = 0.0f;
    static float s2_x1 = 0.0f, s2_x2 = 0.0f, s2_y1 = 0.0f, s2_y2 = 0.0f;

    // Fast check if this frame is steady background vs strong speech burst
    // Always adapt 50Hz hum template cleanly at 0.14 unless active loud voice (>2.4x floor) is speaking!
    // [v1.8.13.2] State-aware wake sensitivity:
    // - In Idle (wake word listening): keep post_floor_rms calibrated at 2.0x reference scale, but feed
    //   full-detail 3.0x voice directly to WakeNet9 with NO 0.18x downward expander gate chopping soft speech!
    // - In Listening/Speaking: keep exact 2.0x gain + downward expander gate for clean server VAD & zero self-talk.
    const bool idle_wake = (Application::GetInstance().GetDeviceState() == kDeviceStateIdle);
    static float last_frame_rms = 0.0f;
    bool update_hum = (last_frame_rms < std::max(550.0f, post_floor_rms * 2.4f));
    double sum_sq = 0.0;
    for (int i = 0; i < got; ++i) {
        float raw_x = static_cast<float>(dest[i]);
        float c = raw_x - hum_tpl[hum_pos];
        if (update_hum) {
            hum_tpl[hum_pos] = hum_tpl[hum_pos] * 0.86f + raw_x * 0.14f;
        } else {
            // Very slow tracking during loud speech so grid phase never drifts
            hum_tpl[hum_pos] = hum_tpl[hum_pos] * 0.985f + raw_x * 0.015f;
        }
        if (++hum_pos >= 320) hum_pos = 0;

        float y1 = b0 * c + b1 * s1_x1 + b2 * s1_x2 - a1 * s1_y1 - a2 * s1_y2;
        s1_x2 = s1_x1; s1_x1 = c; s1_y2 = s1_y1; s1_y1 = y1;
        float y2 = b0 * y1 + b1 * s2_x1 + b2 * s2_x2 - a1 * s2_y1 - a2 * s2_y2;
        s2_x2 = s2_x1; s2_x1 = y1; s2_y2 = s2_y1; s2_y1 = y2;

        float base = y2 * 2.0f;
        float out = idle_wake ? (base * 1.5f) : base;
        if (out > 32767.0f) out = 32767.0f;
        else if (out < -32768.0f) out = -32768.0f;
        dest[i] = static_cast<int16_t>(out);
        sum_sq += (double)base * (double)base;
    }

    if (got > 0) {
        float frame_rms = static_cast<float>(sqrt(sum_sq / (double)got));
        last_frame_rms = frame_rms;
        // Minimum-statistics adaptive noise floor at consistent 2.0x reference scale
        static float win_min_rms = 9999.0f;
        static int win_cnt = 0;
        if (frame_rms < win_min_rms) win_min_rms = frame_rms;
        if (frame_rms < post_floor_rms) {
            post_floor_rms = post_floor_rms * 0.85f + frame_rms * 0.15f;
        }
        if (++win_cnt >= 35) {  // every ~350ms
            post_floor_rms = post_floor_rms * 0.55f + win_min_rms * 0.45f;
            win_min_rms = 9999.0f;
            win_cnt = 0;
        }
        post_floor_rms = std::clamp(post_floor_rms, 55.0f, 950.0f);

        if (idle_wake) {
            // Pass un-gated 3.0x audio straight into WakeNet9 so soft/far wake words are never crushed!
            gate_gain = 1.0f;
            bridge.SetMicCleanRms(static_cast<int>(frame_rms * 1.5f));
        } else {
            // Smooth downward expander ONLY during active chat (clean server VAD, zero self-talk)
            float thresh = std::max(210.0f, post_floor_rms * 1.75f);
            float target_gain = (frame_rms >= thresh) ? 1.0f : 0.18f;
            if (target_gain > gate_gain) {
                gate_gain = 1.0f;  // Instant attack: never clip voice onset!
            } else {
                gate_gain = gate_gain * 0.78f + target_gain * 0.22f;  // Gentle ~60ms release
            }

            if (gate_gain < 0.99f) {
                double out_sq = 0.0;
                for (int i = 0; i < got; ++i) {
                    float s = static_cast<float>(dest[i]) * gate_gain;
                    dest[i] = static_cast<int16_t>(s);
                    out_sq += (double)s * (double)s;
                }
                bridge.SetMicCleanRms(static_cast<int>(sqrt(out_sq / (double)got)));
            } else {
                bridge.SetMicCleanRms(static_cast<int>(frame_rms));
            }
        }
        bridge.AddMicReadSamples(static_cast<uint32_t>(got));
    }

    if (got < samples) {
        memset(dest + got, 0, (size_t)(samples - got) * sizeof(int16_t));
    }
    // Only yield if we somehow ran 12 consecutive non-waiting reads (prevents WDT without slowing 16kHz!)
    static int s_no_wait_streak = 0;
    if (waited) {
        s_no_wait_streak = 0;
    } else if (++s_no_wait_streak >= 12) {
        s_no_wait_streak = 0;
        vTaskDelay(1);
    }
    return samples;
}

int TomSpiAudioCodec::Write(const int16_t* data, int samples) {
    if (!data || samples <= 0) return 0;
    int64_t now = esp_timer_get_time();
    // Track utterance burst length so short listening beeps use shorter echo guard than full TTS speech
    int64_t prev_tx = last_tx_us_.load();
    if (prev_tx == 0 || (now - prev_tx > 350000LL)) {
        tx_burst_samples_.store(samples);
    } else {
        tx_burst_samples_.fetch_add(samples);
    }

    // [v1.3.1 DIAG] Detect mid-utterance feed starvation (decoder/network could not keep real time)
    // (240ms pre-fill lead is intentional; only a gap LONGER than the lead truly empties the speaker)
    if (next_tx_us_ != 0) {
        int64_t behind = now - next_tx_us_;
        if (behind > 240000LL && behind <= 2000000LL) {
            TomSpiBridge::GetInstance().NoteTtsUnderrun();
            ESP_LOGW(TAG, "DIAG TTS feed underrun: %lld ms behind real-time", behind / 1000LL);
        }
    }
    last_tx_us_.store(now);

    auto& bridge = TomSpiBridge::GetInstance();
    // 唱歌眼（Radiant Starlight Stage）音频电平：只在 TomIdleFace arm 时统计（stride-8 均值）
    TomIdleFace::GetInstance().FeedOutputPcmLevel(data, static_cast<size_t>(samples));
    // The App and live video controls also change volume, bypassing AudioCodec.
    if (bridge.GetHardwareVolume() == 0) {
        vTaskDelay(pdMS_TO_TICKS(std::max(1, samples / 16)));
        return samples;
    }

    bool is_tts = (Application::GetInstance().GetDeviceState() == kDeviceStateSpeaking);
    // Disable hardware lip-sync when the user turned it off.
    bool hw_lip = is_tts && bridge.IsLipSyncEnabled();
    last_tx_was_tts_.store(is_tts);
    int offset = 0;
    int64_t push_t0 = esp_timer_get_time();
    while (offset < samples) {
        // [B2] Sonix TOMX v3.1 hardware native lip-sync (0ms A/V skew, full 65..235 @ speed 10,
        // auto-closes on silence_ticks==8 right when speaker actually finishes; disabled on popup beep or mouth lock!)
        int pushed = bridge.PushSpeakerPcm(data + offset, samples - offset, hw_lip);
        offset += pushed;
        if (offset < samples) {
            // [U4] Bounded push wait (1500ms) so AudioOutputTask never deadlocks if Sonix SPI stops clocking
            if (esp_timer_get_time() - push_t0 > 1500000LL) {
                ESP_LOGW(TAG, "PushSpeakerPcm timeout (sonix_link=%d), dropping %d samples",
                         bridge.IsSonixLinkOk() ? 1 : 0, samples - offset);
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }

    // Real-time monotonic pacing with 240ms pre-fill lead (160ms Sonix ring cushion + 80ms HW DMA):
    // Completely absorbs Wi-Fi/Opus jitter and Sonix SPI bursts -> zero voice chat stutter!
    now = esp_timer_get_time();
    if (now - next_tx_us_ > 320000LL || next_tx_us_ == 0) {
        next_tx_us_ = now - 240000LL;
    }
    next_tx_us_ += (int64_t)samples * 1000000LL / 16000LL;
    int64_t sleep_us = next_tx_us_ - now;
    if (sleep_us > 2000LL) {
        vTaskDelay(pdMS_TO_TICKS((uint32_t)(sleep_us / 1000LL)));
    }
    last_tx_us_.store(esp_timer_get_time());
    return samples;
}
