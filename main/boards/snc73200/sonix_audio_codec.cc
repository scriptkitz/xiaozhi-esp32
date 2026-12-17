#include "sonix_audio_codec.h"
#include "sonix_link.h"

#include <algorithm>
#include <cstring>
#include <esp_err.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>

#define TAG "SonixAudioCodec"

namespace {
constexpr uint32_t kMicRingBytes = 16 * 1024;   // ~0.5 s @ 16 kHz mono s16
constexpr uint32_t kOutRingBytes = 16 * 1024;   // ~0.5 s @ 16 kHz mono s16
constexpr uint32_t kXferPeriodMs = 30;          // keepalive / pacing period
constexpr int kReadTimeoutMs = 150;
constexpr int kWriteTimeoutMs = 500;
constexpr int kPumpTaskStack = 4096;
}  // namespace

SonixAudioCodec::SonixAudioCodec(int input_sample_rate, int output_sample_rate) {
    duplex_ = true;
    input_reference_ = false;
    input_channels_ = 1;
    output_channels_ = 1;
    input_sample_rate_ = input_sample_rate;
    output_sample_rate_ = output_sample_rate;
}

SonixAudioCodec::~SonixAudioCodec() {
    running_.store(false);
    vTaskDelay(pdMS_TO_TICKS(kXferPeriodMs + 10));
    if (pump_task_ == nullptr) {
        FreeRing(mic_ring_);
        FreeRing(out_ring_);
        if (down_buf_) {
            heap_caps_free(down_buf_);
            down_buf_ = nullptr;
        }
        if (up_buf_) {
            heap_caps_free(up_buf_);
            up_buf_ = nullptr;
        }
    }
    if (mic_sem_) {
        vSemaphoreDelete(mic_sem_);
        mic_sem_ = nullptr;
    }
}

bool SonixAudioCodec::InitRing(Ring& ring, uint32_t cap) {
    /* ESP32-WROVER-E has 8 MB PSRAM: keep the 32 KB PCM rings out of internal
     * RAM when PSRAM is available; fall back to internal RAM otherwise. */
    ring.buf = static_cast<uint8_t*>(heap_caps_malloc(cap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!ring.buf) {
        ring.buf = static_cast<uint8_t*>(heap_caps_malloc(cap, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    }
    if (!ring.buf) {
        ESP_LOGE(TAG, "ring alloc failed (%u bytes)", static_cast<unsigned>(cap));
        return false;
    }
    ring.cap = cap;
    ring.head = ring.tail = ring.used = 0;
    ring.lock = xSemaphoreCreateMutex();
    if (!ring.lock) {
        heap_caps_free(ring.buf);
        ring.buf = nullptr;
        return false;
    }
    return true;
}

void SonixAudioCodec::FreeRing(Ring& ring) {
    if (ring.lock) {
        vSemaphoreDelete(ring.lock);
        ring.lock = nullptr;
    }
    if (ring.buf) {
        heap_caps_free(ring.buf);
        ring.buf = nullptr;
    }
    ring.cap = ring.head = ring.tail = ring.used = 0;
}

uint32_t SonixAudioCodec::RingWrite(Ring& ring, const uint8_t* data, uint32_t len, bool drop_oldest) {
    if (!ring.buf || !ring.lock || !data || len == 0) {
        return 0;
    }
    xSemaphoreTake(ring.lock, portMAX_DELAY);
    if (len > ring.cap) {
        data += len - ring.cap;
        len = ring.cap;
    }
    if (drop_oldest && ring.used + len > ring.cap) {
        uint32_t drop = ring.used + len - ring.cap;
        ring.tail = (ring.tail + drop) % ring.cap;
        ring.used -= drop;
    }
    uint32_t space = ring.cap - ring.used;
    uint32_t n = std::min(len, space);
    if (n > 0) {
        uint32_t first = std::min(n, ring.cap - ring.head);
        memcpy(ring.buf + ring.head, data, first);
        if (n > first) {
            memcpy(ring.buf, data + first, n - first);
        }
        ring.head = (ring.head + n) % ring.cap;
        ring.used += n;
    }
    xSemaphoreGive(ring.lock);
    return n;
}

uint32_t SonixAudioCodec::RingRead(Ring& ring, uint8_t* out, uint32_t len) {
    if (!ring.buf || !ring.lock || !out || len == 0) {
        return 0;
    }
    xSemaphoreTake(ring.lock, portMAX_DELAY);
    uint32_t n = std::min(len, ring.used);
    if (n > 0) {
        uint32_t first = std::min(n, ring.cap - ring.tail);
        memcpy(out, ring.buf + ring.tail, first);
        if (n > first) {
            memcpy(out + first, ring.buf, n - first);
        }
        ring.tail = (ring.tail + n) % ring.cap;
        ring.used -= n;
    }
    xSemaphoreGive(ring.lock);
    return n;
}

void SonixAudioCodec::RingClear(Ring& ring) {
    if (!ring.buf || !ring.lock) {
        return;
    }
    xSemaphoreTake(ring.lock, portMAX_DELAY);
    ring.head = ring.tail = ring.used = 0;
    xSemaphoreGive(ring.lock);
}

void SonixAudioCodec::PushMic(const uint8_t* data, uint32_t len) {
    if (!mic_ring_.buf || !mic_sem_ || !data || len == 0) {
        return;
    }
    uint32_t written = RingWrite(mic_ring_, data, len, true);
    if (written > 0) {
        xSemaphoreGive(mic_sem_);
    }
}

void SonixAudioCodec::Start() {
    AudioCodec::Start();
    if (running_.load()) {
        return;
    }

    if (!mic_ring_.buf && !InitRing(mic_ring_, kMicRingBytes)) {
        return;
    }
    if (!out_ring_.buf && !InitRing(out_ring_, kOutRingBytes)) {
        FreeRing(mic_ring_);
        mic_ring_ = Ring{};
        return;
    }
    if (!down_buf_) {
        down_buf_ = static_cast<uint8_t*>(heap_caps_malloc(SONIX_AUDIO_FRAME_MAX,
                                                           MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    }
    if (!up_buf_) {
        up_buf_ = static_cast<uint8_t*>(heap_caps_malloc(SONIX_AUDIO_FRAME_MAX,
                                                         MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    }
    if (!mic_sem_) {
        mic_sem_ = xSemaphoreCreateBinary();
    }
    if (!down_buf_ || !up_buf_ || !mic_sem_) {
        ESP_LOGE(TAG, "audio buffer/semaphore alloc failed; stay degraded");
        FreeRing(mic_ring_);
        FreeRing(out_ring_);
        mic_ring_ = Ring{};
        out_ring_ = Ring{};
        return;
    }

    esp_err_t err = sonix_link_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "sonix_link_init failed: %s", esp_err_to_name(err));
    }

    running_.store(true);
    BaseType_t ok = xTaskCreatePinnedToCore(PumpTaskEntry, "sonix_pump", kPumpTaskStack,
                                            this, 6, &pump_task_, 0);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "failed to create sonix_pump task");
        running_.store(false);
        pump_task_ = nullptr;
    }
}

void SonixAudioCodec::SetOutputVolume(int volume) {
    volume = std::clamp(volume, 0, 100);
    AudioCodec::SetOutputVolume(volume);
}

void SonixAudioCodec::EnableInput(bool enable) {
    if (enable == input_enabled_) {
        return;
    }
    AudioCodec::EnableInput(enable);
    if (!enable) {
        RingClear(mic_ring_);
    }
}

void SonixAudioCodec::EnableOutput(bool enable) {
    if (enable == output_enabled_) {
        return;
    }
    AudioCodec::EnableOutput(enable);
    if (!enable) {
        RingClear(out_ring_);
        flush_out_.store(true);
    }
}

int SonixAudioCodec::Read(int16_t* dest, int samples) {
    if (!dest || samples <= 0) {
        return 0;
    }
    uint32_t need = static_cast<uint32_t>(samples) * sizeof(int16_t);
    uint8_t* out = reinterpret_cast<uint8_t*>(dest);
    if (!running_.load() || !mic_ring_.buf) {
        memset(out, 0, need);
        return samples;
    }

    uint32_t got = 0;
    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(kReadTimeoutMs);
    while (got < need) {
        got += RingRead(mic_ring_, out + got, need - got);
        if (got >= need) {
            break;
        }
        TickType_t now = xTaskGetTickCount();
        if (now >= deadline) {
            break;
        }
        if (mic_sem_) {
            xSemaphoreTake(mic_sem_, deadline - now);
        } else {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
    if (got < need) {
        /* Underrun/timeout: return silence rather than 0 so the audio input
         * pipeline keeps its cadence (VAD sees silence, not a stalled task). */
        memset(out + got, 0, need - got);
    }
    return samples;
}

int SonixAudioCodec::Write(const int16_t* data, int samples) {
    if (!data || samples <= 0) {
        return 0;
    }
    if (!output_enabled_ || !out_ring_.buf || !out_ring_.lock) {
        return samples;
    }

    const uint32_t bytes = static_cast<uint32_t>(samples) * sizeof(int16_t);
    const int vol = output_volume_;
    int64_t deadline = esp_timer_get_time() + static_cast<int64_t>(kWriteTimeoutMs) * 1000;

    /* Pace playback by waiting until the ring has room for the whole block.
     * PumpTask drains at 16 kHz; if the SPI bridge is dead we time out and
     * drop instead of stalling the xiaozhi output task forever. */
    for (;;) {
        uint32_t free_bytes = 0;
        xSemaphoreTake(out_ring_.lock, portMAX_DELAY);
        free_bytes = out_ring_.cap - out_ring_.used;
        if (free_bytes >= bytes) {
            uint8_t* dst = out_ring_.buf;
            uint32_t cap = out_ring_.cap;
            uint32_t head = out_ring_.head;
            for (int i = 0; i < samples; ++i) {
                int32_t s = data[i];
                if (vol < 100) {
                    s = s * vol / 100;
                }
                if (s > 32767) {
                    s = 32767;
                } else if (s < -32768) {
                    s = -32768;
                }
                int16_t v = static_cast<int16_t>(s);
                dst[head] = static_cast<uint8_t>(v & 0xFF);
                head = (head + 1) % cap;
                dst[head] = static_cast<uint8_t>((v >> 8) & 0xFF);
                head = (head + 1) % cap;
            }
            out_ring_.head = head;
            out_ring_.used += bytes;
            xSemaphoreGive(out_ring_.lock);
            return samples;
        }
        xSemaphoreGive(out_ring_.lock);

        if (esp_timer_get_time() >= deadline) {
            ESP_LOGW(TAG, "output ring full (no SPI drain?); dropping %d samples", samples);
            return samples;
        }
        vTaskDelay(pdMS_TO_TICKS(3));
    }
}

void SonixAudioCodec::PumpTaskEntry(void* arg) {
    static_cast<SonixAudioCodec*>(arg)->PumpTask();
}

void SonixAudioCodec::PumpTask() {
    /* Probe audio_svc asynchronously so boot never blocks on the SPI link. */
    sonix_audio_stat_t st = {};
    esp_err_t cerr = sonix_audio_ctrl(SONIX_AUDIO_CTRL_START, 0, &st);
    if (cerr == ESP_OK && st.result == 0) {
        ESP_LOGI(TAG, "73200 audio_svc started (mic=%u out=%u blocks=%u)",
                 st.mic_fill, st.out_fill, static_cast<unsigned>(st.mic_blocks));
    } else {
        ESP_LOGW(TAG, "73200 audio_svc not ready (%s, result=%u); audio degraded",
                 esp_err_to_name(cerr), st.result);
    }

    uint16_t seq = seq_;
    uint32_t frames = 0;
    uint32_t errors = 0;
    int64_t last_us = esp_timer_get_time();
    int64_t last_tx_us = 0;
    /* Allow one initial burst (~128 ms) so TTS starts promptly, then pace at 32 KB/s (16k mono s16). */
    int32_t budget_bytes = SONIX_AUDIO_FRAME_MAX;
    const int32_t budget_cap = SONIX_AUDIO_FRAME_MAX * 2;

    while (running_.load()) {
        int64_t now_us = esp_timer_get_time();
        int64_t dt_us = now_us - last_us;
        last_us = now_us;
        if (dt_us > 0) {
            budget_bytes += static_cast<int32_t>(dt_us * (SONIX_AUDIO_OUT_RATE * 2) / 1000000);
            if (budget_bytes > budget_cap) {
                budget_bytes = budget_cap;
            }
        }

        if (flush_out_.exchange(false)) {
            RingClear(out_ring_);
        }

        uint16_t dlen = 0;
        if (output_enabled_ && out_ring_.buf && budget_bytes >= 4) {
            uint32_t avail = 0;
            xSemaphoreTake(out_ring_.lock, portMAX_DELAY);
            avail = out_ring_.used;
            xSemaphoreGive(out_ring_.lock);
            if (avail >= 4) {
                uint32_t want = std::min<uint32_t>(avail, static_cast<uint32_t>(budget_bytes));
                want = std::min<uint32_t>(want, SONIX_AUDIO_FRAME_MAX) & ~3u;
                if (want >= 4) {
                    dlen = static_cast<uint16_t>(RingRead(out_ring_, down_buf_, want));
                    budget_bytes -= dlen;
                }
            }
        }

        /* Send when we have a meaningful chunk, or every 30 ms for keepalive/MIC. */
        if (dlen < 1920 && (now_us - last_tx_us) < static_cast<int64_t>(kXferPeriodMs) * 1000) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        uint16_t flags = SONIX_AUDIO_FLAG_STREAM_ON;
        if (!input_enabled_) {
            flags |= SONIX_AUDIO_FLAG_MUTE_MIC;
        }
        if (!output_enabled_) {
            flags |= SONIX_AUDIO_FLAG_FLUSH_OUT;
        }

        uint16_t ulen = 0;
        uint16_t status = 0;
        esp_err_t err = sonix_audio_xfer(seq++, flags, dlen ? down_buf_ : nullptr, dlen,
                                         up_buf_, SONIX_AUDIO_FRAME_MAX, &ulen, &status);
        last_tx_us = esp_timer_get_time();

        if (err == ESP_OK) {
            ++frames;
            tx_frames_ = frames;
            tx_errors_ = errors;
            if (input_enabled_ && ulen > 0) {
                PushMic(up_buf_, ulen);
            }
            if ((frames % 300) == 0) {
                ESP_LOGI(TAG, "audio frames=%u ulen=%u status=0x%04X ring=%u",
                         static_cast<unsigned>(frames), ulen, status, out_ring_.used);
            }
        } else {
            ++errors;
            tx_errors_ = errors;
            if (errors <= 3 || (errors % 100) == 0) {
                ESP_LOGW(TAG, "audio xfer failed: %s (errors=%u)", esp_err_to_name(err),
                         static_cast<unsigned>(errors));
            }
            vTaskDelay(pdMS_TO_TICKS(20));
        }

        /* Small yield after a downlink frame; empty ring -> 30 ms schedule picks up. */
        if (dlen > 0) {
            vTaskDelay(pdMS_TO_TICKS(2));
        } else {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }

    pump_task_ = nullptr;
    vTaskDelete(NULL);
}
