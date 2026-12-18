#include "tom_spi_bridge.h"
#include "config.h"

#include <driver/gpio.h>
#include <driver/spi_slave.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_random.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <nvs.h>
#include <soc/gpio_struct.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#define TAG "TomSpiBridge"

static constexpr uint16_t SPI_MAGIC_TX   = 0x55AA;
static constexpr uint16_t PKT_HEARTBEAT  = 0x5353;
static constexpr uint16_t PKT_ESP_READY  = 0x5354;
static constexpr uint16_t PKT_CMD        = 0x4530;
static constexpr uint16_t PKT_SCRIPT_REQ = 0x4532;
static constexpr uint16_t PKT_SCRIPT_DAT = 0x4533;
static constexpr uint16_t PKT_SCRIPT_END = 0x4534;
static constexpr uint16_t PKT_TOM_EXT    = 0x5361;
static constexpr uint16_t PKT_TOM_SPK    = 0x5362;
static constexpr uint16_t PKT_TOM_MIC    = 0x5363;
static constexpr uint16_t PKT_TOM_LCD    = 0x5364;
// [L1] Sonix Drive 6 asset write protocol ONLY (NEVER 0x5340/0x5341/0x5342 flash packets!)
static constexpr uint16_t PKT_WRITE_OPEN  = 0x5330;
static constexpr uint16_t PKT_WRITE_DATA  = 0x5331;
static constexpr uint16_t PKT_WRITE_CLOSE = 0x5332;

static constexpr uint16_t REPLY_LEN_STD  = 128;
static constexpr uint16_t REPLY_LEN_FAST = 24;      // 0x5362 SPK & 0x5364 LCD only need 16~24B reply!
static constexpr uint16_t REPLY_LEN_BULK = 0x07F8;  // 2040B
static constexpr uint16_t CMD_PAYLOAD_SZ = 128;
// Sonix factory SPI buffer is 16,504B (0x4078 @ 0x10000dfa). 7KB DMA lets every <=6.8KB JPEG
// and 192ms audio chunk fly in ONE single SPI packet (3-4x higher live video FPS)!
static constexpr size_t   DMA_BUF_SIZE   = 7168;

enum : uint8_t {
    EYE_MANUAL      = 0,
    EYE_ALIVE       = 1,
    EYE_CUTE        = 2,
    EYE_PLAYFUL     = 3,
    EYE_SLEEPY      = 4,
    EYE_DRAMA       = 5,
    EYE_EST666_ONCE = 7,
    EYE_CUSTOM      = 8,
    EYE_DJ_DANCE    = 9,
    EYE_MY_MV1      = 10,
    EYE_MV_ONCE     = 11,
};

enum : uint8_t {
    FX_SOLID     = 0,
    FX_BREATH    = 1,
    FX_HEARTBEAT = 2,
    FX_PARTY     = 3,
    FX_SLEEPY    = 4,
};

namespace {
struct ScopedRecLock {
    SemaphoreHandle_t mtx;
    explicit ScopedRecLock(SemaphoreHandle_t m) : mtx(m) {
        if (mtx) xSemaphoreTakeRecursive(mtx, portMAX_DELAY);
    }
    ~ScopedRecLock() {
        if (mtx) xSemaphoreGiveRecursive(mtx);
    }
};

static std::string TrimStr(const std::string& s) {
    size_t a = s.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) return "";
    size_t b = s.find_last_not_of(" \t\r\n");
    return s.substr(a, b - a + 1);
}

static std::string ToLowerCopy(std::string s) {
    for (char& ch : s) ch = (char)std::tolower((unsigned char)ch);
    return s;
}

static std::string ToUpperCopy(std::string s) {
    for (char& ch : s) ch = (char)std::toupper((unsigned char)ch);
    return s;
}

static bool IsSafeAnimName(const std::string& name) {
    if (name.empty() || name.size() > 36) return false;
    for (char ch : name) {
        unsigned char c = (unsigned char)ch;
        if (!std::isalnum(c) && ch != '_' && ch != '-') return false;
    }
    return true;
}
}  // namespace

static void IRAM_ATTR on_spi_post_setup(spi_slave_transaction_t* trans) {
    (void)trans;
    // Handshake pin (GPIO4) is ACTIVE-LOW: pulling LOW signals Sonix Master to clock SPI!
    GPIO.out_w1tc = (1U << TOM_SPI_HANDSHAKE_GPIO);
}

static void IRAM_ATTR on_spi_post_trans(spi_slave_transaction_t* trans) {
    (void)trans;
    // Return HIGH (idle) after transaction completes
    GPIO.out_w1ts = (1U << TOM_SPI_HANDSHAKE_GPIO);
}

bool TomSpiBridge::Initialize() {
    if (initialized_) return true;

    const bool headless = headless_.load();
    tx_buf_ = static_cast<uint8_t*>(heap_caps_malloc(DMA_BUF_SIZE, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    rx_buf_ = static_cast<uint8_t*>(heap_caps_malloc(DMA_BUF_SIZE, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    spk_ring_ = static_cast<int16_t*>(heap_caps_malloc(SPK_RING_SAMPLES * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    mic_ring_ = static_cast<int16_t*>(heap_caps_malloc(MIC_RING_SAMPLES * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!headless) {
        lcd_jpg_buf_ = static_cast<uint8_t*>(heap_caps_malloc(LCD_JPG_MAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        // [L1-2 #3] Independent 1.5MB PSRAM upload buffer; if allocation fails, never degrade — disable upload cleanly.
        upload_buf_ = static_cast<uint8_t*>(heap_caps_malloc(UPLOAD_BUF_MAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        upload_buf_cap_ = upload_buf_ ? UPLOAD_BUF_MAX : 0;
        if (!upload_buf_) {
            ESP_LOGW(TAG, "PSRAM upload buffer (%uB) unavailable; /api/upload disabled", (unsigned)UPLOAD_BUF_MAX);
        }
        upload_done_sem_ = xSemaphoreCreateBinary();
    } else {
        // headless: 不分配 LCD/上传（省 ~1.6MB PSRAM）
        lcd_jpg_buf_ = nullptr;
        upload_buf_ = nullptr;
        upload_buf_cap_ = 0;
        upload_done_sem_ = nullptr;
    }
    if (!spk_ring_) spk_ring_ = static_cast<int16_t*>(calloc(SPK_RING_SAMPLES, sizeof(int16_t)));
    if (!mic_ring_) mic_ring_ = static_cast<int16_t*>(calloc(MIC_RING_SAMPLES, sizeof(int16_t)));
    if (!tx_buf_ || !rx_buf_ || !spk_ring_ || !mic_ring_) {
        ESP_LOGE(TAG, "Failed to allocate SPI DMA / PSRAM audio ring buffers!");
        return false;
    }
    lcd_mutex_ = headless ? nullptr : xSemaphoreCreateMutex();
    state_mutex_ = xSemaphoreCreateRecursiveMutex();

    gpio_config_t io_conf = {};
    io_conf.intr_type = GPIO_INTR_DISABLE;
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask = (1ULL << TOM_SPI_HANDSHAKE_GPIO);
    gpio_config(&io_conf);
    // Idle HIGH (matches factory & v3.4 active-low handshake)
    GPIO.out_w1ts = (1U << TOM_SPI_HANDSHAKE_GPIO);

    gpio_set_pull_mode(TOM_SPI_MOSI_GPIO, GPIO_FLOATING);
    gpio_set_pull_mode(TOM_SPI_SCLK_GPIO, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(TOM_SPI_CS_GPIO, GPIO_PULLUP_ONLY);

    spi_bus_config_t buscfg = {};
    buscfg.mosi_io_num = TOM_SPI_MOSI_GPIO;
    buscfg.miso_io_num = TOM_SPI_MISO_GPIO;
    buscfg.sclk_io_num = TOM_SPI_SCLK_GPIO;
    buscfg.quadwp_io_num = -1;
    buscfg.quadhd_io_num = -1;
    buscfg.max_transfer_sz = DMA_BUF_SIZE;

    spi_slave_interface_config_t slvcfg = {};
    slvcfg.mode = 0;
    slvcfg.spics_io_num = TOM_SPI_CS_GPIO;
    slvcfg.queue_size = 1;
    slvcfg.flags = 0;
    slvcfg.post_setup_cb = on_spi_post_setup;
    slvcfg.post_trans_cb = on_spi_post_trans;

    esp_err_t ret = spi_slave_initialize(SPI3_HOST, &buscfg, &slvcfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "spi_slave_initialize(SPI3_HOST) failed: %d", (int)ret);
        return false;
    }

    cmd_queue_ = xQueueCreate(16, sizeof(CmdItem));
    raw_queue_ = xQueueCreate(8, sizeof(RawReq*));
    for (int i = 0; i < kRawSlots; ++i) {
        RawReq& slot = raw_slots_[i];
        slot.state.store(0);
        slot.payload = static_cast<uint8_t*>(
            heap_caps_malloc(RAW_PAYLOAD_MAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (!slot.payload) slot.payload = static_cast<uint8_t*>(malloc(RAW_PAYLOAD_MAX));
        slot.reply = static_cast<uint8_t*>(
            heap_caps_malloc(RAW_REPLY_MAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (!slot.reply) slot.reply = static_cast<uint8_t*>(malloc(RAW_REPLY_MAX));
        slot.done = xSemaphoreCreateBinary();
        if (!slot.payload || !slot.reply || !slot.done) {
            ESP_LOGW(TAG, "raw slot %d allocation failed", i);
        }
    }
    int64_t boot_us = esp_timer_get_time();
    last_activity_us_.store(boot_us);
    last_power_act_us_.store(boot_us);
    {
        nvs_handle_t h = 0;
        if (nvs_open("tom_cfg", NVS_READONLY, &h) == ESP_OK) {
            uint16_t m = 30;
            if (nvs_get_u16(h, "auto_off_m", &m) == ESP_OK) {
                if (m > 0 && m < 5) m = 5;
                if (m > 1440) m = 1440;
                auto_off_min_.store(m);
            }
            uint8_t ls = 1;
            if (nvs_get_u8(h, "lip_sync", &ls) == ESP_OK) {
                lip_sync_en_.store(ls != 0);
            }
            uint8_t sd = 1;
            if (nvs_get_u8(h, "sexy_default", &sd) == ESP_OK) {
                sexy_default_.store(sd != 0);
            }
            nvs_close(h);
        }
    }
    initialized_ = true;

    // Pin high-priority SPI audio/control bridge to Core 1 so Wi-Fi/WakeNet on Core 0 never stall DMA!
    xTaskCreatePinnedToCore(SpiTaskEntry, "tom_spi", 3584, this, 9, &spi_task_, 1);
    if (!headless) {
        // [J3] Run tom_eye_fx at prio 1 (below wn_core0 prio 2!) so watchface rendering never starves 2nd WakeNet!
        xTaskCreatePinnedToCore(IdleTaskEntry, "tom_eye_fx", 4096, this, 1, &idle_task_, 0);
    }
    ESP_LOGI(TAG, "TomSpiBridge initialized on SPI3_HOST (%s, PSRAM audio rings ready)",
             headless ? "headless" : "full");
    return true;
}

void TomSpiBridge::SpiTaskEntry(void* arg) {
    static_cast<TomSpiBridge*>(arg)->SpiTaskLoop();
}

void TomSpiBridge::IdleTaskEntry(void* arg) {
    static_cast<TomSpiBridge*>(arg)->IdleTaskLoop();
}

bool TomSpiBridge::SpiExchangeOnce(uint16_t type, const uint8_t* payload, uint16_t payload_len,
                                    uint16_t reply_len_override) {
    // [U4] If an earlier SPI slave transaction timed out (e.g. Sonix stopped clocking / standby),
    // reap it BEFORE touching tx_buf_/rx_buf_ or queuing a new transaction (IDF v6.1.1 has no queue_reset).
    if (spi_trans_in_flight_) {
        spi_slave_transaction_t* done = nullptr;
        esp_err_t rret = spi_slave_get_trans_result(SPI3_HOST, &done, pdMS_TO_TICKS(100));
        if (rret != ESP_OK) {
            sonix_link_down_.store(true);
            return false;
        }
        spi_trans_in_flight_ = false;
        if (sonix_link_down_.exchange(false)) {
            ESP_LOGI(TAG, "Sonix SPI link recovered (reaped in-flight type=0x%04X)", spi_inflight_type_);
        }
        const uint8_t* prev_reply = rx_buf_ + 8 + spi_inflight_payload_len_ + spi_inflight_pad_;
        HandleSonixReply(spi_inflight_type_, prev_reply, spi_inflight_reply_len_);
    }

    const uint16_t reply_len = reply_len_override ? reply_len_override
                                : ((type == PKT_SCRIPT_DAT || type == PKT_SCRIPT_END || type == PKT_TOM_MIC)
                                       ? REPLY_LEN_BULK
                                       : ((type == PKT_TOM_SPK || type == PKT_TOM_LCD || type == PKT_WRITE_DATA)
                                              ? REPLY_LEN_FAST
                                              : REPLY_LEN_STD));
    const uint16_t pad = (payload_len % 4 == 0) ? 0 : (4 - (payload_len % 4));
    const uint16_t total_bytes = 8 + payload_len + reply_len;
    if (total_bytes + 8 > DMA_BUF_SIZE) {
        ESP_LOGE(TAG, "SPI total_bytes=%u > DMA_BUF_SIZE", total_bytes);
        return false;
    }

    memset(tx_buf_, 0, total_bytes + 8);
    memset(rx_buf_, 0, total_bytes + 8);

    tx_buf_[0] = (uint8_t)(SPI_MAGIC_TX & 0xFF);
    tx_buf_[1] = (uint8_t)((SPI_MAGIC_TX >> 8) & 0xFF);
    tx_buf_[2] = (uint8_t)(payload_len & 0xFF);
    tx_buf_[3] = (uint8_t)((payload_len >> 8) & 0xFF);
    tx_buf_[4] = (uint8_t)(type & 0xFF);
    tx_buf_[5] = (uint8_t)((type >> 8) & 0xFF);
    tx_buf_[6] = (uint8_t)(reply_len & 0xFF);
    tx_buf_[7] = (uint8_t)((reply_len >> 8) & 0xFF);
    if (payload && payload_len > 0) {
        memcpy(tx_buf_ + 8, payload, payload_len);
    }

    // Fast sub-ms CS-idle wait (avoids 10ms FreeRTOS 100Hz tick penalty while Sonix prints UART log!)
    int64_t cs_t0 = esp_timer_get_time();
    while (gpio_get_level(TOM_SPI_CS_GPIO) == 0) {
        int64_t waited = esp_timer_get_time() - cs_t0;
        if (waited < 6000LL) {
            esp_rom_delay_us(150);
        } else {
            vTaskDelay(1);
            if (waited > 500000LL) break;
        }
    }

    // [U4] Use persistent member descriptor + 1000ms bounded wait so Sonix clock loss never deadlocks ESP32!
    spi_trans_ = {};
    spi_trans_.length = (size_t)total_bytes * 8;
    spi_trans_.tx_buffer = tx_buf_;
    spi_trans_.rx_buffer = rx_buf_;

    esp_err_t qret = spi_slave_queue_trans(SPI3_HOST, &spi_trans_, pdMS_TO_TICKS(100));
    if (qret != ESP_OK) {
        sonix_link_down_.store(true);
        ESP_LOGW(TAG, "spi_slave_queue_trans failed (%d) for type=0x%04X", (int)qret, type);
        return false;
    }
    spi_trans_in_flight_ = true;
    spi_inflight_type_ = type;
    spi_inflight_payload_len_ = payload_len;
    spi_inflight_reply_len_ = reply_len;
    spi_inflight_pad_ = pad;

    spi_slave_transaction_t* done = nullptr;
    esp_err_t ret = spi_slave_get_trans_result(SPI3_HOST, &done, pdMS_TO_TICKS(1000));
    if (ret != ESP_OK) {
        if (!sonix_link_down_.exchange(true)) {
            ESP_LOGW(TAG, "Sonix SPI timeout (1000ms, type=0x%04X); marking link down", type);
        }
        return false;
    }

    spi_trans_in_flight_ = false;
    if (sonix_link_down_.exchange(false)) {
        ESP_LOGI(TAG, "Sonix SPI link recovered");
    }

    const uint8_t* rx_reply = rx_buf_ + 8 + payload_len + pad;
    HandleSonixReply(type, rx_reply, reply_len);
    return true;
}

void TomSpiBridge::HandleSonixReply(uint16_t req_type, const uint8_t* rx_reply, uint16_t reply_len) {
    if (req_type == PKT_TOM_EXT) {
        const uint8_t* p = nullptr;
        if (reply_len >= 16 && memcmp(rx_reply, "TOMX", 4) == 0) p = rx_reply;
        else if (reply_len >= 20 && memcmp(rx_reply + 4, "TOMX", 4) == 0) p = rx_reply + 4;
        if (p && p[6] == 0x06 && (size_t)(p - rx_reply) + 32 <= reply_len) {
            // [v1.3.1] Sonix telemetry: main-loop tick rate (audio DMA pump health) + SPK underruns
            uint32_t tc = (uint32_t)p[24] | ((uint32_t)p[25] << 8) | ((uint32_t)p[26] << 16) | ((uint32_t)p[27] << 24);
            uint16_t ur = (uint16_t)p[22] | ((uint16_t)p[23] << 8);
            int64_t now = esp_timer_get_time();
            if (diag_prev_us_ > 0) {
                int64_t dt = now - diag_prev_us_;
                if (dt > 300000LL) {
                    int rate = (int)((int64_t)(tc - diag_prev_ticks_) * 1000000LL / dt);
                    sonix_tick_rate_.store(rate);
                    if (rate < sonix_tick_rate_min_.load()) sonix_tick_rate_min_.store(rate);
                    if (rate < 60) {
                        sonix_stalls_.fetch_add(1);
                        ESP_LOGW(TAG, "DIAG Sonix main-loop slow: %d ticks/s (spk_age=%lldms)", rate,
                                 (now - last_spk_push_us_.load()) / 1000LL);
                    }
                }
                if (ur != (uint16_t)diag_prev_underruns_) {
                    ESP_LOGW(TAG, "DIAG Sonix SPK DMA underrun +%u (total %u)",
                             (unsigned)(uint16_t)(ur - (uint16_t)diag_prev_underruns_), (unsigned)ur);
                }
            }
            diag_prev_us_ = now;
            diag_prev_ticks_ = tc;
            diag_prev_underruns_ = ur;
            sonix_ticks_.store(tc);
            sonix_underruns_.store(ur);
            uint16_t cv = (uint16_t)p[13] | ((uint16_t)p[14] << 8);
            ext_batt_cv_.store(cv);
            UpdateCalibratedBattery(cv);
            return;
        }
        if (p) {
            bool first = !ext_ready_.exchange(true);
            ext_ver_.store(((uint16_t)p[4] << 8) | p[5]);
            ext_bri_.store(p[11]);
            uint16_t cv = (uint16_t)p[13] | ((uint16_t)p[14] << 8);
            ext_batt_cv_.store(cv);
            UpdateCalibratedBattery(cv);
            if (first) {
                ESP_LOGI(TAG, "Sonix TOMX v%u.%u ready! feat=0x%02X bri=%u%% batt=%.2fV",
                         p[4], p[5], p[8], p[11], ext_batt_cv_.load() / 100.0f);
            }
            return;
        }
    }

    if (req_type == PKT_TOM_SPK) {
        // "TOMS" ack: track Sonix speaker active/used (A1) & detect factory audio preemption
        const uint8_t* p = nullptr;
        if (reply_len >= 16 && memcmp(rx_reply, "TOMS", 4) == 0) p = rx_reply;
        else if (reply_len >= 20 && memcmp(rx_reply + 4, "TOMS", 4) == 0) p = rx_reply + 4;
        if (p) {
            sonix_spk_active_.store(p[8] != 0);
            sonix_spk_used_.store((uint16_t)p[14] | ((uint16_t)p[15] << 8));
            bool fac = (p[10] != 0) || (p[11] != 0);
            if (fac && !diag_prev_task_run_) {
                factory_audio_preempt_.fetch_add(1);
                ESP_LOGW(TAG, "DIAG factory audio active (cnt=%u run=%u) -> TTS stream preempted!",
                         p[10], p[11]);
            }
            diag_prev_task_run_ = fac;
        }
        return;
    }

    if (req_type == PKT_TOM_LCD) {
        const uint8_t* p = nullptr;
        if (reply_len >= 16 && memcmp(rx_reply, "TOML", 4) == 0) p = rx_reply;
        else if (reply_len >= 20 && memcmp(rx_reply + 4, "TOML", 4) == 0) p = rx_reply + 4;
        if (p) {
            sonix_lcd_frames_.store((uint16_t)p[10] | ((uint16_t)p[11] << 8));
            sonix_lcd_drops_.store((uint16_t)p[12] | ((uint16_t)p[13] << 8));
        }
        return;
    }

    if (req_type == PKT_TOM_MIC) {
        const uint8_t* p = nullptr;
        if (reply_len >= 16 && memcmp(rx_reply, "TOMM", 4) == 0) p = rx_reply;
        else if (reply_len >= 20 && memcmp(rx_reply + 4, "TOMM", 4) == 0) p = rx_reply + 4;
        else {
            // Scan first 32 bytes in case of 1~8 byte SPI alignment shift
            for (int off = 1; off <= 24 && (size_t)(off + 16) <= reply_len; ++off) {
                if (memcmp(rx_reply + off, "TOMM", 4) == 0) { p = rx_reply + off; break; }
            }
        }
        if (p && p[6] == 0x02 && p[7] == 1 && mic_ring_) {
            mic_pkt_ok_.fetch_add(1);
            uint16_t n_samp = (uint16_t)p[10] | ((uint16_t)p[11] << 8);
            uint16_t remain = (uint16_t)p[12] | ((uint16_t)p[13] << 8);
            mic_last_take_.store(n_samp);
            mic_sonix_remain_.store(remain);
            size_t max_bytes = reply_len - (size_t)(p - rx_reply);
            if (max_bytes > 16) {
                uint16_t cap_samp = (uint16_t)((max_bytes - 16) >> 1);
                if (n_samp > cap_samp) n_samp = cap_samp;
                const uint8_t* pcm = p + 16;
                uint32_t w = mic_wpos_.load();
                uint64_t sum_sq = 0;
                int64_t sum = 0;
                int16_t mn = 32767, mx = -32768;
                bool capturing = cap_active_.load();
                int cpos = capturing ? cap_pos_.load() : 0;
                int cmax = capturing ? cap_max_.load() : 0;
                for (uint16_t i = 0; i < n_samp; ++i) {
                    int16_t s = (int16_t)((uint16_t)pcm[i * 2] | ((uint16_t)pcm[i * 2 + 1] << 8));
                    mic_ring_[w & MIC_RING_MASK] = s;
                    if (capturing && cap_buf_ && cpos < cmax) {
                        cap_buf_[cpos++] = s;
                    }
                    sum += s;
                    sum_sq += (uint64_t)((int32_t)s * (int32_t)s);
                    if (s < mn) mn = s;
                    if (s > mx) mx = s;
                    w++;
                }
                mic_wpos_.store(w);
                if (capturing) {
                    cap_pos_.store(cpos);
                    if (cpos >= cmax) cap_active_.store(false);
                }
                if (n_samp > 0) {
                    mic_rx_samples_.fetch_add(n_samp);
                    mic_last_rms_.store((int)sqrtf((float)sum_sq / (float)n_samp));
                    mic_last_dc_.store((int)(sum / n_samp));
                    mic_last_min_.store((int)mn);
                    mic_last_max_.store((int)mx);
                }
            }
        } else if (!p) {
            mic_pkt_miss_.fetch_add(1);
        }
        return;
    }

    uint16_t rx_type = (uint16_t)(rx_reply[0] | (rx_reply[1] << 8));
    const uint8_t* body = rx_reply + 2;
    uint16_t body_len = (reply_len >= 2) ? (reply_len - 2) : 0;
    if (rx_type == 0x0000 && reply_len >= 6) {
        rx_type = (uint16_t)(rx_reply[4] | (rx_reply[5] << 8));
        body = rx_reply + 6;
        body_len = reply_len - 6;
    }

    if (rx_type == PKT_HEARTBEAT && body_len >= 10) {
        uint32_t ver = (uint32_t)body[0] | ((uint32_t)body[1] << 8) |
                       ((uint32_t)body[2] << 16) | ((uint32_t)body[3] << 24);
        int chg = (int)body[8];
        int bat = (int)body[9];
        charging_.store(chg);
        battery_level_.store(bat);
        uint16_t cur_cv = ext_batt_cv_.load();
        if (cur_cv >= 250 && cur_cv <= 460 && cal_batt_pct_.load() < 0) {
            UpdateCalibratedBattery(cur_cv);
        }
        // [P1] Require 3 consecutive heartbeats at same low-batt tier to ignore transient TTS voltage dips
        if (chg > 0) {
            hb_bat_cand_lv_ = 0;
            hb_bat_streak_ = 3;
            stable_low_batt_lv_.store(0);
        } else {
            uint8_t sample_lv = (bat <= 1) ? 2 : ((bat <= 3) ? 1 : 0);
            if (sample_lv == hb_bat_cand_lv_) {
                if (hb_bat_streak_ < 3) hb_bat_streak_++;
                if (hb_bat_streak_ >= 3) {
                    stable_low_batt_lv_.store(sample_lv);
                }
            } else {
                hb_bat_cand_lv_ = sample_lv;
                hb_bat_streak_ = 1;
            }
        }
        if (ver != sonix_fw_.load()) {
            sonix_fw_.store(ver);
            ESP_LOGI(TAG, "Sonix handshake OK: FW=0x%08lX bat=%d/20 chg=%d",
                     (unsigned long)ver, bat, chg);
        }
        // 心跳状态字节 9 的最后一个（原厂 DAT_3ffc906d / rep[15]==body[13]）== 1：有更新
        if (body_len >= 14 && body[13] == 1 && update_avail_cb_) {
            update_avail_cb_();
        }
        return;
    }

    if (req_type == PKT_HEARTBEAT && rx_type == PKT_CMD && body_len >= 2) {
        // 仅心跳搭车的下行 0x4530 才是 <ch><text> 活动事件；直接文本命令的 0x4530 回包是状态包
        int ch = (int)body[0] - '0';
        size_t tlen = (size_t)body_len - 1;
        while (tlen > 0 && body[1 + tlen - 1] == 0) --tlen;
        std::string text(reinterpret_cast<const char*>(body + 1), tlen);
        ESP_LOGI(TAG, "Sonix activity ch=%d: %s", ch, text.c_str());
        if (event_cb_) event_cb_(ch, text);
        return;
    }

    if (req_type == PKT_HEARTBEAT && rx_type == 0x6464) {
        ESP_LOGW(TAG, "Sonix requested factory reset (0x6464)");
        if (factory_reset_cb_) factory_reset_cb_();
        return;
    }

    if (rx_type == PKT_SCRIPT_REQ && body_len >= 5) {
        uint32_t script_len = (uint32_t)body[0] | ((uint32_t)body[1] << 8) |
                              ((uint32_t)body[2] << 16) | ((uint32_t)body[3] << 24);
        memset(fetch_name_, 0, sizeof(fetch_name_));
        for (size_t i = 0; i < 63 && (4 + i) < body_len; ++i) {
            if (body[4 + i] == 0) break;
            fetch_name_[i] = (char)body[4 + i];
        }
        ESP_LOGI(TAG, "Sonix event: %s (%luB)", fetch_name_, (unsigned long)script_len);
        strncpy(last_event_, fetch_name_, sizeof(last_event_) - 1);
        last_event_[sizeof(last_event_) - 1] = '\0';

        // Drain script packet protocol cleanly so Sonix state machine stays happy
        if (script_len > 0 && script_len < 65536) {
            fetching_script_ = true;
            fetch_total_ = script_len;
            fetch_offset_ = 0;
            fetch_start_us_ = esp_timer_get_time();
            fetch_rounds_ = 0;
        }

        if (strncmp(fetch_name_, "wake", 4) == 0) {
            // ALWAYS re-unlock physical main button after Sonix runs wake_setup!
            SendSonixText("canInterruptActivity(1)");
            if (!boot_chime_done_.exchange(true)) {
                SendSonixText("animate(BOOT_FX,1,0.0)");
                SendSonixText("playEffect(sfx_bootfx)");
            }
        } else if (strcmp(fetch_name_, "sleep") == 0 || strcmp(fetch_name_, "power_down") == 0) {
            pending_power_off_.store(true);
        } else if (strcmp(fetch_name_, "battery.low") == 0) {
            // [P1] Imminent Sonix <3.40V hard power-off (~5s); flag only, handled in IdleTaskLoop
            pending_low_batt_.store(2);
        } else if (strcmp(fetch_name_, "low_battery") == 0) {
            // [P1] General low battery event (<=15%); don't overwrite imminent level 2
            uint8_t cur = pending_low_batt_.load();
            if (cur < 1) pending_low_batt_.store(1);
        } else if (strncmp(fetch_name_, "button.press", 12) == 0 ||
                   strcmp(fetch_name_, "Key_Press") == 0) {
            // [v1.6.1] Immediately re-unlock Sonix button interrupt so rapid multi-clicks aren't dropped!
            SendSonixText("canInterruptActivity(1)");
            int64_t now_us = esp_timer_get_time();
            // [H3 + v1.6.1] 180ms debounce + atomic counter allows crisp 5-click combo without coalescing
            if (now_us - last_btn_us_.load() > 180000LL) {
                last_btn_us_.store(now_us);
                btn_cnt_.fetch_add(1);
                pending_ear_btn_.fetch_add(1);
            }
        }
        return;
    }

    if (rx_type == PKT_SCRIPT_DAT) {
        fetch_offset_ += 2030;
        return;
    }
    if (rx_type == PKT_SCRIPT_END) {
        fetching_script_ = false;
        fetch_start_us_ = 0;
        fetch_rounds_ = 0;
        return;
    }
    if (rx_type == PKT_WRITE_OPEN) {
        int ack = (body_len > 0) ? (int)body[0] : 0;
        write_open_ack_.store(ack);
        ESP_LOGI(TAG, "RX[0x5330] WRITE_OPEN ack=%d", ack);
        return;
    }
    if (rx_type == PKT_WRITE_DATA) {
        return;
    }
    if (rx_type == PKT_WRITE_CLOSE) {
        int ack = (body_len > 0) ? (int)body[0] : 0;
        write_close_ack_.store(ack);
        ESP_LOGI(TAG, "RX[0x5332] WRITE_CLOSE ack=%d", ack);
        return;
    }
}

void TomSpiBridge::CompletePendingTransfers() {
    int guard = 0;
    const uint32_t max_rounds = fetch_total_ / 2030U + 5U;
    while (fetching_script_ && guard++ < 40) {
        // [E4] Hard total-time (2s) and round-count guard so a missing PKT_SCRIPT_END
        // can never starve SpiTaskLoop's 350ms heartbeat or physical button/power events!
        int64_t now_us = esp_timer_get_time();
        if ((fetch_start_us_ > 0 && (now_us - fetch_start_us_ > 2000000LL)) ||
            (fetch_rounds_ >= max_rounds)) {
            ESP_LOGW(TAG, "Sonix script fetch timeout/overflow (name=%s off=%lu/%lu rounds=%lu), aborting",
                     fetch_name_, (unsigned long)fetch_offset_, (unsigned long)fetch_total_,
                     (unsigned long)fetch_rounds_);
            fetching_script_ = false;
            fetch_start_us_ = 0;
            fetch_rounds_ = 0;
            break;
        }
        fetch_rounds_++;
        uint8_t req[8] = {0};
        if (fetch_offset_ < fetch_total_) {
            uint32_t off = fetch_offset_, rlen = REPLY_LEN_BULK;
            memcpy(req + 0, &off, 4);
            memcpy(req + 4, &rlen, 4);
            if (!SpiExchangeOnce(PKT_SCRIPT_DAT, req, 8)) {
                fetching_script_ = false;
                fetch_start_us_ = 0;
                fetch_rounds_ = 0;
                break;
            }
        } else {
            SpiExchangeOnce(PKT_SCRIPT_END, req, 8);
            fetching_script_ = false;
            fetch_start_us_ = 0;
            fetch_rounds_ = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(4));
    }
}

void TomSpiBridge::SpiTaskLoop() {
    const uint8_t hb_payload[8] = {0x83, 0xEF, 0x90, 0x60, 0, 0, 0, 0};
    const uint8_t ext_ping[8] = {0x00, 0, 0, 0, 0, 0, 0, 0};

    SpiExchangeOnce(PKT_HEARTBEAT, hb_payload, sizeof(hb_payload));
    CompletePendingTransfers();
    SpiExchangeOnce(PKT_ESP_READY, hb_payload, sizeof(hb_payload));
    CompletePendingTransfers();
    SpiExchangeOnce(PKT_TOM_EXT, ext_ping, sizeof(ext_ping));
    CompletePendingTransfers();

    const bool headless = headless_.load();
    if (!headless) {
        // [G1-4] Boot self-heal: unconditionally exit Sonix live LCD mode in case ESP32 rebooted
        // while idle watchface or live video cast was active (prevents frozen last frame!).
        {
            const uint8_t lcd_exit[8] = {0x01, 0, 0, 0, 0, 0, 0, 0};
            SpiExchangeOnce(PKT_TOM_LCD, lcd_exit, sizeof(lcd_exit));
            CompletePendingTransfers();
        }

        // Ensure physical ear button interrupts are unlocked immediately
        SendSonixText("canInterruptActivity(1)");
        if (!boot_chime_done_.exchange(true)) {
            SendSonixText("animate(BOOT_FX,1,0.0)");
            SendSonixText("playEffect(sfx_bootfx)");
        }
    }

    static uint8_t* spk_pkt = static_cast<uint8_t*>(
        heap_caps_malloc(7000, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    static uint8_t* lcd_pkt = headless ? nullptr : static_cast<uint8_t*>(
        heap_caps_malloc(7000, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    static uint8_t* spi_jpg_copy = headless ? nullptr : static_cast<uint8_t*>(
        heap_caps_malloc(LCD_JPG_MAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    CmdItem item;
    int64_t last_hb_us = esp_timer_get_time();
    int64_t last_mic_us = 0;
    int64_t last_diag_us = 0;

    auto pump_speaker_once = [&]() -> bool {
        if (!spk_pkt) return false;
        uint32_t w = spk_wpos_.load();
        uint32_t r = spk_rpos_.load();
        uint32_t avail = w - r;
        if (avail == 0) return false;
        // Up to 3,199 samples (6,398B = 200ms @ 16kHz) in ONE SPI packet -> 3x fewer audio packets!
        uint32_t take = std::min(avail, (uint32_t)3199);
        uint32_t send_s = (take & 1u) ? take : ((take >= 2) ? (take - 1) : 1);
        if (send_s > avail) send_s = avail;
        spk_pkt[0] = 0x02;  // PUSH_PCM
        spk_pkt[1] = 0x01 | (spk_lip_sync_.load() ? 0x02 : 0x00);
        for (uint32_t i = 0; i < send_s; ++i) {
            int16_t s = spk_ring_[(r + i) & SPK_RING_MASK];
            spk_pkt[2 + i * 2] = (uint8_t)(s & 0xFF);
            spk_pkt[2 + i * 2 + 1] = (uint8_t)((s >> 8) & 0xFF);
        }
        spk_rpos_.store(r + send_s);
        if (!SpiExchangeOnce(PKT_TOM_SPK, spk_pkt, (uint16_t)(2 + send_s * 2))) {
            return false;
        }
        return (avail > send_s);
    };

    for (;;) {
        // 0) 通用原厂事务队列（smarttoy 内容/脚本/固件流）：由 SPI 任务串行执行并回填
        if (raw_queue_) {
            RawReq* rq = nullptr;
            if (xQueueReceive(raw_queue_, &rq, 0) == pdTRUE && rq) {
                const uint16_t pad = (uint16_t)((4u - (rq->payload_len & 3u)) & 3u);
                rq->ok = SpiExchangeOnce(rq->type, rq->payload, rq->payload_len, rq->reply_len);
                rq->out_len = 0;
                if (rq->ok && rq->reply && rq->reply_len > pad) {
                    const uint16_t avail = (uint16_t)(rq->reply_len - pad);
                    memcpy(rq->reply, rx_buf_ + 8 + rq->payload_len + pad, avail);
                    rq->out_len = avail;
                }
                uint8_t prev = rq->state.exchange(2);  // DONE
                if (prev == 3) {
                    rq->state.store(0);  // 调用者已超时放弃，直接回收槽位
                } else {
                    xSemaphoreGive(rq->done);
                }
                continue;
            }
        }

        if (fetching_script_) {
            CompletePendingTransfers();
            last_hb_us = esp_timer_get_time();
            continue;
        }

        // [L1] Execute queued Sonix Drive 6 file write serially on SPI task (pauses live LCD/mic, keeps heartbeat/mouth!)
        if (upload_req_active_.load()) {
            ProcessPendingFileWrite(last_hb_us);
            continue;
        }

        bool busy = false;

        // 0) Instant lock-free jaw movement (0x5361 SET_MOUTH) — never blocked behind speaker PCM!
        uint16_t mreq_val = mouth_req_.exchange(0);
        if (mreq_val != 0) {
            mouth_cmds_.fetch_add(1);
            uint8_t mpkt[8] = {0x02, (uint8_t)(mreq_val & 0xFF), (uint8_t)(mreq_val >> 8), 0, 0, 0, 0, 0};
            SpiExchangeOnce(PKT_TOM_EXT, mpkt, 8);
        }

        // 1) Speaker PCM pump (0x5362) — highest priority during voice/video audio output!
        if (spk_stop_req_.exchange(false)) {
            // [U1] Advance spk_rpos_ exclusively on SPI task up to the pre-stop snapshot so old TTS
            // can never resurrect AND a newly pushed listening ding beep is never accidentally eaten!
            uint32_t target = spk_flush_target_.load();
            uint32_t cur_r = spk_rpos_.load();
            if ((int32_t)(target - cur_r) > 0) {
                spk_rpos_.store(target);
            }
            if (!spk_stop_req_.load()) {
                spk_flush_pending_.store(false);
            }
            uint8_t scmd[8] = {0x03, 0, 0, 0, 0, 0, 0, 0};
            SpiExchangeOnce(PKT_TOM_SPK, scmd, 8);
        }
        // Drain up to 2 audio packets upfront so audio NEVER falls behind real time!
        if (pump_speaker_once()) {
            if (!spk_stop_req_.load() && pump_speaker_once()) busy = true;
        }
        // [A1-3 + D2] While ESP32 ring is empty within 4.5s after speech, poll Sonix SPK status
        // (sub=0x00) every 40ms so sonix_spk_active_ / sonix_spk_used_ stay fresh after long stories.
        {
            static int64_t last_spk_poll_us = 0;
            int64_t now_us = esp_timer_get_time();
            int64_t lp = last_spk_push_us_.load();
            if (lp > 0 && spk_wpos_.load() == spk_rpos_.load() &&
                (now_us - lp < 4500000LL) &&
                (now_us - last_spk_poll_us >= 40000LL)) {
                last_spk_poll_us = now_us;
                uint8_t q[8] = {0x00, 0, 0, 0, 0, 0, 0, 0};
                SpiExchangeOnce(PKT_TOM_SPK, q, 8);
            }
        }

        // 1.5) [TOMX v3.1] Dual-LCD Live Frame Streamer (0x5364) — interleaved with audio!
        // [L1-2 #4] Skip live LCD pushes while an asset upload owns the upload lock.
        int lmode = (headless || upload_busy_.load()) ? 0 : lcd_mode_req_.exchange(0);
        if (!headless && (lmode == 1 || lmode == 2)) {
            uint8_t lcmd[8] = {0x01, (uint8_t)(lmode == 1 ? 1 : 0), 0, 0, 0, 0, 0, 0};
            SpiExchangeOnce(PKT_TOM_LCD, lcmd, 8);
            lcd_live_mode_.store(lmode == 1);
            if (lmode == 2) {
                lcd_jpg_pending_.store(false);
                lcd_pending_kind_.store(0);
                lcd_solid_pending_.store(false);
                // Only queue a default BLINK if not immediately entering another live/info screen & queue is empty!
                if (!IsInfoOrCastBlocking() && (!cmd_queue_ || uxQueueMessagesWaiting(cmd_queue_) == 0)) {
                    SendSonixText(DefaultBlinkCmd());
                }
            }
        }
        if (!headless && !upload_busy_.load() && lcd_solid_pending_.exchange(false)) {
            uint32_t cols = lcd_solid_colors_.load();
            uint8_t lcmd[8] = {
                0x03,
                (uint8_t)(cols & 0xFF), (uint8_t)((cols >> 8) & 0xFF),
                (uint8_t)((cols >> 16) & 0xFF), (uint8_t)((cols >> 24) & 0xFF),
                0, 0, 0
            };
            SpiExchangeOnce(PKT_TOM_LCD, lcmd, 8);
            lcd_live_mode_.store(true);
            lcd_frames_sent_.fetch_add(1);
        }
        if (!headless && !upload_busy_.load() && lcd_jpg_pending_.load() && lcd_jpg_buf_ && spi_jpg_copy && lcd_mutex_) {
            uint32_t total = 0;
            uint8_t kind = 0;
            uint32_t frame_epoch = 0;
            if (xSemaphoreTake(lcd_mutex_, pdMS_TO_TICKS(5)) == pdTRUE) {
                if (lcd_jpg_pending_.exchange(false)) {
                    kind = lcd_pending_kind_.exchange(0);
                    frame_epoch = lcd_pending_epoch_.load();
                    total = lcd_jpg_len_.load();
                    if (total >= 64 && total <= LCD_JPG_MAX) {
                        memcpy(spi_jpg_copy, lcd_jpg_buf_, total);
                    } else {
                        total = 0;
                    }
                }
                xSemaphoreGive(lcd_mutex_);
            }
            if (kind == 1 && total >= 64 && lcd_pkt) {
                uint32_t off = 0;
                // 6,800B single-shot chunk fits every live video JPEG in 1 SPI packet (zero chunk tax!)
                constexpr uint32_t kChunkMax = 6800;
                bool aborted = (frame_epoch != 0 && frame_epoch != lcd_frame_epoch_.load());
                while (!aborted && off < total) {
                    // Abort mid-frame cleanly if live mode was turned off or epoch changed!
                    if (lcd_mode_req_.load() == 2 || (frame_epoch != 0 && frame_epoch != lcd_frame_epoch_.load())) {
                        aborted = true;
                        break;
                    }
                    // Audio ALWAYS takes priority between JPEG chunks so sound never lags or stalls TCP!
                    if ((spk_wpos_.load() - spk_rpos_.load()) >= 1600) {
                        pump_speaker_once();
                    }
                    // [Stage 12] Interleave 32ms mic PCM poll between RGB565 chunks so live Listening Eye NEVER drops mic audio!
                    if (mic_en_.load()) {
                        int64_t mic_now = esp_timer_get_time();
                        if (mic_now - last_mic_us >= 32000LL) {
                            last_mic_us = mic_now;
                            uint8_t mcmd[8] = {0x02, 0xE8, 0x03, 0, 0, 0, 0, 0};
                            SpiExchangeOnce(PKT_TOM_MIC, mcmd, 8);
                        }
                    }
                    uint32_t clen = std::min(total - off, kChunkMax);
                    uint8_t flags = (off == 0 ? 0x01 : 0x00) | ((off + clen >= total) ? 0x02 : 0x00);
                    lcd_pkt[0] = 0x02;
                    lcd_pkt[1] = flags;
                    lcd_pkt[2] = (uint8_t)(clen & 0xFF);
                    lcd_pkt[3] = (uint8_t)((clen >> 8) & 0xFF);
                    memcpy(lcd_pkt + 4, spi_jpg_copy + off, clen);
                    uint16_t send_len = (uint16_t)(((4 + clen) + 3) & ~3u);
                    if (send_len > 4 + clen) {
                        memset(lcd_pkt + 4 + clen, 0, send_len - (4 + clen));
                    }
                    if (!SpiExchangeOnce(PKT_TOM_LCD, lcd_pkt, send_len)) {
                        aborted = true;
                        break;
                    }
                    off += clen;
                }
                if (!aborted) {
                    lcd_live_mode_.store(true);
                    lcd_frames_sent_.fetch_add(1);
                    if (lcd_jpg_pending_.load()) busy = true;
                }
            } else if (kind == 2 && total == 65536 && lcd_pkt) {
                // [G1-1 + J2] Full-frame 256x128 RGB565 push via 0x5364 sub=0x04
                uint32_t off = 0;
                constexpr uint32_t kChunkMax = 6000;
                bool aborted = (frame_epoch != lcd_frame_epoch_.load());
                while (!aborted && off < total) {
                    if (lcd_mode_req_.load() == 2 || frame_epoch != lcd_frame_epoch_.load()) {
                        aborted = true;
                        break;
                    }
                    if ((spk_wpos_.load() - spk_rpos_.load()) >= 1600) {
                        pump_speaker_once();
                    }
                    // [Stage 12] Interleave 32ms mic PCM poll between RGB565 chunks so live Listening Eye NEVER drops mic audio!
                    if (mic_en_.load()) {
                        int64_t mic_now = esp_timer_get_time();
                        if (mic_now - last_mic_us >= 32000LL) {
                            last_mic_us = mic_now;
                            uint8_t mcmd[8] = {0x02, 0xE8, 0x03, 0, 0, 0, 0, 0};
                            SpiExchangeOnce(PKT_TOM_MIC, mcmd, 8);
                        }
                    }
                    uint32_t clen = std::min(total - off, kChunkMax);
                    uint8_t flags = (off == 0 ? 0x01 : 0x00) | ((off + clen >= total) ? 0x02 : 0x00);
                    lcd_pkt[0] = 0x04;
                    lcd_pkt[1] = flags;
                    lcd_pkt[2] = (uint8_t)(clen & 0xFF);
                    lcd_pkt[3] = (uint8_t)((clen >> 8) & 0xFF);
                    uint32_t hdr = 4;
                    if (off == 0) {
                        // START packet carries u16 LE x=0, y=0, w=256, h=128 at buf[4..11]
                        lcd_pkt[4]  = 0; lcd_pkt[5]  = 0;
                        lcd_pkt[6]  = 0; lcd_pkt[7]  = 0;
                        lcd_pkt[8]  = 0; lcd_pkt[9]  = 1;  // 256
                        lcd_pkt[10] = 128; lcd_pkt[11] = 0;  // 128
                        hdr = 12;
                    }
                    memcpy(lcd_pkt + hdr, spi_jpg_copy + off, clen);
                    uint16_t send_len = (uint16_t)(((hdr + clen) + 3) & ~3u);
                    if (send_len > hdr + clen) {
                        memset(lcd_pkt + hdr + clen, 0, send_len - (hdr + clen));
                    }
                    if (!SpiExchangeOnce(PKT_TOM_LCD, lcd_pkt, send_len)) {
                        aborted = true;
                        break;
                    }
                    off += clen;
                }
                if (!aborted) {
                    lcd_live_mode_.store(true);
                    lcd_frames_sent_.fetch_add(1);
                    if (lcd_jpg_pending_.load()) busy = true;
                }
            }
        }

        int64_t now = esp_timer_get_time();
        // [v1.6.1] 150ms heartbeat when idle (fast physical button multi-click response); 350ms during audio/video!
        int64_t hb_interval_us = (!busy && spk_wpos_.load() == spk_rpos_.load()) ? 150000LL : 350000LL;
        if (now - last_hb_us >= hb_interval_us) {
            SpiExchangeOnce(PKT_HEARTBEAT, hb_payload, sizeof(hb_payload));
            CompletePendingTransfers();
            last_hb_us = esp_timer_get_time();
        }
        // [v1.3.1] 1Hz Sonix health telemetry (tick rate / SPK underruns)
        if (ext_ready_.load() && now - last_diag_us >= 1000000LL) {
            last_diag_us = now;
            uint8_t q[8] = {0x06, 0, 0, 0, 0, 0, 0, 0};
            SpiExchangeOnce(PKT_TOM_EXT, q, 8);
        }
        // [v1.8.13.13] Never let stale queued animate()/queueAnimation() flash over live cast/marquee/info screen!
        auto should_drop_stale_anim = [&](const CmdItem& ci) -> bool {
            if (ci.type != PKT_CMD) return false;
            if (!lcd_live_mode_.load() && !IsInfoOrCastBlocking()) return false;
            const char* s = reinterpret_cast<const char*>(ci.payload);
            return (strncmp(s, "0animate(", 9) == 0 || strncmp(s, "0queueAnimation(", 16) == 0);
        };
        // Drain one queued command non-blockingly even when busy (so ear dance / vol / bri never starve!)
        if (busy) {
            if (xQueueReceive(cmd_queue_, &item, 0) == pdTRUE) {
                if (!should_drop_stale_anim(item)) {
                    SpiExchangeOnce(item.type, item.payload, item.len);
                    CompletePendingTransfers();
                }
            }
            continue;
        }

        // 2) Microphone PCM pump (0x5363) — polls every 32ms when listening/wakeword active!
        int mreq = mic_ctrl_req_.exchange(0);
        if (mreq == 1 || mreq == 2) {
            uint8_t mcmd[8] = {(uint8_t)(mreq == 1 ? 0x01 : 0x03), 0, 0, 0, 0, 0, 0, 0};
            SpiExchangeOnce(PKT_TOM_MIC, mcmd, 8);
            mic_en_.store(mreq == 1);
        }
        if (mic_en_.load() && (now - last_mic_us >= 32000LL)) {
            last_mic_us = now;
            uint8_t mcmd[8] = {0x02, 0xE8, 0x03, 0, 0, 0, 0, 0};
            SpiExchangeOnce(PKT_TOM_MIC, mcmd, 8);
        }

        // 4) Drain queued 0x4530 / 0x5361 commands (1 tick = 10ms on FREERTOS_HZ=100; avoids 0-tick spin!)
        if (xQueueReceive(cmd_queue_, &item, 1) == pdTRUE) {
            if (!should_drop_stale_anim(item)) {
                SpiExchangeOnce(item.type, item.payload, item.len);
                CompletePendingTransfers();
                if (item.post_delay_ms > 0) {
                    vTaskDelay(pdMS_TO_TICKS(item.post_delay_ms));
                }
            }
        }
    }
}

void TomSpiBridge::IdleTaskLoop() {
    // Pure eye-only alive animations (removed ID_1/ID_3 whose factory .mot scripts micro-twitch the jaw!)
    static const char* kAliveAnims[] = {
        "BLINK", "BLINK", "BLINK", "WINK", "LEFT_S", "RIGHT_S", "UP_S", "SW_S"
    };
    // [v1.8.13.9] Custom Velvet Amethyst sexy cat-eye default suite (face-matched blue-gray lids, seamless rest frame!)
    static const char* kSexyAliveAnims[] = {
        "SEXY_BLINK", "SEXY_BLINK", "SEXY_BLINK",
        "SEXY_WINK", "SEXY_WINK",
        "SEXY_GLANCE_L", "SEXY_GLANCE_R",
        "SEXY_FLIRT", "SEXY_LOVE"
    };
    static const char* kCuteAnims[] = {
        "PUPPY_EYES-01", "PUPPY_EYES", "HAPPY", "WINK", "BLINK", "UP_L", "NEUTRAL", "WIGGLE_1_2"
    };
    static const char* kPlayfulAnims[] = {
        "CROSS_EYE", "SQUINT", "SHIFTY_EYES", "LAUGH", "WINK", "ROLL", "SURPRISED", "MIND_BLOWN", "WIGGLE_1_2", "WIGGLE_2_3"
    };
    static const char* kSleepyAnims[] = {
        "TIRED", "TIRED", "BLINK", "DOWN_L", "TIRED", "SLEEP", "IDLE_4S"
    };
    static const char* kDramaAnims[] = {
        "MIND_BLOWN", "SURPRISED", "ROLL", "PUPPY_EYES-01", "LAUGH", "CROSS_EYE", "SHIFTY_EYES", "TIRED"
    };

    {
        ScopedRecLock lk(state_mutex_);
        next_auto_us_ = esp_timer_get_time() + 3000000LL;
        last_pet_decay_us_ = esp_timer_get_time();
    }
    int64_t next_fx_us = 0;

    for (;;) {
        int64_t now = esp_timer_get_time();

        // Dispatch physical main button callback on non-SPI task
        // [F1] sfx_click is played inside ear_btn_cb_ ONLY when not speaking, so interrupting TTS
        // never triggers a competing factory sound effect before the listening popup chime!
        int btn_presses = pending_ear_btn_.exchange(0);
        if (btn_presses > 0) {
            ESP_LOGI(TAG, "Physical button pressed (x%d) -> dispatching button callback", btn_presses);
            NoteActivity();
            for (int i = 0; i < btn_presses; ++i) {
                if (ear_btn_cb_) ear_btn_cb_();
            }
        }

        // [v1.8.13.5] Sonix 20-min Force-Sleep keepalive + ESP32-controlled auto power-off policy
        // Plugged in (charging > 0) NEVER auto-offs; on battery, auto-offs gracefully after auto_off_min_
        // (default 30 min, 0 = disabled) of true inactivity.
        {
            bool busy_now = (charging_.load() > 0) ||
                            ai_speaking_.load() ||
                            (GetSpeakerQueued() > 0) ||
                            IsSonixSpeakerBusy() ||
                            repeater_active_.load() ||
                            upload_busy_.load() ||
                            IsShowPlaying() ||
                            (auto_off_busy_cb_ && auto_off_busy_cb_());
            if (!busy_now) {
                ScopedRecLock lk(state_mutex_);
                if (timer_active_ || game_reveal_pending_ || !pending_sfx_.empty() || choreo_count_ > 0) {
                    busy_now = true;
                }
            }
            if (busy_now) {
                last_power_act_us_.store(now);
                auto_off_triggered_.store(false);
            }

            uint16_t off_min = auto_off_min_.load();
            bool should_auto_off = false;
            if (!busy_now && off_min > 0 && charging_.load() == 0 && !imminent_power_handled_) {
                int64_t idle_us = now - last_power_act_us_.load();
                if (idle_us >= static_cast<int64_t>(off_min) * 60000000LL) {
                    should_auto_off = true;
                }
            }

            if (should_auto_off) {
                if (!auto_off_triggered_.exchange(true)) {
                    ESP_LOGI(TAG, "Auto power-off after %u min idle on battery -> graceful BYE_FX + standby()",
                             (unsigned)off_min);
                    pending_power_off_.store(true);
                }
            } else if (now >= 20000000LL && !pending_power_off_.load() && !imminent_power_handled_) {
                // Reset Sonix hardcoded 20-min Force-Sleep watchdog (0x1ac28 inside say()) at 20s after boot
                // and every 5 minutes thereafter. After 15s uptime, say() returns '0' silently (0 audio/SD IO).
                bool ka_due = (last_sonix_ka_us_ == 0) || (now - last_sonix_ka_us_ >= 300000000LL);
                if (ka_due && !ai_speaking_.load() && !upload_busy_.load() &&
                    cmd_queue_ && uxQueueMessagesWaiting(cmd_queue_) < 4) {
                    last_sonix_ka_us_ = now;
                    SendSonixText("say(_ka)");
                    ESP_LOGI(TAG, "Sonix 20-min Force-Sleep keepalive sent (chg=%d idle=%lds/%um)",
                             charging_.load(), (long)((now - last_power_act_us_.load()) / 1000000LL),
                             (unsigned)off_min);
                }
            }
        }

        // [v1.8.13.19] 3-stage glitch-free power-off:
        // 1) If triggered mid-chat (voice shutdown), wait up to 1.8s for goodbye TTS to begin, then let it finish
        //    naturally (up to 6.0s) until 200ms continuous silence; skip waiting if already idle (App/auto-off).
        // 2) Hard-isolate chat/audio channel & flush Sonix PCM stream + 180ms quiet gap so TTS NEVER collides with sfx_byefx!
        // 3) Play exclusive farewell SFX + BYE_FX animation, wait 1850ms, then cleanly cut power via standby().
        if (pending_power_off_.exchange(false)) {
            ESP_LOGI(TAG, "Power-off requested -> 3-stage clean farewell & standby()");
            {
                ScopedRecLock lk(state_mutex_);
                CancelChoreo();
                pending_emo_anim_.clear();
                pending_sfx_.clear();
                pending_sfx_saw_speech_ = false;
                timer_active_ = false;
                timer_mode_.clear();
                game_reveal_pending_ = false;
                idle_resume_us_ = 0;
                eye_mode_.store(EYE_MANUAL);
                SetLightFx(FX_SOLID);
            }
            sing_bri_override_.store(0);

            auto get_chat_st = [&]() -> int {
                return power_off_state_cb_ ? power_off_state_cb_() : 0;
            };
            auto spk_busy = [&]() -> bool {
                return GetSpeakerQueued() > 0 || IsSonixSpeakerBusy();
            };

            int init_st = get_chat_st();
            bool saw_speech = (init_st == 2) || spk_busy();
            if (init_st != 0 || saw_speech) {
                int64_t t_start = esp_timer_get_time();
                // Stage 1a: if voice command just arrived and cloud goodbye TTS hasn't started yet, wait up to 1.8s
                if (!saw_speech) {
                    int64_t arrive_deadline = t_start + 1800000LL;
                    while (esp_timer_get_time() < arrive_deadline) {
                        int st = get_chat_st();
                        if (st == 2 || spk_busy()) {
                            saw_speech = true;
                            break;
                        }
                        if (st == 0 && (esp_timer_get_time() - t_start) >= 350000LL) {
                            break;
                        }
                        vTaskDelay(pdMS_TO_TICKS(40));
                    }
                }
                // Stage 1b: if goodbye TTS is playing, wait up to 6.0s for 200ms continuous silence
                if (saw_speech) {
                    int64_t drain_deadline = esp_timer_get_time() + 6000000LL;
                    int64_t quiet_since = 0;
                    while (esp_timer_get_time() < drain_deadline) {
                        int st = get_chat_st();
                        bool busy = (st == 2) || spk_busy();
                        if (!busy) {
                            if (quiet_since == 0) {
                                quiet_since = esp_timer_get_time();
                            } else if ((esp_timer_get_time() - quiet_since) >= 200000LL) {
                                break;
                            }
                        } else {
                            quiet_since = 0;
                        }
                        vTaskDelay(pdMS_TO_TICKS(40));
                    }
                }
            }

            // Stage 2: Hard-isolate cloud audio channel, suppress wake/TTS, drain Sonix PCM + 180ms quiet gap
            if (power_off_pre_clean_cb_) {
                power_off_pre_clean_cb_();
            }
            StopSpeakerStream();
            SendSonixText("stopBackgroundEffects()");
            if (lcd_live_mode_.load()) {
                SetLcdLiveMode(false);
            }
            vTaskDelay(pdMS_TO_TICKS(180));

            // Stage 3: Exclusive farewell SFX + animation -> clean standby()
            bool is_night_off = night_dim_.load() || (night_check_cb_ && night_check_cb_());
            if (!is_night_off) {
                SendSonixText("playEffect(sfx_byefx)");
            }
            SendSonixText("animate(BYE_FX,1,0.0)");
            vTaskDelay(pdMS_TO_TICKS(1850));
            SendSonixText("standby()");
            vTaskDelay(pdMS_TO_TICKS(1500));
            if (power_off_post_cb_) {
                power_off_post_cb_();
            }
        }

        // [P1] Low battery warning & imminent power-off handling (runs in IdleTaskLoop, 0 extra tasks!)
        {
            uint8_t ev = pending_low_batt_.exchange(0);
            int bat = battery_level_.load();
            int chg = charging_.load();
            bool is_night = night_dim_.load() || (night_check_cb_ && night_check_cb_());

            if (ev == 2 && !imminent_power_handled_) {
                // Imminent <3.40V hard power-off (~5s): execute SLEEP immediately (no TTS wait, no standby())
                imminent_power_handled_ = true;
                {
                    ScopedRecLock lk(state_mutex_);
                    CancelChoreo();
                    pending_emo_anim_.clear();
                    pending_sfx_.clear();
                    pending_sfx_saw_speech_ = false;
                    eye_mode_.store(EYE_MANUAL);
                    SetLightFx(FX_SOLID);
                }
                sing_bri_override_.store(0);
                ESP_LOGI(TAG, "LowBatt warn level=2 bat=%d/20 (%.2fV) chg=%d night=%d (imminent)",
                         bat, GetBatteryVoltage(), chg, is_night ? 1 : 0);
                last_batt_warn_us_.store(now);
                last_batt_warn_lv_ = 2;
                if (lcd_live_mode_.load()) {
                    SetLcdLiveMode(false);
                }
                if (!is_night && !repeater_active_.load()) {
                    SendSonixText("playEffect(sfx_byefx)");
                }
                SendSonixText("animate(BYE_FX,1,0.0)");
            } else if (chg > 0) {
                // Charging: suppress all low-battery warnings and reset throttle timer cleanly
                deferred_low_batt_ev_ = 0;
                deferred_low_batt_eyes_lv_ = 0;
                last_batt_warn_us_.store(0);
                last_batt_warn_lv_ = 0;
                imminent_power_handled_ = false;
            } else {
                if (ev == 1 && deferred_low_batt_ev_ < 1) {
                    deferred_low_batt_ev_ = 1;
                }
                bool blocked = repeater_active_.load() || upload_busy_.load() ||
                               (low_batt_blocked_cb_ && low_batt_blocked_cb_());

                // Flush deferred TIRED eyes / severe red flash once AI finishes speaking
                if (deferred_low_batt_eyes_lv_ > 0) {
                    if (now - deferred_low_batt_eyes_us_ >= 6000000LL) {
                        deferred_low_batt_eyes_lv_ = 0;
                    } else if (!blocked && !IsAiTurnActive(now)) {
                        uint8_t dlv = deferred_low_batt_eyes_lv_;
                        deferred_low_batt_eyes_lv_ = 0;
                        {
                            ScopedRecLock lk(state_mutex_);
                            CancelChoreo();
                            eye_mode_.store(EYE_MANUAL);
                            idle_resume_us_ = now + 6000000LL;
                        }
                        EnqueueEyeSequence("TIRED:0, EARS_1:0, BLINK:0.5, DOWN_L:0.6, TIRED:0.8");
                        if (dlv >= 2 && low_batt_visual_cb_) {
                            int pct = (bat >= 0) ? std::min(100, bat * 5) : 5;
                            low_batt_visual_cb_(pct);
                        }
                    }
                }

                uint8_t lv = std::max(deferred_low_batt_ev_, stable_low_batt_lv_.load());
                if (lv > 0 && !blocked) {
                    int64_t lw = last_batt_warn_us_.load();
                    int64_t min_gap = (lv >= 2) ? 180000000LL : 600000000LL;  // 3m severe / 10m general
                    bool allow = (lw == 0) || (lv > last_batt_warn_lv_) || (now - lw >= min_gap);
                    deferred_low_batt_ev_ = 0;
                    if (allow) {
                        last_batt_warn_us_.store(now);
                        last_batt_warn_lv_ = lv;
                        ESP_LOGI(TAG, "LowBatt warn level=%d bat=%d/20 (%.2fV) chg=%d night=%d",
                                 (int)lv, bat, GetBatteryVoltage(), chg, is_night ? 1 : 0);
                        if (IsAiTurnActive(now)) {
                            // Mid-conversation: defer SFX via M1 & defer TIRED/flash until speech ends
                            if (!is_night) {
                                QueueDeferredSfx("ttom_low_battery_04a", true);
                            }
                            deferred_low_batt_eyes_lv_ = lv;
                            deferred_low_batt_eyes_us_ = now;
                        } else {
                            {
                                ScopedRecLock lk(state_mutex_);
                                CancelChoreo();
                                eye_mode_.store(EYE_MANUAL);
                                idle_resume_us_ = now + 6000000LL;
                            }
                            EnqueueEyeSequence("TIRED:0, EARS_1:0, BLINK:0.5, DOWN_L:0.6, TIRED:0.8");
                            if (!is_night) {
                                SendSonixText("playEffect(ttom_low_battery_04a)");
                            }
                            if (lv >= 2 && low_batt_visual_cb_) {
                                int pct = (bat >= 0) ? std::min(100, bat * 5) : 5;
                                low_batt_visual_cb_(pct);
                            }
                        }
                    }
                }
            }
        }

        // [M1] Dispatch deferred tool SFX only after AI TTS reply finishes (max 4s wait, else discard).
        {
            std::string fire_sfx;
            {
                ScopedRecLock lk(state_mutex_);
                if (!pending_sfx_.empty()) {
                    int64_t elapsed = now - pending_sfx_queued_us_;
                    bool spk_busy = ai_speaking_.load() || (GetSpeakerQueued() > 0) || IsSonixSpeakerBusy();
                    if (spk_busy) {
                        pending_sfx_saw_speech_ = true;
                    }
                    if (elapsed >= 4000000LL) {
                        ESP_LOGW(TAG, "M1 deferred SFX '%s' timed out after 4s, discarding", pending_sfx_.c_str());
                        pending_sfx_.clear();
                        pending_sfx_saw_speech_ = false;
                    } else if (!spk_busy && !IsInfoOrCastBlocking() && (pending_sfx_saw_speech_ || elapsed >= 900000LL)) {
                        fire_sfx = pending_sfx_;
                        pending_sfx_.clear();
                        pending_sfx_saw_speech_ = false;
                    }
                }
            }
            if (!fire_sfx.empty()) {
                SendSonixText("playEffect(" + fire_sfx + ")");
            }
        }

        // [Stage 12] Flush deferred speaking emotion animation cleanly at sentence pause (0 SD-NAND stall during TTS!)
        {
            std::string fire_emo;
            {
                ScopedRecLock lk(state_mutex_);
                if (!pending_emo_anim_.empty()) {
                    if (now - pending_emo_us_ >= 6000000LL) {
                        pending_emo_anim_.clear();
                    } else if (!ai_speaking_.load() && GetSpeakerQueued() == 0 && !IsSonixSpeakerBusy() &&
                               !lcd_live_mode_.load() && !IsInfoOrCastBlocking() &&
                               eye_mode_.load() != EYE_CUSTOM && IsSingEyeAllowed()) {
                        fire_emo = pending_emo_anim_;
                        pending_emo_anim_.clear();
                    }
                }
            }
            if (!fire_emo.empty()) {
                SendSonixText("animate(" + fire_emo + ",1,0.0)");
            }
        }

        // [T1 v1.8.13.7 + v1.8.13.11] Release deferred/paused custom skin once speaker is truly idle
        // (>400ms after last PCM push) and no high-priority info screen (token/QR/cast/OTA) is active!
        {
            std::string fire_skin;
            uint8_t fire_fx = FX_SOLID;
            bool spk_clear = !ai_speaking_.load() && (GetSpeakerQueued() == 0) && !IsSonixSpeakerBusy() &&
                             (now - last_spk_push_us_.load() > 400000LL) &&
                             !upload_busy_.load() && !repeater_active_.load() &&
                             !lcd_live_mode_.load() && !IsInfoOrCastBlocking();
            if (spk_clear) {
                ScopedRecLock lk(state_mutex_);
                if (!pending_skin_anim_.empty()) {
                    fire_skin = pending_skin_anim_;
                    fire_fx = pending_skin_fx_;
                    pending_skin_anim_.clear();
                    ESP_LOGI(TAG, "Applying deferred skin '%s' after speech idle", fire_skin.c_str());
                    StartSkinLoopNow(fire_skin, fire_fx);
                } else if (skin_resume_pending_.load() && skin_paused_.load() &&
                           eye_mode_.load() == EYE_CUSTOM) {
                    std::string resume_anim = custom_loop_anim_;
                    next_auto_us_ = now + CustomLoopPeriodUs(resume_anim);
                    skin_resume_pending_.store(false);
                    skin_paused_.store(false);
                    if (!resume_anim.empty()) {
                        if (lcd_live_mode_.load()) {
                            SetLcdLiveMode(false);
                        }
                        SendSonixText("animate(" + resume_anim + ",20,0.0)");
                        ESP_LOGI(TAG, "Resumed paused custom skin '%s' after speech idle", resume_anim.c_str());
                    }
                }
            }
        }

        // Dispatch due non-blocking choreography steps (never stalls SpiTaskLoop audio!)
        for (;;) {
            char step_cmd[48] = {0};
            {
                ScopedRecLock lk(state_mutex_);
                int best = -1;
                for (int i = 0; i < choreo_count_; ++i) {
                    if (choreo_steps_[i].due_us <= now) {
                        if (best < 0 || choreo_steps_[i].due_us < choreo_steps_[best].due_us) {
                            best = i;
                        }
                    }
                }
                if (best >= 0) {
                    strncpy(step_cmd, choreo_steps_[best].cmd, sizeof(step_cmd) - 1);
                    choreo_steps_[best] = choreo_steps_[choreo_count_ - 1];
                    choreo_count_--;
                }
            }
            if (step_cmd[0] == '\0') break;
            SendSonixText(step_cmd);
        }

        // Safety auto-close jaw 260ms after speech finishes (fast speed=10 so it snaps shut cleanly, never creeps!)
        if (mouth_is_open_.load()) {
            int64_t lmo = last_mouth_open_us_.load();
            if (lmo > 0 && (now - lmo > 260000LL)) {
                mouth_is_open_.store(false);
                mouth_req_.store((uint16_t)((10U << 8) | 235U));
            }
        }

        // [D1] Deferred safety close for hardware lip-sync: let Sonix finish the last syllables
        // instead of slamming shut early; send one fallback close once speaker is truly idle (or 3s max).
        int64_t phc = pending_hw_close_us_.load();
        if (phc > 0) {
            bool spk_idle = (GetSpeakerQueued() == 0) && !IsSonixSpeakerBusy();
            if (spk_idle || (now - phc >= 3000000LL)) {
                if (pending_hw_close_us_.compare_exchange_strong(phc, 0)) {
                    mouth_is_open_.store(false);
                    mouth_req_.store((uint16_t)((10U << 8) | 235U));
                }
            }
        }

        // [E1] Game delayed reveal (e.g. DICE_ROLL -> D_d1_d2 after 1.1s)
        {
            // Keep validation and dispatch together so a newer game cannot slip in between.
            ScopedRecLock lk(state_mutex_);
            if (game_reveal_pending_ && now >= game_reveal_us_) {
                game_reveal_pending_ = false;
                if (eye_mode_.load() == EYE_MANUAL && !game_reveal_anim_.empty()) {
                    StartSkinLoop(game_reveal_anim_, FX_SOLID);
                    SendSonixText("testmot(1,1)");
                }
            }
        }

        // [E1 + v1.8.7] Auto-resume natural alive blinking after one-shot shows/games/dramas/wooden-fish
        {
            ScopedRecLock lk(state_mutex_);
            if (idle_resume_us_ > 0 && now >= idle_resume_us_) {
                idle_resume_us_ = 0;
                muyu_mode_ = false;
                if (eye_mode_.load() == EYE_MV_ONCE ||
                    (eye_mode_.load() == EYE_MANUAL && !timer_active_ && !game_reveal_pending_)) {
                    eye_mode_.store(EYE_ALIVE);
                    next_auto_us_ = now + 400000LL;
                }
            }
        }

        // [E1 + v1.8.13.1] DJ Party high-frequency disco ear dance (direct 0x5361 ear_move @ 350ms, ~2.85Hz) & track loop
        if (eye_mode_.load() == EYE_DJ_DANCE && !lcd_live_mode_.load()) {
            std::string play_track;
            uint8_t beat_ear = 0;
            {
                ScopedRecLock lk(state_mutex_);
                if (now >= dj_next_track_us_ && !dj_track_.empty()) {
                    play_track = dj_track_;
                    dj_next_track_us_ = now + 15200000LL;
                }
                if (now >= dj_next_beat_us_ && cmd_queue_ && uxQueueMessagesWaiting(cmd_queue_) < 6 &&
                    (now - last_spk_push_us_.load() > 600000LL)) {
                    // Full-throw high(3) <-> low(1) alternating disco bounce every 350ms (5x faster than legacy {1,3,4,5}@880ms!)
                    static const uint8_t kEarBeatSeq[2] = {3, 1};
                    beat_ear = kEarBeatSeq[dj_beat_step_++ & 1U];
                    dj_next_beat_us_ = now + 350000LL;
                }
            }
            if (!play_track.empty()) {
                SendSonixText("playEffect(" + play_track + ")");
            }
            if (beat_ear != 0) {
                SendTomExt(0x03, beat_ear, 0, 0, 0, 0, true);
            }
        }

        // [E1] On-board countdown timer / 5-stage Pomodoro / sleep-off
        {
            ScopedRecLock lk(state_mutex_);
            uint8_t new_pomo_stage = 0;
            if (timer_active_ && timer_mode_ == "focus" && timer_total_sec_ > 0 && now < timer_end_us_) {
                uint32_t rem_sec = (uint32_t)((timer_end_us_ - now) / 1000000LL);
                uint8_t want_stage = 5;
                float ratio = (float)rem_sec / (float)timer_total_sec_;
                if ((timer_total_sec_ >= 90 && rem_sec <= 60) || ratio <= 0.12f) want_stage = 1;
                else if (ratio <= 0.30f) want_stage = 2;
                else if (ratio <= 0.55f) want_stage = 3;
                else if (ratio <= 0.80f) want_stage = 4;
                if (want_stage != pomo_stage_) {
                    pomo_stage_ = want_stage;
                    new_pomo_stage = want_stage;
                }
            }
            if (new_pomo_stage > 0 && !timer_skin_.empty() &&
                (pending_skin_anim_ == timer_skin_ ||
                 (eye_mode_.load() == EYE_CUSTOM && custom_loop_anim_ == timer_skin_))) {
                timer_skin_ = "HUD_POMO_" + std::to_string((unsigned)new_pomo_stage);
                StartSkinLoop(timer_skin_, light_fx_.load());
                SendSonixText("testmot(1,1)");
                ESP_LOGI(TAG, "Pomodoro stage -> HUD_POMO_%u", (unsigned)new_pomo_stage);
            }
            if (timer_active_ && now >= timer_end_us_) {
                bool sleep = timer_mode_ == "sleep";
                FinishTimerLocked();
                if (!sleep) {
                    if (eye_mode_.load() == EYE_ALIVE && !IsInfoOrCastBlocking()) {
                        eye_mode_.store(EYE_MANUAL);
                        idle_resume_us_ = now + 9000000LL;
                        SendSonixText("animate(SURPRISED,1,0.0)");
                    }
                    UpdatePetStats(0, 10, 15);
                    // Temporary overlay only. An explicit effect/brightness change cancels it.
                    alarm_fx_until_us_.store(now + 9000000LL);
                    SendSonixText("playEffect(timer_alarm)");
                    RunCombo("ear_dance");
                }
            }
        }

        // [E1] Virtual pet gentle decay (every 10 minutes)
        {
            std::string swap_pet_anim;
            {
                ScopedRecLock lk(state_mutex_);
                if (now - last_pet_decay_us_ >= 600000000LL) {
                    last_pet_decay_us_ = now;
                    UpdatePetStats(-2, -1, 0);
                    if (eye_mode_.load() == EYE_CUSTOM && custom_loop_anim_.rfind("HUD_PET_", 0) == 0) {
                        std::string want = CurrentPetHudAnim();
                        if (want != custom_loop_anim_) swap_pet_anim = want;
                    }
                }
            }
            if (!swap_pet_anim.empty()) {
                StartSkinLoop(swap_pet_anim, FX_SOLID);
            }
        }

        // Real 22Hz hardware PWM light FX (zero SD-NAND wear via TOMX 0x5361!)
        if (ext_ready_.load() && !night_dim_.load() && !force_full_bri_.load()) {
            int sb = sing_bri_override_.load();
            uint8_t fx = (now < alarm_fx_until_us_.load()) ? static_cast<uint8_t>(FX_PARTY)
                                                           : light_fx_.load();
            if (sb > 0) {
                int ub = std::clamp(user_bri_.load(), 10, 100);
                int target_bri = std::clamp((ub * sb) / 100, 10, 100);
                if (last_fx_bri_ != target_bri) {
                    if (SendTomExt(0x01, (uint8_t)target_bri, 0, 0, 0, 0, true)) {
                        last_fx_bri_ = target_bri;
                    }
                }
            } else if (fx == FX_SOLID) {
                int ub = user_bri_.load();
                if (last_fx_bri_ != ub) {
                    if (SendTomExt(0x01, (uint8_t)std::clamp(ub, 0, 100), 0, 0, 0, 0, true)) {
                        last_fx_bri_ = ub;
                    }
                }
            } else if (now >= next_fx_us) {
                next_fx_us = now + 45000LL;  // ~22Hz
                uint32_t ms = (uint32_t)(now / 1000LL);
                int bri = 100;
                if (fx == FX_BREATH) {
                    float ph = (float)(ms % 3200U) * (6.2831853f / 3200.0f);
                    bri = 6 + (int)((0.5f - 0.5f * cosf(ph)) * 94.0f + 0.5f);
                } else if (fx == FX_SLEEPY) {
                    float ph = (float)(ms % 4800U) * (6.2831853f / 4800.0f);
                    bri = 3 + (int)((0.5f - 0.5f * cosf(ph)) * 23.0f + 0.5f);
                } else if (fx == FX_HEARTBEAT) {
                    uint32_t t = ms % 1150U;
                    if (t < 110)      bri = 10 + (int)(90U * t / 110U);
                    else if (t < 240) bri = 100 - (int)(74U * (t - 110) / 130U);
                    else if (t < 330) bri = 26 + (int)(56U * (t - 240) / 90U);
                    else if (t < 520) bri = 82 - (int)(72U * (t - 330) / 190U);
                    else              bri = 10;
                } else if (fx == FX_PARTY) {
                    uint32_t step = (ms / 140U) % 4U;
                    bri = (step == 0 || step == 2) ? 100 : 20;
                }
                bri = std::clamp(bri, 0, 100);
                if (bri != last_fx_bri_) {
                    if (SendTomExt(0x01, (uint8_t)bri, 0, 0, 0, 0, true)) {
                        last_fx_bri_ = bri;
                    }
                }
            }
        }

        // Auto eye modes & persistent skin/show loop renewal
        // Never open SD-NAND .savi files during TTS speech — prevents Sonix Core 0 audio pump stalls!
        int64_t spk_idle_us = now - last_spk_push_us_.load();
        uint8_t em = eye_mode_.load();
        bool due = false;
        {
            ScopedRecLock lk(state_mutex_);
            due = (em != EYE_MANUAL && em != EYE_MV_ONCE && now >= next_auto_us_);
        }
        if (due && !lcd_live_mode_.load() && !IsInfoOrCastBlocking() && !repeater_active_.load() && !upload_busy_.load()) {
            if (em == EYE_MY_MV1 && spk_idle_us > 500000LL) {
                SendSonixText("animate(MY_MV1_A-01,1,0.0)");
                SendSonixText("playEffect(my_mv1)");
                SendSonixText("queueAnimation(MY_MV1_B-01,1,0.0)");
                ScopedRecLock lk(state_mutex_);
                next_auto_us_ = now + 18900000LL;
            } else if (((em == EYE_CUSTOM && !skin_paused_.load()) || em == EYE_DJ_DANCE) && spk_idle_us > 500000LL) {
                std::string anim;
                {
                    ScopedRecLock lk(state_mutex_);
                    anim = custom_loop_anim_;
                    next_auto_us_ = now + CustomLoopPeriodUs(anim);
                }
                if (!anim.empty()) {
                    SendSonixText("animate(" + anim + ",20,0.0)");
                }
            } else if (em == EYE_EST666_ONCE && spk_idle_us > 500000LL) {
                bool first = false;
                {
                    ScopedRecLock lk(state_mutex_);
                    if (!est666_greeted_) {
                        est666_greeted_ = true;
                        first = true;
                        next_auto_us_ = now + 4100000LL;
                    } else {
                        next_auto_us_ = now + 47500000LL;
                    }
                }
                if (first) {
                    SendSonixText("animate(EST666-01,1,0.0)");
                } else {
                    SendSonixText("animate(EST666,20,0.0)");
                }
            } else if (spk_idle_us > 2000000LL && now >= ai_busy_until_us_.load()) {
                const char* pick = DefaultBlinkAnim();
                int64_t delay_us = 3000000LL;
                if (em == EYE_ALIVE) {
                    if (sexy_default_.load()) {
                        pick = kSexyAliveAnims[esp_random() % (sizeof(kSexyAliveAnims) / sizeof(kSexyAliveAnims[0]))];
                    } else {
                        pick = kAliveAnims[esp_random() % (sizeof(kAliveAnims) / sizeof(kAliveAnims[0]))];
                    }
                    delay_us = 2800000LL + (int64_t)(esp_random() % 2600000U);
                } else if (em == EYE_CUTE) {
                    pick = kCuteAnims[esp_random() % (sizeof(kCuteAnims) / sizeof(kCuteAnims[0]))];
                    delay_us = 2200000LL + (int64_t)(esp_random() % 2000000U);
                } else if (em == EYE_PLAYFUL) {
                    pick = kPlayfulAnims[esp_random() % (sizeof(kPlayfulAnims) / sizeof(kPlayfulAnims[0]))];
                    delay_us = 2400000LL + (int64_t)(esp_random() % 2200000U);
                } else if (em == EYE_SLEEPY) {
                    pick = kSleepyAnims[esp_random() % (sizeof(kSleepyAnims) / sizeof(kSleepyAnims[0]))];
                    delay_us = 3200000LL + (int64_t)(esp_random() % 2500000U);
                } else if (em == EYE_DRAMA) {
                    pick = kDramaAnims[esp_random() % (sizeof(kDramaAnims) / sizeof(kDramaAnims[0]))];
                    delay_us = 3600000LL + (int64_t)(esp_random() % 2000000U);
                    if ((esp_random() % 2) == 0) {
                        SendTomExt(0x03, (uint8_t)(1 + (esp_random() % 3)));
                    }
                }
                char cmd[64];
                snprintf(cmd, sizeof(cmd), "animate(%s,1,0.0)", pick);
                SendSonixText(cmd);
                ScopedRecLock lk(state_mutex_);
                next_auto_us_ = now + delay_us;
            }
        }

        // [v1.5.1] Drive standby watchface on this existing 20ms task (zero extra task stack -> +4.5KB DRAM!)
        if (idle_tick_cb_) {
            idle_tick_cb_();
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

std::string TomSpiBridge::NormalizeSonixCommand(std::string c) const {
    auto trim = [](std::string s) {
        size_t a = s.find_first_not_of(" \t\r\n");
        size_t b = s.find_last_not_of(" \t\r\n");
        return (a == std::string::npos) ? std::string() : s.substr(a, b - a + 1);
    };
    c = trim(c);
    size_t lp = c.find('(');
    size_t rp = c.rfind(')');
    if (lp != std::string::npos && rp != std::string::npos && rp > lp) {
        std::string fn = trim(c.substr(0, lp));
        std::string args = c.substr(lp + 1, rp - lp - 1);
        std::string clean;
        size_t pos = 0;
        while (pos <= args.size()) {
            size_t cm = args.find(',', pos);
            std::string tok = (cm == std::string::npos) ? args.substr(pos) : args.substr(pos, cm - pos);
            if (!clean.empty()) clean += ',';
            clean += trim(tok);
            if (cm == std::string::npos) break;
            pos = cm + 1;
        }
        c = fn + "(" + clean + ")";
    }
    if (c.rfind("setBrightness(", 0) == 0) {
        c = "setBrigthness(" + c.substr(14);
    }
    if (c.rfind("setVolume(", 0) == 0) {
        size_t r = c.find(')');
        if (r != std::string::npos && r > 10) {
            int v = std::clamp(atoi(c.substr(10, r - 10).c_str()), 11, 100);
            c = "setVolume(" + std::to_string(v) + ")";
        }
    } else if (c.rfind("testmot(", 0) == 0 && c.find(',') == std::string::npos) {
        size_t r = c.find(')');
        if (r != std::string::npos && r > 8) {
            c = "testmot(1," + c.substr(8, r - 8) + ")";
        }
    } else if (c.rfind("animate(", 0) == 0 || c.rfind("queueAnimation(", 0) == 0) {
        size_t l = c.find('(');
        size_t r = c.rfind(')');
        size_t c1 = c.find(',', l + 1);
        size_t c2 = (c1 != std::string::npos) ? c.find(',', c1 + 1) : std::string::npos;
        if (l != std::string::npos && c1 != std::string::npos && c2 != std::string::npos && r > c2) {
            std::string fn = c.substr(0, l);
            std::string name = c.substr(l + 1, c1 - l - 1);
            int loops = std::clamp(atoi(c.substr(c1 + 1, c2 - c1 - 1).c_str()), 1, 99);
            float dly = std::clamp((float)atof(c.substr(c2 + 1, r - c2 - 1).c_str()), 0.0f, 999.9f);
            char dbuf[16];
            snprintf(dbuf, sizeof(dbuf), "%.1f", dly);
            c = fn + "(" + name + "," + std::to_string(loops) + "," + dbuf + ")";
        }
    }
    return c;
}

bool TomSpiBridge::SendSonixText(const std::string& cmd, uint16_t post_delay_ms) {
    if (!cmd_queue_) return false;
    std::string norm = NormalizeSonixCommand(cmd);
    if (norm.empty()) return false;
    if (norm.rfind("animate(", 0) == 0 || norm.rfind("queueAnimation(", 0) == 0 ||
        norm.rfind("playEffect(", 0) == 0) {
        anim_cmds_.fetch_add(1);
        int64_t age = esp_timer_get_time() - last_spk_push_us_.load();
        if (age < 400000LL) {
            anim_during_speech_.fetch_add(1);
            ESP_LOGW(TAG, "DIAG SD-NAND script during speech: %s", norm.c_str());
        }
    }
    if (norm.rfind("setVolume(", 0) == 0) {
        if (norm == last_vol_cmd_) return true;
        last_vol_cmd_ = norm;
    }
    std::string raw = "0" + norm;
    CmdItem item = {};
    item.type = PKT_CMD;
    item.len = CMD_PAYLOAD_SZ;
    item.post_delay_ms = post_delay_ms;
    strncpy((char*)item.payload, raw.c_str(), sizeof(item.payload) - 1);
    return xQueueSend(cmd_queue_, &item, pdMS_TO_TICKS(50)) == pdTRUE;
}

bool TomSpiBridge::SendTomExt(uint8_t sub, uint8_t p1, uint8_t p2, uint8_t p3,
                              uint8_t p4, uint8_t p5, bool non_blocking) {
    if (!cmd_queue_) return false;
    if (non_blocking && uxQueueMessagesWaiting(cmd_queue_) > 6) return false;
    CmdItem item = {};
    item.type = PKT_TOM_EXT;
    item.len = 8;
    item.payload[0] = sub;
    item.payload[1] = p1;
    item.payload[2] = p2;
    item.payload[3] = p3;
    item.payload[4] = p4;
    item.payload[5] = p5;
    return xQueueSend(cmd_queue_, &item, non_blocking ? 0 : pdMS_TO_TICKS(50)) == pdTRUE;
}

void TomSpiBridge::SetBrightness(int bri) {
    ScopedRecLock lk(state_mutex_);
    timer_saved_fx_ = -1;
    if (!timer_skin_.empty() && pending_skin_anim_ == timer_skin_) pending_skin_fx_ = FX_SOLID;
    alarm_fx_until_us_.store(0);
    bri = std::clamp(bri, 0, 100);
    user_bri_.store(bri);
    light_fx_.store(FX_SOLID);
    last_fx_bri_ = bri;
    if (ext_ready_.load()) {
        SendTomExt(0x01, (uint8_t)bri);
    }
}

void TomSpiBridge::SetLightFx(uint8_t fx) {
    alarm_fx_until_us_.store(0);
    light_fx_.store(fx);
    last_fx_bri_ = -1;
    if (fx == FX_SOLID && ext_ready_.load()) {
        int ub = user_bri_.load();
        SendTomExt(0x01, (uint8_t)ub);
        last_fx_bri_ = ub;
    }
}

// [E1-c] Strict whitelist for RAW:/CMD:/fallback Sonix scripts (blocks SD-NAND writes & config mutations)
bool TomSpiBridge::IsAllowedSonixScript(const std::string& raw, std::string& clean_out) {
    std::string s;
    s.reserve(raw.size());
    for (char ch : raw) {
        if (ch == '\r' || ch == '\n') continue;
        s.push_back(ch);
    }
    s = TrimStr(s);
    if (s.empty() || s.size() > 110) return false;

    size_t lp = s.find('(');
    size_t rp = s.rfind(')');
    if (lp == std::string::npos || rp != s.size() - 1 || lp == 0) return false;
    for (size_t i = lp + 1; i < rp; ++i) {
        unsigned char c = static_cast<unsigned char>(s[i]);
        if (c < 0x20 || c == '(' || c == ')' || c == ';') return false;
    }
    std::string fn = TrimStr(s.substr(0, lp));
    static const char* kAllowed[] = {
        "animate", "queueAnimation", "stopAnimation",
        "playEffect", "playBackgroundEffect", "stopBackgroundEffects",
        "testmot", "setVolume",
    };
    bool ok = false;
    for (const char* w : kAllowed) {
        if (fn == w) { ok = true; break; }
    }
    if (!ok) return false;
    clean_out = s;
    return true;
}

int64_t TomSpiBridge::CustomLoopPeriodUs(const std::string& anim_name) {
    if (anim_name.rfind("REAL_", 0) == 0 ||
        anim_name == "PIXAR_CAT" ||
        anim_name == "DRAGON_FIRE" ||
        anim_name == "SNAKE_JADE" ||
        anim_name == "HUMAN_HAZEL" ||
        anim_name == "HUMAN_BLUE" ||
        anim_name == "CYBER_IRIS") {
        return 119500000LL;
    }
    if (anim_name == "FX_SLEEP" || anim_name == "FX_NIGHT") return 79500000LL;
    if (anim_name == "FX_BREATH") return 63500000LL;
    if (anim_name == "FX_PARTY")  return 31500000LL;
    if (anim_name == "FX_HEART")  return 27500000LL;
    if (anim_name == "DUAL_CHASE") return 79500000LL;
    if (anim_name == "DUAL_PORTAL" || anim_name == "DUAL_PONG") return 59500000LL;
    if (anim_name.rfind("HUD_POMO_", 0) == 0 ||
        anim_name.rfind("HUD_PET_", 0) == 0 ||
        anim_name.rfind("HUD_WX_", 0) == 0) {
        return 39500000LL;
    }
    return 28000000LL;
}

void TomSpiBridge::StartSkinLoopNow(const std::string& anim_name, uint8_t fx) {
    think_fx_active_.store(false);
    {
        ScopedRecLock lk(state_mutex_);
        CancelChoreo();
        pending_emo_anim_.clear();
        pending_skin_anim_.clear();
        custom_loop_anim_ = anim_name;
        game_reveal_pending_ = false;
        idle_resume_us_ = 0;
        eye_mode_.store(EYE_CUSTOM);
        next_auto_us_ = esp_timer_get_time() + CustomLoopPeriodUs(anim_name);
    }
    skin_paused_.store(false);
    skin_resume_pending_.store(false);
    // Ensure live LCD mode is released BEFORE animate() so tom_ext_video_hook never cancels it!
    if (lcd_live_mode_.load()) {
        SetLcdLiveMode(false);
    }
    SetLightFx(fx);
    SendSonixText("animate(" + anim_name + ",20,0.0)");
}

void TomSpiBridge::StartSkinLoop(const std::string& anim_name, uint8_t fx) {
    int64_t now = esp_timer_get_time();
    // [v1.8.13.7] Defer ONLY when speaker audio is actually active (prevents SD-NAND TTS stutter).
    // Do NOT defer on THINK/LISTEN ai_busy_until_us_ so voice set_eyes switches instantly (~50ms)!
    bool spk_busy = ai_speaking_.load() || (GetSpeakerQueued() > 0) || IsSonixSpeakerBusy() ||
                    (now - last_spk_push_us_.load() <= 400000LL);
    if (spk_busy) {
        ScopedRecLock lk(state_mutex_);
        pending_skin_anim_ = anim_name;
        pending_skin_fx_ = fx;
        pending_skin_us_ = now;
        ESP_LOGI(TAG, "Deferred skin '%s' until speaker finishes", anim_name.c_str());
        return;
    }
    StartSkinLoopNow(anim_name, fx);
}

void TomSpiBridge::StartEyeMode(uint8_t mode) {
    int64_t now = esp_timer_get_time();
    think_fx_active_.store(false);
    uint8_t prev_mode = eye_mode_.load();
    {
        ScopedRecLock lk(state_mutex_);
        CancelChoreo();
        pending_skin_anim_.clear();
        game_reveal_pending_ = false;
        idle_resume_us_ = 0;
        est666_greeted_ = false;
        eye_mode_.store(mode);
        next_auto_us_ = now + 80000LL;
    }
    skin_paused_.store(false);
    skin_resume_pending_.store(false);
    if (mode == EYE_SLEEPY) {
        SetLightFx(FX_SLEEPY);
    } else if (mode == EYE_EST666_ONCE || mode == EYE_ALIVE) {
        SetLightFx(FX_SOLID);
    }
    // [v1.8.13.7] When leaving a looping custom skin/show back to natural/mood eyes, stop the old
    // SD-NAND .savi loop immediately so it never lingers or causes TTS audio stutter!
    bool was_loop_show = (prev_mode == EYE_CUSTOM || prev_mode == EYE_DJ_DANCE ||
                          prev_mode == EYE_MY_MV1 || prev_mode == EYE_MV_ONCE ||
                          prev_mode == EYE_EST666_ONCE);
    bool is_alive_mood = (mode == EYE_ALIVE || mode == EYE_CUTE || mode == EYE_PLAYFUL ||
                          mode == EYE_SLEEPY || mode == EYE_DRAMA);
    if (was_loop_show && is_alive_mood) {
        bool spk_busy = ai_speaking_.load() || (GetSpeakerQueued() > 0) || IsSonixSpeakerBusy() ||
                        (now - last_spk_push_us_.load() <= 400000LL);
        if (spk_busy) {
            SendSonixText("stopAnimation()");
            ScopedRecLock lk(state_mutex_);
            pending_emo_anim_ = DefaultBlinkAnim();
            pending_emo_us_ = now;
        } else {
            if (lcd_live_mode_.load()) {
                SetLcdLiveMode(false);
            }
            SendSonixText(DefaultBlinkCmd());
            ScopedRecLock lk(state_mutex_);
            next_auto_us_ = now + 2200000LL;
        }
    }
}

void TomSpiBridge::CancelChoreo() {
    ScopedRecLock lk(state_mutex_);
    choreo_count_ = 0;
}

void TomSpiBridge::ScheduleChoreo(int delay_ms, const std::string& sonix_cmd) {
    if (sonix_cmd.empty()) return;
    if (delay_ms <= 0) {
        SendSonixText(sonix_cmd);
        return;
    }
    ScopedRecLock lk(state_mutex_);
    if (choreo_count_ >= kMaxChoreoSteps) return;
    ChoreoStep& st = choreo_steps_[choreo_count_++];
    st.due_us = esp_timer_get_time() + (int64_t)delay_ms * 1000LL;
    memset(st.cmd, 0, sizeof(st.cmd));
    strncpy(st.cmd, sonix_cmd.c_str(), sizeof(st.cmd) - 1);
}

bool TomSpiBridge::EnqueueEyeSequence(const std::string& seq_text) {
    think_fx_active_.store(false);
    size_t start = 0;
    bool first = true;
    int sent = 0;
    while (start < seq_text.size()) {
        size_t comma = seq_text.find(',', start);
        std::string tok = TrimStr((comma == std::string::npos) ? seq_text.substr(start) : seq_text.substr(start, comma - start));
        if (!tok.empty()) {
            std::string name = tok;
            float delay_sec = 0.0f;
            size_t colon = tok.find(':');
            if (colon != std::string::npos && colon > 0) {
                name = TrimStr(tok.substr(0, colon));
                delay_sec = std::clamp((float)atof(tok.substr(colon + 1).c_str()), 0.0f, 30.0f);
            }
            if (IsSafeAnimName(name)) {
                char cmd[96];
                snprintf(cmd, sizeof(cmd), "%s(%s,1,%.1f)", first ? "animate" : "queueAnimation", name.c_str(), delay_sec);
                SendSonixText(cmd);
                first = false;
                sent++;
            }
        }
        if (comma == std::string::npos) break;
        start = comma + 1;
    }
    return sent > 0;
}

void TomSpiBridge::UpdatePetStats(int d_hunger, int d_mood, int d_aff) {
    ScopedRecLock lk(state_mutex_);
    pet_hunger_ = std::clamp(pet_hunger_ + d_hunger, 0, 100);
    pet_mood_   = std::clamp(pet_mood_ + d_mood, 0, 100);
    pet_aff_    = std::clamp(pet_aff_ + d_aff, 0, 999);
}

std::string TomSpiBridge::CurrentPetHudAnim() const {
    if (pet_hunger_ <= 30) return "HUD_PET_HUNGRY";
    if (pet_hunger_ >= 75 && pet_mood_ >= 75) return "HUD_PET_HAPPY";
    return "HUD_PET_NORM";
}

void TomSpiBridge::ShowPetHud() {
    std::string anim;
    {
        ScopedRecLock lk(state_mutex_);
        muyu_mode_ = false;
        anim = CurrentPetHudAnim();
    }
    StartSkinLoop(anim, FX_SOLID);
    if (anim == "HUD_PET_HUNGRY") {
        SendSonixText("testmot(1,3)");
    } else if (anim == "HUD_PET_HAPPY") {
        SendSonixText("testmot(1,1)");
    }
}

bool TomSpiBridge::IsAiTurnActive(int64_t now) const {
    return ai_speaking_.load() || (GetSpeakerQueued() > 0) || IsSonixSpeakerBusy() ||
           (now < ai_busy_until_us_.load());
}

void TomSpiBridge::QueueDeferredSfx(const std::string& sfx_name, bool in_ai_turn) {
    if (sfx_name.empty()) return;
    if (!in_ai_turn) {
        SendSonixText("playEffect(" + sfx_name + ")");
        return;
    }
    int64_t now = esp_timer_get_time();
    ScopedRecLock lk(state_mutex_);
    pending_sfx_ = sfx_name;
    pending_sfx_queued_us_ = now;
    pending_sfx_saw_speech_ = ai_speaking_.load() || (GetSpeakerQueued() > 0) || IsSonixSpeakerBusy();
}

void TomSpiBridge::TapWoodenFish() {
    think_fx_active_.store(false);
    int64_t now = esp_timer_get_time();
    bool in_ai = IsAiTurnActive(now);
    uint32_t merit = 0;
    {
        ScopedRecLock lk(state_mutex_);
        CancelChoreo();
        pending_emo_anim_.clear();
        muyu_mode_ = true;
        game_reveal_pending_ = false;
        idle_resume_us_ = now + 8000000LL;  // Auto-exit wooden fish 8s after last tap (consecutive taps refresh!)
        eye_mode_.store(EYE_MANUAL);
        muyu_merit_++;
        merit = muyu_merit_;
        UpdatePetStats(0, 3, 2);
    }
    SetLightFx(FX_SOLID);
    SendSonixText("animate(HUD_MUYU,1,0.0)");
    // [M1] Defer sfx_muyu until after AI TTS ("功德加一") finishes so Sonix factory audio never preempts TTS!
    QueueDeferredSfx("sfx_muyu", in_ai);
    if (merit % 10 == 0) {
        ScheduleChoreo(0,   "testmot(1,1)");
        ScheduleChoreo(140, "testmot(1,3)");
        ScheduleChoreo(280, "testmot(1,1)");
    } else {
        SendSonixText((merit & 1U) ? "testmot(1,1)" : "testmot(1,2)");
    }
}

void TomSpiBridge::PlayMyMv1(bool loop_mode) {
    int64_t now = esp_timer_get_time();
    {
        ScopedRecLock lk(state_mutex_);
        CancelChoreo();
        pending_emo_anim_.clear();
        game_reveal_pending_ = false;
        muyu_mode_ = false;
        if (loop_mode) {
            eye_mode_.store(EYE_MY_MV1);
            idle_resume_us_ = 0;
            next_auto_us_ = now + 18900000LL;
        } else {
            eye_mode_.store(EYE_MV_ONCE);
            idle_resume_us_ = now + 19400000LL;
        }
    }
    ai_busy_until_us_.store(now + 19500000LL);
    SetLightFx(FX_SOLID);
    SendSonixText("stopBackgroundEffects()");
    SendSonixText("animate(MY_MV1_A-01,1,0.0)");
    SendSonixText("playEffect(my_mv1)");
    SendSonixText("queueAnimation(MY_MV1_B-01,1,0.0)");
}

void TomSpiBridge::StartDjParty(const std::string& track) {
    int64_t now = esp_timer_get_time();
    std::string anim;
    std::string dj_sfx;
    {
        ScopedRecLock lk(state_mutex_);
        CancelChoreo();
        pending_emo_anim_.clear();
        game_reveal_pending_ = false;
        muyu_mode_ = false;
        idle_resume_us_ = 0;
        if (track == "cyber") {
            dj_track_ = "dj_cyber";
            custom_loop_anim_ = "NEON_CAT";
        } else {
            dj_track_ = "dj_party";
            custom_loop_anim_ = "DISCO_EYE";
        }
        anim = custom_loop_anim_;
        dj_sfx = dj_track_;
        eye_mode_.store(EYE_DJ_DANCE);
        dj_beat_step_ = 0;
        dj_next_track_us_ = now + 15200000LL;
        dj_next_beat_us_  = now + 350000LL;
        next_auto_us_     = now + 28000000LL;
    }
    SetLightFx(FX_SOLID);
    SendSonixText("animate(" + anim + ",20,0.0)");
    SendSonixText("playEffect(" + dj_sfx + ")");
}

bool TomSpiBridge::IsShowPlaying() const {
    uint8_t em = eye_mode_.load();
    return (em == EYE_DJ_DANCE || em == EYE_MY_MV1 || em == EYE_MV_ONCE || em == EYE_EST666_ONCE);
}

void TomSpiBridge::ClearPendingForCast() {
    {
        ScopedRecLock lk(state_mutex_);
        CancelChoreo();
        pending_emo_anim_.clear();
        pending_sfx_.clear();
        pending_sfx_saw_speech_ = false;
        pending_skin_anim_.clear();
        game_reveal_pending_ = false;
    }
    think_fx_active_.store(false);
    skin_resume_pending_.store(false);
    ai_speaking_.store(false);
    ai_busy_until_us_.store(0);
    sing_bri_override_.store(0);
    StopSpeakerStream();
}

void TomSpiBridge::StopActiveShow(bool with_click) {
    int64_t now = esp_timer_get_time();
    {
        ScopedRecLock lk(state_mutex_);
        CancelChoreo();
        dj_track_.clear();
        pending_emo_anim_.clear();
        pending_sfx_.clear();
        game_reveal_pending_ = false;
        muyu_mode_ = false;
        idle_resume_us_ = 0;
        eye_mode_.store(EYE_ALIVE);
        next_auto_us_ = now + 1800000LL;
    }
    skin_paused_.store(false);
    skin_resume_pending_.store(false);
    SetLightFx(FX_SOLID);
    // Stop Channel 1 background audio + preempt Channel 2 long playEffect (dj_party/dj_cyber/my_mv1) with tiny click!
    SendSonixText("stopBackgroundEffects()");
    if (with_click) {
        SendSonixText("playEffect(sfx_click)");
    }
    SendSonixText("stopAnimation()");
    mouth_is_open_.store(false);
    mouth_req_.store((uint16_t)((10U << 8) | 235U));
    SendTomExt(0x03, 2);
    ESP_LOGI(TAG, "Stopped active show cleanly -> EYE_ALIVE");
}

// Called under state_mutex_ by cancellation, replacement and natural expiry.
void TomSpiBridge::FinishTimerLocked() {
    if (!timer_active_) return;
    timer_active_ = false;
    timer_total_sec_ = 0;
    timer_end_us_ = 0;
    if (timer_mode_ == "sleep") {
        SendSonixText("stopBackgroundEffects()");
        ApplyVolume(user_vol_.load());
    }
    if (!timer_skin_.empty()) {
        if (pending_skin_anim_ == timer_skin_) pending_skin_anim_.clear();
        if (eye_mode_.load() == EYE_CUSTOM && custom_loop_anim_ == timer_skin_ &&
            pending_skin_anim_.empty()) {
            int restore = timer_saved_fx_ >= 0 ? timer_saved_fx_ : light_fx_.load();
            StartEyeMode(EYE_ALIVE);
            if (restore != FX_SOLID) SetLightFx(static_cast<uint8_t>(restore));
        }
    }
    timer_skin_.clear();
    timer_mode_.clear();
    timer_saved_fx_ = -1;
}

void TomSpiBridge::StartTimerTask(uint32_t seconds, const std::string& mode) {
    ScopedRecLock lk(state_mutex_);
    FinishTimerLocked();
    alarm_fx_until_us_.store(0);
    if (seconds == 0) return;
    muyu_mode_ = false;
    timer_active_ = true;
    timer_total_sec_ = seconds;
    timer_end_us_ = esp_timer_get_time() + static_cast<int64_t>(seconds) * 1000000LL;
    timer_mode_ = ToLowerCopy(TrimStr(mode));
    if (timer_mode_ == "focus" || timer_mode_ == "sleep") {
        timer_saved_fx_ = light_fx_.load();
        if (timer_mode_ == "focus") {
            pomo_stage_ = 5;
            timer_skin_ = "HUD_POMO_5";
            StartSkinLoop(timer_skin_, FX_SOLID);
        } else {
            if (user_vol_.load() > 55) ApplyVolume(55);
            timer_skin_ = "FX_SLEEP";
            StartSkinLoop(timer_skin_, FX_SLEEPY);
            SendSonixText("playBackgroundEffect(whitenoise)");
        }
    }
}

void TomSpiBridge::FeedSnack(const std::string& snack_raw) {
    think_fx_active_.store(false);
    std::string snack = ToLowerCopy(TrimStr(snack_raw));
    static const struct { const char* key; const char* sfx; const char* react; int ear; } kSnacks[] = {
        {"tacos",     "ttom_sb_munchies_01_tacos",          "HAPPY",      1},
        {"donuts",    "ttom_sb_munchies_02_donuts",         "WINK",       1},
        {"steak",     "ttom_sb_munchies_03_steak",          "HAPPY",      1},
        {"beans",     "ttom_sb_munchies_04_beans",          "CROSS_EYE",  2},
        {"pizza",     "ttom_sb_munchies_05_pizza",          "HAPPY",      1},
        {"cereal",    "ttom_sb_munchies_06_cereal",         "BLINK",      2},
        {"chips",     "ttom_sb_munchies_07_chips",          "LAUGH",      1},
        {"spaghetti", "ttom_sb_munchies_08_spaghetti",      "PUPPY_EYES", 1},
        {"mac",       "ttom_sb_munchies_09_mac_and_cheese", "HAPPY",      1},
        {"cheese",    "ttom_sb_munchies_10_string_cheese",  "WIGGLE_1_2", 1},
        {"yogurt",    "ttom_sb_munchies_11_yogurt",         "PUPPY_EYES", 2},
        {"cucumbers", "ttom_sb_munchies_12_cucumbers",      "SQUINT",     3},
        {"soda",      "ttom_sb_munchies_13_soda",           "SURPRISED",  1},
        {"peppers",   "ttom_sb_munchies_14_peppers",        "FIRE_EYE",   1},
    };
    int pick = -1;
    if (snack == "random" || snack.empty()) {
        pick = (int)(esp_random() % 14U);
    } else {
        for (int i = 0; i < 14; ++i) {
            if (snack == kSnacks[i].key) { pick = i; break; }
        }
    }
    if (pick < 0) pick = 4;  // pizza fallback

    int64_t now = esp_timer_get_time();
    bool in_ai = IsAiTurnActive(now);
    {
        ScopedRecLock lk(state_mutex_);
        CancelChoreo();
        pending_emo_anim_.clear();
        muyu_mode_ = false;
        game_reveal_pending_ = false;
        eye_mode_.store(EYE_MANUAL);
        idle_resume_us_ = now + 8000000LL;
        UpdatePetStats(25, 12, 15);
    }
    ai_busy_until_us_.store(now + 4000000LL);
    SetLightFx(FX_SOLID);
    QueueDeferredSfx(kSnacks[pick].sfx, in_ai);
    SendSonixText(std::string("animate(") + kSnacks[pick].react + ",2,0.0)");
    ScheduleChoreo(60,  "testmot(1,4)");
    ScheduleChoreo(240, "testmot(1,5)");
    ScheduleChoreo(390, "testmot(1,4)");
    ScheduleChoreo(570, "testmot(1,5)");
    ScheduleChoreo(720, "testmot(1,4)");
    ScheduleChoreo(900, "testmot(1,5)");
    char ec[24];
    snprintf(ec, sizeof(ec), "testmot(1,%d)", kSnacks[pick].ear);
    ScheduleChoreo(980, ec);
    if (pick == 13) {  // peppers easter egg
        SetLightFx(FX_HEARTBEAT);
        SendSonixText("queueAnimation(MIND_BLOWN,1,0.2)");
    }
}

bool TomSpiBridge::RunCombo(const std::string& name_raw) {
    think_fx_active_.store(false);
    std::string name = ToLowerCopy(TrimStr(name_raw));
    int64_t now = esp_timer_get_time();
    bool in_ai = IsAiTurnActive(now);
    if (name == "ear_dance") {
        CancelChoreo();
        ScheduleChoreo(0,   "testmot(1,1)");
        ScheduleChoreo(220, "testmot(1,3)");
        ScheduleChoreo(440, "testmot(1,1)");
        ScheduleChoreo(660, "testmot(1,2)");
        return true;
    }
    if (name == "ears") {
        CancelChoreo();
        ScheduleChoreo(0,   "animate(EARS_1,1,0.0)");
        ScheduleChoreo(320, "animate(EARS_3,1,0.0)");
        ScheduleChoreo(640, "animate(EARS_1,1,0.0)");
        ScheduleChoreo(960, "animate(EARS_2,1,0.0)");
        return true;
    }
    if (name == "mouth") {
        CancelChoreo();
        ScheduleChoreo(0,    "animate(MOUTH_10,1,0.0)");
        ScheduleChoreo(280,  "animate(MOUTH_1,1,0.0)");
        ScheduleChoreo(560,  "animate(MOUTH_10,1,0.0)");
        ScheduleChoreo(840,  "animate(MOUTH_2,1,0.0)");
        ScheduleChoreo(1120, "animate(MOUTH_9,1,0.0)");
        ScheduleChoreo(1400, "animate(MOUTH_5,1,0.0)");
        return true;
    }
    if (name == "show") {
        CancelChoreo();
        SetLightFx(FX_SOLID);
        ai_busy_until_us_.store(now + 4000000LL);
        ScheduleChoreo(0,    "animate(HAPPY,1,0.0)");
        QueueDeferredSfx("ttom_intro_01", in_ai);
        ScheduleChoreo(300,  "animate(EARS_3,1,0.0)");
        ScheduleChoreo(620,  "animate(MOUTH_10,1,0.0)");
        ScheduleChoreo(900,  "animate(MOUTH_2,1,0.0)");
        ScheduleChoreo(1180, "animate(MOUTH_9,1,0.0)");
        ScheduleChoreo(1460, "animate(EARS_1,1,0.0)");
        ScheduleChoreo(1780, "animate(WINK,1,0.0)");
        ScheduleChoreo(2130, "animate(MOUTH_5,1,0.0)");
        ScheduleChoreo(2280, "animate(EARS_2,1,0.0)");
        return true;
    }
    if (name == "cute") {
        CancelChoreo();
        EnqueueEyeSequence("NEUTRAL:0, PUPPY_EYES-01:0.2, EARS_1:0, WINK:0.8, HAPPY:0.3");
        QueueDeferredSfx("ttom_intro_02b", in_ai);
        return true;
    }
    if (name == "laugh") {
        CancelChoreo();
        ScheduleChoreo(0,   "animate(LAUGH,1,0.0)");
        QueueDeferredSfx("ttom_intro_05", in_ai);
        ScheduleChoreo(270, "animate(MOUTH_10,1,0.0)");
        ScheduleChoreo(510, "animate(MOUTH_3,1,0.0)");
        ScheduleChoreo(750, "animate(MOUTH_10,1,0.0)");
        ScheduleChoreo(990, "animate(MOUTH_5,1,0.0)");
        return true;
    }
    if (name == "scan") {
        CancelChoreo();
        return EnqueueEyeSequence("LEFT_S:0, NW_S:0.2, UP_S:0.2, NE_S:0.2, RIGHT_S:0.2, SE_S:0.2, DOWN_S:0.2, SW_S:0.2, NEUTRAL:0.2");
    }
    if (name == "tired") {
        CancelChoreo();
        SetLightFx(FX_SLEEPY);
        EnqueueEyeSequence("TIRED:0, EARS_1:0, BLINK:0.5, DOWN_L:0.6, TIRED:0.8");
        QueueDeferredSfx("ttom_low_battery_04a", in_ai);
        return true;
    }
    if (name == "suspicious") {
        CancelChoreo();
        EnqueueEyeSequence("SQUINT:0, EARS_3:0, LEFT_S:0.4, RIGHT_S:0.4, SHIFTY_EYES:0.5, SQUINT:0.6, EARS_2:0");
        QueueDeferredSfx("ttom_wifi_pair_01c", in_ai);
        return true;
    }
    if (name == "dizzy") {
        CancelChoreo();
        EnqueueEyeSequence("LEFT_S:0, UP_S:0.1, RIGHT_S:0.1, DOWN_S:0.1, LEFT_S:0.1, UP_S:0.1, CROSS_EYE:0.3, WIGGLE_1_3:0.5, NEUTRAL:0.4");
        QueueDeferredSfx("ttom_bluetooth_success_01a", in_ai);
        return true;
    }
    if (name == "mindblown") {
        CancelChoreo();
        SetLightFx(FX_HEARTBEAT);
        ScheduleChoreo(0,   "animate(SURPRISED,1,0.0)");
        ScheduleChoreo(120, "animate(EARS_3,1,0.0)");
        ScheduleChoreo(300, "animate(MOUTH_10,1,0.0)");
        QueueDeferredSfx("ttom_intro_04", in_ai);
        ScheduleChoreo(670, "queueAnimation(MIND_BLOWN,1,0.2)");
        ScheduleChoreo(770, "animate(MOUTH_5,1,0.0)");
        return true;
    }
    if (name == "sassy") {
        CancelChoreo();
        SetLightFx(FX_SOLID);
        EnqueueEyeSequence("SQUINT:0, EARS_1:0, ROLL:0.2, SHIFTY_EYES:0.3, ROLL:0.2, EARS_2:0, NEUTRAL:0.3");
        QueueDeferredSfx("ttom_generic_failure_06", in_ai);
        return true;
    }
    if (name == "est666") {
        CancelChoreo();
        SetLightFx(FX_SOLID);
        ai_busy_until_us_.store(now + 4800000LL);
        SendSonixText("animate(EST666-01,1,0.0)");
        return true;
    }
    if (name == "sleep_aid" || name == "sleep_mode") {
        if (user_vol_.load() > 55) {
            SendSonixText("setVolume(55)");
        }
        StartSkinLoop("FX_SLEEP", FX_SLEEPY);
        SendSonixText("playBackgroundEffect(whitenoise)");
        return true;
    }
    if (name == "party") {
        StartSkinLoop("DISCO_EYE", FX_PARTY);
        return true;
    }
    if (name == "love_burst") {
        StartSkinLoop("CYBER_LOVE", FX_HEARTBEAT);
        return true;
    }
    return false;
}

bool TomSpiBridge::RunActingDrama(const std::string& drama_raw) {
    think_fx_active_.store(false);
    std::string drama = ToLowerCopy(TrimStr(drama_raw));
    int64_t now = esp_timer_get_time();
    bool in_ai = IsAiTurnActive(now);
    {
        ScopedRecLock lk(state_mutex_);
        CancelChoreo();
        pending_emo_anim_.clear();
        game_reveal_pending_ = false;
        muyu_mode_ = false;
        eye_mode_.store(EYE_MANUAL);
        idle_resume_us_ = now + 9000000LL;
    }
    ai_busy_until_us_.store(now + 6000000LL);

    if (drama == "shy") {
        SetLightFx(FX_BREATH);
        SendSonixText("testmot(1,3)");
        EnqueueEyeSequence("PUPPY_EYES:0, DOWN_L:0.3, LEFT_S:0.4, PUPPY_EYES-01:0.3");
        QueueDeferredSfx("ttom_intro_02b", in_ai);
        return true;
    }
    if (drama == "play_dead") {
        SetLightFx(FX_SOLID);
        {
            ScopedRecLock lk(state_mutex_);
            idle_resume_us_ = 0;  // stay playing dead until woken!
        }
        ScheduleChoreo(0,   "animate(SURPRISED,1,0.0)");
        ScheduleChoreo(220, "testmot(1,4)");
        ScheduleChoreo(400, "animate(CROSS_EYE,1,0.0)");
        ScheduleChoreo(720, "testmot(1,3)");
        ScheduleChoreo(800, "testmot(1,5)");
        ScheduleChoreo(880, "animate(SLEEP,1,0.0)");
        return true;
    }
    if (drama == "rage") {
        SetLightFx(FX_HEARTBEAT);
        ScheduleChoreo(0,   "animate(FIRE_EYE,3,0.0)");
        ScheduleChoreo(60,  "testmot(1,3)");
        ScheduleChoreo(220, "testmot(1,4)");
        ScheduleChoreo(480, "testmot(1,1)");
        ScheduleChoreo(640, "testmot(1,5)");
        ScheduleChoreo(760, "testmot(1,3)");
        return true;
    }
    if (drama == "detective") {
        SetLightFx(FX_SOLID);
        SendSonixText("testmot(1,1)");
        return EnqueueEyeSequence("SQUINT:0, LEFT_S:0.3, RIGHT_S:0.3, SHIFTY_EYES:0.4, SQUINT:0.5");
    }
    if (drama == "celebrate") {
        SetLightFx(FX_PARTY);
        ScheduleChoreo(0,   "animate(GOLD_COIN,3,0.0)");
        QueueDeferredSfx("ttom_intro_05", in_ai);
        ScheduleChoreo(90,  "testmot(1,1)");
        ScheduleChoreo(270, "testmot(1,3)");
        ScheduleChoreo(450, "testmot(1,1)");
        ScheduleChoreo(630, "testmot(1,2)");
        return true;
    }
    if (drama == "hug") {
        SetLightFx(FX_HEARTBEAT);
        ScheduleChoreo(0,   "animate(CYBER_LOVE,3,0.0)");
        ScheduleChoreo(50,  "testmot(1,1)");
        ScheduleChoreo(270, "testmot(1,2)");
        ScheduleChoreo(450, "testmot(1,1)");
        return true;
    }
    if (drama == "scared") {
        SetLightFx(FX_HEARTBEAT);
        ScheduleChoreo(0,   "animate(SURPRISED,1,0.0)");
        ScheduleChoreo(120, "testmot(1,1)");
        ScheduleChoreo(240, "testmot(1,4)");
        ScheduleChoreo(440, "queueAnimation(MIND_BLOWN,1,0.1)");
        ScheduleChoreo(590, "testmot(1,5)");
        return true;
    }
    return RunCombo(drama);
}

// ==================== Direct Audio Ring API ====================
int TomSpiBridge::PushSpeakerPcm(const int16_t* samples, int count, bool lip_sync) {
    if (!spk_ring_ || !samples || count <= 0) return 0;
    int64_t now_us = esp_timer_get_time();
    last_spk_push_us_.store(now_us);
    last_activity_us_.store(now_us);
    if (lip_sync) pending_hw_close_us_.store(0);
    spk_lip_sync_.store(lip_sync);
    uint32_t w = spk_wpos_.load();
    uint32_t r = spk_rpos_.load();
    uint32_t used = w - r;
    uint32_t free_s = (used < SPK_RING_SAMPLES) ? (SPK_RING_SAMPLES - used - 1) : 0;
    uint32_t take = std::min((uint32_t)count, free_s);
    for (uint32_t i = 0; i < take; ++i) {
        spk_ring_[w & SPK_RING_MASK] = samples[i];
        w++;
    }
    spk_wpos_.store(w);
    return (int)take;
}

void TomSpiBridge::StopSpeakerStream() {
    // [U1] Never write spk_rpos_ off the SPI task (racing pump_speaker_once resurrects old TTS!).
    // Snapshot spk_wpos_ before raising spk_flush_pending_/spk_stop_req_ so SPI task drains pre-stop PCM only.
    spk_flush_target_.store(spk_wpos_.load());
    spk_flush_pending_.store(true);
    spk_stop_req_.store(true);
    // [F1] Clear deferred close & stale speaker-busy telemetry and snap jaw closed immediately!
    pending_hw_close_us_.store(0);
    sonix_spk_active_.store(false);
    sonix_spk_used_.store(0);
    mouth_is_open_.store(false);
    mouth_req_.store((uint16_t)((10U << 8) | 235U));
}

void TomSpiBridge::SetMicEnabled(bool enable) {
    if (enable) {
        mic_rpos_.store(mic_wpos_.load());
        mic_ctrl_req_.store(1);
    } else {
        mic_ctrl_req_.store(2);
    }
}

int TomSpiBridge::ReadMicPcm(int16_t* dest, int max_samples) {
    if (!mic_ring_ || !dest || max_samples <= 0) return 0;
    uint32_t w = mic_wpos_.load();
    uint32_t r = mic_rpos_.load();
    if (w - r > MIC_RING_SAMPLES) {
        r = w - MIC_RING_SAMPLES;
    }
    uint32_t avail = w - r;
    uint32_t take = std::min((uint32_t)max_samples, avail);
    for (uint32_t i = 0; i < take; ++i) {
        dest[i] = mic_ring_[r & MIC_RING_MASK];
        r++;
    }
    mic_rpos_.store(r);
    return (int)take;
}

void TomSpiBridge::FlushMicPcm() {
    mic_rpos_.store(mic_wpos_.load());
}

uint32_t TomSpiBridge::GetMicAvailable() const {
    return mic_wpos_.load() - mic_rpos_.load();
}

uint32_t TomSpiBridge::GetSpeakerQueued() const {
    uint32_t w = spk_wpos_.load();
    if (spk_flush_pending_.load()) {
        uint32_t target = spk_flush_target_.load();
        return ((int32_t)(w - target) > 0) ? (w - target) : 0U;
    }
    return w - spk_rpos_.load();
}

int TomSpiBridge::CaptureMicWav(int16_t* dst, int max_samples, int timeout_ms) {
    if (!dst || max_samples <= 0) return 0;
    cap_buf_ = dst;
    cap_max_.store(max_samples);
    cap_pos_.store(0);
    cap_active_.store(true);
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000LL;
    while (cap_active_.load() && esp_timer_get_time() < deadline) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    cap_active_.store(false);
    int got = cap_pos_.load();
    cap_buf_ = nullptr;
    return got;
}

void TomSpiBridge::SetAutoOffMinutes(uint16_t minutes) {
    if (minutes > 0 && minutes < 5) minutes = 5;
    if (minutes > 1440) minutes = 1440;
    auto_off_min_.store(minutes);
    last_power_act_us_.store(esp_timer_get_time());
    auto_off_triggered_.store(false);
    nvs_handle_t h = 0;
    if (nvs_open("tom_cfg", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u16(h, "auto_off_m", minutes);
        nvs_commit(h);
        nvs_close(h);
    }
    ESP_LOGI(TAG, "Auto power-off policy set to %u min (0=never, plugged-in never auto-offs)",
             (unsigned)minutes);
}

void TomSpiBridge::SetLipSyncEnabled(bool en) {
    lip_sync_en_.store(en);
    if (!en) {
        spk_lip_sync_.store(false);
        mouth_is_open_.store(false);
        mouth_req_.store((uint16_t)((10U << 8) | 235U));  // immediately close jaw cleanly
    }
    nvs_handle_t h = 0;
    if (nvs_open("tom_cfg", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "lip_sync", en ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
    ESP_LOGI(TAG, "Voice/sing/repeater lip-sync %s (persisted to NVS)", en ? "ENABLED" : "DISABLED");
}

void TomSpiBridge::SetSexyDefaultEyes(bool en) {
    sexy_default_.store(en);
    nvs_handle_t h = 0;
    if (nvs_open("tom_cfg", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "sexy_default", en ? 1 : 0);
        nvs_commit(h);
        nvs_close(h);
    }
    int64_t now = esp_timer_get_time();
    think_fx_active_.store(false);
    {
        ScopedRecLock lk(state_mutex_);
        CancelChoreo();
        pending_skin_anim_.clear();
        game_reveal_pending_ = false;
        muyu_mode_ = false;
        idle_resume_us_ = 0;
        eye_mode_.store(EYE_ALIVE);
        next_auto_us_ = now + 2600000LL;
    }
    skin_paused_.store(false);
    skin_resume_pending_.store(false);
    SetLightFx(FX_SOLID);
    bool spk_busy = ai_speaking_.load() || (GetSpeakerQueued() > 0) || IsSonixSpeakerBusy() ||
                    (now - last_spk_push_us_.load() <= 400000LL);
    if (spk_busy) {
        SendSonixText("stopAnimation()");
        ScopedRecLock lk(state_mutex_);
        pending_emo_anim_ = DefaultBlinkAnim();
        pending_emo_us_ = now;
    } else {
        if (lcd_live_mode_.load()) {
            SetLcdLiveMode(false);
        }
        SendSonixText(en ? "animate(SEXY_WINK,1,0.0)" : "animate(BLINK,1,0.0)");
    }
    ESP_LOGI(TAG, "Default eye theme -> %s (persisted to NVS)", en ? "SEXY_VELVET" : "FACTORY");
}

void TomSpiBridge::NoteActivity() {
    int64_t now = esp_timer_get_time();
    last_activity_us_.store(now);
    last_power_act_us_.store(now);
    auto_off_triggered_.store(false);
    if (activity_cb_) activity_cb_();
}

bool TomSpiBridge::IsIdleFaceAllowed() const {
    if (repeater_active_.load()) return false;
    if (upload_busy_.load()) return false;
    if (eye_mode_.load() != EYE_ALIVE) return false;
    if (esp_timer_get_time() < ai_busy_until_us_.load()) return false;
    ScopedRecLock lk(state_mutex_);
    if (timer_active_ || muyu_mode_ || game_reveal_pending_) return false;
    return true;
}

bool TomSpiBridge::IsListenEyeAllowed() const {
    if (repeater_active_.load() || upload_busy_.load()) return false;
    uint8_t em = eye_mode_.load();
    if ((em == EYE_CUSTOM && !skin_paused_.load()) || em == EYE_DJ_DANCE ||
        em == EYE_MY_MV1 || em == EYE_MV_ONCE || em == EYE_EST666_ONCE) {
        return false;
    }
    ScopedRecLock lk(state_mutex_);
    if (timer_active_ || muyu_mode_ || game_reveal_pending_) return false;
    return true;
}

bool TomSpiBridge::IsSingEyeAllowed() const {
    if (!IsListenEyeAllowed()) return false;
    // Never override interactive snacks / acting dramas / combos / wooden fish (which set EYE_MANUAL)!
    if (eye_mode_.load() == EYE_MANUAL) return false;
    return true;
}

bool TomSpiBridge::IsCustomSkinMode() const {
    return eye_mode_.load() == EYE_CUSTOM;
}

void TomSpiBridge::SetNightDim(bool dim) {
    if (dim && force_full_bri_.load()) {
        return;  // [Q1] Never dim while Wi-Fi QR config screen is active!
    }
    bool prev = night_dim_.exchange(dim);
    if (dim == prev) return;
    if (!ext_ready_.load()) return;
    if (dim) {
        SendTomExt(0x01, 20);
        last_fx_bri_ = 20;
    } else {
        int ub = std::clamp(user_bri_.load(), 0, 100);
        SendTomExt(0x01, (uint8_t)ub);
        last_fx_bri_ = ub;
    }
}

void TomSpiBridge::SetForceFullBrightness(bool en) {
    bool prev = force_full_bri_.exchange(en);
    if (en) {
        night_dim_.store(false);
        if (ext_ready_.load()) {
            SendTomExt(0x01, 100);
            last_fx_bri_ = 100;
        }
    } else if (prev && ext_ready_.load()) {
        int ub = std::clamp(user_bri_.load(), 0, 100);
        SendTomExt(0x01, (uint8_t)ub);
        last_fx_bri_ = ub;
    }
}

void TomSpiBridge::SetLcdLiveMode(bool enable) {
    if (headless_.load()) {
        // 无屏板卡：不进入/退出 TomOne 的 0x5364 live 通道，原厂 SAVI 保持自管
        lcd_mode_req_.store(0);
        return;
    }
    if (!enable) {
        // [J2] Bump epoch FIRST so any concurrent/in-flight watchface frame is rejected before COMMIT!
        lcd_frame_epoch_.fetch_add(1);
        lcd_jpg_pending_.store(false);
        lcd_pending_kind_.store(0);
        lcd_solid_pending_.store(false);
    }
    lcd_mode_req_.store(enable ? 1 : 2);
}

uint32_t TomSpiBridge::BeginLcdFrameEpoch() {
    uint32_t ep = lcd_frame_epoch_.fetch_add(1) + 1;
    SetLcdLiveMode(true);
    return ep;
}

bool TomSpiBridge::PushLcdSolid(uint16_t left_rgb565, uint16_t right_rgb565) {
    if (headless_.load()) return false;
    lcd_solid_colors_.store((static_cast<uint32_t>(right_rgb565) << 16) | left_rgb565);
    lcd_solid_pending_.store(true);
    return true;
}

bool TomSpiBridge::PushLcdJpeg(const uint8_t* jpg_data, size_t jpg_len) {
    if (headless_.load()) return false;
    if (!jpg_data || jpg_len < 64 || jpg_len > LCD_JPG_MAX || !lcd_jpg_buf_ || !lcd_mutex_) {
        return false;
    }
    if (jpg_data[0] != 0xFF || jpg_data[1] != 0xD8) return false;
    if (xSemaphoreTake(lcd_mutex_, pdMS_TO_TICKS(40)) != pdTRUE) return false;
    memcpy(lcd_jpg_buf_, jpg_data, jpg_len);
    lcd_jpg_len_.store(static_cast<uint32_t>(jpg_len));
    lcd_pending_epoch_.store(0);
    lcd_pending_kind_.store(1);
    lcd_jpg_pending_.store(true);
    xSemaphoreGive(lcd_mutex_);
    return true;
}

bool TomSpiBridge::PushLcdJpegEpoch(const uint8_t* jpg_data, size_t jpg_len, uint32_t epoch) {
    if (headless_.load()) return false;
    if (!jpg_data || jpg_len < 64 || jpg_len > LCD_JPG_MAX || !lcd_jpg_buf_ || !lcd_mutex_) {
        return false;
    }
    if (jpg_data[0] != 0xFF || jpg_data[1] != 0xD8) return false;
    if (xSemaphoreTake(lcd_mutex_, pdMS_TO_TICKS(40)) != pdTRUE) return false;
    if (epoch != lcd_frame_epoch_.load()) {
        xSemaphoreGive(lcd_mutex_);
        return false;
    }
    memcpy(lcd_jpg_buf_, jpg_data, jpg_len);
    lcd_jpg_len_.store(static_cast<uint32_t>(jpg_len));
    lcd_pending_epoch_.store(epoch);
    lcd_pending_kind_.store(1);
    lcd_jpg_pending_.store(true);
    xSemaphoreGive(lcd_mutex_);
    return true;
}

bool TomSpiBridge::PushLcdFrame565(const uint16_t* fb256x128, uint32_t epoch) {
    if (headless_.load()) return false;
    if (!fb256x128 || !lcd_jpg_buf_ || !lcd_mutex_) return false;
    if (xSemaphoreTake(lcd_mutex_, pdMS_TO_TICKS(40)) != pdTRUE) return false;
    if (epoch != lcd_frame_epoch_.load()) {
        xSemaphoreGive(lcd_mutex_);
        return false;
    }
    memcpy(lcd_jpg_buf_, fb256x128, 65536U);
    lcd_jpg_len_.store(65536U);
    lcd_pending_epoch_.store(epoch);
    lcd_pending_kind_.store(2);
    lcd_jpg_pending_.store(true);
    xSemaphoreGive(lcd_mutex_);
    return true;
}

void TomSpiBridge::SetHardwareVolume(int vol) {
    const int v = std::clamp(vol, 0, 100);
    ScopedRecLock lk(state_mutex_);
    user_vol_.store(v);
    ApplyVolume(v);
}

void TomSpiBridge::ApplyVolume(int v) {
    // [TOMX v3.0] Hardware SNAUD01 analog DAC volume (0..100 incl. true 0% mute, ZERO SD-NAND write!)
    if (ext_ready_.load() && (ext_ver_.load() >> 8) >= 3) {
        SendTomExt(0x05, static_cast<uint8_t>(v));
    } else {
        SendSonixText("setVolume(" + std::to_string(std::clamp(v, 11, 100)) + ")");
    }
}

// ==================== High-Level Embodied Command Router ====================
bool TomSpiBridge::ExecuteCommand(const std::string& cmd_raw) {
    std::string cmd = TrimStr(cmd_raw);
    if (cmd.empty()) return false;
    int64_t now = esp_timer_get_time();

    if (cmd.rfind("IDLE_FACE:", 0) == 0) {
        std::string sub = ToUpperCopy(TrimStr(cmd.substr(10)));
        if (!idle_face_cb_) return false;
        return idle_face_cb_(sub);
    }
    if (cmd.rfind("SYS:", 0) == 0) {
        std::string sub = ToUpperCopy(TrimStr(cmd.substr(4)));
        if (!sys_action_cb_) return false;
        return sys_action_cb_(sub);
    }
    // [G1-3] Any real command counts as user/AI activity and immediately exits idle watchface
    // BEFORE queuing the new animation/eye command!
    if (cmd != "STAT" && cmd != "CAPS" && cmd != "SPEAK_END" && cmd != "IDLE") {
        NoteActivity();
    }
    if (cmd.rfind("REPEATER:", 0) == 0) {
        std::string sub = ToUpperCopy(TrimStr(cmd.substr(9)));
        if (!repeater_cb_) return false;
        return repeater_cb_(sub);
    }
    // [F2.6] While offline repeater mode owns Tom's eyes & mic, ignore stray AI lifecycle eye changes!
    if (repeater_active_.load()) {
        if (cmd == "LISTEN" || cmd == "LISTENING" ||
            cmd == "THINK" || cmd == "THINKING" ||
            cmd == "IDLE" || cmd.rfind("EMO:", 0) == 0) {
            return true;
        }
    }
    if (cmd == "WAKE") {
        think_fx_active_.store(false);
        // [v1.8.13.1] If DJ/MV/looping show is active when woken, stop show & preempt loud audio immediately!
        if (IsShowPlaying()) {
            StopActiveShow(true);
        } else {
            ScopedRecLock lk(state_mutex_);
            CancelChoreo();
            pending_emo_anim_.clear();
            game_reveal_pending_ = false;
            muyu_mode_ = false;
            idle_resume_us_ = 0;
            if (eye_mode_.load() == EYE_MANUAL && !timer_active_) {
                eye_mode_.store(EYE_ALIVE);
                next_auto_us_ = now + 2200000LL;
            }
        }
        ai_busy_until_us_.store(now + 4500000LL);
        // Verified from factory testmot(1,1) @ 0x10003c50: ear_move(3) = EARS STRAIGHT UP!
        SendTomExt(0x03, 3);
        // [v1.8.13.7] Keep active EYE_CUSTOM skin intact on wake (do not clobber with native BLINK!);
        // if previously paused during speech, arm immediate resume so the skin animates smoothly.
        if (eye_mode_.load() == EYE_CUSTOM) {
            if (skin_paused_.load()) {
                skin_resume_pending_.store(true);
            }
        } else {
            skin_resume_pending_.store(false);
            // [v1.8.13.11] Never blit Sonix .savi frame 0 over an active info overlay (Token / Wi-Fi QR / Cast)!
            if (!IsInfoOrCastBlocking() && !lcd_live_mode_.load()) {
                SendSonixText(sexy_default_.load() ? "animate(SEXY_WINK,1,0.0)" : "animate(BLINK,2,0.0)");
            }
        }
        return true;
    }
    if (cmd == "LISTEN" || cmd == "LISTENING") {
        if (think_fx_active_.exchange(false)) {
            SendSonixText("stopAnimation()");
        }
        ai_busy_until_us_.store(now + 4500000LL);
        // [v1.8.13.7] Keep custom skin alive during Listening (no TTS plays while listening!)
        if (eye_mode_.load() == EYE_CUSTOM && skin_paused_.load()) {
            skin_resume_pending_.store(true);
        }
        // Keep ears perked via zero-SD 0x5361
        SendTomExt(0x03, 3);
        return true;
    }
    if (cmd == "THINK" || cmd == "THINKING") {
        ai_busy_until_us_.store(now + 6000000LL);
        SendTomExt(0x03, 2);
        if (eye_mode_.load() != EYE_CUSTOM && eye_mode_.load() != EYE_DJ_DANCE) {
            // [v1.8.13.11] Never launch THINK_FX over an active info overlay (e.g. ShowToken),
            // because Sonix blits frame 0 before tom_ext_video_hook cancels it!
            if (!IsInfoOrCastBlocking() && !lcd_live_mode_.load()) {
                think_fx_active_.store(true);
                SendSonixText("animate(THINK_FX,20,0.0)");
            }
        } else if (eye_mode_.load() == EYE_CUSTOM && skin_paused_.load()) {
            skin_resume_pending_.store(true);
        }
        return true;
    }
    if (cmd == "SPEAK_START" || cmd == "SPEAKING") {
        ai_speaking_.store(true);
        ai_busy_until_us_.store(now + 12000000LL);
        pending_hw_close_us_.store(0);
        skin_resume_pending_.store(false);
        // [v1.8.6 + T1] Restore native speaking eyes so interactive FX (snacks/combos/dramas/emotions)
        // are NEVER blocked by live LCD! Exit THINK_FX cleanly with a single native BLINK (unless an
        // interactive tool already replaced THINK_FX), and pause looping EYE_CUSTOM to prevent SD underruns.
        bool stopped = false;
        if (think_fx_active_.exchange(false)) {
            uint8_t em = eye_mode_.load();
            bool eye_locked = (em == EYE_CUSTOM || em == EYE_DJ_DANCE ||
                               em == EYE_MY_MV1 || em == EYE_MV_ONCE || em == EYE_EST666_ONCE) ||
                              IsInfoOrCastBlocking() || lcd_live_mode_.load();
            SendSonixText(eye_locked ? "stopAnimation()" : DefaultBlinkCmd());
            stopped = true;
        }
        if (eye_mode_.load() == EYE_CUSTOM) {
            if (!skin_paused_.exchange(true)) {
                if (!stopped) {
                    SendSonixText("stopAnimation()");
                }
                ESP_LOGI(TAG, "Paused custom skin during speech (zero SD stall)");
            }
        }
        SendTomExt(0x03, 3);
        return true;
    }
    if (cmd == "SPEAK_END") {
        ai_speaking_.store(false);
        // [v1.8.13.7] Resume paused custom skin right after TTS drains (~400ms), so eyes never stay frozen
        // during multi-turn Listening/Thinking gaps or after finishing a reply!
        if (skin_paused_.load() && eye_mode_.load() == EYE_CUSTOM) {
            skin_resume_pending_.store(true);
        }
        // [D1] In hardware lip-sync mode, Sonix is still playing the last ~0.3-1s of audio when
        // ESP32's queue drains; only close immediately if speaker is already idle, else defer (3s max).
        if (spk_lip_sync_.load()) {
            if (GetSpeakerQueued() == 0 && !IsSonixSpeakerBusy()) {
                pending_hw_close_us_.store(0);
                mouth_is_open_.store(false);
                mouth_req_.store((uint16_t)((10U << 8) | 235U));
            } else {
                pending_hw_close_us_.store(now);
            }
            return true;
        }
        mouth_is_open_.store(false);
        mouth_req_.store((uint16_t)((10U << 8) | 235U));  // crisp close
        return true;
    }
    if (cmd == "IDLE" || cmd == "STOP") {
        ai_speaking_.store(false);
        ai_busy_until_us_.store(0);
        bool blocked = IsInfoOrCastBlocking() || lcd_live_mode_.load();
        if (think_fx_active_.exchange(false) && !blocked) {
            SendSonixText("stopAnimation()");
        }
        if (!blocked && skin_paused_.load() && eye_mode_.load() == EYE_CUSTOM) {
            skin_resume_pending_.store(true);
        }
        {
            ScopedRecLock lk(state_mutex_);
            // [v1.8.13.7] Preserve intentional indefinite EYE_MANUAL (play_dead/MODE:0/sleep) and ongoing
            // timed shows (IdleTaskLoop auto-restores EYE_ALIVE once now >= idle_resume_us_).
            if (eye_mode_.load() == EYE_MANUAL && idle_resume_us_ > 0 && now >= idle_resume_us_ &&
                !timer_active_ && !game_reveal_pending_ && !muyu_mode_) {
                idle_resume_us_ = 0;
                eye_mode_.store(EYE_ALIVE);
                next_auto_us_ = now + 2000000LL;
            }
        }
        if (!blocked && !IsShowPlaying()) {
            SendTomExt(0x03, 2);  // relaxed mid ears (so next wake perks cleanly up to 3!)
        }
        return true;
    }
    if (cmd == "SLEEP" || cmd == "POWEROFF" || cmd == "POWER:OFF") {
        pending_power_off_.store(true);
        return true;
    }
    if (cmd.rfind("AUTO_OFF:", 0) == 0) {
        int m = atoi(cmd.substr(9).c_str());
        if (m < 0) m = 0;
        if (m > 1440) m = 1440;
        SetAutoOffMinutes(static_cast<uint16_t>(m));
        return true;
    }
    if (cmd.rfind("LIP:", 0) == 0) {
        std::string arg = ToUpperCopy(TrimStr(cmd.substr(4)));
        if (arg == "OFF" || arg == "0" || arg == "FALSE" || arg == "CLOSE") {
            SetLipSyncEnabled(false);
        } else if (arg == "TOGGLE") {
            SetLipSyncEnabled(!lip_sync_en_.load());
        } else {
            SetLipSyncEnabled(true);
        }
        return true;
    }
    if (cmd == "STAT" || cmd == "CAPS") {
        return true;
    }
    if (cmd.rfind("MENU:", 0) == 0) {
        ESP_LOGW(TAG, "Voice dual-eye menu is not supported on All-in-One: %s", cmd.c_str());
        return false;
    }
    if (cmd.rfind("EMO:", 0) == 0) {
        std::string emo = ToLowerCopy(TrimStr(cmd.substr(4)));
        ai_busy_until_us_.store(now + 5000000LL);
        const bool sexy = sexy_default_.load();
        const char* anim = sexy ? "SEXY_LOVE" : "HAPPY";
        uint8_t ear = 2;  // Verified: ear_move(3)=HIGH (perked), 2=MID, 1=LOW (drooped)
        if (sexy) {
            if (emo == "happy" || emo == "laughing" || emo == "loving" ||
                emo == "kissy" || emo == "embarrassed") {
                anim = "SEXY_LOVE"; ear = 3;
            } else if (emo == "wink" || emo == "cool" || emo == "confident" ||
                       emo == "silly" || emo == "funny") {
                anim = "SEXY_WINK"; ear = 3;
            } else if (emo == "surprised" || emo == "shocked") {
                anim = "SEXY_FLIRT"; ear = 3;
            } else if (emo == "thinking" || emo == "confused") {
                anim = "SEXY_GLANCE_L"; ear = 2;
            } else if (emo == "angry") {
                anim = "SEXY_GLANCE_R"; ear = 1;
            } else if (emo == "sad" || emo == "crying" || emo == "sleepy") {
                anim = "SEXY_BLINK"; ear = 1;
            } else {
                anim = "SEXY_BLINK"; ear = 2;
            }
        } else {
            if (emo == "happy")       { anim = "HAPPY"; ear = 3; }
            else if (emo == "laughing") { anim = "LAUGH"; ear = 3; }
            else if (emo == "funny")  { anim = "CROSS_EYE"; ear = 3; }
            else if (emo == "silly")  { anim = "WIGGLE_1_3"; ear = 3; }
            else if (emo == "sad" || emo == "crying") { anim = "TIRED"; ear = 1; }
            else if (emo == "angry")  { anim = "SQUINT"; ear = 1; }
            else if (emo == "loving") { anim = "CYBER_LOVE"; ear = 3; }
            else if (emo == "kissy" || emo == "embarrassed") { anim = "PUPPY_EYES"; ear = 2; }
            else if (emo == "surprised" || emo == "shocked") { anim = "SURPRISED"; ear = 3; }
            else if (emo == "thinking" || emo == "confused") { anim = "ROLL"; ear = 2; }
            else if (emo == "wink")   { anim = "WINK"; ear = 3; }
            else if (emo == "sleepy") { anim = "SLEEP_2"; ear = 1; }
            else if (emo == "cool" || emo == "confident") { anim = "NEON_CAT"; ear = 3; }
            else if (emo == "neutral") { anim = "BLINK"; ear = 2; }
        }
        SendTomExt(0x03, ear);
        // [Stage 12 + v1.8.12 + v1.8.13.11] Never open SD-NAND eye .savi during TTS speech OR overwrite
        // active interactive FX or high-priority info screens (Token / Wi-Fi QR / Cast)!
        if (eye_mode_.load() != EYE_CUSTOM && IsSingEyeAllowed() &&
            !IsInfoOrCastBlocking() && !lcd_live_mode_.load()) {
            bool busy_spk = ai_speaking_.load() || (GetSpeakerQueued() > 0) || IsSonixSpeakerBusy() ||
                            (now - last_spk_push_us_.load() <= 350000LL);
            if (busy_spk) {
                ScopedRecLock lk(state_mutex_);
                pending_emo_anim_ = anim;
                pending_emo_us_ = now;
            } else {
                SendSonixText(std::string("animate(") + anim + (sexy ? ",1,0.0)" : ",2,0.0)"));
            }
        }
        return true;
    }
    if (cmd.rfind("BRI:", 0) == 0) {
        SetBrightness(atoi(cmd.substr(4).c_str()));
        return true;
    }
    if (cmd.rfind("FX:", 0) == 0) {
        ScopedRecLock lk(state_mutex_);
        timer_saved_fx_ = -1;
        uint8_t fx = static_cast<uint8_t>(std::clamp(atoi(cmd.substr(3).c_str()), 0, 4));
        if (!timer_skin_.empty() && pending_skin_anim_ == timer_skin_) pending_skin_fx_ = fx;
        SetLightFx(fx);
        return true;
    }
    if (cmd.rfind("VOL:", 0) == 0) {
        SetHardwareVolume(atoi(cmd.substr(4).c_str()));
        return true;
    }
    if (cmd.rfind("E:", 0) == 0) {
        int p = std::clamp(atoi(cmd.substr(2).c_str()), 1, 3);
        // TomSync E:1=high, E:2=mid, E:3=low -> hardware ear_move 3=high, 2=mid, 1=low
        uint8_t hw_pos = (p == 1) ? 3 : ((p == 3) ? 1 : 2);
        SendTomExt(0x03, hw_pos);
        return true;
    }
    if (cmd.rfind("M:", 0) == 0) {
        int m = atoi(cmd.substr(2).c_str());
        // Full expressive jaw range at factory fast speed=10: M:4=65 (MAX wide), M:6=130 (mid), M:5=235 (closed)
        uint8_t pwm = (m == 4) ? 65 : ((m == 6) ? 130 : 235);
        uint8_t steps = 10;
        if (m == 4 || m == 6) {
            last_mouth_open_us_.store(now);
            mouth_is_open_.store(true);
        } else {
            mouth_is_open_.store(false);
        }
        mouth_req_.store((uint16_t)(((uint16_t)steps << 8) | pwm));
        return true;
    }
    if (cmd.rfind("SKIN:", 0) == 0) {
        std::string raw = TrimStr(cmd.substr(5));
        std::string s = ToLowerCopy(raw);
        {
            ScopedRecLock lk(state_mutex_);
            muyu_mode_ = false;
        }
        if (s == "sexy" || s == "velvet" || s == "sexy_eyes" || s == "siren") {
            SetSexyDefaultEyes(true);
            return true;
        }
        if (s == "factory" || s == "original" || s == "classic") {
            SetSexyDefaultEyes(false);
            return true;
        }
        if (s == "alive" || s == "default" || s == "stop" || s == "normal") {
            StartEyeMode(EYE_ALIVE);
            return true;
        }
        if (s == "real_cat_green" || s == "cat") StartSkinLoop("REAL_CAT_GREEN");
        else if (s == "real_cat_amber" || s == "amber") StartSkinLoop("REAL_CAT_AMBER");
        else if (s == "real_cat_odd" || s == "odd") StartSkinLoop("REAL_CAT_ODD");
        else if (s == "pixar" || s == "pixar_cat") StartSkinLoop("PIXAR_CAT");
        else if (s == "dragon" || s == "dragon_fire") StartSkinLoop("DRAGON_FIRE");
        else if (s == "snake" || s == "snake_jade") StartSkinLoop("SNAKE_JADE");
        else if (s == "cyber" || s == "cyber_iris") StartSkinLoop("CYBER_IRIS");
        else if (s == "love" || s == "cyber_love") StartSkinLoop("CYBER_LOVE", FX_HEARTBEAT);
        else if (s == "neon" || s == "neon_cat") StartSkinLoop("NEON_CAT");
        else if (s == "matrix") StartSkinLoop("MATRIX");
        else if (s == "fire" || s == "fire_eye") StartSkinLoop("FIRE_EYE");
        else if (s == "galaxy") StartSkinLoop("GALAXY");
        else if (s == "disco" || s == "disco_eye") StartSkinLoop("DISCO_EYE", FX_PARTY);
        else if (s == "human_blue") StartSkinLoop("HUMAN_BLUE");
        else if (s == "human_hazel") StartSkinLoop("HUMAN_HAZEL");
        else {
            std::string up = ToUpperCopy(raw);
            if (!IsSafeAnimName(up)) return false;
            StartSkinLoop(up);
        }
        return true;
    }
    if (cmd.rfind("DUAL:", 0) == 0) {
        std::string d = ToLowerCopy(TrimStr(cmd.substr(5)));
        {
            ScopedRecLock lk(state_mutex_);
            muyu_mode_ = false;
        }
        if (d == "portal") { StartSkinLoop("DUAL_PORTAL"); SendSonixText("testmot(1,1)"); return true; }
        if (d == "chase" || d == "laser") { StartSkinLoop("DUAL_CHASE"); SendSonixText("testmot(1,1)"); return true; }
        if (d == "pong" || d == "pingpong") { StartSkinLoop("DUAL_PONG"); SendSonixText("testmot(1,2)"); return true; }
        if (d == "muyu" || d == "tap_muyu") { TapWoodenFish(); return true; }
        if (d == "pomodoro" || d == "pomo") { StartTimerTask(1500, "focus"); return true; }
        if (d == "pet" || d == "pet_feed" || d == "pet_play") { ShowPetHud(); return true; }
        if (d == "weather") return idle_face_cb_ && idle_face_cb_("WEATHER");
        if (d == "weather_sun") { StartSkinLoop("HUD_WX_SUN"); return true; }
        if (d == "stop") { StartEyeMode(EYE_ALIVE); return true; }
        return false;
    }
    if (cmd.rfind("HUD:", 0) == 0) {
        std::string sub = ToUpperCopy(TrimStr(cmd.substr(4)));
        if (sub == "PET") { ShowPetHud(); return true; }
        if (sub == "WEATHER" || sub == "WX") {
            return idle_face_cb_ && idle_face_cb_("WEATHER");
        }
        if (sub.rfind("WX:", 0) == 0) {
            std::string k = sub.substr(3);
            if (k != "SUN" && k != "CLOUD" && k != "RAIN" && k != "STORM" && k != "SNOW") return false;
            {
                ScopedRecLock lk(state_mutex_);
                muyu_mode_ = false;
            }
            StartSkinLoop("HUD_WX_" + k, FX_SOLID);
            return true;
        }
        if (sub == "POMO" || sub == "FOCUS") { StartTimerTask(1500, "focus"); return true; }
        if (sub.rfind("POMO:", 0) == 0) {
            int st = std::clamp(atoi(sub.substr(5).c_str()), 1, 5);
            {
                ScopedRecLock lk(state_mutex_);
                pomo_stage_ = (uint8_t)st;
                muyu_mode_ = false;
            }
            StartSkinLoop("HUD_POMO_" + std::to_string(st), FX_SOLID);
            return true;
        }
        if (sub == "MUYU") { TapWoodenFish(); return true; }
        return false;
    }
    if (cmd.rfind("MUYU:", 0) == 0) {
        std::string sub = ToUpperCopy(TrimStr(cmd.substr(5)));
        if (sub == "STOP" || sub == "EXIT") {
            {
                ScopedRecLock lk(state_mutex_);
                muyu_mode_ = false;
            }
            StartEyeMode(EYE_ALIVE);
            return true;
        }
        TapWoodenFish();
        return true;
    }
    if (cmd.rfind("MV:", 0) == 0) {
        std::string sub = ToLowerCopy(TrimStr(cmd.substr(3)));
        if (sub == "stop") {
            StopActiveShow(true);
            return true;
        }
        PlayMyMv1(sub == "loop");
        return true;
    }
    if (cmd.rfind("DJ:", 0) == 0) {
        std::string tr = ToLowerCopy(TrimStr(cmd.substr(3)));
        if (tr == "stop") {
            StopActiveShow(true);
            return true;
        }
        StartDjParty(tr);
        return true;
    }
    if (cmd.rfind("GAME:", 0) == 0) {
        std::string g = TrimStr(cmd.substr(5));
        std::string gu = ToUpperCopy(g);
        if (gu.rfind("DICE:", 0) != 0 && gu.rfind("RPS:", 0) != 0 &&
            gu.rfind("COIN:", 0) != 0) return false;
        ScopedRecLock game_lock(state_mutex_);
        {
            CancelChoreo();
            game_reveal_pending_ = false;
            game_reveal_anim_.clear();
            pending_skin_anim_.clear();
            muyu_mode_ = false;
            eye_mode_.store(EYE_MANUAL);
            idle_resume_us_ = 0;
        }
        SetLightFx(FX_SOLID);
        if (gu.rfind("DICE:", 0) == 0) {
            size_t c1 = g.find(':', 5);
            int d1 = (c1 != std::string::npos) ? std::clamp(atoi(g.substr(5, c1 - 5).c_str()), 1, 6)
                                               : (int)(esp_random() % 6U) + 1;
            int d2 = (c1 != std::string::npos) ? std::clamp(atoi(g.substr(c1 + 1).c_str()), 1, 6)
                                               : (int)(esp_random() % 6U) + 1;
            SendSonixText("animate(DICE_ROLL,1,0.0)");
            ScheduleChoreo(40,  "testmot(1,1)");
            ScheduleChoreo(200, "testmot(1,3)");
            ScheduleChoreo(360, "testmot(1,2)");
            {
                ScopedRecLock lk(state_mutex_);
                game_reveal_anim_ = "D_" + std::to_string(d1) + "_" + std::to_string(d2);
                game_reveal_us_ = now + 1100000LL;
                game_reveal_pending_ = true;
            }
            return true;
        }
        if (gu.rfind("RPS:", 0) == 0) {
            std::string r = ToLowerCopy(TrimStr(g.substr(4)));
            std::string anim = (r == "rock") ? "RPS_ROCK" : (r == "scissor" ? "RPS_SCISSOR" : "RPS_PAPER");
            StartSkinLoop(anim, FX_SOLID);
            ScheduleChoreo(0,   "testmot(1,1)");
            ScheduleChoreo(120, "testmot(1,3)");
            ScheduleChoreo(240, "testmot(1,1)");
            return true;
        }
        if (gu.rfind("COIN:", 0) == 0) {
            std::string side = ToLowerCopy(TrimStr(g.substr(5)));
            std::string anim = (side == "tails") ? "COIN_TAILS" : "COIN_HEADS";
            SendSonixText("testmot(1,1)");
            SendSonixText("animate(" + anim + ",2,0.0)");
            {
                ScopedRecLock lk(state_mutex_);
                idle_resume_us_ = now + 8000000LL;
            }
            return true;
        }
        return false;
    }
    if (cmd.rfind("FEED:", 0) == 0) {
        FeedSnack(cmd.substr(5));
        return true;
    }
    if (cmd.rfind("ACT:", 0) == 0) {
        return RunActingDrama(cmd.substr(4));
    }
    if (cmd.rfind("TIMER:", 0) == 0) {
        std::string t = TrimStr(cmd.substr(6));
        std::string tu = ToUpperCopy(t);
        if (tu == "CANCEL" || t == "0") {
            StartTimerTask(0, "");
            return true;
        }
        size_t sep = t.find(':');
        long raw_sec = atol((sep != std::string::npos ? t.substr(0, sep) : t).c_str());
        if (raw_sec <= 0) return false;
        uint32_t sec = (uint32_t)std::clamp<long>(raw_sec, 1L, 14400L);
        std::string mode = (sep != std::string::npos) ? t.substr(sep + 1) : "remind";
        StartTimerTask(sec, mode);
        return true;
    }
    if (cmd.rfind("MODE:", 0) == 0) {
        int m = atoi(cmd.substr(5).c_str());
        if (m == 6) return false;  // est666_loop removed
        StartEyeMode((uint8_t)std::clamp(m, 0, 7));
        return true;
    }
    if (cmd.rfind("SEQ:", 0) == 0) {
        std::string seq = TrimStr(cmd.substr(4));
        if (seq.empty()) return false;
        {
            ScopedRecLock lk(state_mutex_);
            CancelChoreo();
            muyu_mode_ = false;
            eye_mode_.store(EYE_MANUAL);
            idle_resume_us_ = now + 9000000LL;
        }
        ai_busy_until_us_.store(now + 6000000LL);
        return EnqueueEyeSequence(seq);
    }
    if (cmd.rfind("SONG:", 0) == 0) {
        std::string s = ToLowerCopy(TrimStr(cmd.substr(5)));
        if (s == "mv" || s == "my_mv1") {
            PlayMyMv1(false);
            return true;
        }
        if (s == "666" || s == "liuge") {
            return RunCombo("est666");
        }
        if (s == "dj") {
            StartDjParty("cyber");
            return true;
        }
        if (!IsSafeAnimName(s)) return false;
        ai_busy_until_us_.store(now + 10000000LL);
        return SendSonixText("playEffect(" + s + ")");
    }
    if (cmd.rfind("COMBO:", 0) == 0) {
        std::string cb = TrimStr(cmd.substr(6));
        {
            ScopedRecLock lk(state_mutex_);
            pending_emo_anim_.clear();
            eye_mode_.store(EYE_MANUAL);
            idle_resume_us_ = now + 8000000LL;
        }
        ai_busy_until_us_.store(now + 5000000LL);
        return RunCombo(cb);
    }
    if (cmd.rfind("CMD:", 0) == 0 || cmd.rfind("RAW:", 0) == 0) {
        std::string clean;
        if (!IsAllowedSonixScript(cmd.substr(4), clean)) {
            ESP_LOGW(TAG, "Blocked non-whitelisted Sonix script: %s", cmd.c_str());
            return false;
        }
        if (clean.rfind("animate(", 0) == 0 || clean.rfind("queueAnimation(", 0) == 0) {
            ScopedRecLock lk(state_mutex_);
            CancelChoreo();
            muyu_mode_ = false;
            eye_mode_.store(EYE_MANUAL);
            idle_resume_us_ = now + 12000000LL;
            ai_busy_until_us_.store(now + 5000000LL);
        }
        return SendSonixText(clean);
    }

    // [E1-b + E1-c] Only allow whitelisted raw Sonix script passthrough; reject unknown commands honestly!
    std::string clean;
    if (IsAllowedSonixScript(cmd, clean)) {
        return SendSonixText(clean);
    }
    ESP_LOGW(TAG, "Unsupported TomOne command rejected: %s", cmd.c_str());
    return false;
}

void TomSpiBridge::UpdateCalibratedBattery(uint16_t raw_cv) {
    if (raw_cv < 250 || raw_cv > 460) return;
    int chg = charging_.load();
    if (chg < 0) return;  // wait until first heartbeat reports charging state

    // [v1.8.13.3] Nonlinear Li-ion SOC curves calibrated to real ~400mA load & +0.18V charging IR rise:
    // Eliminates factory linear table's "instant 100% on plug-in (>=4.00V) -> instant drop to 55% on unplug (3.74V)".
    struct CurvePt { uint16_t cv; uint8_t pct; };
    static constexpr CurvePt kDischgCurve[] = {
        {340, 0}, {345, 5}, {350, 12}, {356, 22}, {362, 35},
        {367, 48}, {372, 62}, {377, 75}, {383, 86}, {390, 94}, {398, 100},
    };
    static constexpr CurvePt kChgCurve[] = {
        {355, 0}, {360, 5}, {367, 12}, {374, 22}, {380, 35},
        {385, 48}, {390, 62}, {396, 75}, {402, 86}, {409, 94}, {416, 100},
    };

    const CurvePt* tbl = (chg > 0) ? kChgCurve : kDischgCurve;
    constexpr size_t kN = sizeof(kDischgCurve) / sizeof(kDischgCurve[0]);
    float inst_pct = 0.0f;
    if (raw_cv <= tbl[0].cv) {
        inst_pct = static_cast<float>(tbl[0].pct);
    } else if (raw_cv >= tbl[kN - 1].cv) {
        inst_pct = static_cast<float>(tbl[kN - 1].pct);
    } else {
        for (size_t i = 1; i < kN; ++i) {
            if (raw_cv <= tbl[i].cv) {
                float frac = static_cast<float>(raw_cv - tbl[i - 1].cv) /
                             static_cast<float>(tbl[i].cv - tbl[i - 1].cv);
                inst_pct = tbl[i - 1].pct + frac * (tbl[i].pct - tbl[i - 1].pct);
                break;
            }
        }
    }

    // EMA low-pass smoothing (~7s time constant @ 1Hz) suppresses transient speaker/motor voltage dips
    if (batt_ema_pct_ < 0.0f) {
        batt_ema_pct_ = inst_pct;
    } else {
        batt_ema_pct_ = batt_ema_pct_ * 0.85f + inst_pct * 0.15f;
    }
    int rounded = std::clamp(static_cast<int>(lroundf(batt_ema_pct_)), 0, 100);
    cal_batt_pct_.store(rounded);
}

int TomSpiBridge::GetCalibratedBatteryPct() const {
    int p = cal_batt_pct_.load();
    if (p >= 0) return p;
    int bat = battery_level_.load();
    return (bat >= 0) ? std::min(100, bat * 5) : -1;
}

std::string TomSpiBridge::GetStatusSummary() const {
    char buf[224];
    int bat = battery_level_.load();
    int bat_pct = GetCalibratedBatteryPct();
    int rem_sec = 0;
    int hunger = 80, mood = 85, lv = 1;
    uint32_t merit = 0;
    std::string tmode;
    {
        ScopedRecLock lk(state_mutex_);
        hunger = pet_hunger_;
        mood = pet_mood_;
        lv = 1 + std::clamp(pet_aff_ / 100, 0, 9);
        merit = muyu_merit_;
        if (timer_active_) {
            int64_t rem_us = timer_end_us_ - esp_timer_get_time();
            rem_sec = (rem_us > 0) ? (int)(rem_us / 1000000LL) : 0;
            tmode = timer_mode_;
        }
    }
    snprintf(buf, sizeof(buf),
             "TomOne All-in-One (ESP32+Sonix TOMX v%u.%u) | bat=%d/20 (%d%%, %.2fV) chg=%d | bri=%d%% vol=%d%% fx=%u mode=%u | pet=H%d/M%d/Lv%d muyu=%lu timer=%ds(%s)",
             ext_ver_.load() >> 8, ext_ver_.load() & 0xFF,
             bat, bat_pct, GetBatteryVoltage(),
             charging_.load(), user_bri_.load(), user_vol_.load(),
             (unsigned)light_fx_.load(), (unsigned)eye_mode_.load(),
             hunger, mood, lv, (unsigned long)merit, rem_sec, tmode.empty() ? "none" : tmode.c_str());
    return std::string(buf);
}

// ==================== [L1] Safe Sonix Drive 6 File Write (0x5330/0x5331/0x5332) ====================
const char* TomSpiBridge::SonixWriteResultName(SonixWriteResult r) {
    switch (r) {
        case SonixWriteResult::OK:         return "OK";
        case SonixWriteResult::BUSY:       return "BUSY";
        case SonixWriteResult::BAD_NAME:   return "BAD_NAME";
        case SonixWriteResult::OPEN_FAIL:  return "OPEN_FAIL";
        case SonixWriteResult::DATA_FAIL:  return "DATA_FAIL";
        case SonixWriteResult::CLOSE_FAIL: return "CLOSE_FAIL";
        case SonixWriteResult::TIMEOUT:    return "TIMEOUT";
        case SonixWriteResult::NO_BUF:     return "NO_BUF";
    }
    return "UNKNOWN";
}

bool TomSpiBridge::SanitizeSonixFilename(const std::string& raw, std::string& clean_out) {
    clean_out.clear();
    std::string s = TrimStr(raw);
    size_t slash = s.find_last_of("/\\");
    if (slash != std::string::npos) {
        s = s.substr(slash + 1);
    }
    if (s.empty() || s.size() > 44) return false;
    if (s.find("..") != std::string::npos) return false;
    size_t dot = s.rfind('.');
    if (dot == std::string::npos || dot == 0 || dot + 1 >= s.size()) return false;

    std::string stem = s.substr(0, dot);
    std::string ext = ToLowerCopy(s.substr(dot));
    if (ext != ".savi" && ext != ".mp3" && ext != ".mot") return false;

    for (char ch : stem) {
        unsigned char c = (unsigned char)ch;
        if (!std::isalnum(c) && ch != '_' && ch != '-') return false;
    }
    clean_out = stem + ext;
    return (clean_out.size() <= 44);
}

uint8_t* TomSpiBridge::AcquireUploadBuffer(size_t* out_cap, bool* out_busy) {
    if (out_cap) *out_cap = upload_buf_cap_;
    if (out_busy) *out_busy = false;
    if (!upload_buf_ || upload_buf_cap_ == 0 || !upload_done_sem_) {
        return nullptr;
    }
    bool expected = false;
    if (!upload_busy_.compare_exchange_strong(expected, true)) {
        if (out_busy) *out_busy = true;
        return nullptr;
    }
    return upload_buf_;
}

void TomSpiBridge::ReleaseUploadBuffer() {
    if (!upload_req_active_.load()) {
        upload_busy_.store(false);
    }
}

std::string TomSpiBridge::GetUploadLastName() const {
    ScopedRecLock lk(state_mutex_);
    return upload_last_name_;
}

std::string TomSpiBridge::GetUploadLastResult() const {
    ScopedRecLock lk(state_mutex_);
    return upload_last_result_;
}

void TomSpiBridge::ProcessPendingFileWrite(int64_t& last_hb_us) {
    const uint8_t hb_payload[8] = {0x83, 0xEF, 0x90, 0x60, 0, 0, 0, 0};

    auto wait_ack = [&](std::atomic<int>& ack_atom) -> bool {
        if (ack_atom.load() != -1) {
            return ack_atom.load() == 1;
        }
        int64_t t0 = esp_timer_get_time();
        while (esp_timer_get_time() - t0 < 300000LL) {
            vTaskDelay(1);
            SpiExchangeOnce(PKT_HEARTBEAT, hb_payload, sizeof(hb_payload));
            CompletePendingTransfers();
            last_hb_us = esp_timer_get_time();
            if (ack_atom.load() != -1) {
                return ack_atom.load() == 1;
            }
        }
        return false;
    };

    const size_t total = upload_len_;
    ESP_LOGI(TAG, "L1 SPI write start: %s (%uB)", upload_path_, (unsigned)total);

    uint32_t cs = 0;
    for (size_t i = 0; i < total; ++i) cs += upload_buf_[i];

    write_open_ack_.store(-1);
    write_close_ack_.store(-1);
    SonixWriteResult res = SonixWriteResult::OK;

    uint16_t name_len = (uint16_t)(strlen(upload_path_) + 1);
    if (!SpiExchangeOnce(PKT_WRITE_OPEN, reinterpret_cast<const uint8_t*>(upload_path_), name_len) ||
        !wait_ack(write_open_ack_)) {
        res = SonixWriteResult::OPEN_FAIL;
        ESP_LOGE(TAG, "L1 WRITE_OPEN failed for %s (ack=%d)", upload_path_, write_open_ack_.load());
    }

    size_t off = 0;
    while (res == SonixWriteResult::OK && off < total) {
        // Keep jaw servo responsive and heartbeat alive every 350ms so buttons/power-off never stall!
        uint16_t mreq_val = mouth_req_.exchange(0);
        if (mreq_val != 0) {
            uint8_t mpkt[8] = {0x02, (uint8_t)(mreq_val & 0xFF), (uint8_t)(mreq_val >> 8), 0, 0, 0, 0, 0};
            SpiExchangeOnce(PKT_TOM_EXT, mpkt, 8);
        }
        int64_t now = esp_timer_get_time();
        if (now - last_hb_us >= 350000LL) {
            SpiExchangeOnce(PKT_HEARTBEAT, hb_payload, sizeof(hb_payload));
            CompletePendingTransfers();
            last_hb_us = esp_timer_get_time();
        }
        // [v1.8.13.21] Turbo 6912B SPI chunk (fits existing 7168B DMA buffer with REPLY_LEN_FAST=24, 0 extra DRAM, +69% SPI throughput!)
        uint16_t chunk = (uint16_t)std::min<size_t>(6912U, total - off);
        if (!SpiExchangeOnce(PKT_WRITE_DATA, upload_buf_ + off, chunk)) {
            res = SonixWriteResult::DATA_FAIL;
            ESP_LOGE(TAG, "L1 WRITE_DATA failed at off=%u/%u", (unsigned)off, (unsigned)total);
            break;
        }
        off += chunk;
        taskYIELD();
    }

    if (res == SonixWriteResult::OK) {
        uint8_t cs_bytes[4] = {
            (uint8_t)(cs & 0xFF),
            (uint8_t)((cs >> 8) & 0xFF),
            (uint8_t)((cs >> 16) & 0xFF),
            (uint8_t)((cs >> 24) & 0xFF),
        };
        if (!SpiExchangeOnce(PKT_WRITE_CLOSE, cs_bytes, 4) || !wait_ack(write_close_ack_)) {
            res = SonixWriteResult::CLOSE_FAIL;
            ESP_LOGE(TAG, "L1 WRITE_CLOSE failed for %s (ack=%d cs=0x%08lX)",
                     upload_path_, write_close_ack_.load(), (unsigned long)cs);
        }
    }

    upload_res_ = res;
    {
        ScopedRecLock lk(state_mutex_);
        upload_last_name_ = upload_path_;
        upload_last_result_ = SonixWriteResultName(res);
    }
    ESP_LOGI(TAG, "L1 SPI write done: %s -> %s (cs=0x%08lX)",
             upload_path_, SonixWriteResultName(res), (unsigned long)cs);

    // Release upload lock ONLY here after SPI task is completely done reading upload_buf_!
    upload_req_active_.store(false);
    upload_busy_.store(false);
    if (upload_done_sem_) {
        xSemaphoreGive(upload_done_sem_);
    }
}

TomSpiBridge::SonixWriteResult TomSpiBridge::CommitUploadBuffer(
    const std::string& name, size_t len, int timeout_ms) {
    if (!upload_buf_ || upload_buf_cap_ == 0 || !upload_done_sem_) {
        ReleaseUploadBuffer();
        return SonixWriteResult::NO_BUF;
    }
    std::string clean;
    if (!SanitizeSonixFilename(name, clean) || len == 0 || len > upload_buf_cap_) {
        ReleaseUploadBuffer();
        return SonixWriteResult::BAD_NAME;
    }
    // Drain any stale semaphore token from an earlier timed-out call before queuing this write
    xSemaphoreTake(upload_done_sem_, 0);
    memset(upload_path_, 0, sizeof(upload_path_));
    strncpy(upload_path_, clean.c_str(), sizeof(upload_path_) - 1);
    upload_len_ = len;
    upload_res_ = SonixWriteResult::TIMEOUT;
    upload_req_active_.store(true);

    if (timeout_ms < 5000) timeout_ms = 5000;
    if (xSemaphoreTake(upload_done_sem_, pdMS_TO_TICKS(timeout_ms)) == pdTRUE) {
        return upload_res_;
    }
    // Timed out waiting on HTTP side: DO NOT clear upload_busy_! SpiTaskLoop owns buffer until finished.
    ESP_LOGW(TAG, "L1 CommitUploadBuffer(%s) timed out after %dms; SPI task still draining",
             clean.c_str(), timeout_ms);
    {
        ScopedRecLock lk(state_mutex_);
        upload_last_name_ = clean;
        upload_last_result_ = "TIMEOUT";
    }
    return SonixWriteResult::TIMEOUT;
}

TomSpiBridge::SonixWriteResult TomSpiBridge::WriteSonixFile(
    const std::string& name, const uint8_t* data, size_t len, int timeout_ms) {
    if (!data || len == 0) return SonixWriteResult::BAD_NAME;
    size_t cap = 0;
    bool busy = false;
    uint8_t* buf = AcquireUploadBuffer(&cap, &busy);
    if (!buf) {
        return busy ? SonixWriteResult::BUSY : SonixWriteResult::NO_BUF;
    }
    if (len > cap) {
        ReleaseUploadBuffer();
        return SonixWriteResult::BAD_NAME;
    }
    memcpy(buf, data, len);
    return CommitUploadBuffer(name, len, timeout_ms);
}

bool TomSpiBridge::RawXfer(uint16_t type, const void* payload, uint16_t payload_len,
                           uint8_t* reply, uint16_t reply_len, uint16_t* out_len,
                           uint32_t timeout_ms)
{
    if (out_len) *out_len = 0;
    if (!initialized_ || !raw_queue_) return false;
    if (payload_len > RAW_PAYLOAD_MAX || reply_len > RAW_REPLY_MAX) return false;
    if ((size_t)8 + payload_len + reply_len + 8 > DMA_BUF_SIZE) return false;

    // 取一个空闲槽（固定缓冲，无堆分配；超时槽由 SPI 任务完成后回收）
    RawReq* rq = nullptr;
    for (int i = 0; i < kRawSlots; ++i) {
        uint8_t expected = 0;
        if (raw_slots_[i].state.compare_exchange_strong(expected, 1)) {
            rq = &raw_slots_[i];
            break;
        }
    }
    if (!rq) {
        ESP_LOGW(TAG, "RawXfer type=0x%04X: all raw slots busy", type);
        return false;
    }
    if (!rq->payload || !rq->reply || !rq->done) {
        rq->state.store(0);
        return false;
    }
    rq->type = type;
    rq->payload_len = payload_len;
    rq->reply_len = reply_len;
    rq->out_len = 0;
    rq->ok = false;
    if (payload_len && payload) {
        memcpy(rq->payload, payload, payload_len);
    }
    xSemaphoreTake(rq->done, 0);  // 清掉可能残留的信号量
    if (xQueueSend(raw_queue_, &rq, pdMS_TO_TICKS(200)) != pdTRUE) {
        rq->state.store(0);
        return false;
    }
    if (xSemaphoreTake(rq->done, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        // 超时：尝试把槽位交给 SPI 任务回收（它完成后看到 ABANDONED 会重置为 FREE）。
        uint8_t expected = 1;
        if (rq->state.compare_exchange_strong(expected, 3)) {
            ESP_LOGW(TAG, "RawXfer type=0x%04X timeout (%ums); slot recycled by SPI task",
                     type, (unsigned)timeout_ms);
            return false;
        }
        // 与完成路径竞争：SPI 任务已把槽位置 DONE，稍等其 Give 后复位
        if (xSemaphoreTake(rq->done, pdMS_TO_TICKS(50)) == pdTRUE) {
            rq->state.store(0);
        } else {
            uint8_t expected_done = 2;
            rq->state.compare_exchange_strong(expected_done, 0);
        }
        ESP_LOGW(TAG, "RawXfer type=0x%04X timeout (%ums)", type, (unsigned)timeout_ms);
        return false;
    }
    const bool ok = rq->ok;
    if (ok && reply && reply_len) {
        const uint16_t pad = (uint16_t)((4u - (payload_len & 3u)) & 3u);
        const uint16_t avail = (uint16_t)((reply_len > pad) ? (reply_len - pad) : 0);
        memcpy(reply, rq->reply, avail);
        if (out_len) *out_len = avail;
    }
    rq->state.store(0);
    return ok;
}
