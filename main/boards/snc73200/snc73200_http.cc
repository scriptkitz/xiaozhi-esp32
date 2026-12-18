// SNC73200 板载 HTTP 控制接口（精简移植自 TomOne-V27 talking_tom_v27_board.cc）
// 端口 8080（避开小智配网 AP 的 :80 与 ctrl 32768），鉴权：X-Tom-Token 头或 ?k=。
// 接口：/api/status /api/cmd /api/lcd/{solid,jpeg,exit} /api/qr /api/upload /api/mic_wav。

#include "snc73200_http.h"

#include "application.h"
#include "device_state.h"
#include "tom_idle_face.h"
#include "tom_repeater.h"
#include "tom_spi_bridge.h"

#include <esp_heap_caps.h>
#include <esp_http_server.h>
#include <esp_log.h>
#include <esp_random.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <nvs.h>
#include <wifi_manager.h>

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>

#define TAG "Snc73200Http"

std::atomic<bool> g_snc_manual_lcd_hold{false};

namespace {

httpd_handle_t s_httpd = nullptr;
char s_api_token[32] = {0};
constexpr int kHttpPort = 8080;

// ---------------- 用户二维码 3 个常驻槽（NVS tom_cfg）----------------
constexpr int kUserQrSlots = 3;
struct UserQrSlot {
    std::string data;
    std::string label;
    bool both = false;
};
const char* const kQrDefaultLabels[kUserQrSlots] = {"WECHAT", "PAY ME", "FOLLOW"};
const char* const kQrDataKeys[kUserQrSlots]      = {"qr_data", "qr2_data", "qr3_data"};
const char* const kQrLblKeys[kUserQrSlots]       = {"qr_lbl",  "qr2_lbl",  "qr3_lbl"};
const char* const kQrBothKeys[kUserQrSlots]      = {"qr_both", "qr2_both", "qr3_both"};
std::mutex s_user_qr_mutex;
UserQrSlot s_user_qr[kUserQrSlots] = {
    {"", "WECHAT", false},
    {"", "PAY ME", false},
    {"", "FOLLOW", false},
};

void InitUserQrFromNvs() {
    nvs_handle_t h = 0;
    if (nvs_open("tom_cfg", NVS_READONLY, &h) != ESP_OK) return;
    for (int i = 0; i < kUserQrSlots; ++i) {
        char data_buf[224] = {0};
        size_t dlen = sizeof(data_buf);
        std::string d;
        if (nvs_get_str(h, kQrDataKeys[i], data_buf, &dlen) == ESP_OK) d = data_buf;
        char lbl_buf[32] = {0};
        size_t llen = sizeof(lbl_buf);
        std::string l = kQrDefaultLabels[i];
        if (nvs_get_str(h, kQrLblKeys[i], lbl_buf, &llen) == ESP_OK && lbl_buf[0] != '\0') l = lbl_buf;
        uint8_t both = 0;
        bool b = (nvs_get_u8(h, kQrBothKeys[i], &both) == ESP_OK && both != 0);
        {
            std::lock_guard<std::mutex> lk(s_user_qr_mutex);
            s_user_qr[i].data = d;
            s_user_qr[i].label = l;
            s_user_qr[i].both = b;
        }
        if (!d.empty()) {
            ESP_LOGI(TAG, "Loaded User QR slot #%d (%uB, label=%s, both=%d)",
                     i + 1, (unsigned)d.size(), l.c_str(), b ? 1 : 0);
        }
    }
    nvs_close(h);
}

bool SaveUserQrToNvs(int slot_idx, const std::string& data, const std::string& label, bool both) {
    if (slot_idx < 0 || slot_idx >= kUserQrSlots) return false;
    nvs_handle_t h = 0;
    if (nvs_open("tom_cfg", NVS_READWRITE, &h) != ESP_OK) return false;
    std::string clean_lbl = label.empty() ? kQrDefaultLabels[slot_idx] : label.substr(0, 16);
    bool ok = true;
    if (data.empty()) {
        for (const char* key : {kQrDataKeys[slot_idx], kQrLblKeys[slot_idx], kQrBothKeys[slot_idx]}) {
            esp_err_t rc = nvs_erase_key(h, key);
            if (rc != ESP_OK && rc != ESP_ERR_NVS_NOT_FOUND) ok = false;
        }
    } else {
        ok = nvs_set_str(h, kQrDataKeys[slot_idx], data.c_str()) == ESP_OK &&
             nvs_set_str(h, kQrLblKeys[slot_idx], clean_lbl.c_str()) == ESP_OK &&
             nvs_set_u8(h, kQrBothKeys[slot_idx], both ? 1 : 0) == ESP_OK;
    }
    ok = nvs_commit(h) == ESP_OK && ok;
    nvs_close(h);
    if (!ok) return false;
    {
        std::lock_guard<std::mutex> lk(s_user_qr_mutex);
        s_user_qr[slot_idx].data = data;
        s_user_qr[slot_idx].label = clean_lbl;
        s_user_qr[slot_idx].both = both;
    }
    return true;
}

// ---------------- 鉴权 ----------------
void InitLanAuthToken() {
    if (s_api_token[0] != '\0') return;
    nvs_handle_t h = 0;
    if (nvs_open("tom_auth", NVS_READWRITE, &h) == ESP_OK) {
        size_t len = sizeof(s_api_token);
        if (nvs_get_str(h, "token", s_api_token, &len) != ESP_OK || strlen(s_api_token) < 8) {
            snprintf(s_api_token, sizeof(s_api_token), "%08lx%08lx",
                     (unsigned long)esp_random(), (unsigned long)esp_random());
            nvs_set_str(h, "token", s_api_token);
            nvs_commit(h);
        }
        nvs_close(h);
    } else {
        snprintf(s_api_token, sizeof(s_api_token), "%08lx%08lx",
                 (unsigned long)esp_random(), (unsigned long)esp_random());
    }
}

bool ConstantTimeTokenEq(const char* candidate, size_t cand_len) {
    size_t expected_len = strlen(s_api_token);
    if (expected_len == 0 || cand_len != expected_len) return false;
    uint8_t diff = 0;
    for (size_t i = 0; i < expected_len; ++i) {
        diff |= static_cast<uint8_t>(candidate[i] ^ s_api_token[i]);
    }
    return diff == 0;
}

bool CheckHttpAuth(httpd_req_t* req) {
    char tok[64] = {0};
    if (httpd_req_get_hdr_value_str(req, "X-Tom-Token", tok, sizeof(tok)) == ESP_OK) {
        if (ConstantTimeTokenEq(tok, strlen(tok))) return true;
    }
    char q[512] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        memset(tok, 0, sizeof(tok));
        if (httpd_query_key_value(q, "k", tok, sizeof(tok)) == ESP_OK) {
            if (ConstantTimeTokenEq(tok, strlen(tok))) return true;
        }
    }
    ESP_LOGW(TAG, "HTTP 401 Unauthorized on %s", req->uri);
    httpd_resp_set_status(req, "401 Unauthorized");
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_sendstr(req, "401 Unauthorized: missing or invalid token (use X-Tom-Token header or ?k=)");
    return false;
}

std::string UrlDecode(const std::string& in) {
    std::string out;
    out.reserve(in.size());
    for (size_t i = 0; i < in.size(); ++i) {
        if (in[i] == '%' && i + 2 < in.size() &&
            std::isxdigit(static_cast<unsigned char>(in[i + 1])) &&
            std::isxdigit(static_cast<unsigned char>(in[i + 2]))) {
            char hex[3] = {in[i + 1], in[i + 2], 0};
            out.push_back(static_cast<char>(strtol(hex, nullptr, 16)));
            i += 2;
        } else if (in[i] == '+') {
            out.push_back(' ');
        } else {
            out.push_back(in[i]);
        }
    }
    return out;
}

// ---------------- LCD 直控辅助 ----------------
bool PrepareLcdLiveInternal() {
    if (TomRepeater::GetInstance().IsActive()) {
        TomRepeater::GetInstance().Stop();
        vTaskDelay(pdMS_TO_TICKS(150));
    }
    auto& app = Application::GetInstance();
    if (app.GetDeviceState() != kDeviceStateIdle) {
        app.CloseAudioChannel();
        for (int i = 0; i < 40 && app.GetDeviceState() != kDeviceStateIdle; ++i) {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
    auto& bridge = TomSpiBridge::GetInstance();
    auto& face = TomIdleFace::GetInstance();
    g_snc_manual_lcd_hold.store(true);
    face.Exit(true);
    face.HideInfo();
    bridge.NoteActivity();
    bridge.SendSonixText("stopAnimation()");
    bridge.SetLcdLiveMode(true);
    vTaskDelay(pdMS_TO_TICKS(60));
    return true;
}

int RecvBody(httpd_req_t* req, uint8_t* buf, size_t cap) {
    if (req->content_len <= 0 || static_cast<size_t>(req->content_len) > cap) return -1;
    size_t rem = static_cast<size_t>(req->content_len);
    size_t off = 0;
    int timeouts = 0;
    while (rem > 0) {
        int r = httpd_req_recv(req, reinterpret_cast<char*>(buf + off), rem);
        if (r <= 0) {
            if (r == HTTPD_SOCK_ERR_TIMEOUT && ++timeouts <= 3) continue;
            return -1;
        }
        timeouts = 0;
        off += static_cast<size_t>(r);
        rem -= static_cast<size_t>(r);
    }
    return static_cast<int>(off);
}

// ---------------- JPEG 校验（Sonix 硬件解码器兼容）----------------
bool IsSafeSonixJpeg(const uint8_t* data, size_t len, const char** reason_out = nullptr) {
    auto fail = [&](const char* r) {
        if (reason_out) *reason_out = r;
        return false;
    };
    if (!data || len < 64 || len >= 65000) return fail("size out of range (64..64999B)");
    if (data[0] != 0xFF || data[1] != 0xD8) return fail("missing SOI");

    bool has_sof0 = false, has_dqt = false, has_dht = false, has_sos = false;
    int dht_tables = 0;
    size_t pos = 2;
    while (pos + 2 <= len) {
        if (data[pos] != 0xFF) return fail("bad marker alignment");
        while (pos < len && data[pos] == 0xFF) pos++;
        if (pos >= len) break;
        uint8_t marker = data[pos++];
        if (marker == 0xD8 || marker == 0xD9 || (marker >= 0xD0 && marker <= 0xD7) || marker == 0x01) {
            if (marker == 0xD9) break;
            continue;
        }
        if (pos + 2 > len) return fail("truncated segment length");
        uint16_t seg_len = (static_cast<uint16_t>(data[pos]) << 8) | data[pos + 1];
        if (seg_len < 2 || pos + seg_len > len) return fail("invalid segment length");
        const uint8_t* seg = data + pos + 2;
        size_t payload_len = seg_len - 2;

        if (marker == 0xC2 || (marker >= 0xC1 && marker <= 0xCF && marker != 0xC4 && marker != 0xC8 && marker != 0xCC)) {
            return fail("unsupported SOF (must be baseline SOF0)");
        }
        if (marker == 0xC0) {
            if (payload_len < 15) return fail("short SOF0");
            uint8_t prec = seg[0];
            uint16_t h = (static_cast<uint16_t>(seg[1]) << 8) | seg[2];
            uint16_t w = (static_cast<uint16_t>(seg[3]) << 8) | seg[4];
            uint8_t nc = seg[5];
            if (prec != 8 || w != 256 || h != 128 || nc != 3) return fail("SOF0 must be 8-bit 256x128 3-comp");
            int samp_sum = 0;
            for (int c = 0; c < 3; ++c) {
                uint8_t sf = seg[6 + c * 3 + 1];
                int hi = (sf >> 4) & 0x0F, vi = sf & 0x0F;
                if (hi == 0 || vi == 0) return fail("invalid sampling factor");
                samp_sum += hi * vi;
            }
            if (samp_sum != 6 && samp_sum != 4) return fail("subsampling must be YUV420 or YUV422");
            has_sof0 = true;
        } else if (marker == 0xDB) {
            size_t p = 0;
            while (p < payload_len) {
                uint8_t pq_tq = seg[p++];
                uint8_t pq = pq_tq >> 4, tq = pq_tq & 0x0F;
                if (pq != 0 || tq > 1 || p + 64 > payload_len) return fail("DQT must be 8-bit table 0/1");
                p += 64;
                has_dqt = true;
            }
        } else if (marker == 0xC4) {
            size_t p = 0;
            while (p < payload_len) {
                if (p + 17 > payload_len) return fail("truncated DHT");
                uint8_t tc_th = seg[p++];
                uint8_t tc = tc_th >> 4, th = tc_th & 0x0F;
                if (tc > 1 || th > 1) return fail("invalid DHT id");
                int sym_sum = 0;
                for (int b = 0; b < 16; ++b) sym_sum += seg[p + b];
                p += 16;
                if (p + static_cast<size_t>(sym_sum) > payload_len) return fail("DHT symbol overflow");
                if ((tc == 0 && sym_sum != 12) || (tc == 1 && sym_sum != 162)) return fail("non-Annex-K optimized DHT rejected");
                p += static_cast<size_t>(sym_sum);
                dht_tables++;
                has_dht = true;
            }
        } else if (marker == 0xDA) {
            has_sos = true;
            break;
        }
        pos += seg_len;
    }
    if (!has_sof0) return fail("missing SOF0");
    if (!has_dqt) return fail("missing DQT");
    if (!has_dht || dht_tables < 4) return fail("missing standard 4 Annex-K DHT tables");
    if (!has_sos) return fail("missing SOS");
    return true;
}

// ---------------- 素材上传校验（.savi/.mp3/.mot）----------------
uint32_t ReadU32LE(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

bool ValidateBaselineJpeg(const uint8_t* p, size_t len) {
    if (len < 16 || len >= 65536 || p[0] != 0xFF || p[1] != 0xD8) return false;
    bool has_sof0 = false;
    size_t pos = 2;
    while (pos + 2 <= len) {
        if (p[pos] != 0xFF) return false;
        while (pos < len && p[pos] == 0xFF) pos++;
        if (pos >= len) break;
        uint8_t marker = p[pos++];
        if (marker == 0xD8 || marker == 0x01 || (marker >= 0xD0 && marker <= 0xD7)) continue;
        if (marker == 0xD9 || marker == 0xDA) break;
        if (marker == 0xC0) has_sof0 = true;
        else if (marker == 0xC2) return false;
        if (pos + 2 > len) return false;
        uint16_t seg_len = ((uint16_t)p[pos] << 8) | (uint16_t)p[pos + 1];
        if (seg_len < 2 || pos + seg_len > len) return false;
        pos += seg_len;
    }
    return has_sof0;
}

bool ValidateSaviAsset(const uint8_t* data, size_t len, const char** err_out) {
    if (len < 48 || memcmp(data, "SAVI", 4) != 0) {
        *err_out = "BAD_FORMAT: bad SAVI magic";
        return false;
    }
    uint32_t flags   = ReadU32LE(data + 8);
    uint32_t nf      = ReadU32LE(data + 16);
    uint32_t w       = ReadU32LE(data + 20);
    uint32_t h       = ReadU32LE(data + 24);
    uint32_t idx_off = ReadU32LE(data + 32);
    uint32_t idx_sz  = ReadU32LE(data + 36);
    if (flags == 0 || w != 256 || h != 128 || nf < 1 || nf > 600) {
        *err_out = "BAD_FORMAT: SAVI header invalid (need 256x128, 1..600 frames)";
        return false;
    }
    if (idx_off < 48 || idx_sz != 4U * nf || (uint64_t)idx_off + idx_sz > len) {
        *err_out = "BAD_FORMAT: SAVI index table out of bounds";
        return false;
    }
    uint32_t table_end = idx_off + idx_sz;
    uint32_t prev_off = 0;
    for (uint32_t i = 0; i < nf; ++i) {
        uint32_t cur = ReadU32LE(data + idx_off + i * 4U);
        uint32_t nxt = (i + 1 < nf) ? ReadU32LE(data + idx_off + (i + 1) * 4U) : (uint32_t)len;
        if (cur < table_end || cur >= len || nxt > len || nxt <= cur) {
            *err_out = "BAD_FORMAT: SAVI frame offsets not monotonic/in-bounds";
            return false;
        }
        if (i > 0 && cur <= prev_off) {
            *err_out = "BAD_FORMAT: SAVI frame offsets not strictly increasing";
            return false;
        }
        prev_off = cur;
        if (!ValidateBaselineJpeg(data + cur, nxt - cur)) {
            *err_out = "BAD_FORMAT: SAVI frame not Baseline JPEG (<64KB, SOF0, no SOF2)";
            return false;
        }
    }
    return true;
}

bool ValidateMp3Asset(const uint8_t* data, size_t len, const char** err_out) {
    if (len < 128) {
        *err_out = "BAD_FORMAT: MP3 too small";
        return false;
    }
    bool has_id3 = (data[0] == 'I' && data[1] == 'D' && data[2] == '3');
    bool has_sync = (data[0] == 0xFF && (data[1] & 0xE0) == 0xE0);
    if (!has_id3 && !has_sync) {
        *err_out = "BAD_FORMAT: MP3 missing ID3 or frame sync";
        return false;
    }
    return true;
}

bool ValidateMotAsset(const uint8_t* data, size_t len, const char** err_out) {
    if (len < 8 || len > 4096) {
        *err_out = "BAD_FORMAT: MOT size must be 8..4096B";
        return false;
    }
    for (size_t i = 0; i < len; ++i) {
        uint8_t c = data[i];
        if (c != '\r' && c != '\n' && c != '\t' && (c < 0x20 || c > 0x7E)) {
            *err_out = "BAD_FORMAT: MOT must be pure ASCII";
            return false;
        }
    }
    if (memcmp(data, "Time,", 5) != 0) {
        *err_out = "BAD_FORMAT: MOT must start with Time,";
        return false;
    }
    bool has_end = false;
    for (size_t i = 0; i + 3 <= len; ++i) {
        if (memcmp(data + i, "End", 3) == 0) { has_end = true; break; }
    }
    if (!has_end) {
        *err_out = "BAD_FORMAT: MOT missing End";
        return false;
    }
    return true;
}

bool ExtractMultipartFileInPlace(uint8_t* buf, size_t total_len, const char* content_type,
                                 std::string& filename_out, size_t& file_len_out) {
    const char* bpos = strstr(content_type, "boundary=");
    if (!bpos) return false;
    std::string boundary = "--";
    bpos += 9;
    if (*bpos == '"') {
        bpos++;
        while (*bpos && *bpos != '"') boundary.push_back(*bpos++);
    } else {
        while (*bpos && *bpos != ';' && *bpos != ' ' && *bpos != '\r' && *bpos != '\n') boundary.push_back(*bpos++);
    }
    if (boundary.size() < 4 || boundary.size() > 80) return false;

    auto find_seq = [&](size_t start, const char* pat, size_t plen) -> size_t {
        if (plen == 0 || start + plen > total_len) return std::string::npos;
        for (size_t i = start; i + plen <= total_len; ++i) {
            if (buf[i] == (uint8_t)pat[0] && memcmp(buf + i, pat, plen) == 0) return i;
        }
        return std::string::npos;
    };
    size_t p0 = find_seq(0, boundary.c_str(), boundary.size());
    if (p0 == std::string::npos) return false;
    size_t hdr_start = p0 + boundary.size();
    size_t hdr_end = find_seq(hdr_start, "\r\n\r\n", 4);
    if (hdr_end == std::string::npos) return false;
    if (filename_out.empty()) {
        std::string hdr(reinterpret_cast<const char*>(buf + hdr_start), hdr_end - hdr_start);
        size_t fn = hdr.find("filename=\"");
        if (fn != std::string::npos) {
            fn += 10;
            size_t fn_end = hdr.find('"', fn);
            if (fn_end != std::string::npos) filename_out = hdr.substr(fn, fn_end - fn);
        }
    }
    size_t body_start = hdr_end + 4;
    std::string end_mark = "\r\n" + boundary;
    size_t body_end = find_seq(body_start, end_mark.c_str(), end_mark.size());
    if (body_end == std::string::npos || body_end <= body_start) return false;
    size_t flen = body_end - body_start;
    memmove(buf, buf + body_start, flen);
    file_len_out = flen;
    return true;
}

// ---- Upload Turbo（移植自 TomOne v1.8.13.21）：上传期间关 Wi-Fi 节能 + 暂停 WakeNet/MIC ----
// 目的：/api/upload 是 HTTP 收包 + 大块 SPI 写 73200 的长事务，上传时唤醒词/麦克风和对话会抢 SPI；
// 这里做单请求作用域的简化版（TomOne 原版是 4.5s 批量窗口 + ForceStopChatToIdleSync）。
struct UploadTurboGuard {
    bool active = false;
    TomSpiBridge* bridge = nullptr;

    void Enter(TomSpiBridge& b) {
        if (active) return;
        bridge = &b;
        auto& app = Application::GetInstance();
        // 先把进行中的对话/语音通道收回 Idle，避免上传期间继续收发音频
        const DeviceState st = app.GetDeviceState();
        if (st == kDeviceStateConnecting || st == kDeviceStateListening ||
            st == kDeviceStateSpeaking || st == kDeviceStateNotifying) {
            app.CloseAudioChannel();
            for (int i = 0; i < 80 && app.GetDeviceState() != kDeviceStateIdle; ++i) {
                vTaskDelay(pdMS_TO_TICKS(10));
            }
        }
        active = true;
        ESP_LOGI(TAG, "Upload turbo on (WIFI_PS_NONE + pause WakeNet/MIC)");
        esp_wifi_set_ps(WIFI_PS_NONE);
        app.GetAudioService().EnableWakeWordDetection(false);
        bridge->SetMicEnabled(false);
    }

    void Exit() {
        if (!active) return;
        active = false;
        ESP_LOGI(TAG, "Upload turbo off -> restore WIFI_PS_MIN_MODEM, MIC & WakeNet");
        esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
        if (bridge) {
            bridge->FlushMicPcm();
            bridge->SetMicEnabled(true);
        }
        auto& app = Application::GetInstance();
        if (app.GetDeviceState() == kDeviceStateIdle) {
            app.GetAudioService().EnableWakeWordDetection(true);
        }
    }

    ~UploadTurboGuard() { Exit(); }
};

// ---------------- HTTP handlers ----------------
esp_err_t StatusHandler(httpd_req_t* req) {
    if (!CheckHttpAuth(req)) return ESP_FAIL;
    auto& bridge = TomSpiBridge::GetInstance();
    auto& face = TomIdleFace::GetInstance();
    std::string ip = WifiManager::GetInstance().GetIpAddress();
    char buf[640];
    int n = snprintf(buf, sizeof(buf),
        "{\"ip\":\"%s\",\"port\":%d,\"battery_pct\":%d,\"charging\":%d,\"voltage\":%.2f,"
        "\"volume\":%d,\"brightness\":%d,\"tomx\":%d,\"link_ok\":%d,\"lcd_live\":%d,"
        "\"idle_face\":%d,\"info_active\":%d,\"repeater\":%d,\"upload_busy\":%d,"
        "\"free_heap\":%u,\"free_psram\":%u}",
        ip.c_str(), kHttpPort, bridge.GetCalibratedBatteryPct(), bridge.GetCharging() ? 1 : 0,
        bridge.GetBatteryVoltage(), bridge.GetHardwareVolume(), bridge.GetBrightness(),
        bridge.IsExtReady() ? 1 : 0, bridge.IsSonixLinkOk() ? 1 : 0, bridge.IsLcdLiveMode() ? 1 : 0,
        face.IsActive() ? 1 : 0, face.IsInfoActive() ? 1 : 0,
        TomRepeater::GetInstance().IsActive() ? 1 : 0, bridge.IsUploadBusy() ? 1 : 0,
        (unsigned)esp_get_free_heap_size(), (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, buf, n > 0 ? std::min(n, (int)sizeof(buf) - 1) : 0);
    return ESP_OK;
}

esp_err_t CmdHandler(httpd_req_t* req) {
    if (!CheckHttpAuth(req)) return ESP_FAIL;
    char q[320] = {0};
    char val[200] = {0};
    std::string cmd;
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
        httpd_query_key_value(q, "cmd", val, sizeof(val)) == ESP_OK) {
        cmd = UrlDecode(val);
    }
    bool ok = !cmd.empty() && TomSpiBridge::GetInstance().ExecuteCommand(cmd);
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_sendstr(req, ok ? "OK" : "ERR");
    return ESP_OK;
}

esp_err_t LcdSolidHandler(httpd_req_t* req) {
    if (!CheckHttpAuth(req)) return ESP_FAIL;
    uint16_t cl = 0x0000, cr = 0x0000;
    char q[160] = {0}, v[24] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        if (httpd_query_key_value(q, "l", v, sizeof(v)) == ESP_OK) cl = (uint16_t)strtoul(v, nullptr, 16);
        memset(v, 0, sizeof(v));
        if (httpd_query_key_value(q, "r", v, sizeof(v)) == ESP_OK) cr = (uint16_t)strtoul(v, nullptr, 16);
    }
    PrepareLcdLiveInternal();
    auto& bridge = TomSpiBridge::GetInstance();
    bool ok = bridge.PushLcdSolid(cl, cr);
    if (!ok) g_snc_manual_lcd_hold.store(false);
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_sendstr(req, ok ? "OK" : "ERR");
    return ESP_OK;
}

esp_err_t LcdJpegHandler(httpd_req_t* req) {
    if (!CheckHttpAuth(req)) return ESP_FAIL;
    if (req->content_len < 64 || req->content_len >= 65000) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid jpeg size (64..64999B)");
        return ESP_FAIL;
    }
    uint8_t* jpg = static_cast<uint8_t*>(
        heap_caps_malloc(static_cast<size_t>(req->content_len), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!jpg) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    int got = RecvBody(req, jpg, static_cast<size_t>(req->content_len));
    const char* jerr = nullptr;
    bool ok = (got > 0) && IsSafeSonixJpeg(jpg, static_cast<size_t>(got), &jerr);
    if (!ok) {
        ESP_LOGW(TAG, "HTTP /api/lcd/jpeg rejected (%d B): %s", got, jerr ? jerr : "recv_fail");
        free(jpg);
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_set_type(req, "text/plain");
        std::string msg = std::string("rejected: ") + (jerr ? jerr : "recv_fail");
        httpd_resp_sendstr(req, msg.c_str());
        return ESP_OK;
    }
    PrepareLcdLiveInternal();
    bool pushed = TomSpiBridge::GetInstance().PushLcdJpeg(jpg, static_cast<size_t>(got));
    free(jpg);
    if (!pushed) {
        g_snc_manual_lcd_hold.store(false);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "jpeg push failed");
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

esp_err_t LcdExitHandler(httpd_req_t* req) {
    if (!CheckHttpAuth(req)) return ESP_FAIL;
    Snc73200ExitLcdLive();
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

void SafeLabelCopy(const std::string& src, char* dst, size_t cap) {
    size_t n = std::min(src.size(), cap - 1);
    for (size_t i = 0; i < n; ++i) {
        char c = src[i];
        dst[i] = (c == '"' || c == '\\') ? ' ' : c;
    }
    dst[n] = '\0';
}

esp_err_t QrGetHandler(httpd_req_t* req) {
    if (!CheckHttpAuth(req)) return ESP_FAIL;
    UserQrSlot snap[kUserQrSlots];
    {
        std::lock_guard<std::mutex> lk(s_user_qr_mutex);
        for (int i = 0; i < kUserQrSlots; ++i) snap[i] = s_user_qr[i];
    }
    char l0[24], l1[24], l2[24];
    SafeLabelCopy(snap[0].label, l0, sizeof(l0));
    SafeLabelCopy(snap[1].label, l1, sizeof(l1));
    SafeLabelCopy(snap[2].label, l2, sizeof(l2));
    char resp[512];
    int n = snprintf(
        resp, sizeof(resp),
        "{\"has_qr\":%s,\"label\":\"%s\",\"both\":%s,\"len\":%u,\"slots\":["
        "{\"slot\":1,\"has_qr\":%s,\"label\":\"%s\",\"both\":%s,\"len\":%u},"
        "{\"slot\":2,\"has_qr\":%s,\"label\":\"%s\",\"both\":%s,\"len\":%u},"
        "{\"slot\":3,\"has_qr\":%s,\"label\":\"%s\",\"both\":%s,\"len\":%u}]}",
        snap[0].data.empty() ? "false" : "true", l0, snap[0].both ? "true" : "false", (unsigned)snap[0].data.size(),
        snap[0].data.empty() ? "false" : "true", l0, snap[0].both ? "true" : "false", (unsigned)snap[0].data.size(),
        snap[1].data.empty() ? "false" : "true", l1, snap[1].both ? "true" : "false", (unsigned)snap[1].data.size(),
        snap[2].data.empty() ? "false" : "true", l2, snap[2].both ? "true" : "false", (unsigned)snap[2].data.size());
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, resp, n > 0 ? std::min(n, (int)sizeof(resp) - 1) : 0);
    return ESP_OK;
}

esp_err_t QrPostHandler(httpd_req_t* req) {
    if (!CheckHttpAuth(req)) return ESP_FAIL;
    int slot_num = 1;
    std::string label;
    bool both = false;
    bool show_now = true;
    bool clear_req = false;
    char q[256] = {0}, val[64] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
        if (httpd_query_key_value(q, "slot", val, sizeof(val)) == ESP_OK) slot_num = atoi(val);
        memset(val, 0, sizeof(val));
        if (httpd_query_key_value(q, "label", val, sizeof(val)) == ESP_OK) {
            std::string dec = UrlDecode(val);
            std::string ascii;
            for (unsigned char ch : dec) {
                if (ch >= 0x20 && ch <= 0x7E) ascii.push_back(static_cast<char>(ch));
            }
            if (!ascii.empty()) label = ascii.substr(0, 16);
        }
        memset(val, 0, sizeof(val));
        if (httpd_query_key_value(q, "both", val, sizeof(val)) == ESP_OK) {
            both = (val[0] == '1' || val[0] == 't' || val[0] == 'T');
        }
        memset(val, 0, sizeof(val));
        if (httpd_query_key_value(q, "show", val, sizeof(val)) == ESP_OK) {
            show_now = !(val[0] == '0' || val[0] == 'f' || val[0] == 'F');
        }
        memset(val, 0, sizeof(val));
        if (httpd_query_key_value(q, "clear", val, sizeof(val)) == ESP_OK) clear_req = (val[0] == '1');
    }
    if (slot_num < 1 || slot_num > kUserQrSlots) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_set_type(req, "text/plain");
        httpd_resp_sendstr(req, "slot must be 1..3");
        return ESP_OK;
    }
    int slot_idx = slot_num - 1;
    if (label.empty()) label = kQrDefaultLabels[slot_idx];

    if (clear_req) {
        if (!SaveUserQrToNvs(slot_idx, "", kQrDefaultLabels[slot_idx], false)) {
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "QR_CLEAR_FAILED");
            return ESP_OK;
        }
        TomIdleFace::GetInstance().HideInfo();
        httpd_resp_set_type(req, "text/plain");
        httpd_resp_sendstr(req, "OK CLEARED");
        return ESP_OK;
    }
    if (req->content_len <= 0 || req->content_len > 200) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_set_type(req, "text/plain");
        httpd_resp_sendstr(req, "QR content must be 1..200 bytes");
        return ESP_OK;
    }
    uint8_t body[201] = {0};
    int got = RecvBody(req, body, 200);
    if (got <= 0) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    std::string payload(reinterpret_cast<const char*>(body), static_cast<size_t>(got));
    while (!payload.empty() && (payload.back() == '\r' || payload.back() == '\n' || payload.back() == ' ')) {
        payload.pop_back();
    }
    if (!TomIdleFace::CanEncodeUserQr(payload)) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_set_type(req, "text/plain");
        httpd_resp_sendstr(req, "QR content too long for 128x128 round eye (max QR v7 / ~154B)");
        return ESP_OK;
    }
    if (!SaveUserQrToNvs(slot_idx, payload, label, both)) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "QR_SAVE_FAILED");
        return ESP_FAIL;
    }
    if (show_now) {
        g_snc_manual_lcd_hold.store(false);
        TomIdleFace::GetInstance().Exit(true);
        TomIdleFace::GetInstance().ShowUserQr(payload, label, both, 0);
    }
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_sendstr(req, "OK");
    return ESP_OK;
}

esp_err_t UploadAssetHandler(httpd_req_t* req) {
    if (!CheckHttpAuth(req)) return ESP_FAIL;
    auto send_plain = [&](const char* status, const std::string& msg) -> esp_err_t {
        httpd_resp_set_status(req, status);
        httpd_resp_set_type(req, "text/plain");
        httpd_resp_sendstr(req, msg.c_str());
        return ESP_OK;
    };
    auto& bridge = TomSpiBridge::GetInstance();
    size_t cap = 0;
    bool busy = false;
    uint8_t* buf = bridge.AcquireUploadBuffer(&cap, &busy);
    if (!buf) {
        if (busy) return send_plain("409 Conflict", "BUSY");
        return send_plain("503 Service Unavailable", "NO_BUF");
    }
    if (req->content_len <= 0) {
        bridge.ReleaseUploadBuffer();
        return send_plain("400 Bad Request", "BAD_FORMAT: empty body");
    }
    if (static_cast<size_t>(req->content_len) > cap) {
        bridge.ReleaseUploadBuffer();
        return send_plain("413 Payload Too Large", "PAYLOAD_TOO_LARGE");
    }
    std::string raw_name;
    char q[256] = {0}, val[128] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
        httpd_query_key_value(q, "name", val, sizeof(val)) == ESP_OK) {
        raw_name = UrlDecode(val);
    }
    char ctype[160] = {0};
    bool is_multipart = (httpd_req_get_hdr_value_str(req, "Content-Type", ctype, sizeof(ctype)) == ESP_OK &&
                         strstr(ctype, "multipart/form-data") != nullptr);
    std::string clean_name;
    if (!is_multipart && !TomSpiBridge::SanitizeSonixFilename(raw_name, clean_name)) {
        bridge.ReleaseUploadBuffer();
        return send_plain("400 Bad Request", "BAD_NAME");
    }
    // 上传前停掉复读机/表盘
    if (TomRepeater::GetInstance().IsActive()) TomRepeater::GetInstance().Stop();
    TomIdleFace::GetInstance().Exit(true);
    UploadTurboGuard turbo;
    turbo.Enter(bridge);
    int got = RecvBody(req, buf, cap);
    if (got <= 0) {
        bridge.ReleaseUploadBuffer();
        return send_plain("400 Bad Request", "RECV_FAIL");
    }
    size_t file_len = static_cast<size_t>(got);
    if (is_multipart) {
        if (!ExtractMultipartFileInPlace(buf, file_len, ctype, raw_name, file_len)) {
            bridge.ReleaseUploadBuffer();
            return send_plain("400 Bad Request", "BAD_FORMAT: invalid multipart");
        }
        if (!TomSpiBridge::SanitizeSonixFilename(raw_name, clean_name)) {
            bridge.ReleaseUploadBuffer();
            return send_plain("400 Bad Request", "BAD_NAME");
        }
    }
    const char* err_msg = "BAD_FORMAT";
    bool valid = false;
    size_t dot = clean_name.rfind('.');
    std::string ext = (dot != std::string::npos) ? clean_name.substr(dot) : "";
    if (ext == ".savi") valid = ValidateSaviAsset(buf, file_len, &err_msg);
    else if (ext == ".mp3") valid = ValidateMp3Asset(buf, file_len, &err_msg);
    else if (ext == ".mot") valid = ValidateMotAsset(buf, file_len, &err_msg);
    else {
        bridge.ReleaseUploadBuffer();
        return send_plain("400 Bad Request", "BAD_NAME");
    }
    if (!valid) {
        ESP_LOGW(TAG, "upload rejected (%s, %uB): %s", clean_name.c_str(), (unsigned)file_len, err_msg);
        bridge.ReleaseUploadBuffer();
        return send_plain("400 Bad Request", err_msg);
    }
    int timeout_ms = 15000 + static_cast<int>(file_len / 2048U) * 35;
    auto res = bridge.CommitUploadBuffer(clean_name, file_len, timeout_ms);
    switch (res) {
        case TomSpiBridge::SonixWriteResult::OK: {
            char ok_msg[96];
            snprintf(ok_msg, sizeof(ok_msg), "OK %s %u", clean_name.c_str(), (unsigned)file_len);
            return send_plain("200 OK", ok_msg);
        }
        case TomSpiBridge::SonixWriteResult::BUSY:
            return send_plain("409 Conflict", "BUSY");
        case TomSpiBridge::SonixWriteResult::BAD_NAME:
            return send_plain("400 Bad Request", "BAD_NAME");
        case TomSpiBridge::SonixWriteResult::TIMEOUT:
            return send_plain("504 Gateway Timeout", "TIMEOUT");
        case TomSpiBridge::SonixWriteResult::NO_BUF:
            return send_plain("503 Service Unavailable", "NO_BUF");
        default:
            return send_plain("500 Internal Server Error", TomSpiBridge::SonixWriteResultName(res));
    }
}

// /api/mic_wav：抓取一段 73200 MIC PCM（0x5363，16k/mono/s16）封装成 WAV，用于上机验证 MIC 链路/增益。
esp_err_t MicWavHandler(httpd_req_t* req) {
    if (!CheckHttpAuth(req)) return ESP_FAIL;
    constexpr int kSamples = 24000;  // 1.5 s @16k
    int16_t* pcm = static_cast<int16_t*>(
        heap_caps_malloc(kSamples * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!pcm) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }
    int got = TomSpiBridge::GetInstance().CaptureMicWav(pcm, kSamples, 3000);
    if (got < 0) got = 0;
    const uint32_t data_bytes = static_cast<uint32_t>(got) * 2U;
    const uint32_t riff_size = 36U + data_bytes;
    uint8_t hdr[44] = {
        'R', 'I', 'F', 'F',
        (uint8_t)(riff_size & 0xFF), (uint8_t)((riff_size >> 8) & 0xFF),
        (uint8_t)((riff_size >> 16) & 0xFF), (uint8_t)((riff_size >> 24) & 0xFF),
        'W', 'A', 'V', 'E', 'f', 'm', 't', ' ', 16, 0, 0, 0, 1, 0, 1, 0,
        0x80, 0x3E, 0, 0,   // 16000 Hz
        0x00, 0x7D, 0, 0,   // 32000 B/s
        2, 0, 16, 0,        // block align 2, 16-bit
        'd', 'a', 't', 'a',
        (uint8_t)(data_bytes & 0xFF), (uint8_t)((data_bytes >> 8) & 0xFF),
        (uint8_t)((data_bytes >> 16) & 0xFF), (uint8_t)((data_bytes >> 24) & 0xFF),
    };
    httpd_resp_set_type(req, "audio/wav");
    httpd_resp_send_chunk(req, reinterpret_cast<const char*>(hdr), sizeof(hdr));
    if (data_bytes > 0) {
        httpd_resp_send_chunk(req, reinterpret_cast<const char*>(pcm), data_bytes);
    }
    httpd_resp_send_chunk(req, nullptr, 0);
    free(pcm);
    ESP_LOGI(TAG, "/api/mic_wav captured %d samples (%u B)", got, (unsigned)data_bytes);
    return ESP_OK;
}

}  // namespace

const char* Snc73200HttpToken() {
    return s_api_token;
}

bool Snc73200ShowQrSlot(int slot_1based) {
    UserQrSlot chosen;
    int idx = -1;
    {
        std::lock_guard<std::mutex> lk(s_user_qr_mutex);
        if (slot_1based >= 1 && slot_1based <= kUserQrSlots) {
            if (!s_user_qr[slot_1based - 1].data.empty()) {
                chosen = s_user_qr[slot_1based - 1];
                idx = slot_1based - 1;
            }
        } else {
            for (int i = 0; i < kUserQrSlots; ++i) {
                if (!s_user_qr[i].data.empty()) {
                    chosen = s_user_qr[i];
                    idx = i;
                    break;
                }
            }
        }
    }
    if (idx < 0 || chosen.data.empty()) return false;
    g_snc_manual_lcd_hold.store(false);
    TomIdleFace::GetInstance().Exit(true);
    TomIdleFace::GetInstance().ShowUserQr(chosen.data, chosen.label, chosen.both, 0);
    return true;
}

bool Snc73200PrepareLcdLive() {
    return PrepareLcdLiveInternal();
}

bool Snc73200PushLcdSolid(uint16_t left, uint16_t right) {
    PrepareLcdLiveInternal();
    return TomSpiBridge::GetInstance().PushLcdSolid(left, right);
}

void Snc73200ExitLcdLive() {
    g_snc_manual_lcd_hold.store(false);
    TomIdleFace::GetInstance().HideInfo();
    TomSpiBridge::GetInstance().SetLcdLiveMode(false);
}

void Snc73200HttpInit() {
    InitLanAuthToken();
    InitUserQrFromNvs();
    if (s_httpd) return;
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = kHttpPort;
    cfg.ctrl_port = 32770;       // 避开配网 AP httpd 默认 32768
    cfg.stack_size = 6144;
    cfg.max_uri_handlers = 12;
    cfg.lru_purge_enable = true;
    cfg.recv_wait_timeout = 30;
    cfg.send_wait_timeout = 15;
    if (httpd_start(&s_httpd, &cfg) != ESP_OK) {
        ESP_LOGW(TAG, "httpd_start(:%d) failed", kHttpPort);
        return;
    }
    const httpd_uri_t uris[] = {
        {"/api/status", HTTP_GET, StatusHandler, nullptr},
        {"/api/cmd", HTTP_GET, CmdHandler, nullptr},
        {"/api/lcd/solid", HTTP_GET, LcdSolidHandler, nullptr},
        {"/api/lcd/jpeg", HTTP_POST, LcdJpegHandler, nullptr},
        {"/api/lcd/exit", HTTP_GET, LcdExitHandler, nullptr},
        {"/api/qr", HTTP_GET, QrGetHandler, nullptr},
        {"/api/qr", HTTP_POST, QrPostHandler, nullptr},
        {"/api/upload", HTTP_POST, UploadAssetHandler, nullptr},
        {"/api/mic_wav", HTTP_GET, MicWavHandler, nullptr},
    };
    for (const auto& u : uris) {
        httpd_register_uri_handler(s_httpd, &u);
    }
    ESP_LOGI(TAG, "LAN API ready on :%d (token=%s; header X-Tom-Token or ?k=)", kHttpPort, s_api_token);
}
