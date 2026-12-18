#include "smarttoy_cloud.h"
#include "smarttoy_socket.h"
#include "sonix_link.h"

#include "board.h"
#include "ota.h"
#include "settings.h"
#include "system_info.h"

#include <cJSON.h>
#include <esp_app_desc.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_mac.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <miniz.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#define TAG "SmartToy"

namespace smarttoy {

namespace {

constexpr const char* kDefaultBase = "https://smarttoy-api.humanprogram.com";
constexpr const char* kDefaultPassword = "123456";  // 原厂注册口令未知；NVS smarttoy/password 可覆盖
constexpr size_t kMaxChunk = 0x40000;                // 单块上传/解压上限 256KB
constexpr size_t kPushChunk = 0x2000;                // 与 sonix_push_file 的分块一致

std::mutex s_state_mutex;
std::string s_base_url = kDefaultBase;
std::string s_serial;
std::string s_device_id;
std::string s_token;
std::string s_ssid;
int s_profile_id = 0;
Callbacks s_callbacks;

std::atomic<bool> s_network_up{false};
std::atomic<bool> s_update_requested{false};
std::atomic<bool> s_need_full_sync{false};
std::atomic<bool> s_socket_connected{false};
TaskHandle_t s_task = nullptr;
int64_t s_last_check_us = 0;
bool s_initialized = false;

std::mutex s_init_mutex;

// ---------------------------------------------------------------------------
// 小工具
// ---------------------------------------------------------------------------

std::string DefaultSerialFromMac() {
    uint8_t mac[6] = {0};
    if (esp_read_mac(mac, ESP_MAC_WIFI_STA) != ESP_OK) {
        return "SNC73200";
    }
    char buf[16];
    snprintf(buf, sizeof(buf), "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3], mac[4],
             mac[5]);
    return buf;
}

std::string JsonScalarToString(const cJSON* item) {
    if (!item) {
        return "";
    }
    if (cJSON_IsString(item) && item->valuestring) {
        return item->valuestring;
    }
    if (cJSON_IsNumber(item)) {
        char buf[32];
        snprintf(buf, sizeof(buf), "%.0f", item->valuedouble);
        return buf;
    }
    if (cJSON_IsBool(item)) {
        return cJSON_IsTrue(item) ? "1" : "0";
    }
    return "";
}

int JsonIntValue(const cJSON* item, int def = 0) {
    if (!item) {
        return def;
    }
    if (cJSON_IsNumber(item)) {
        return item->valueint;
    }
    if (cJSON_IsString(item) && item->valuestring) {
        return atoi(item->valuestring);
    }
    return def;
}

const cJSON* JsonFindKey(const cJSON* root, std::initializer_list<const char*> names) {
    if (!cJSON_IsObject(root)) {
        return nullptr;
    }
    for (const char* name : names) {
        const cJSON* item = cJSON_GetObjectItemCaseSensitive(root, name);
        if (item) {
            return item;
        }
    }
    return nullptr;
}

const cJSON* JsonFindKeyContaining(const cJSON* root, const char* needle) {
    if (!cJSON_IsObject(root)) {
        return nullptr;
    }
    const cJSON* item = nullptr;
    cJSON_ArrayForEach(item, root) {
        if (item->string && strstr(item->string, needle)) {
            return item;
        }
    }
    return nullptr;
}

std::string JsonFindString(const cJSON* root, std::initializer_list<const char*> names) {
    return JsonScalarToString(JsonFindKey(root, names));
}

std::string UrlEncode(const std::string& in) {
    static const char* hex = "0123456789ABCDEF";
    std::string out;
    out.reserve(in.size() * 3);
    for (unsigned char c : in) {
        if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') {
            out.push_back(static_cast<char>(c));
        } else {
            out.push_back('%');
            out.push_back(hex[c >> 4]);
            out.push_back(hex[c & 0x0F]);
        }
    }
    return out;
}

std::string Trim(const std::string& s) {
    size_t b = 0;
    size_t e = s.size();
    while (b < e && isspace(static_cast<unsigned char>(s[b]))) {
        b++;
    }
    while (e > b && isspace(static_cast<unsigned char>(s[e - 1]))) {
        e--;
    }
    return s.substr(b, e - b);
}

bool EndsWith(const std::string& s, const char* suffix) {
    size_t n = strlen(suffix);
    return s.size() >= n && s.compare(s.size() - n, n, suffix) == 0;
}

std::string Shorten(const std::string& s, size_t max_len = 200) {
    if (s.size() <= max_len) {
        return s;
    }
    return s.substr(0, max_len) + "...";
}

std::string VersionString() {
    return esp_app_get_description()->version;
}

std::string LocalAllpacksMd5();
bool SonixReadContentFile(const std::string& name, std::vector<uint8_t>& out);

struct HttpResponse {
    int status = 0;
    std::string body;
};

bool HttpPerform(const char* method, const std::string& url, const std::string& body,
                 HttpResponse& resp, int timeout_ms = 15000) {
    auto network = Board::GetInstance().GetNetwork();
    if (!network) {
        ESP_LOGE(TAG, "no network interface");
        return false;
    }
    auto http = network->CreateHttp(0);
    if (!http) {
        ESP_LOGE(TAG, "CreateHttp failed");
        return false;
    }
    http->SetTimeout(timeout_ms);
    http->SetHeader("Accept", "application/json");
    http->SetHeader("User-Agent", SystemInfo::GetUserAgent());
    std::string token = GetToken();
    if (!token.empty()) {
        http->SetHeader("token", token);
    }
    if (body.empty()) {
        http->SetContent(std::string());
    } else {
        http->SetHeader("Content-Type", "application/json");
        http->SetContent(std::string(body));
    }
    if (auto opened = http->Open(method, url); !opened) {
        ESP_LOGE(TAG, "%s %s open failed: %s", method, url.c_str(),
                 opened.error().ToString().c_str());
        return false;
    }
    auto status = http->GetStatusCode();
    if (!status) {
        ESP_LOGE(TAG, "%s %s status failed: %s", method, url.c_str(),
                 status.error().ToString().c_str());
        return false;
    }
    resp.status = *status;
    resp.body = http->ReadAll();
    if (resp.status < 200 || resp.status >= 300) {
        ESP_LOGW(TAG, "%s %s -> HTTP %d: %s", method, url.c_str(), resp.status,
                 Shorten(resp.body, 160).c_str());
        return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// 73200 内容回读（getContentFile -> 0x4540/41/42）
// ---------------------------------------------------------------------------

std::recursive_mutex s_content_mutex;
bool s_content_pending = false;
bool s_content_ok = false;
std::string s_content_path;
std::vector<uint8_t> s_content_data;

void OnSonixContentFile(const char* path, const uint8_t* data, size_t len, bool ok) {
    std::lock_guard<std::recursive_mutex> lock(s_content_mutex);
    if (!s_content_pending) {
        ESP_LOGD(TAG, "unsolicited content file '%s' (%u bytes)", path, (unsigned)len);
        return;
    }
    s_content_pending = false;
    s_content_ok = ok;
    s_content_path = path ? path : "";
    s_content_data.assign(data, data + len);
}

bool SonixReadContentFile(const std::string& name, std::vector<uint8_t>& out) {
    std::lock_guard<std::recursive_mutex> lock(s_content_mutex);
    s_content_data.clear();
    s_content_ok = false;
    s_content_path.clear();
    s_content_pending = true;
    int rc = sonix_get_content_file(name.c_str());
    s_content_pending = false;
    if (rc != 0 || !s_content_ok) {
        ESP_LOGW(TAG, "getContentFile('%s') failed (rc=%d)", name.c_str(), rc);
        return false;
    }
    out = s_content_data;
    return true;
}

std::string ContentFileAsString(const std::string& name) {
    std::vector<uint8_t> buf;
    if (!SonixReadContentFile(name, buf) || buf.empty()) {
        return "";
    }
    return std::string(buf.begin(), buf.end());
}

// ---------------------------------------------------------------------------
// 自定义 zip 文件流（/api/zip?zipType=miniz&compress=false&files[]=...）
//   4B  seq (LE) | 1B nameLen | name... |
//   loop: 2B rawLen | 2B compLen | compLen bytes (compLen=0 时是 rawLen 字节原文)
//         rawLen=0 && compLen=0 表示当前文件结束；随后 1B nameLen=0 表示流结束
// ---------------------------------------------------------------------------

class HttpReader {
public:
    bool Open(const std::string& url) {
        auto network = Board::GetInstance().GetNetwork();
        if (!network) {
            return false;
        }
        http_ = network->CreateHttp(0);
        if (!http_) {
            return false;
        }
        http_->SetTimeout(30000);
        http_->SetHeader("Accept", "*/*");
        http_->SetHeader("User-Agent", SystemInfo::GetUserAgent());
        if (auto opened = http_->Open("GET", url); !opened) {
            ESP_LOGE(TAG, "GET %s open failed: %s", Shorten(url, 160).c_str(),
                     opened.error().ToString().c_str());
            return false;
        }
        auto status = http_->GetStatusCode();
        if (!status) {
            ESP_LOGE(TAG, "GET %s status failed", Shorten(url, 160).c_str());
            return false;
        }
        if (*status != 200) {
            ESP_LOGW(TAG, "GET %s -> HTTP %d", Shorten(url, 160).c_str(), *status);
            return false;
        }
        return true;
    }

    bool ReadExact(void* dst, size_t n) {
        uint8_t* out = static_cast<uint8_t*>(dst);
        while (n > 0) {
            if (pos_ >= len_) {
                if (!Fill()) {
                    return false;
                }
            }
            size_t take = std::min(n, len_ - pos_);
            memcpy(out, buf_ + pos_, take);
            out += take;
            pos_ += take;
            n -= take;
        }
        return true;
    }

    bool ReadU8(uint8_t& v) { return ReadExact(&v, 1); }

    bool ReadU16(uint16_t& v) {
        uint8_t b[2];
        if (!ReadExact(b, 2)) {
            return false;
        }
        v = static_cast<uint16_t>(b[0] | (b[1] << 8));
        return true;
    }

    bool ReadU32(uint32_t& v) {
        uint8_t b[4];
        if (!ReadExact(b, 4)) {
            return false;
        }
        v = static_cast<uint32_t>(b[0]) | (static_cast<uint32_t>(b[1]) << 8) |
            (static_cast<uint32_t>(b[2]) << 16) | (static_cast<uint32_t>(b[3]) << 24);
        return true;
    }

private:
    bool Fill() {
        auto ret = http_->Read(reinterpret_cast<char*>(buf_), sizeof(buf_));
        if (!ret) {
            ESP_LOGW(TAG, "HTTP read failed: %s", ret.error().ToString().c_str());
            return false;
        }
        if (*ret <= 0) {
            return false;
        }
        len_ = static_cast<size_t>(*ret);
        pos_ = 0;
        return true;
    }

    std::unique_ptr<Http> http_;
    uint8_t buf_[4096];
    size_t pos_ = 0;
    size_t len_ = 0;
};

uint8_t* AllocBuf(size_t n) {
    uint8_t* p = static_cast<uint8_t*>(heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!p) {
        p = static_cast<uint8_t*>(malloc(n));
    }
    return p;
}

// 解压一个 chunk（compLen != 0）。返回输出字节数，失败返回 0。
size_t InflateChunk(uint8_t* out, size_t out_cap, const uint8_t* in, size_t in_len) {
    size_t got = tinfl_decompress_mem_to_mem(out, out_cap, in, in_len, TINFL_FLAG_PARSE_ZLIB_HEADER);
    if (got == TINFL_DECOMPRESS_MEM_TO_MEM_FAILED || got == 0) {
        got = tinfl_decompress_mem_to_mem(out, out_cap, in, in_len, 0);
    }
    if (got == TINFL_DECOMPRESS_MEM_TO_MEM_FAILED) {
        return 0;
    }
    return got;
}

uint32_t Sum8(const uint8_t* data, size_t len) {
    uint32_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        sum += data[i];
    }
    return sum;
}

bool AllowSonixFirmwareUpdate() {
    Settings cfg("smarttoy", false);
    return cfg.GetBool("allow_sonix_fw_update", false);
}

bool PushFirmwareWireStream(const std::string& name, const uint8_t* data, size_t len) {
    if (!AllowSonixFirmwareUpdate()) {
        ESP_LOGW(TAG, "refusing 73200 firmware '%s': would overwrite TOMX v3.1 extension "
                      "(set NVS smarttoy/allow_sonix_fw_update=1 to allow)", name.c_str());
        return false;
    }
    uint8_t rep[SONIX_CMD_MAX];
    uint16_t rlen = 0;
    esp_err_t err = sonix_xfer(SONIX_CMD_FW_BEGIN, name.c_str(), static_cast<uint16_t>(name.size()),
                               rep, 0x80, &rlen);
    if (err != ESP_OK) {
        return false;
    }
    uint32_t sum = 0;
    size_t off = 0;
    while (off < len) {
        size_t n = std::min(kPushChunk, len - off);
        err = sonix_xfer(SONIX_CMD_FW_DATA, data + off, static_cast<uint16_t>(n), rep, 0x80, &rlen);
        if (err != ESP_OK) {
            return false;
        }
        sum += Sum8(data + off, n);
        off += n;
    }
    uint8_t tail[4] = {
        static_cast<uint8_t>(sum & 0xFF), static_cast<uint8_t>((sum >> 8) & 0xFF),
        static_cast<uint8_t>((sum >> 16) & 0xFF), static_cast<uint8_t>((sum >> 24) & 0xFF)};
    err = sonix_xfer(SONIX_CMD_FW_END, tail, 4, rep, 0x80, &rlen);
    if (err != ESP_OK) {
        return false;
    }
    if (rlen < 4) {
        return false;
    }
    uint32_t head = static_cast<uint32_t>(rep[0]) | (static_cast<uint32_t>(rep[1]) << 8) |
                    (static_cast<uint32_t>(rep[2]) << 16) | (static_cast<uint32_t>(rep[3]) << 24);
    if (head != 1u) {
        ESP_LOGW(TAG, "firmware '%s' rejected (head=%08X)", name.c_str(), (unsigned)head);
        return false;
    }
    return true;
}

bool ReceiveContentEntry(HttpReader& r, const std::string& name) {
    uint8_t rep[SONIX_CMD_MAX];
    uint16_t rlen = 0;
    if (sonix_xfer(SONIX_CMD_FILE_BEGIN, name.c_str(), static_cast<uint16_t>(name.size()), rep, 0x80,
                   &rlen) != ESP_OK) {
        ESP_LOGW(TAG, "FILE_BEGIN '%s' failed", name.c_str());
        return false;
    }
    uint8_t* raw = nullptr;
    uint8_t* comp = nullptr;
    size_t raw_cap = 0;
    size_t comp_cap = 0;
    uint32_t sum = 0;
    bool ok = true;
    while (true) {
        uint16_t raw_len = 0;
        uint16_t comp_len = 0;
        if (!r.ReadU16(raw_len) || !r.ReadU16(comp_len)) {
            ok = false;
            break;
        }
        if (raw_len == 0) {
            ok = (comp_len == 0);
            break;
        }
        if (raw_len > kMaxChunk || comp_len > kMaxChunk) {
            ESP_LOGW(TAG, "chunk too large raw=%u comp=%u", raw_len, comp_len);
            ok = false;
            break;
        }
        if (raw_len > raw_cap) {
            free(raw);
            raw = AllocBuf(raw_len);
            raw_cap = raw ? raw_len : 0;
            if (!raw) {
                ok = false;
                break;
            }
        }
        if (comp_len == 0) {
            if (!r.ReadExact(raw, raw_len)) {
                ok = false;
                break;
            }
        } else {
            if (comp_len > comp_cap) {
                free(comp);
                comp = AllocBuf(comp_len);
                comp_cap = comp ? comp_len : 0;
                if (!comp) {
                    ok = false;
                    break;
                }
            }
            if (!r.ReadExact(comp, comp_len)) {
                ok = false;
                break;
            }
            size_t got = InflateChunk(raw, raw_len, comp, comp_len);
            if (got != raw_len) {
                ESP_LOGW(TAG, "'%s' inflate %u -> %u (want %u)", name.c_str(), comp_len,
                         (unsigned)got, raw_len);
                ok = false;
                break;
            }
        }
        if (sonix_xfer(SONIX_CMD_FILE_DATA, raw, raw_len, rep, 0x80, &rlen) != ESP_OK) {
            ESP_LOGW(TAG, "'%s' FILE_DATA failed at %u", name.c_str(), (unsigned)sum);
            ok = false;
            break;
        }
        sum += Sum8(raw, raw_len);
    }
    if (ok) {
        uint8_t tail[4] = {
            static_cast<uint8_t>(sum & 0xFF), static_cast<uint8_t>((sum >> 8) & 0xFF),
            static_cast<uint8_t>((sum >> 16) & 0xFF), static_cast<uint8_t>((sum >> 24) & 0xFF)};
        if (sonix_xfer(SONIX_CMD_FILE_END, tail, 4, rep, 0x80, &rlen) != ESP_OK || rlen < 3 ||
            rep[0] != 0x32 || rep[1] != 0x53 || rep[2] != 1) {
            ESP_LOGW(TAG, "'%s' FILE_END rejected (rlen=%u status=%u)", name.c_str(),
                     (unsigned)rlen, rlen >= 3 ? rep[2] : 0);
            ok = false;
        } else {
            ESP_LOGI(TAG, "pushed '%s' %u bytes, sum=0x%08X", name.c_str(), (unsigned)sum,
                     (unsigned)sum);
        }
    }
    free(raw);
    free(comp);
    return ok;
}

bool ReceiveFirmwareEntry(HttpReader& r, const std::string& name) {
    if (!AllowSonixFirmwareUpdate()) {
        ESP_LOGW(TAG, "refusing 73200 firmware '%s': would overwrite TOMX v3.1 extension "
                      "(set NVS smarttoy/allow_sonix_fw_update=1 to allow)", name.c_str());
        return false;
    }
    std::vector<uint8_t> data;
    bool ok = true;
    while (true) {
        uint16_t raw_len = 0;
        uint16_t comp_len = 0;
        if (!r.ReadU16(raw_len) || !r.ReadU16(comp_len)) {
            ok = false;
            break;
        }
        if (raw_len == 0) {
            ok = (comp_len == 0);
            break;
        }
        if (raw_len > kMaxChunk || comp_len > kMaxChunk) {
            ok = false;
            break;
        }
        size_t old = data.size();
        data.resize(old + raw_len);
        if (comp_len == 0) {
            if (!r.ReadExact(data.data() + old, raw_len)) {
                ok = false;
                break;
            }
        } else {
            uint8_t* comp = AllocBuf(comp_len);
            if (!comp) {
                ok = false;
                break;
            }
            bool read_ok = r.ReadExact(comp, comp_len);
            size_t got = read_ok ? InflateChunk(data.data() + old, raw_len, comp, comp_len) : 0;
            free(comp);
            if (!read_ok || got != raw_len) {
                ok = false;
                break;
            }
        }
    }
    if (!ok) {
        ESP_LOGW(TAG, "firmware entry '%s' stream broken", name.c_str());
        return false;
    }
    if (data.empty()) {
        return false;
    }
    // 纯槽镜像 .sfw 以 "SN_FWIN" 开头；否则视为已经拼好线流的字节直接转发。
    if (data.size() >= 8 && memcmp(data.data(), "SN_FWIN", 7) == 0) {
        esp_err_t err = sonix_push_firmware(name.c_str(), data.data(), data.size());
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "push_firmware '%s' failed: %s", name.c_str(), esp_err_to_name(err));
            return false;
        }
        ESP_LOGI(TAG, "pushed firmware '%s' (%u bytes, pure sfw)", name.c_str(),
                 (unsigned)data.size());
        return true;
    }
    if (PushFirmwareWireStream(name, data.data(), data.size())) {
        ESP_LOGI(TAG, "pushed firmware '%s' (%u bytes, wire stream)", name.c_str(),
                 (unsigned)data.size());
        return true;
    }
    return false;
}

bool DownloadZipStream(const std::string& url, bool firmware_mode) {
    auto r = std::make_unique<HttpReader>();  // 4KB 读缓冲放堆上，避免大栈帧
    if (!r->Open(url)) {
        return false;
    }
    uint32_t seq = 0;
    if (!r->ReadU32(seq)) {
        ESP_LOGW(TAG, "zip stream missing seq");
        return false;
    }
    ESP_LOGI(TAG, "zip stream start seq=%u fw=%d url=%s", (unsigned)seq, firmware_mode ? 1 : 0,
             Shorten(url, 180).c_str());
    sonix_update_status(firmware_mode ? 2 : 3);
    bool ok = true;
    int files = 0;
    while (ok) {
        uint8_t name_len = 0;
        if (!r->ReadU8(name_len)) {
            ok = false;
            break;
        }
        if (name_len == 0) {
            break;
        }
        if (name_len > 127) {
            ESP_LOGW(TAG, "zip name too long: %u", name_len);
            ok = false;
            break;
        }
        char name[128];
        if (!r->ReadExact(name, name_len)) {
            ok = false;
            break;
        }
        name[name_len] = '\0';
        bool is_fw = firmware_mode || EndsWith(name, ".sfw");
        ok = is_fw ? ReceiveFirmwareEntry(*r, name) : ReceiveContentEntry(*r, name);
        if (ok) {
            files++;
        }
    }
    ESP_LOGI(TAG, "zip stream %s (%d file(s))", ok ? "done" : "FAILED", files);
    return ok;
}

// ---------------------------------------------------------------------------
// 本地 md5 影子（NVS 优先，其次读 73200 的 <name>.md5hash 文件）
// ---------------------------------------------------------------------------

std::string ExtractHashFromContent(const std::string& content, const char* key) {
    std::string text = Trim(content);
    if (text.empty()) {
        return "";
    }
    if (text[0] == '{') {
        cJSON* root = cJSON_Parse(text.c_str());
        if (!root) {
            return "";
        }
        std::string v = JsonFindString(root, {key, "hash", "md5"});
        cJSON_Delete(root);
        return v;
    }
    // 4 字节二进制（原厂 scriptbin.md5hash）
    if (text.size() == 4) {
        uint32_t v = static_cast<uint8_t>(text[0]) | (static_cast<uint32_t>(static_cast<uint8_t>(text[1])) << 8) |
                     (static_cast<uint32_t>(static_cast<uint8_t>(text[2])) << 16) |
                     (static_cast<uint32_t>(static_cast<uint8_t>(text[3])) << 24);
        return std::to_string(v);
    }
    if (text.size() <= 64) {
        return text;
    }
    return "";
}

std::string LocalAllpacksMd5() {
    Settings cfg("smarttoy", false);
    std::string h = cfg.GetString("allpacks_md5");
    if (!h.empty()) {
        return h;
    }
    std::string content = ContentFileAsString("allpacks.md5hash");
    if (!content.empty()) {
        return ExtractHashFromContent(content, "allpacks.md5hash");
    }
    return "";
}

std::string LocalScriptHash() {
    Settings cfg("smarttoy", false);
    std::string h = cfg.GetString("scriptbin_hash");
    if (!h.empty()) {
        return h;
    }
    std::vector<uint8_t> buf;
    if (SonixReadContentFile("scriptbin.md5hash", buf) && !buf.empty()) {
        std::string s(buf.begin(), buf.end());
        if (buf.size() == 4) {
            uint32_t v = static_cast<uint32_t>(buf[0]) | (static_cast<uint32_t>(buf[1]) << 8) |
                         (static_cast<uint32_t>(buf[2]) << 16) |
                         (static_cast<uint32_t>(buf[3]) << 24);
            return std::to_string(v);
        }
        std::string t = Trim(s);
        if (t.size() <= 64) {
            return t;
        }
    }
    return "";
}

void PushContentHashFile(const std::string& name, const std::string& content) {
    if (name.empty() || content.empty()) {
        return;
    }
    esp_err_t err = sonix_push_file(name.c_str(), reinterpret_cast<const uint8_t*>(content.data()),
                                    content.size());
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "write '%s' to 73200 failed: %s", name.c_str(), esp_err_to_name(err));
    }
}

void SaveString(const char* key, const std::string& value) {
    Settings cfg("smarttoy", true);
    cfg.SetString(key, value);
}

// ---------------------------------------------------------------------------
// 账号
// ---------------------------------------------------------------------------

bool ParseProfilesAndToken(const std::string& body, bool store) {
    cJSON* root = cJSON_Parse(body.c_str());
    if (!root) {
        ESP_LOGW(TAG, "login reply is not JSON: %s", Shorten(body, 120).c_str());
        return false;
    }
    const cJSON* token = JsonFindKey(root, {"token", "Token"});
    if (!token) {
        if (const cJSON* data = cJSON_GetObjectItemCaseSensitive(root, "data")) {
            token = JsonFindKey(data, {"token", "Token"});
        }
    }
    std::string token_s = JsonScalarToString(token);
    const cJSON* profiles = JsonFindKey(root, {"profiles", "Profiles"});
    if (!profiles) {
        if (const cJSON* data = cJSON_GetObjectItemCaseSensitive(root, "data")) {
            profiles = JsonFindKey(data, {"profiles", "Profiles"});
        }
    }
    if (token_s.empty() && !profiles) {
        ESP_LOGW(TAG, "login reply has neither token nor profiles");
        cJSON_Delete(root);
        return false;
    }
    if (store) {
        if (!token_s.empty()) {
            {
                std::lock_guard<std::mutex> lock(s_state_mutex);
                s_token = token_s;
            }
            SaveString("token", token_s);
        }
        if (profiles) {
            char* js = cJSON_PrintUnformatted(profiles);
            if (js) {
                SaveString("profiles_json", js);
                if (cJSON_IsArray(profiles) && cJSON_GetArraySize(profiles) > 0) {
                    const cJSON* first = cJSON_GetArrayItem(profiles, 0);
                    int pid = JsonIntValue(JsonFindKey(first, {"id", "profileId", "profileID"}), 0);
                    if (pid > 0) {
                        Settings cfg("smarttoy", true);
                        cfg.SetInt("profile_id", pid);
                        std::lock_guard<std::mutex> lock(s_state_mutex);
                        s_profile_id = pid;
                    }
                }
                cJSON_free(js);
            }
        }
    }
    cJSON_Delete(root);
    return true;
}

bool ParseScriptMeta(const std::string& body, std::string& file, std::string& hash) {
    cJSON* root = cJSON_Parse(body.c_str());
    if (!root) {
        return false;
    }
    const cJSON* obj = root;
    if (cJSON_IsArray(root) && cJSON_GetArraySize(root) > 0) {
        obj = cJSON_GetArrayItem(root, 0);
    }
    file = JsonFindString(obj, {"file", "filename", "location", "path", "scriptbin"});
    if (file.empty()) {
        const cJSON* item = JsonFindKey(obj, {"file", "location"});
        file = JsonScalarToString(item);
    }
    const cJSON* h = JsonFindKeyContaining(obj, "md5hash");
    if (!h) {
        h = JsonFindKey(obj, {"hash", "md5", "version"});
    }
    hash = JsonScalarToString(h);
    cJSON_Delete(root);
    return !file.empty();
}

}  // namespace

// ---------------------------------------------------------------------------
// 公共 API
// ---------------------------------------------------------------------------

void Init(const Callbacks& callbacks) {
    std::lock_guard<std::mutex> lock(s_init_mutex);
    if (s_initialized) {
        s_callbacks = callbacks;
        return;
    }
    s_callbacks = callbacks;

    Settings cfg("smarttoy", true);
    std::string base = cfg.GetString("base_url");
    if (base.empty()) {
        base = kDefaultBase;
    }
    while (!base.empty() && base.back() == '/') {
        base.pop_back();
    }
    std::string serial = cfg.GetString("serial");
    if (serial.empty()) {
        serial = DefaultSerialFromMac();
        cfg.SetString("serial", serial);
    }
    std::string password = cfg.GetString("password");
    if (password.empty()) {
        password = kDefaultPassword;
        cfg.SetString("password", password);
    }
    std::string device_id = cfg.GetString("device_id");
    if (device_id.empty()) {
        device_id = serial;
        cfg.SetString("device_id", device_id);
    }
    s_base_url = base;
    s_serial = serial;
    s_device_id = device_id;
    s_token = cfg.GetString("token");
    s_profile_id = cfg.GetInt("profile_id", 0);
    ESP_LOGI(TAG, "init: base=%s serial=%s device=%s token=%s profile=%d", s_base_url.c_str(),
             s_serial.c_str(), s_device_id.c_str(), s_token.empty() ? "(none)" : "yes", s_profile_id);

    sonix_set_content_file_callback(OnSonixContentFile);
    SocketStart();

    s_initialized = true;
    xTaskCreate(
        [](void*) {
            while (true) {
                ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000));
                if (!s_network_up.load()) {
                    continue;
                }
                bool do_sync = s_update_requested.exchange(false);
                if (s_need_full_sync.exchange(false)) {
                    do_sync = true;
                }
                if (!do_sync) {
                    continue;
                }
                ESP_LOGI(TAG, "cloud sync start (heap=%u)", (unsigned)esp_get_free_heap_size());
                LoginOrRegister();
                CheckSonixBinFile(false);
                CheckContentPacks(false);
                Settings c("smarttoy", false);
                bool allow_ota = c.GetBool("allow_esp32_ota", false);
                CheckOsImages(allow_ota);
                ESP_LOGI(TAG, "cloud sync done (heap=%u)", (unsigned)esp_get_free_heap_size());
            }
        },
        "smarttoy", 12288, nullptr, 3, &s_task);
}

void OnNetworkConnected(const std::string& ssid) {
    {
        std::lock_guard<std::mutex> lock(s_state_mutex);
        s_ssid = ssid;
    }
    s_network_up.store(true);
    s_need_full_sync.store(true);
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
    SocketOnNetworkConnected();
    // 原厂心跳/首次联网后都会检查一次更新
    RequestUpdateCheck(true);
}

void OnNetworkDisconnected() {
    s_network_up.store(false);
    SocketOnNetworkDisconnected();
}

bool IsNetworkConnected() {
    return s_network_up.load();
}

void RequestUpdateCheck(bool force) {
    int64_t now = esp_timer_get_time();
    if (!force && now - s_last_check_us < 60LL * 1000000LL) {
        return;
    }
    s_last_check_us = now;
    s_update_requested.store(true);
    if (s_task) {
        xTaskNotifyGive(s_task);
    }
}

bool IsWebSocketConnected() {
    return s_socket_connected.load();
}

void SetSocketConnected(bool connected) {
    s_socket_connected.store(connected);
}

bool SendWebSocketMessage(const std::string& payload) {
    if (!IsWebSocketConnected()) {
        return false;
    }
    return SocketEmit("message", payload);
}

bool SendAppMessage(const std::string& message) {
    cJSON* root = cJSON_CreateObject();
    if (!root) {
        return false;
    }
    cJSON_AddStringToObject(root, "deviceID", GetDeviceId().c_str());
    cJSON_AddStringToObject(root, "message", message.c_str());
    char* js = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!js) {
        return false;
    }
    HttpResponse resp;
    bool ok = HttpPerform("POST", GetBaseUrl() + "/socketIO", js, resp);
    cJSON_free(js);
    return ok;
}

std::string GetBaseUrl() {
    std::lock_guard<std::mutex> lock(s_state_mutex);
    return s_base_url;
}

std::string GetSerial() {
    std::lock_guard<std::mutex> lock(s_state_mutex);
    return s_serial;
}

std::string GetDeviceId() {
    std::lock_guard<std::mutex> lock(s_state_mutex);
    return s_device_id;
}

std::string GetToken() {
    std::lock_guard<std::mutex> lock(s_state_mutex);
    return s_token;
}

int GetProfileId() {
    std::lock_guard<std::mutex> lock(s_state_mutex);
    return s_profile_id;
}

std::string GetSsid() {
    std::lock_guard<std::mutex> lock(s_state_mutex);
    return s_ssid;
}

const Callbacks& GetCallbacks() {
    return s_callbacks;
}

int GetFirmwareVersionInt() {
    Settings cfg("smarttoy", false);
    return cfg.GetInt("os_version", 0);
}

int GetContentVersionInt() {
    Settings cfg("smarttoy", false);
    return cfg.GetInt("content_version", 0);
}

bool LoginOrRegister() {
    Settings cfg("smarttoy", false);
    std::string serial = cfg.GetString("serial", s_serial);
    std::string password = cfg.GetString("password", kDefaultPassword);
    cJSON* root = cJSON_CreateObject();
    if (!root) {
        return false;
    }
    cJSON_AddStringToObject(root, "serial", serial.c_str());
    cJSON_AddStringToObject(root, "password", password.c_str());
    char* js = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!js) {
        return false;
    }
    HttpResponse resp;
    bool ok = HttpPerform("POST", GetBaseUrl() + "/api/customer-login-or-register", js, resp);
    cJSON_free(js);
    if (!ok) {
        ESP_LOGW(TAG, "login failed (status=%d)", resp.status);
        return false;
    }
    ok = ParseProfilesAndToken(resp.body, true);
    if (ok) {
        ESP_LOGI(TAG, "login ok, profile=%d", GetProfileId());
    }
    return ok;
}

bool FetchProfiles() {
    HttpResponse resp;
    if (!HttpPerform("GET", GetBaseUrl() + "/api/customer-get-profiles", "", resp)) {
        return false;
    }
    if (!ParseProfilesAndToken(resp.body, true)) {
        SaveString("profiles_json", resp.body);
    }
    return true;
}

bool EditProfile(const std::string& profileJson) {
    if (profileJson.empty()) {
        return false;
    }
    HttpResponse resp;
    bool ok = HttpPerform("POST", GetBaseUrl() + "/api/customer-edit-profile", profileJson, resp);
    if (ok && !resp.body.empty()) {
        SaveString("last_profile_reply", resp.body);
    }
    return ok;
}

bool CheckSonixBinFile(bool force) {
    HttpResponse resp;
    if (!HttpPerform("GET", GetBaseUrl() + "/api/sonix-bin-file", "", resp)) {
        return false;
    }
    std::string file;
    std::string hash;
    if (!ParseScriptMeta(resp.body, file, hash)) {
        ESP_LOGW(TAG, "sonix-bin-file: no usable 'file' in %s", Shorten(resp.body, 140).c_str());
        return false;
    }
    std::string local = LocalScriptHash();
    if (!force && !hash.empty() && local == hash) {
        ESP_LOGI(TAG, "script.bin up to date (hash=%s)", hash.c_str());
        return true;
    }
    ESP_LOGI(TAG, "script.bin update: local='%s' cloud='%s' file='%s'", local.c_str(), hash.c_str(),
             file.c_str());
    std::string url = GetBaseUrl() + "/api/zip?zipType=miniz&compress=false&files[]=" +
                      UrlEncode(file);
    if (!DownloadZipStream(url, false)) {
        ESP_LOGW(TAG, "script.bin download failed");
        return false;
    }
    if (!hash.empty()) {
        SaveString("scriptbin_hash", hash);
        bool digits = !hash.empty() &&
                      std::all_of(hash.begin(), hash.end(),
                                  [](unsigned char c) { return isdigit(c) != 0; });
        if (digits) {
            uint32_t v = static_cast<uint32_t>(strtoul(hash.c_str(), nullptr, 10));
            uint8_t raw[4] = {static_cast<uint8_t>(v & 0xFF), static_cast<uint8_t>((v >> 8) & 0xFF),
                              static_cast<uint8_t>((v >> 16) & 0xFF),
                              static_cast<uint8_t>((v >> 24) & 0xFF)};
            sonix_push_file("scriptbin.md5hash", raw, sizeof(raw));
        } else {
            PushContentHashFile("scriptbin.md5hash", hash);
        }
    }
    ESP_LOGI(TAG, "script.bin updated");
    return true;
}

bool CheckContentPacks(bool force) {
    HttpResponse resp;
    if (!HttpPerform("GET", GetBaseUrl() + "/api/packs", "", resp)) {
        return false;
    }
    cJSON* root = cJSON_Parse(resp.body.c_str());
    if (!root) {
        ESP_LOGW(TAG, "/api/packs reply not JSON: %s", Shorten(resp.body, 120).c_str());
        return false;
    }
    std::string cloud_md5 = JsonFindString(root, {"allpacks.md5hash", "md5hash"});
    const cJSON* packs = JsonFindKey(root, {"packs", "Packs"});
    if (!cloud_md5.empty() && !force) {
        std::string local = LocalAllpacksMd5();
        if (local == cloud_md5) {
            ESP_LOGI(TAG, "content packs up to date (md5=%s)", cloud_md5.c_str());
            cJSON_Delete(root);
            return true;
        }
        ESP_LOGI(TAG, "content packs update: local='%s' cloud='%s'", local.c_str(),
                 cloud_md5.c_str());
    }
    if (!cJSON_IsArray(packs)) {
        ESP_LOGW(TAG, "packs array missing");
        cJSON_Delete(root);
        return false;
    }
    int max_content_ver = GetContentVersionInt();
    bool ok = true;
    int downloaded = 0;
    int count = cJSON_GetArraySize(packs);
    for (int i = 0; i < count && ok; i++) {
        const cJSON* pack = cJSON_GetArrayItem(packs, i);
        int id = JsonIntValue(JsonFindKey(pack, {"id", "packId", "packID"}), -1);
        int ver = JsonIntValue(JsonFindKey(pack, {"versionId", "version"}), -1);
        if (id < 0 || ver < 0) {
            ESP_LOGW(TAG, "pack[%d] missing id/versionId", i);
            continue;
        }
        if (ver > max_content_ver) {
            max_content_ver = ver;
        }
        std::string detail_url =
            GetBaseUrl() + "/api/packs/" + std::to_string(id) + "/versions/" + std::to_string(ver);
        HttpResponse detail;
        if (!HttpPerform("GET", detail_url, "", detail)) {
            ok = false;
            break;
        }
        cJSON* droot = cJSON_Parse(detail.body.c_str());
        if (!droot) {
            ESP_LOGW(TAG, "pack %d/%d detail not JSON", id, ver);
            ok = false;
            break;
        }
        const cJSON* files = nullptr;
        if (cJSON_IsArray(droot)) {
            files = droot;
        } else {
            files = JsonFindKey(droot, {"files", "Files"});
        }
        if (!cJSON_IsArray(files)) {
            ESP_LOGW(TAG, "pack %d/%d has no files array", id, ver);
            cJSON_Delete(droot);
            ok = false;
            break;
        }
        std::string base_zip = GetBaseUrl() + "/api/zip?zipType=miniz&compress=false";
        std::string url = base_zip;
        int loc_count = 0;
        auto flush = [&]() -> bool {
            if (loc_count == 0) {
                return true;
            }
            bool r = DownloadZipStream(url, false);
            url = base_zip;
            loc_count = 0;
            return r;
        };
        int fcount = cJSON_GetArraySize(files);
        for (int f = 0; f < fcount && ok; f++) {
            const cJSON* fitem = cJSON_GetArrayItem(files, f);
            std::string loc = JsonFindString(fitem, {"location", "Location"});
            if (loc.empty()) {
                loc = JsonFindString(fitem, {"name", "Name"});
            }
            if (loc.empty()) {
                continue;
            }
            std::string add = "&files[]=" + UrlEncode(loc);
            if (loc_count > 0 && url.size() + add.size() > 900) {
                ok = flush();
                if (!ok) {
                    break;
                }
            }
            url += add;
            loc_count++;
        }
        if (ok) {
            ok = flush();
        }
        if (ok) {
            downloaded++;
            if (detail.body.size() <= 4096) {
                PushContentHashFile(std::to_string(ver) + ".md5hash", detail.body);
            }
        }
        cJSON_Delete(droot);
    }
    if (ok) {
        if (!cloud_md5.empty()) {
            SaveString("allpacks_md5", cloud_md5);
        }
        {
            Settings cfg("smarttoy", true);
            cfg.SetInt("content_version", max_content_ver);
        }
        // 把 /api/packs 的 JSON 作为 allpacks.md5hash 影子写回 73200（原厂行为）
        if (resp.body.size() <= 4096) {
            PushContentHashFile("allpacks.md5hash", resp.body);
        }
        ESP_LOGI(TAG, "content packs updated (%d pack(s), version=%d)", downloaded, max_content_ver);
    }
    cJSON_Delete(root);
    return ok;
}

bool CheckOsImages(bool allow_upgrade) {
    Settings cfg("smarttoy", false);
    int character_id = cfg.GetInt("character_id", 1);
    std::string url = GetBaseUrl() + "/api/OSImages?characterID=" + std::to_string(character_id);
    HttpResponse resp;
    if (!HttpPerform("GET", url, "", resp)) {
        return false;
    }
    cJSON* root = cJSON_Parse(resp.body.c_str());
    if (!root) {
        ESP_LOGW(TAG, "OSImages reply not JSON");
        return false;
    }
    const cJSON* arr = root;
    if (!cJSON_IsArray(root)) {
        arr = JsonFindKey(root, {"OSImages", "images", "data"});
    }
    if (!cJSON_IsArray(arr) || cJSON_GetArraySize(arr) == 0) {
        ESP_LOGI(TAG, "OSImages: empty list");
        cJSON_Delete(root);
        return true;
    }
    const cJSON* item = cJSON_GetArrayItem(arr, 0);
    int cloud_ver = JsonIntValue(JsonFindKey(item, {"version", "Version"}), -1);
    std::string file = JsonFindString(item, {"file", "File", "url"});
    int local_ver = cfg.GetInt("os_version", 0);
    ESP_LOGI(TAG, "OSImages: cloud=%d local=%d file=%s (items=%d)", cloud_ver, local_ver,
             file.c_str(), cJSON_GetArraySize(arr));
    bool ok = true;
    if (cloud_ver > local_ver && !file.empty()) {
        std::string fw_url = file;
        if (fw_url.compare(0, 4, "http") != 0) {
            fw_url = GetBaseUrl() + (file[0] == '/' ? "" : "/") + file;
        }
        if (!allow_upgrade) {
            ESP_LOGW(TAG, "ESP32 OTA available v%d -> %d (disabled; set NVS smarttoy/allow_esp32_ota=1)",
                     local_ver, cloud_ver);
        } else {
            ESP_LOGI(TAG, "ESP32 OTA start: v%d -> v%d %s", local_ver, cloud_ver, fw_url.c_str());
            ReportUpdateStart();
            if (Ota::Upgrade(fw_url, nullptr)) {
                Settings wcfg("smarttoy", true);
                wcfg.SetInt("os_version", cloud_ver);
                ESP_LOGI(TAG, "ESP32 OTA done, restarting");
                vTaskDelay(pdMS_TO_TICKS(500));
                esp_restart();
            } else {
                ESP_LOGE(TAG, "ESP32 OTA failed");
                ok = false;
            }
        }
    }
    cJSON_Delete(root);
    return ok;
}

bool PushSonixFirmware(const std::string& name, const uint8_t* data, size_t len) {
    if (name.size() < 4 || !EndsWith(name, ".sfw") || !data || len == 0) {
        return false;
    }
    if (!AllowSonixFirmwareUpdate()) {
        ESP_LOGW(TAG, "refusing 73200 firmware '%s': would overwrite TOMX v3.1 extension "
                      "(set NVS smarttoy/allow_sonix_fw_update=1 to allow)", name.c_str());
        return false;
    }
    if (len >= 8 && memcmp(data, "SN_FWIN", 7) == 0) {
        return sonix_push_firmware(name.c_str(), data, len) == ESP_OK;
    }
    return PushFirmwareWireStream(name, data, len);
}

// ---------------------------------------------------------------------------
// Socket.IO 上行（原厂 OP 码）
// ---------------------------------------------------------------------------

void OnSocketJoined() {
    ReportDeviceInfo();
    ReportVersion();
}

bool ReportDeviceInfo() {
    int volume = sonix_get_volume();
    int brightness = sonix_get_brightness();
    if (volume < 0) {
        volume = 0;
    }
    if (brightness < 0) {
        brightness = 0;
    }
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    char mac_str[16];
    snprintf(mac_str, sizeof(mac_str), "%02x%02x%02x%02x%02x%02x", mac[0], mac[1], mac[2], mac[3],
             mac[4], mac[5]);
    Settings cfg("smarttoy", false);
    int first_setup = cfg.GetBool("first_setup_done", false) ? 0 : 1;

    cJSON* root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "OP", "1");
    cJSON_AddStringToObject(root, "ID", GetDeviceId().c_str());
    cJSON* dt = cJSON_AddObjectToObject(root, "DT");
    cJSON_AddStringToObject(dt, "version", VersionString().c_str());
    cJSON_AddStringToObject(dt, "wifi", GetSsid().c_str());
    cJSON_AddStringToObject(dt, "mac_address", mac_str);
    cJSON_AddStringToObject(dt, "volume", std::to_string(volume).c_str());
    cJSON_AddStringToObject(dt, "brightness", std::to_string(brightness).c_str());
    cJSON_AddStringToObject(dt, "firstSetup", std::to_string(first_setup).c_str());
    char* js = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!js) {
        return false;
    }
    bool ok = SendWebSocketMessage(js);
    cJSON_free(js);
    if (ok && first_setup) {
        Settings wcfg("smarttoy", true);
        wcfg.SetBool("first_setup_done", true);
    }
    return ok;
}

bool ReportVersion(int acc) {
    cJSON* root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "OP", "7");
    cJSON_AddStringToObject(root, "ID", GetDeviceId().c_str());
    if (acc >= 0) {
        cJSON_AddStringToObject(root, "ACC", std::to_string(acc).c_str());
    }
    cJSON* dt = cJSON_AddObjectToObject(root, "DT");
    cJSON_AddStringToObject(dt, "firmware", std::to_string(GetFirmwareVersionInt()).c_str());
    cJSON_AddStringToObject(dt, "content", std::to_string(GetContentVersionInt()).c_str());
    char* js = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!js) {
        return false;
    }
    bool ok = SendWebSocketMessage(js);
    cJSON_free(js);
    return ok;
}

bool ReportBattery(int percent, bool charging) {
    cJSON* root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "OP", "4");
    cJSON_AddStringToObject(root, "ID", GetDeviceId().c_str());
    cJSON* dt = cJSON_AddObjectToObject(root, "DT");
    cJSON_AddStringToObject(dt, "percent", std::to_string(percent).c_str());
    cJSON_AddStringToObject(dt, "charging", std::to_string(charging ? 1 : 0).c_str());
    char* js = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!js) {
        return false;
    }
    bool ok = SendWebSocketMessage(js);
    cJSON_free(js);
    return ok;
}

bool ReportPassthrough(const std::string& json) {
    cJSON* dt = cJSON_Parse(json.c_str());
    if (!dt) {
        return false;
    }
    cJSON* root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "OP", "10");
    cJSON_AddStringToObject(root, "ID", GetDeviceId().c_str());
    cJSON_AddItemToObject(root, "DT", dt);
    char* js = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!js) {
        return false;
    }
    bool ok = SendWebSocketMessage(js);
    cJSON_free(js);
    return ok;
}

bool ReportUpdateStart() {
    std::string payload = "{\"OP\":\"5\",\"ID\":\"" + GetDeviceId() + "\",\"DT\":\"\"}";
    return SendWebSocketMessage(payload);
}

}  // namespace smarttoy
