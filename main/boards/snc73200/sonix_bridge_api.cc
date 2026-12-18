// sonix_bridge_api.cc — 原厂 73200 协议在 TomSpiBridge 上的适配层。
//
// TomOne-V27 的 TomSpiBridge 已经验证了 SPI 事务、音频流（0x5362/0x5363）与心跳；
// 这里只补上 smarttoy 云端需要的原厂命令：0x4530 文本命令（slot 1 的 getContentFile /
// startActivity / updateStatus）、0x4540-0x4542 内容回读、0x5330-0x5332 文件推送、
// 0x5340-0x5342 固件推送。所有事务走 TomSpiBridge::RawXfer（由 SPI 任务串行执行）。

#include "sonix_link.h"
#include "settings.h"
#include "tom_spi_bridge.h"

#include <esp_heap_caps.h>
#include <esp_log.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>

#define TAG "SonixBridgeAPI"

namespace {

constexpr size_t kRawChunk = 6800;  // 8 + 6800 + 128 + 8 <= DMA_BUF_SIZE(7168)
constexpr uint16_t PUSH_CHUNK = 0x1A00;

uint32_t sum8(const uint8_t *p, size_t n)
{
    uint32_t s = 0;
    for (size_t i = 0; i < n; ++i) {
        s += p[i];
    }
    return s;
}

uint32_t sum4le(uint32_t v)
{
    return (v & 0xFFu) + ((v >> 8) & 0xFFu) + ((v >> 16) & 0xFFu) + ((v >> 24) & 0xFFu);
}

void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}

uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

sonix_file_cb_t s_file_cb = nullptr;

struct TextReply {
    uint16_t cmd = 0;
    uint16_t len = 0;
    uint8_t rep[SONIX_CMD_MAX] = {0};
};

// 原厂 JsNativeSendSpi：payload = sprintf("%d%s", slot, text)，plen 恒 0x80，cmd=0x4530
esp_err_t text_cmd(int slot, const char *text, TextReply *r)
{
    uint8_t buf[SONIX_CMD_MAX];
    memset(buf, 0, sizeof(buf));
    snprintf((char *)buf, sizeof(buf), "%d%s", slot, text);

    memset(r, 0, sizeof(*r));
    uint16_t rlen = 0;
    bool ok = TomSpiBridge::GetInstance().RawXfer(
        SONIX_CMD_ACTIVITY, buf, SONIX_CMD_MAX, r->rep, SONIX_CMD_MAX, &rlen, 3000);
    if (!ok) {
        return ESP_FAIL;
    }
    r->len = rlen;
    if (rlen >= 2) {
        r->cmd = get16(r->rep);
    }
    return ESP_OK;
}

int query_status(int slot, const char *text)
{
    TextReply r;
    if (text_cmd(slot, text, &r) != ESP_OK || r.len < 7) {
        return -1;
    }
    if (r.cmd != SONIX_CMD_ACTIVITY || r.rep[2] != (uint8_t)('0' + slot)) {
        return -1;
    }
    return r.rep[3];
}

bool handle_content_info(const uint8_t *p, uint16_t n)
{
    if (n < 6) {
        return false;
    }
    uint32_t total = get32(p + 2);
    char path[256] = {0};
    size_t plen = n - 6;
    if (plen > sizeof(path) - 1) {
        plen = sizeof(path) - 1;
    }
    memcpy(path, p + 6, plen);

    if (total == 0 || total > 0x270FFu) {
        ESP_LOGW(TAG, "content '%s' bad size %u", path, (unsigned)total);
        return false;
    }
    ESP_LOGI(TAG, "content '%s' %u bytes", path, (unsigned)total);

    uint8_t *buf = (uint8_t *)heap_caps_malloc(total, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) {
        buf = (uint8_t *)malloc(total);
    }
    if (!buf) {
        return false;
    }
    uint8_t *rep = (uint8_t *)heap_caps_malloc(SONIX_BLOCK_MAX + 4,
                                               MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!rep) {
        rep = (uint8_t *)malloc(SONIX_BLOCK_MAX + 4);
    }
    if (!rep) {
        free(buf);
        return false;
    }

    const uint32_t consume = SONIX_BLOCK_MAX - 2 - 8;  // 0x7EE，与原厂一致
    uint16_t rlen = 0;
    uint32_t got = 0;
    bool ok = true;
    auto &bridge = TomSpiBridge::GetInstance();

    while (got < total) {
        uint32_t req[2] = { got, SONIX_BLOCK_MAX };
        if (!bridge.RawXfer(SONIX_CMD_CONTENT_CHUNK, req, 8, rep, SONIX_BLOCK_MAX, &rlen, 3000) ||
            rlen < 2 || get16(rep) != SONIX_CMD_CONTENT_CHUNK) {
            ok = false;
            break;
        }
        uint32_t avail = (uint32_t)(rlen - 2);
        uint32_t take = total - got;
        if (take > consume) {
            take = consume;
        }
        if (take > avail) {
            take = avail;
        }
        if (take == 0) {
            ok = false;
            break;
        }
        memcpy(buf + got, rep + 2, take);
        got += take;
    }

    if (ok && got == total) {
        uint8_t zero[8] = {0};
        if (bridge.RawXfer(SONIX_CMD_CONTENT_END, zero, 8, rep, SONIX_BLOCK_MAX, &rlen, 3000) &&
            rlen >= 6 && get16(rep) == SONIX_CMD_CONTENT_END) {
            uint32_t snc_sum = get32(rep + 2);
            uint32_t my_sum = sum8(buf, total);
            if (snc_sum != my_sum) {
                ESP_LOGW(TAG, "content '%s' cs 0x%08X != 0x%08X", path, (unsigned)snc_sum,
                         (unsigned)my_sum);
                ok = false;
            }
        } else {
            ESP_LOGW(TAG, "content '%s' end(0x4542) failed", path);
            ok = false;
        }
    } else {
        ok = false;
    }

    if (s_file_cb) {
        s_file_cb(path, buf, got, ok);
    }
    free(rep);
    free(buf);
    return ok;
}

}  // namespace

extern "C" {

esp_err_t sonix_xfer(uint16_t cmd, const void *payload, uint16_t plen,
                     void *reply, uint16_t rlen, uint16_t *reply_len)
{
    if (reply_len) {
        *reply_len = 0;
    }
    auto &bridge = TomSpiBridge::GetInstance();

    // 0x5331/0x5341 是顺序追加的数据流，大块可拆成多个同命令事务发送（校验和只在结尾算一次）。
    if (plen > kRawChunk && (cmd == SONIX_CMD_FILE_DATA || cmd == SONIX_CMD_FW_DATA)) {
        const uint8_t *p = (const uint8_t *)payload;
        uint16_t last_len = 0;
        for (size_t off = 0; off < plen; off += kRawChunk) {
            uint16_t n = (uint16_t)((plen - off > kRawChunk) ? kRawChunk : (plen - off));
            uint16_t got = 0;
            if (!bridge.RawXfer(cmd, p + off, n, (uint8_t *)reply, rlen, &got, 5000)) {
                return ESP_FAIL;
            }
            last_len = got;
        }
        if (reply_len) {
            *reply_len = last_len;
        }
        return ESP_OK;
    }

    uint16_t got = 0;
    if (!bridge.RawXfer(cmd, payload, plen, (uint8_t *)reply, rlen, &got, 3000)) {
        return ESP_FAIL;
    }
    if (reply_len) {
        *reply_len = got;
    }
    return ESP_OK;
}

esp_err_t sonix_push_file(const char *name, const uint8_t *data, size_t len)
{
    if (!name || !data || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    size_t nlen = strlen(name);
    if (nlen == 0 || nlen > 0x40) {
        return ESP_ERR_INVALID_SIZE;
    }

    uint8_t rep[SONIX_CMD_MAX];
    uint16_t rlen = 0;
    esp_err_t err = sonix_xfer(SONIX_CMD_FILE_BEGIN, name, (uint16_t)nlen, rep, 0x80, &rlen);
    if (err != ESP_OK) {
        return err;
    }

    uint32_t sum = 0;
    size_t off = 0;
    while (off < len) {
        size_t n = len - off;
        if (n > PUSH_CHUNK) {
            n = PUSH_CHUNK;
        }
        err = sonix_xfer(SONIX_CMD_FILE_DATA, data + off, (uint16_t)n, rep, 0x80, &rlen);
        if (err != ESP_OK) {
            return err;
        }
        sum += sum8(data + off, n);
        off += n;
    }

    uint8_t tail[4];
    put32(tail, sum);
    err = sonix_xfer(SONIX_CMD_FILE_END, tail, 4, rep, 0x80, &rlen);
    if (err != ESP_OK) {
        return err;
    }
    if (rlen < 3 || get16(rep) != SONIX_CMD_FILE_END || rep[2] != 1) {
        ESP_LOGW(TAG, "push_file '%s' rejected (rlen=%u cmd=0x%04X status=%u)", name, (unsigned)rlen,
                 rlen >= 2 ? get16(rep) : 0u, rlen >= 3 ? rep[2] : 0u);
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t sonix_push_firmware(const char *name, const uint8_t *sfw, size_t len)
{
    if (!name || !sfw || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    // 默认禁止：原厂 .sfw 会覆盖 73200 侧 TOMX v3.1 扩展（0x5362/0x5363 将失效）。
    if (!Settings("smarttoy", false).GetBool("allow_sonix_fw_update", false)) {
        ESP_LOGW(TAG, "refusing 73200 firmware '%s': would overwrite TOMX v3.1 extension "
                      "(set NVS smarttoy/allow_sonix_fw_update=1 to allow)", name);
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (len >= 0x01000000u) {
        return ESP_ERR_INVALID_SIZE;
    }
    size_t nlen = strlen(name);
    if (nlen < 4 || nlen > 0x40 || strcmp(name + nlen - 4, ".sfw") != 0) {
        return ESP_ERR_INVALID_SIZE;
    }

    uint32_t h = (uint32_t)len;
    uint32_t v = sum8(sfw, len) + sum4le(h);
    uint32_t u = v + sum4le(v);
    size_t stream_len = len + 8;

    uint8_t rep[SONIX_CMD_MAX];
    uint16_t rlen = 0;
    esp_err_t err = sonix_xfer(SONIX_CMD_FW_BEGIN, name, (uint16_t)nlen, rep, 0x80, &rlen);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t *buf = (uint8_t *)malloc(PUSH_CHUNK);
    if (!buf) {
        return ESP_ERR_NO_MEM;
    }
    size_t off = 0;
    while (off < stream_len) {
        size_t n = stream_len - off;
        if (n > PUSH_CHUNK) {
            n = PUSH_CHUNK;
        }
        for (size_t i = 0; i < n; i++) {
            size_t pos = off + i;
            if (pos < 4) {
                buf[i] = (uint8_t)(h >> (8 * pos));
            } else if (pos < 4 + len) {
                buf[i] = sfw[pos - 4];
            } else {
                buf[i] = (uint8_t)(v >> (8 * (pos - 4 - len)));
            }
        }
        err = sonix_xfer(SONIX_CMD_FW_DATA, buf, (uint16_t)n, rep, 0x80, &rlen);
        if (err != ESP_OK) {
            break;
        }
        off += n;
    }
    free(buf);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t tail[4];
    put32(tail, u);
    err = sonix_xfer(SONIX_CMD_FW_END, tail, 4, rep, 0x80, &rlen);
    if (err != ESP_OK) {
        return err;
    }
    if (rlen < 4 || get32(rep) != 1u) {
        ESP_LOGW(TAG, "push_firmware '%s' rejected (rlen=%u head=%08X)", name, (unsigned)rlen,
                 rlen >= 4 ? (unsigned)get32(rep) : 0u);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "firmware '%s' accepted; 73200 will rename to 6:sonixfw/update.sfw and reset",
             name);
    return ESP_OK;
}

int sonix_get_content_file(const char *name)
{
    if (!name || !*name) {
        return -1;
    }
    char cmd[SONIX_CMD_MAX];
    snprintf(cmd, sizeof(cmd), "getContentFile(%s)", name);

    TextReply r;
    if (text_cmd(1, cmd, &r) != ESP_OK) {
        return -1;
    }
    if (r.cmd == SONIX_CMD_CONTENT_INFO) {
        return handle_content_info(r.rep, r.len) ? 0 : -1;
    }
    ESP_LOGW(TAG, "getContentFile('%s'): unexpected reply cmd=0x%04X len=%u", name,
             (unsigned)r.cmd, (unsigned)r.len);
    return -1;
}

int sonix_update_status(int step)
{
    char cmd[SONIX_CMD_MAX];
    snprintf(cmd, sizeof(cmd), "updateStatus(%d)", step);
    return (query_status(0, cmd) == '1') ? 0 : -1;
}

int sonix_start_activity(const char *handle)
{
    char cmd[SONIX_CMD_MAX];
    snprintf(cmd, sizeof(cmd), "startActivity(%s)", handle ? handle : "");
    return (query_status(1, cmd) == '1') ? 0 : -1;
}

int sonix_get_volume(void)
{
    return TomSpiBridge::GetInstance().GetHardwareVolume();
}

int sonix_get_brightness(void)
{
    return TomSpiBridge::GetInstance().GetBrightness();
}

void sonix_set_content_file_callback(sonix_file_cb_t cb)
{
    s_file_cb = cb;
}

}  // extern "C"
