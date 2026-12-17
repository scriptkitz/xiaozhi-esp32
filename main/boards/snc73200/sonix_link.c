/**
 * sonix_link.c - ESP32 <-> Sonix SNC73200 SPI 链路（从机端）
 *
 * 2026-12-15 逐条命令复核后重写。总线角色：73200 = SPI 主机，ESP32 = SPI 从机
 * （原厂 ESP32 用 esp-idf spi_slave 驱动；见 esp32_sonix_protocol.md §1/§2）。
 *
 * 帧：AA 55 | plen | cmd | rlen | payload（小端；magic 字 0x55AA 的 LE 字节）
 *   - rlen 字段必须写“期望回包长度”：普通 0x80，0x4533/34/41/42 为 0x7F8；
 *     73200 把它当初始 reply_len（写 0 就收不到回包）。
 *   - 73200 读 payload 按 4 字节对齐；回包从 rx + 8 + plen + pad 开始；
 *     一次事务时钟长度 = (8 + plen + rlen) 字节（原厂写法）。
 *
 * 已核实的命令语义全部以 73200 固件（snc73200-xt25f16_dump.bin）反汇编为准，
 * 每条封装上方注明依据。未实机验证的细节都在注释里标了「推断」。
 */
#include "sonix_link.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/spi_slave.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_attr.h"

static const char *TAG = "sonix";

/* ------------------------------------------------------------------ */
/* 状态                                                                */
/* ------------------------------------------------------------------ */

static bool                s_inited;
static SemaphoreHandle_t   s_mutex;
static uint8_t            *s_tx;      /* DMA 可访问；8 + plen + rlen */
static uint8_t            *s_rx;
static size_t              s_buf_size;

/* 有界 SPI 等待 + 重新回收上一次超时事务（照 TomOne-V27 U4）。
 * - spi_slave_queue_trans / get_trans_result 不用 portMAX_DELAY；
 * - 超时后 s_in_flight 保持 true，下一次事务前先 reap 旧事务（IDF 6.1 无 queue_reset）；
 * - s_trans 必须常驻（超时返回时事务仍可能被 DMA 使用，不能放在函数栈上）；
 * - 以上字段只在持有 s_mutex（sonix_lock）时访问。 */
static spi_slave_transaction_t s_trans;
static bool     s_in_flight;
static bool     s_link_down;
static uint16_t s_inflight_cmd;

/* 音频事务临时缓冲：不在任务栈上放 4KB 数组（由 sonix_lock 串行化访问） */
static uint8_t             s_audio_req[8 + SONIX_AUDIO_FRAME_MAX];
static uint8_t             s_audio_rep[8 + SONIX_AUDIO_FRAME_MAX];

static sonix_callbacks_t   s_cbs;
static sonix_file_cb_t     s_file_cb;
static sonix_script_cb_t   s_script_cb;

/* 心跳应答 +16 带回的 extra（原厂 g_heartbeat_extra @0x3ffc8544） */
static uint32_t s_hb_extra;

/* 原厂 g_contentSeq3 初值（RAM 0x3ffbf1e8 = 83 EF 90 60），心跳请求第 1 个 u32。
 * 73200 SonixEventStateMachine 会拿它当 “wifi version” 与 0x6090EF78 比较，
 * 小于是会置 prev_wi_ver；所以必须发这个常量（或 >= 0x6090EF78 的值）。 */
#define SONIX_HB_VERSION   0x6090EF83u

/* 原厂每 slot 一份 0x80 命令缓冲；我们每次覆盖清零，只保留 listenFor 结果缓冲 */
static char s_listen_buf[128];

/* ------------------------------------------------------------------ */
/* 工具                                                                */
/* ------------------------------------------------------------------ */

static inline void put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(v >> 8);
}

static inline uint16_t get16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

static inline void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}

static inline uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* 逐字节累加和（0x4534 / 0x4542 / 0x5332 / 0x5342 校验用，mod 2^32） */
static uint32_t sum8(const uint8_t *p, size_t n)
{
    uint32_t s = 0;
    for (size_t i = 0; i < n; i++) {
        s += p[i];
    }
    return s;
}

/* u32 的 4 个字节之和（73200 的 sum4：V + sum4(V) 之类） */
static uint32_t sum4le(uint32_t v)
{
    return (v & 0xFFu) + ((v >> 8) & 0xFFu) + ((v >> 16) & 0xFFu) + ((v >> 24) & 0xFFu);
}

/* 32 位小端字累加和（flash_svc 0x4562 的读回校验用） */
static uint32_t sum32_words(const uint8_t *p, size_t n)
{
    uint32_t s = 0;
    for (size_t i = 0; i + 4 <= n; i += 4) {
        s += get32(p + i);
    }
    return s;
}

/* 回包码与请求码不同的几组（其余命令回包码 == 请求码） */
static uint16_t expected_reply_cmd(uint16_t req_cmd)
{
    switch (req_cmd) {
    case SONIX_CMD_RUN_SCRIPT:  return SONIX_CMD_SCRIPT_INFO;   /* 0x4529 -> 0x4532 */
    case SONIX_CMD_FLASH_BEGIN: return SONIX_CMD_FLASH_BEGIN - 0x10;  /* 0x4550 */
    case SONIX_CMD_FLASH_DATA:  return SONIX_CMD_FLASH_DATA  - 0x10;  /* 0x4551 */
    case SONIX_CMD_FLASH_END:   return SONIX_CMD_FLASH_END   - 0x10;  /* 0x4552 */
    case SONIX_CMD_FLASH_READ:  return SONIX_CMD_FLASH_READ  - 0x10;  /* 0x4553 */
    case SONIX_CMD_FLASH_INFO:  return SONIX_CMD_FLASH_INFO  - 0x10;  /* 0x4554 */
    default:                    return req_cmd;
    }
}

/* 心跳 extra 混淆（原厂 FUN_4010af2c @0x4010af2c，表在 0x3f40bd80/bda0/bdc0） */
static uint32_t hb_mix(uint32_t x)
{
    static const uint8_t T1[32] = {
          2,   8,  47,  53,  59,  61,  67,  71,  73,  79,  83,  89,  97, 101, 103, 107,
        249, 251, 252, 254, 233, 239, 241, 247, 227, 229, 154, 196, 197, 199, 211, 223
    };
    static const uint8_t T2[32] = {  /* @0x3f40bdc0 */
        109, 113, 127, 131, 137, 139, 149, 151, 157, 163, 167, 173, 179, 181, 191, 193,
        154, 196, 197, 199, 211, 223, 227, 229, 233, 239, 241, 247, 249, 251, 252, 254
    };
    static const uint8_t T3[32] = {  /* @0x3f40bda0 */
        131, 137, 139, 149, 151, 109, 113, 127,  71,   2,   8,  47,  53,  59,  61,  67,
        101, 103, 107,  73,  79,  83,  89,  97, 157, 163, 167, 173, 179, 181, 191, 193
    };

    uint8_t b0 = (uint8_t)(x & 0xFF);
    uint8_t b1 = (uint8_t)((x >> 8) & 0xFF);
    uint8_t b2 = (uint8_t)((x >> 16) & 0xFF);
    uint8_t b3 = (uint8_t)((x >> 24) & 0xFF);

    uint8_t y0 = (uint8_t)(b0 ^ T1[b2 >> 3]);
    uint32_t out = 0;
    out |= (uint32_t)(uint8_t)(b2 ^ T2[b0 & 0x1F]) << 24;
    out |= (uint32_t)(uint8_t)(b1 ^ T3[(b1 >> 1) & 0x1F]) << 16;
    out |= (uint32_t)y0 << 8;
    out |= (uint32_t)(uint8_t)((T1[y0 & 0x1F] - 0x39) ^ b3);
    return out;
}

/* REQ 握手（GPIO4，输出、低有效）：拉低通知 73200 “有帧待发”。 */
static void req_low(void)
{
    gpio_set_level((gpio_num_t)SONIX_PIN_REQ, 0);
}
static void req_high(void)
{
    gpio_set_level((gpio_num_t)SONIX_PIN_REQ, 1);
}

/* ------------------------------------------------------------------ */
/* 初始化                                                              */
/* ------------------------------------------------------------------ */

esp_err_t sonix_link_init(void)
{
    if (s_inited) {
        return ESP_OK;
    }

    s_buf_size = 8 + SONIX_PLEN_MAX + SONIX_BLOCK_MAX + 8;
    s_tx = (uint8_t *)heap_caps_malloc(s_buf_size, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    s_rx = (uint8_t *)heap_caps_malloc(s_buf_size, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!s_tx || !s_rx) {
        ESP_LOGE(TAG, "DMA buffer alloc failed (%u bytes x2)", (unsigned)s_buf_size);
        return ESP_ERR_NO_MEM;
    }

    s_mutex = xSemaphoreCreateRecursiveMutex();
    if (!s_mutex) {
        return ESP_ERR_NO_MEM;
    }
    s_in_flight = false;
    s_link_down = false;

    /* 握手输出脚：空闲为高 */
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << SONIX_PIN_REQ,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    req_high();

    /* 73200 是主机：ESP32 必须用 spi_slave（原厂也是 spi_slave_transmit） */
    spi_bus_config_t bus = {
        .mosi_io_num     = SONIX_PIN_MOSI,
        .miso_io_num     = SONIX_PIN_MISO,
        .sclk_io_num     = SONIX_PIN_SCLK,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = (int)s_buf_size,
    };
    spi_slave_interface_config_t slv = {
        .mode        = 0,               /* CPOL=0, CPHA=0 */
        .spics_io_num = SONIX_PIN_CS,   /* 73200 主机的 CS 输出 -> ESP32 GPIO5 */
        .queue_size  = 1,
        .flags       = 0,
    };
    esp_err_t err = spi_slave_initialize(SONIX_SPI_HOST, &bus, &slv, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_slave_initialize: %s", esp_err_to_name(err));
        return err;
    }

    s_inited = true;
    ESP_LOGI(TAG, "SPI slave ready: MOSI=%d MISO=%d SCLK=%d CS=%d REQ=%d (73200=master)",
             SONIX_PIN_MOSI, SONIX_PIN_MISO, SONIX_PIN_SCLK, SONIX_PIN_CS, SONIX_PIN_REQ);
    return ESP_OK;
}

void sonix_set_callbacks(const sonix_callbacks_t *cbs)
{
    if (cbs) {
        s_cbs = *cbs;
    } else {
        memset(&s_cbs, 0, sizeof(s_cbs));
    }
}

void sonix_set_content_file_callback(sonix_file_cb_t cb) { s_file_cb = cb; }
void sonix_set_script_callback(sonix_script_cb_t cb)     { s_script_cb = cb; }

void sonix_lock(void)   { if (s_mutex) xSemaphoreTakeRecursive(s_mutex, portMAX_DELAY); }
void sonix_unlock(void) { if (s_mutex) xSemaphoreGiveRecursive(s_mutex); }

bool sonix_link_is_down(void)
{
    return s_link_down;
}

/* ------------------------------------------------------------------ */
/* 核心事务（从机侧）                                                  */
/* ------------------------------------------------------------------ */

static esp_err_t sonix_xfer_max(uint16_t cmd, const void *payload, uint16_t plen,
                                void *reply, uint16_t rlen, uint16_t *reply_len,
                                uint16_t max_rlen)
{
    if (!s_inited) {
        return ESP_ERR_INVALID_STATE;
    }
    if (plen > SONIX_PLEN_MAX || rlen > max_rlen) {
        return ESP_ERR_INVALID_SIZE;
    }
    size_t total = (size_t)8 + plen + rlen;
    if (total > s_buf_size) {
        return ESP_ERR_INVALID_SIZE;
    }

    /* 回包位置：73200 读 payload 按 4 字节对齐；有效回包 = rlen - pad */
    uint16_t pad = (uint16_t)((4u - (plen & 3u)) & 3u);
    uint16_t avail = (uint16_t)(rlen - pad);

    sonix_lock();

    /* 上一次事务超时后还没回收：必须先 reap，才能安全复用 s_tx/s_rx 并入队新事务。
     * IDF 6.1 的 spi_slave 没有 queue_reset，超时未取走的事务会占着 queue_size=1。 */
    if (s_in_flight) {
        spi_slave_transaction_t *done = NULL;
        esp_err_t rret = spi_slave_get_trans_result(SONIX_SPI_HOST, &done,
                                                    pdMS_TO_TICKS(SONIX_SPI_REAP_TIMEOUT_MS));
        if (rret != ESP_OK) {
            s_link_down = true;
            sonix_unlock();
            ESP_LOGD(TAG, "reap in-flight cmd=0x%04X failed: %s",
                     s_inflight_cmd, esp_err_to_name(rret));
            return rret;
        }
        s_in_flight = false;
        if (s_link_down) {
            s_link_down = false;
            ESP_LOGI(TAG, "SPI link recovered (reaped stale cmd=0x%04X)", s_inflight_cmd);
        } else {
            ESP_LOGD(TAG, "reaped late reply cmd=0x%04X (discarded)", s_inflight_cmd);
        }
    }

    memset(s_tx, 0, total);
    /* 73200 SpiFrameReceiveHandler 把前两字节按 LE 组成 u16 后与 0x55AA 比较
     * （movw r0,#0x55aa; cmp），所以线上字节序是 AA 55（TomOne-V27 实测同款）。 */
    s_tx[0] = 0xAA;
    s_tx[1] = 0x55;
    put16(s_tx + 2, plen);
    put16(s_tx + 4, cmd);
    put16(s_tx + 6, rlen);            /* 必须写 rlen！73200 用它当 reply_len */
    if (payload && plen) {
        memcpy(s_tx + 8, payload, plen);
    }
    memset(s_rx, 0, total);

    /* 事务描述符常驻：超时返回后 DMA 仍可能写入 s_rx，不能放函数栈上 */
    memset(&s_trans, 0, sizeof(s_trans));
    s_trans.length    = total * 8;       /* 原厂：8 + plen + rlen 字节 */
    s_trans.tx_buffer = s_tx;
    s_trans.rx_buffer = s_rx;

    esp_err_t err = spi_slave_queue_trans(SONIX_SPI_HOST, &s_trans,
                                          pdMS_TO_TICKS(SONIX_SPI_QUEUE_TIMEOUT_MS));
    if (err != ESP_OK) {
        s_link_down = true;
        sonix_unlock();
        ESP_LOGW(TAG, "queue_trans cmd=0x%04X: %s", cmd, esp_err_to_name(err));
        return err;
    }
    s_in_flight    = true;
    s_inflight_cmd = cmd;

    /* 先武装好从机事务再拉低握手，避免 73200 抢先开时钟 */
    req_low();
    spi_slave_transaction_t *ret = NULL;
    err = spi_slave_get_trans_result(SONIX_SPI_HOST, &ret,
                                     pdMS_TO_TICKS(SONIX_SPI_XFER_TIMEOUT_MS));
    req_high();

    if (err != ESP_OK) {
        /* 保持 s_in_flight=true；下一次调用会先 reap。1000ms 有界等待防任务永久阻塞。 */
        if (!s_link_down) {
            s_link_down = true;
            ESP_LOGW(TAG, "SPI timeout (%ums, cmd=0x%04X); mark link down (reap on next call)",
                     SONIX_SPI_XFER_TIMEOUT_MS, cmd);
        }
        sonix_unlock();
        return err;
    }

    s_in_flight = false;
    if (s_link_down) {
        s_link_down = false;
        ESP_LOGI(TAG, "SPI link recovered");
    }

    const uint8_t *r = s_rx + 8 + plen + pad;

    if (reply_len) {
        *reply_len = avail;
    }
    if (reply) {
        if (avail < 2) {
            sonix_unlock();
            return ESP_ERR_INVALID_SIZE;
        }
        memcpy(reply, r, avail);
    }
    if (avail >= 2) {
        uint16_t rcmd = get16(r);
        if (rcmd != cmd && rcmd != expected_reply_cmd(cmd)) {
            ESP_LOGD(TAG, "reply cmd 0x%04X != 0x%04X (req 0x%04X)", rcmd, cmd, cmd);
        }
    }

    sonix_unlock();
    return ESP_OK;
}

esp_err_t sonix_xfer(uint16_t cmd, const void *payload, uint16_t plen,
                     void *reply, uint16_t rlen, uint16_t *reply_len)
{
    return sonix_xfer_max(cmd, payload, plen, reply, rlen, reply_len, SONIX_BLOCK_MAX);
}

/* ------------------------------------------------------------------ */
/* 音频桥：0x4580 AUDIO_XFER / 0x4581 AUDIO_CTRL（需 73200 audio_svc）  */
/* ------------------------------------------------------------------ */

esp_err_t sonix_audio_xfer(uint16_t seq, uint16_t flags,
                           const void *down, uint16_t dlen,
                           void *up, uint16_t max_up, uint16_t *ulen, uint16_t *status)
{
    if (!s_inited || !up || !ulen) {
        return ESP_ERR_INVALID_STATE;
    }
    if (dlen > SONIX_AUDIO_FRAME_MAX || (dlen & 3u) != 0 ||
        max_up > SONIX_AUDIO_FRAME_MAX || (dlen && !down)) {
        return ESP_ERR_INVALID_ARG;
    }

    sonix_lock();
    put16(s_audio_req + 0, seq);
    put16(s_audio_req + 2, dlen);
    put16(s_audio_req + 4, flags);
    put16(s_audio_req + 6, 0);
    if (dlen) {
        memcpy(s_audio_req + 8, down, dlen);
    }

    uint16_t rep_len = 0;
    uint16_t rlen = (uint16_t)(SONIX_AUDIO_FRAME_MAX + 8);
    esp_err_t err = sonix_xfer_max(SONIX_CMD_AUDIO_XFER, s_audio_req,
                                   (uint16_t)(8 + dlen), s_audio_rep, rlen, &rep_len, rlen);
    if (err == ESP_OK) {
        if (rep_len < 8) {
            err = ESP_ERR_INVALID_RESPONSE;
        } else if (get16(s_audio_rep) != SONIX_CMD_AUDIO_XFER ||
                   get16(s_audio_rep + 2) != seq) {
            err = ESP_ERR_INVALID_RESPONSE;
        } else {
            uint16_t ul = get16(s_audio_rep + 4);
            uint16_t st = get16(s_audio_rep + 6);
            if (ul > max_up || (uint32_t)8 + ul > rep_len) {
                err = ESP_ERR_INVALID_SIZE;
            } else {
                if (ul) {
                    memcpy(up, s_audio_rep + 8, ul);
                }
                *ulen = ul;
                if (status) {
                    *status = st;
                }
            }
        }
    }
    sonix_unlock();
    return err;
}

esp_err_t sonix_audio_ctrl(uint16_t op, uint16_t arg, sonix_audio_stat_t *st)
{
    if (!s_inited) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t req[4];
    put16(req + 0, op);
    put16(req + 2, arg);

    /* 回包：2 cmd + 24 payload = 26，按 4 字节对齐 rlen=28 */
    uint8_t rep[32] = {0};
    uint16_t rep_len = 0;
    esp_err_t err = sonix_xfer_max(SONIX_CMD_AUDIO_CTRL, req, sizeof(req),
                                   rep, 28, &rep_len, 28);
    if (err != ESP_OK) {
        return err;
    }
    if (rep_len < 26 || get16(rep) != SONIX_CMD_AUDIO_CTRL || get16(rep + 2) != op) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    if (st) {
        st->op         = get16(rep + 2);
        st->result     = get16(rep + 4);
        st->mic_fill   = get16(rep + 6);
        st->out_fill   = get16(rep + 8);
        st->mic_blocks = get32(rep + 10);
        st->mic_drops  = get32(rep + 14);
        st->out_drops  = get32(rep + 18);
        st->underruns  = get32(rep + 22);
    }
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/* 0x4530 文本命令通道                                                 */
/*                                                                    */
/* 原厂 JsNativeSendSpi：payload = sprintf("%d%s", slot, text)，       */
/* cmd = 0x4530，plen 恒 0x80。                                        */
/* 回包：30 45 <slot 字符> <u32 value> 00，状态字 = (char)u32 = rep[3]。*/
/* ------------------------------------------------------------------ */

typedef struct {
    uint16_t cmd;
    uint16_t len;
    uint8_t  rep[SONIX_CMD_MAX];
} text_reply_t;

static esp_err_t text_cmd(int slot, const char *text, text_reply_t *r)
{
    uint8_t buf[SONIX_CMD_MAX];
    memset(buf, 0, sizeof(buf));
    snprintf((char *)buf, sizeof(buf), "%d%s", slot, text);

    memset(r, 0, sizeof(*r));
    esp_err_t err = sonix_xfer(SONIX_CMD_ACTIVITY, buf, SONIX_CMD_MAX,
                               r->rep, SONIX_CMD_MAX, &r->len);
    if (err == ESP_OK && r->len >= 2) {
        r->cmd = get16(r->rep);
    }
    return err;
}

/* 发文本命令，返回状态字符（0..255）；通信/格式错误返回 -1。
 * 只有回包 cmd=0x4530 且 slot 字节匹配才算数；
 * 0x4540 等其它回包由调用者自己用 text_cmd() 处理。 */
static int query_status(int slot, const char *text)
{
    text_reply_t r;
    if (text_cmd(slot, text, &r) != ESP_OK || r.len < 7) {
        return -1;
    }
    if (r.cmd != SONIX_CMD_ACTIVITY) {
        return -1;
    }
    if (r.rep[2] != (uint8_t)('0' + slot)) {
        return -1;
    }
    return r.rep[3];                    /* u32 value 的低字节（ASCII 状态字） */
}

/* 原厂 WaitForEffectComplete() 的语义：返回 状态字 - '0' */
int sonix_send_text(int slot, const char *text)
{
    int ch = query_status(slot, text);
    return (ch == '1') ? 0 : -1;
}

/* 反复发 text 直到状态字 == '1' */
static int wait_char_1(int slot, const char *text, int timeout_ms)
{
    int waited = 0;
    do {
        vTaskDelay(pdMS_TO_TICKS(10));
        waited += 10;
        if (query_status(slot, text) == '1') {
            return 0;
        }
    } while (waited < timeout_ms);
    return -1;
}

/* ---- 各 JS API 封装（命令文本与原厂 JsNative* 逐字一致） ---- */

int sonix_say(const char *name)
{
    char cmd[SONIX_CMD_MAX];
    snprintf(cmd, sizeof(cmd), "say(%s)", name);
    if (query_status(0, cmd) != '1') {
        return -1;
    }
    /* 原厂：每 10ms 发 sayComplete( )，直到状态 1 */
    return wait_char_1(0, "sayComplete( )", 120000);
}

int sonix_animate(const char *name, int loop, float delay_sec)
{
    char cmd[SONIX_CMD_MAX];
    snprintf(cmd, sizeof(cmd), "animate(%s,%d,%.1f)", name, loop, delay_sec);
    return sonix_send_text(0, cmd);
}

int sonix_queue_animation(const char *name, int loop, float delay_sec)
{
    char cmd[SONIX_CMD_MAX];
    snprintf(cmd, sizeof(cmd), "queueAnimation(%s,%d,%.1f)", name, loop, delay_sec);
    return sonix_send_text(0, cmd);
}

int sonix_next(const char *name)
{
    char cmd[SONIX_CMD_MAX];
    snprintf(cmd, sizeof(cmd), "next(%s)", name);
    return sonix_send_text(0, cmd);
}

int sonix_stop_animation(void)          { return sonix_send_text(0, "stopAnimation()"); }
int sonix_wait_animation_complete(void) { return wait_char_1(0, "animComplete()", 120000); }

int sonix_play_effect(const char *name)
{
    char cmd[SONIX_CMD_MAX];
    snprintf(cmd, sizeof(cmd), "playEffect(%s)", name);
    if (query_status(0, cmd) != '1') {
        return -1;
    }
    return wait_char_1(0, "effectComplete( )", 60000);
}

int sonix_play_background_effect(const char *name)
{
    char cmd[SONIX_CMD_MAX];
    snprintf(cmd, sizeof(cmd), "playBackgroundEffect(%s)", name);
    return sonix_send_text(0, cmd);
}

/* 原厂这条没有括号 */
int sonix_stop_background_effects(void)  { return sonix_send_text(0, "stopBackgroundEffects"); }

/* 原厂 JsNativeWaitForBackgroundEffects：循环发 effectComplete()，直到返回值 != 0 */
int sonix_wait_background_effects(void)
{
    int waited = 0;
    do {
        int ch = query_status(0, "effectComplete()");
        if (ch >= 0 && ch != '0') {
            return 0;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
        waited += 10;
    } while (waited < 60000);
    return -1;
}

int sonix_wait_for_user(void)            { return sonix_send_text(0, "waitForUser()"); }
int sonix_standby(void)                  { return sonix_send_text(0, "standby()"); }

int sonix_set_volume(int v)
{
    char cmd[SONIX_CMD_MAX];
    snprintf(cmd, sizeof(cmd), "setVolume(%d)", v);
    return sonix_send_text(0, cmd);
}

int sonix_get_volume(void)
{
    int ch = query_status(0, "getVolume()");
    if (ch < '0' || ch > '9') {
        return -1;
    }
    int v = ch - '0';
    /* 原厂 JsNativeGetVolume：值 < 11 时 *10（0..10 -> 0..100） */
    if (v < 11) {
        v *= 10;
    }
    return v;
}

/* 注意：73200 的命令名表里拼写是 "setBrigthness" / "getBrigthness"（固件笔误），
 * 原厂 ESP32 发的是 "setBrightness"，会被 ParseCommandName 判 invalid 回 '0'。
 * 这里直接发固件认的拼写，保证真的能调亮度。 */
int sonix_set_brightness(int v)
{
    char cmd[SONIX_CMD_MAX];
    snprintf(cmd, sizeof(cmd), "setBrigthness(%d)", v);
    return sonix_send_text(0, cmd);
}

int sonix_get_brightness(void)
{
    int ch = query_status(0, "getBrigthness()");
    if (ch < '0' || ch > '9') {
        return -1;
    }
    return ch - '0';
}

int sonix_can_interrupt_activity(int id)
{
    char cmd[SONIX_CMD_MAX];
    snprintf(cmd, sizeof(cmd), "canInterruptActivity(%d)", id);
    return sonix_send_text(0, cmd);
}

/* 73200 40 项命令名表里没有下面两个名字（只有 40 个字符串，已逐一提取核对），
 * 原厂 ESP32 发过去会走 SendCommandError 回 '0'。保留接口但如实返回失败。 */
int sonix_resume_after_interruption(void) { return sonix_send_text(0, "resumeAfterInterruption()"); }
int sonix_install_firmware_upgrade(void)  { return sonix_send_text(0, "installFirmwareUpgrade()"); }

int sonix_update_status(int step)
{
    char cmd[SONIX_CMD_MAX];
    snprintf(cmd, sizeof(cmd), "updateStatus(%d)", step);
    return sonix_send_text(0, cmd);
}

int sonix_wifi_status(int state)
{
    char cmd[SONIX_CMD_MAX];
    snprintf(cmd, sizeof(cmd), "wifiStatus(%d)", state);
    return sonix_send_text(0, cmd);
}

int sonix_store_int(const char *key, int v)
{
    char cmd[SONIX_CMD_MAX];
    snprintf(cmd, sizeof(cmd), "storeInt(%s,%d)", key, v);
    return sonix_send_text(0, cmd);
}

int sonix_store_string(const char *key, const char *v)
{
    char cmd[SONIX_CMD_MAX];
    snprintf(cmd, sizeof(cmd), "storeString(%s,%s)", key, v);
    return sonix_send_text(0, cmd);
}

/* getInt 的回包不是 u32 状态字段，而是 30 45 <slot> <ASCII 数字串>\0（buf+3 起） */
int sonix_get_int(const char *key)
{
    char cmd[SONIX_CMD_MAX];
    text_reply_t r;
    snprintf(cmd, sizeof(cmd), "getInt(%s)", key);
    if (text_cmd(0, cmd, &r) != ESP_OK || r.len < 7 ||
        r.cmd != SONIX_CMD_ACTIVITY || r.rep[2] != '0') {
        return -1;
    }
    return atoi((const char *)r.rep + 3);
}

/* ------------------------------------------------------------------ */
/* listenFor                                                           */
/* ------------------------------------------------------------------ */

const char *sonix_listen_for(const char *words, int timeout)
{
    char cmd[SONIX_CMD_MAX];
    int n = 1;
    for (const char *p = words; *p; p++) {
        if (*p == '|') {
            n++;
        }
    }

    snprintf(cmd, sizeof(cmd), "listenFor(%s,%d)", words, timeout);
    if (query_status(0, cmd) != '1') {
        return NULL;
    }

    /* listenComplete( ) 的状态字：'z'(0x7a) = 仍在听（原厂 r = 0x7a-0x30 = 0x4a），
     * '0' = 超时，'1'..'n' = 命中第 n 个词 */
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(10));
        int ch = query_status(0, "listenComplete( )");
        if (ch < 0) {
            continue;
        }
        if (ch == 'z') {
            continue;
        }
        if (ch == '0') {
            return "<timeout>";
        }
        int idx = ch - '0';
        if (idx < 1 || idx > n) {
            return NULL;
        }
        const char *s = words;
        for (int i = 1; i < idx; i++) {
            s = strchr(s, '|');
            if (!s) {
                return NULL;
            }
            s++;
        }
        const char *e = strchr(s, '|');
        size_t len = e ? (size_t)(e - s) : strlen(s);
        if (len >= sizeof(s_listen_buf)) {
            len = sizeof(s_listen_buf) - 1;
        }
        memcpy(s_listen_buf, s, len);
        s_listen_buf[len] = 0;
        return s_listen_buf;
    }
}

/* ------------------------------------------------------------------ */
/* 脚本拉取（0x4532 / 0x4533 / 0x4534）                                */
/* ------------------------------------------------------------------ */

/* 原厂只消费每块前 0x7EE 字节（回包数据区 0x7F6，少用 8 字节）——照抄以保持
 * 偏移步进与原厂完全一致（73200 的 0x4533 按请求 offset 随机取，无内部游标） */
#define CHUNK_CONSUME   (SONIX_BLOCK_MAX - 2 - 8)   /* 0x7EE */

static bool handle_script_info(const uint8_t *p, uint16_t n)
{
    if (n < 6) {
        return false;
    }
    uint32_t total = get32(p + 2);
    char name[64] = {0};
    size_t nlen = n - 6;
    if (nlen > sizeof(name) - 1) {
        nlen = sizeof(name) - 1;
    }
    memcpy(name, p + 6, nlen);

    /* 0x4529 找不到脚本时 SendScriptLengthToEsp32 写 u32 = 0x30 ('0') */
    if (total == 0x30u) {
        ESP_LOGW(TAG, "script '%s' not found", name);
        return false;
    }
    if (total == 0 || total > 0xFF9Au) {   /* 原厂判定 total < 0xff9b */
        ESP_LOGW(TAG, "script '%s' bad size %u", name, (unsigned)total);
        return false;
    }

    static const char prefix[] = "function smarttoyMain() {  ";   /* 27 字符 */
    static const char suffix[] = "  } smarttoyMain();";           /* 19 字符 */
    const size_t prefix_len = sizeof(prefix) - 1;

    size_t cap = prefix_len + total + sizeof(suffix) + 8;
    char *src = (char *)heap_caps_malloc(cap, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!src) {
        src = (char *)malloc(cap);
    }
    if (!src) {
        return false;
    }
    memcpy(src, prefix, prefix_len);

    uint8_t *rep = (uint8_t *)heap_caps_malloc(SONIX_BLOCK_MAX + 4,
                                               MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!rep) {
        rep = (uint8_t *)malloc(SONIX_BLOCK_MAX + 4);
    }
    if (!rep) {
        free(src);
        return false;
    }
    uint16_t rlen = 0;
    uint32_t got = 0;
    bool ok = true;

    while (got < total) {
        uint32_t req[2] = { got, SONIX_BLOCK_MAX };   /* 原厂 payload = {offset, 0x7F8} 共 8 字节 */
        if (sonix_xfer(SONIX_CMD_SCRIPT_CHUNK, req, 8, rep, SONIX_BLOCK_MAX, &rlen) != ESP_OK ||
            rlen < 2 || get16(rep) != SONIX_CMD_SCRIPT_CHUNK) {
            ok = false;
            break;
        }
        uint32_t avail_data = (uint32_t)(rlen - 2);
        uint32_t take = total - got;
        if (take > CHUNK_CONSUME) {
            take = CHUNK_CONSUME;
        }
        if (take > avail_data) {
            take = avail_data;
        }
        if (take == 0) {
            ok = false;
            break;
        }
        memcpy(src + prefix_len + got, rep + 2, take);
        got += take;
    }

    if (ok) {
        /* 0x4534 收尾：payload = {0,0} 8 字节（原厂经同一个 task 发 8 字节），
         * 回包 34 45 + u32 脚本正文字节和（不校验按原厂只打日志） */
        uint8_t zero[8] = {0};
        if (sonix_xfer(SONIX_CMD_SCRIPT_END, zero, 8, rep, SONIX_BLOCK_MAX, &rlen) == ESP_OK &&
            rlen >= 6 && get16(rep) == SONIX_CMD_SCRIPT_END) {
            uint32_t snc_sum = get32(rep + 2);
            uint32_t my_sum = sum8((const uint8_t *)(src + prefix_len), total);
            if (snc_sum != my_sum) {
                ESP_LOGW(TAG, "script '%s' cs 0x%08X != 0x%08X", name,
                         (unsigned)snc_sum, (unsigned)my_sum);
            }
        } else {
            ESP_LOGW(TAG, "script '%s' end(0x4534) failed", name);
            ok = false;
        }
    }

    memcpy(src + prefix_len + total, suffix, sizeof(suffix));   /* 含 0 */

    if (ok && s_script_cb) {
        s_script_cb(name, src);
    } else if (!ok) {
        ESP_LOGW(TAG, "script '%s' truncated (%u/%u)", name, (unsigned)got, (unsigned)total);
    }
    free(rep);
    free(src);
    return ok;
}

int sonix_request_script(const char *name)
{
    if (!name || !*name) {
        return -1;
    }
    char nm[64];
    snprintf(nm, sizeof(nm), "%s", name);        /* 截到 ≤63 字符，保证带 NUL */
    uint16_t plen = (uint16_t)(strlen(nm) + 1);

    uint8_t rep[SONIX_CMD_MAX];
    uint16_t rlen = 0;
    if (sonix_xfer(SONIX_CMD_RUN_SCRIPT, nm, plen, rep, 0x80, &rlen) != ESP_OK) {
        return -1;
    }
    if (rlen < 6 || get16(rep) != SONIX_CMD_SCRIPT_INFO) {
        ESP_LOGW(TAG, "runScript(%s): reply rlen=%u cmd=0x%04X", nm, (unsigned)rlen,
                 rlen >= 2 ? get16(rep) : (unsigned)0);
        return -1;
    }
    return handle_script_info(rep, rlen) ? 0 : -1;
}

/* ------------------------------------------------------------------ */
/* 内容文件回读（getContentFile -> 0x4540 / 0x4541 / 0x4542）          */
/* ------------------------------------------------------------------ */

/* 0x4540 回包：40 45 <u32 size> <path...>；size 合法范围 1..0x270FF */
static bool handle_content_info(const uint8_t *p, uint16_t n)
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

    if (total == 0 || total > 0x270FFu) {        /* 原厂：0 或 >0x270ff 视为失败/空 */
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
    uint16_t rlen = 0;
    uint32_t got = 0;
    bool ok = true;

    while (got < total) {
        uint32_t req[2] = { got, SONIX_BLOCK_MAX };
        if (sonix_xfer(SONIX_CMD_CONTENT_CHUNK, req, 8, rep, SONIX_BLOCK_MAX, &rlen) != ESP_OK ||
            rlen < 2 || get16(rep) != SONIX_CMD_CONTENT_CHUNK) {
            ok = false;
            break;
        }
        uint32_t avail_data = (uint32_t)(rlen - 2);
        uint32_t take = total - got;
        if (take > CHUNK_CONSUME) {
            take = CHUNK_CONSUME;
        }
        if (take > avail_data) {
            take = avail_data;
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
        if (sonix_xfer(SONIX_CMD_CONTENT_END, zero, 8, rep, SONIX_BLOCK_MAX, &rlen) == ESP_OK &&
            rlen >= 6 && get16(rep) == SONIX_CMD_CONTENT_END) {
            uint32_t snc_sum = get32(rep + 2);
            uint32_t my_sum = sum8(buf, total);
            if (snc_sum != my_sum) {
                ESP_LOGW(TAG, "content '%s' cs 0x%08X != 0x%08X", path,
                         (unsigned)snc_sum, (unsigned)my_sum);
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

int sonix_get_content_file(const char *name)
{
    if (!name || !*name) {
        return -1;
    }
    char cmd[SONIX_CMD_MAX];
    snprintf(cmd, sizeof(cmd), "getContentFile(%s)", name);

    /* 原厂 TriggerGetContentFile 走 slot 1；HandleGetContentFile 把这个文本命令
     * 的回包直接改写成 cmd=0x4540 + size u32 + path（不是普通的 30 45 状态包）。 */
    text_reply_t r;
    if (text_cmd(1, cmd, &r) != ESP_OK) {
        return -1;
    }
    if (r.cmd == SONIX_CMD_CONTENT_INFO) {
        return handle_content_info(r.rep, r.len) ? 0 : -1;
    }
    ESP_LOGW(TAG, "getContentFile('%s'): unexpected reply cmd=0x%04X len=%u",
             name, r.cmd, (unsigned)r.len);
    return -1;
}

int sonix_request_content(const char *name)
{
    /* 0x4540 只能由 73200 作为 getContentFile 的应答发出；直接把 0x4540 当请求
     * 发过去，73200 的 0x4540 处理分支写出的 buffer 没有 40 45 头（是 size u32
     * 直接打头），ESP32 解析不了，所以统一走文本命令路径。 */
    return sonix_get_content_file(name);
}

/* ------------------------------------------------------------------ */
/* 0x5330/0x5331/0x5332 文件推送                                       */
/* ------------------------------------------------------------------ */

#define PUSH_CHUNK  0x2000u

esp_err_t sonix_push_file(const char *name, const uint8_t *data, size_t len)
{
    if (!name || !data || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    size_t nlen = strlen(name);
    if (nlen == 0 || nlen > 0x40) {        /* HandleFileReceived: plen < 0x41 */
        return ESP_ERR_INVALID_SIZE;
    }

    uint8_t rep[SONIX_CMD_MAX];
    uint16_t rlen = 0;

    /* 0x5330：文件名（73200 自己加 "ym_z" 前缀并建目录/开写句柄） */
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

    /* 0x5332：u32 逐字节和；FUN_6002d698 与累计值比对，回包 data[0]=1 才是成功 */
    uint8_t tail[4];
    put32(tail, sum);
    err = sonix_xfer(SONIX_CMD_FILE_END, tail, 4, rep, 0x80, &rlen);
    if (err != ESP_OK) {
        return err;
    }
    if (rlen < 3 || get16(rep) != SONIX_CMD_FILE_END || rep[2] != 1) {
        ESP_LOGW(TAG, "push_file '%s' rejected (rlen=%u cmd=0x%04X status=%u)",
                 name, (unsigned)rlen, rlen >= 2 ? get16(rep) : 0u, rlen >= 3 ? rep[2] : 0u);
        return ESP_FAIL;
    }
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/* 0x5340/0x5341/0x5342 固件推送                                       */
/*                                                                    */
/* 73200 实测规则（FUN_6002d5a8 / FUN_60021ff4 / 0x5342 分支）：        */
/*  - 0x5341 首块 payload[0..3] 是 4 字节头 H，不写入文件；             */
/*    剩余字节 + 后续块组成磁盘文件 F，大小 |F| = |S| - 4；             */
/*  - H 按 b0 + (b1<<8) + (b2<<16) + (b3<<4) 算出的值 必须等于 |F|-4；   */
/*  - 0x5342 的 u32 必须等于所有 0x5341 payload（含 H 的 4 字节）字节和；*/
/*  - 文件末尾 u32 V 必须满足 V + sum4(V) == 0x5342 的 u32；            */
/*  - 通过后 73200 把末 4 字节改成 V - sum4(|F|-4)（= sum_bytes(sfw)）。 */
/*                                                                    */
/* 因此对纯槽镜像 sfw（长度 L）构造线流 S = [LE32(L)][sfw][LE32(V)]，   */
/* V = sum_bytes(sfw) + sum4(LE32(L))；此时 |F| = L+4，                 */
/* H 值 = L = |F|-4 ✓，V + sum4(V) = sum_bytes(S) ✓，固件末尾被改成     */
/* sum_bytes(sfw)（在 region 表之外，不碰槽 CRC）。                       */
/* ------------------------------------------------------------------ */

esp_err_t sonix_push_firmware(const char *name, const uint8_t *sfw, size_t len)
{
    if (!name || !sfw || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    /* b3 必须是 0：73200 用 b3<<4 而不是 b3<<24（固件怪癖），长度须 < 16MB */
    if (len >= 0x01000000u) {
        return ESP_ERR_INVALID_SIZE;
    }
    size_t nlen = strlen(name);
    if (nlen < 4 || nlen > 0x40 || strcmp(name + nlen - 4, ".sfw") != 0) {
        return ESP_ERR_INVALID_SIZE;
    }

    uint32_t h = (uint32_t)len;
    uint32_t v = sum8(sfw, len) + sum4le(h);
    uint32_t u = v + sum4le(v);            /* == sum8(线流) */
    size_t stream_len = len + 8;

    uint8_t rep[SONIX_CMD_MAX];
    uint16_t rlen = 0;

    esp_err_t err = sonix_xfer(SONIX_CMD_FW_BEGIN, name, (uint16_t)nlen, rep, 0x80, &rlen);
    if (err != ESP_OK) {
        return err;
    }
    /* 0x5340 回包是 StoreScriptErrorCode(1) 写的 01 00 00 00（没有 40 53 头） */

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
        /* 按偏移拼块：[H 4B][sfw L B][V 4B] */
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
    /* 0x5342 成功/失败回包同样没有 42 53 头：成功 = 01 00 00 00，失败 = 00 00 00 00 */
    if (rlen < 4 || get32(rep) != 1u) {
        ESP_LOGW(TAG, "push_firmware '%s' rejected (rlen=%u head=%08X)",
                 name, (unsigned)rlen, rlen >= 4 ? (unsigned)get32(rep) : 0u);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "firmware '%s' accepted; 73200 will rename to 6:sonixfw/update.sfw and reset",
             name);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
/* 下行事件处理                                                        */
/* ------------------------------------------------------------------ */

static void handle_activity(const uint8_t *p, uint16_t n)
{
    if (n < 3) {
        return;
    }
    int ch = p[2] - '0';
    char text[SONIX_CMD_MAX] = {0};
    size_t len = n - 3;
    if (len > sizeof(text) - 1) {
        len = sizeof(text) - 1;
    }
    memcpy(text, p + 3, len);
    ESP_LOGI(TAG, "activity ch=%d: %s", ch, text);
    if (s_cbs.on_activity) {
        s_cbs.on_activity(ch, text);
    }
}

/* 一次心跳（0x5353），顺带处理 73200 搭车下发的命令 */
static void heartbeat_once(void)
{
    uint8_t req[8];
    put32(req + 0, SONIX_HB_VERSION);                    /* 原厂 constant contentSeq3 */
    put32(req + 4, s_hb_extra ? hb_mix(s_hb_extra) : 0); /* 原厂：extra 混淆后回传 */

    uint8_t rep[SONIX_CMD_MAX];
    uint16_t rlen = 0;
    if (sonix_xfer(SONIX_CMD_HEARTBEAT, req, 8, rep, 0x80, &rlen) != ESP_OK || rlen < 2) {
        return;
    }

    uint16_t cmd = get16(rep);
    switch (cmd) {
    case SONIX_CMD_SCRIPT_INFO:      /* 73200 事件触发，直接搭车发脚本元信息 */
        handle_script_info(rep, rlen);
        break;
    case SONIX_CMD_CONTENT_INFO:
        handle_content_info(rep, rlen);
        break;
    case SONIX_CMD_ACTIVITY:
        handle_activity(rep, rlen);
        break;
    case SONIX_CMD_FACTORY_RESET:
        ESP_LOGW(TAG, "factory reset requested");
        if (s_cbs.on_factory_reset) {
            s_cbs.on_factory_reset();
        }
        break;
    case SONIX_CMD_HEARTBEAT:
        /* 30 45 布局：+2 u32 contentSeq2, +6 contentSeq1, +7..+15 9 个状态字节，
         * +15==1 -> 有更新（原厂 TryStartUpdateTask），
         * +16 u32 extra（下次请求经 hb_mix 回传），+20 u32（tick 差值/100） */
        if (rlen >= 16 && rep[15] == 1 && s_cbs.on_update_available) {
            /* 注意：rep[15] 是 9 个状态字节的最后一个（原厂 DAT_3ffc906d） */
            s_cbs.on_update_available();
        }
        if (rlen >= 20) {
            s_hb_extra = get32(rep + 16);
        }
        break;
    default:
        break;
    }
}

int sonix_send_esp_ready(void)
{
    uint8_t req[8];
    put32(req + 0, SONIX_HB_VERSION);
    put32(req + 4, 0);
    uint8_t rep[SONIX_CMD_MAX];
    uint16_t rlen = 0;
    if (sonix_xfer(SONIX_CMD_MISC, req, 8, rep, 0x80, &rlen) != ESP_OK) {
        return -1;
    }
    ESP_LOGI(TAG, "ESP ready (0x5354) sent");
    return 0;
}

static void sonix_event_task(void *arg)
{
    (void)arg;
    sonix_send_esp_ready();
    while (1) {
        heartbeat_once();
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void sonix_start_tasks(void)
{
    if (!s_inited) {
        ESP_LOGE(TAG, "call sonix_link_init() first");
        return;
    }
    xTaskCreatePinnedToCore(sonix_event_task, "sonix_evt", 8192, NULL, 5, NULL, 0);
}

/* ------------------------------------------------------------------ */
/* 主动流程：startActivity                                             */
/* ------------------------------------------------------------------ */

int sonix_start_activity(const char *handle)
{
    char cmd[SONIX_CMD_MAX];
    snprintf(cmd, sizeof(cmd), "startActivity(%s)", handle);
    return sonix_send_text(1, cmd);     /* 原厂 SpiCommandDispatchThread 用 slot 1 */
}

/* ------------------------------------------------------------------ */
/* 槽外 flash 读写（0x4560-0x4563，需要 73200 的 flash_svc 补丁）        */
/*                                                                    */
/* 注意：flash_svc 的 reply()/do_data()/do_read() 会改写 SPI_REPLY_LEN， */
/* 73200 主机按它写回的字节数上时钟，所以这里的 rlen 必须与之对齐：       */
/*   BEGIN/END: 补丁设 3 -> 主机写 align4(3)=4，这里传 4                 */
/*   DATA:      补丁设 7 -> 主机写 align4(7)=8，这里传 8                 */
/*   READ:      补丁设 2+len -> 主机写 align4(2+len)，这里传 align4      */
/* ------------------------------------------------------------------ */

#define FLASH_CHUNK  0x2000u

static esp_err_t flash_status(const uint8_t *rep, uint16_t rlen,
                              uint8_t want_lo, uint8_t want_hi)
{
    if (rlen < 3) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    if (rep[0] != want_lo || rep[1] != want_hi) {
        ESP_LOGW(TAG, "flash reply head %02X %02X != %02X %02X", rep[0], rep[1], want_lo, want_hi);
        return ESP_ERR_INVALID_RESPONSE;
    }
    switch (rep[2]) {
    case 0:  return ESP_OK;
    case 1:  return ESP_ERR_INVALID_ARG;
    case 3:  return ESP_ERR_INVALID_CRC;
    default: return ESP_FAIL;
    }
}

esp_err_t sonix_flash_begin(uint32_t addr, uint32_t len)
{
    uint8_t pl[12];
    uint8_t rep[SONIX_CMD_MAX];
    uint16_t rlen = 0;

    put32(pl + 0, SONIX_FLASH_MAGIC);
    put32(pl + 4, addr);
    put32(pl + 8, len);

    esp_err_t err = sonix_xfer(SONIX_CMD_FLASH_BEGIN, pl, 12, rep, 4, &rlen);
    if (err != ESP_OK) {
        return err;
    }
    return flash_status(rep, rlen, 0x50, 0x45);
}

esp_err_t sonix_flash_write(uint32_t addr, const uint8_t *data, size_t len)
{
    if (!data || len == 0 || (len & 3u) != 0 || (addr & 3u) != 0) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t *pl = (uint8_t *)heap_caps_malloc(4 + FLASH_CHUNK,
                                              MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!pl) {
        pl = (uint8_t *)malloc(4 + FLASH_CHUNK);
    }
    if (!pl) {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = ESP_OK;
    size_t off = 0;
    while (off < len) {
        size_t n = len - off;
        if (n > FLASH_CHUNK) {
            n = FLASH_CHUNK;
        }
        put32(pl, addr + (uint32_t)off);
        memcpy(pl + 4, data + off, n);

        uint8_t rep[SONIX_CMD_MAX];
        uint16_t rlen = 0;
        err = sonix_xfer(SONIX_CMD_FLASH_DATA, pl, (uint16_t)(4 + n), rep, 8, &rlen);
        if (err != ESP_OK) {
            break;
        }
        err = flash_status(rep, rlen, 0x51, 0x45);
        if (err != ESP_OK) {
            break;
        }
        if (rlen >= 7) {
            uint32_t written = get32(rep + 3);
            if (written != n) {
                err = ESP_ERR_INVALID_SIZE;
                break;
            }
        }
        off += n;
    }

    free(pl);
    return err;
}

esp_err_t sonix_flash_end(uint32_t addr, uint32_t len, uint32_t word_sum)
{
    uint8_t pl[12];
    uint8_t rep[SONIX_CMD_MAX];
    uint16_t rlen = 0;

    put32(pl + 0, addr);
    put32(pl + 4, len);
    put32(pl + 8, word_sum);

    esp_err_t err = sonix_xfer(SONIX_CMD_FLASH_END, pl, 12, rep, 4, &rlen);
    if (err != ESP_OK) {
        return err;
    }
    return flash_status(rep, rlen, 0x52, 0x45);
}

esp_err_t sonix_flash_read(uint32_t addr, void *out, size_t len)
{
    if (!out || len == 0 || len > 1024) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t pl[8];
    uint8_t rep[1024 + 4];
    uint16_t rlen = 0;
    uint16_t want = (uint16_t)((2u + len + 3u) & ~3u);   /* flash_svc 写 align4(2+len) */

    put32(pl + 0, addr);
    put32(pl + 4, (uint32_t)len);

    esp_err_t err = sonix_xfer(SONIX_CMD_FLASH_READ, pl, 8, rep, want, &rlen);
    if (err != ESP_OK) {
        return err;
    }
    if (rlen < (uint16_t)(2 + len) || get16(rep) != (SONIX_CMD_FLASH_READ - 0x10)) {
        return ESP_ERR_INVALID_SIZE;
    }
    memcpy(out, rep + 2, len);
    return ESP_OK;
}

esp_err_t sonix_flash_info(sonix_flash_info_t *out)
{
    uint8_t rep[16];
    uint16_t rlen = 0;

    esp_err_t err = sonix_xfer(SONIX_CMD_FLASH_INFO, NULL, 0, rep, 16, &rlen);
    if (err != ESP_OK) {
        return err;
    }
    if (rlen < 14 || get16(rep) != (SONIX_CMD_FLASH_INFO - 0x10)) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    if (out) {
        out->version    = (uint16_t)get16(rep + 2);
        out->area_start = get32(rep + 4);
        out->area_len   = get32(rep + 8);
        out->max_chunk  = (uint16_t)get16(rep + 12);
    }
    return ESP_OK;
}

esp_err_t sonix_flash_load(uint32_t addr, const uint8_t *data, size_t len)
{
    if (!data || len == 0 || (addr & 0xFFFu) != 0) {
        return ESP_ERR_INVALID_ARG;
    }

    uint32_t padded = (uint32_t)((len + 3u) & ~3u);

    esp_err_t err = sonix_flash_begin(addr, padded);
    if (err != ESP_OK) {
        return err;
    }

    size_t off = 0;
    while (off < padded) {
        size_t n = padded - off;
        if (n > FLASH_CHUNK) {
            n = FLASH_CHUNK;
        }
        if (off + n <= len) {
            err = sonix_flash_write(addr + (uint32_t)off, data + off, n);
        } else {
            uint8_t *tmp = (uint8_t *)malloc(n);
            if (!tmp) {
                err = ESP_ERR_NO_MEM;
                break;
            }
            size_t have = len > off ? len - off : 0;
            memcpy(tmp, data + off, have);
            memset(tmp + have, 0xFF, n - have);
            err = sonix_flash_write(addr + (uint32_t)off, tmp, n);
            free(tmp);
        }
        if (err != ESP_OK) {
            return err;
        }
        off += n;
    }

    /* word sum 用补齐后的数据算（flash_svc 按小端 u32 累加） */
    uint32_t sum = sum32_words(data, len);
    if (len & 3u) {
        uint8_t w[4] = {0xFF, 0xFF, 0xFF, 0xFF};
        memcpy(w, data + (len & ~(size_t)3u), len & 3u);
        sum += get32(w);
    }
    return sonix_flash_end(addr, padded, sum);
}
