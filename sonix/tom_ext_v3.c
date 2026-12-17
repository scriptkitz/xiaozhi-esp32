#include <stdint.h>

/*
 * Talking Tom V27 - Sonix SNC73200 (Core 0) Custom Extension v3.1 ("Seal-the-Shell Edition")
 *
 * Linked at 0x10023000..0x10025FFF (Flash 0xB4000..0xB6FFF in Primary Slot 2 0x80000).
 * Pure .text + .rodata (ZERO .data / ZERO .bss) — runtime state lives in verified
 * untouched SDRAM at 0x30700000..0x3073FFFF (256 KB; ICACHE starts at 0x30780000).
 *
 * v3.1 Fix & Upgrade over v3.0:
 *   - Factory SAVI_PROC_TASK deletes itself (vTaskDelete(NULL) @ 0x1001f4a8) whenever no .savi
 *     is playing. v3.1 spawns a dedicated persistent TOMX_LCD FreeRTOS task (2048-word stack,
 *     prio 24) on demand when live LCD mode activates, with pipelined double-buffering
 *     (FREE / READY / DECODING) so SPI reception and hardware JPEG decode run in parallel!
 *
 * Capabilities (EXT_FEATURES = 0x7F):
 *   [M1] 0x4530 setBrigthness(0..100) live hardware PWM (no SD-NAND write, true 0% screen-off)
 *   [M1] .mot compiler 1022-halfword unlock (uxtb -> uxth)
 *   [M1+] SPI 0x5361 ('Sa'): PING, SET_BRI, SET_MOUTH, SET_EAR, COMBO, SET_VOL(hw DAC, 0..100), TELEMETRY
 *   [M3+] SPI 0x5362 ('Sb'): Real-time SNAUD01 Speaker PCM streaming (8..48kHz 16-bit mono)
 *                            + upgraded wide-swing hardware lip-sync (65..235, speed 10)
 *   [M3+] SPI 0x5363 ('Sc'): Real-time SNAUD01 Onboard Microphone PCM capture (16kHz 16-bit mono)
 *                            + opportunistic DMA drain on every SPI packet (zero-drop during video!)
 *   [M2]  SPI 0x5364 ('Sd'): Zero-SD-wear Real-Time Dual-LCD Live Frame Streaming!
 *                            - Pipelined double-buffered 64KB SDRAM JPEG -> hw JPEG decode -> ST7735S!
 *                            - Direct RGB565 Solid Dual-Eye Fill & Arbitrary Rect Blit!
 */

/* Verified factory function pointers (CPU runtime address | 1 for Thumb) */
typedef uint32_t (*fn_u32_void_t)(void);
typedef uint32_t (*fn_u32_u32_t)(uint32_t);
typedef uint32_t (*fn_u32_ptr_t)(void *);
typedef void     (*fn_void_u32_t)(uint32_t);
typedef void     (*fn_void_ptr_t)(void *);
typedef void     (*fn_void_u32_u32_t)(uint32_t, uint32_t);
typedef void     (*fn_void_ptr_u32_t)(void *, uint32_t);
typedef int32_t  (*fn_xtask_create_t)(
    void (*pxTaskCode)(void *),
    const char *pcName,
    uint16_t usStackDepth,
    void *pvParameters,
    uint32_t uxPriority,
    void **pxCreatedTask
);

#define FN_GET_TICK          ((fn_u32_void_t)0x10020A8Du)     /* xTaskGetTickCount */
#define FN_XTASK_CREATE      ((fn_xtask_create_t)0x10020A0Du) /* xTaskCreate */
#define FN_VTASK_DELAY       ((fn_void_u32_t)0x1001F4E9u)     /* vTaskDelay(ticks) */
#define FN_VTASK_DELAY_UNTIL ((fn_void_ptr_u32_t)0x1001F545u) /* vTaskDelayUntil(prev, inc) */
#define FN_LCD_PWM_SET_DUTY  ((fn_void_u32_t)0x10015FD9u)     /* lcd_pwm_set_duty(0..100) */
#define FN_CODEC_SET_VOL     ((fn_void_u32_t)0x1000CDF9u)     /* SNAUD01 hw analog DAC volume (0..100, 0=mute) */
#define FN_MOUTH_MOVE        ((fn_void_u32_u32_t)0x1000995Du) /* mouth_move(pwm 65..235, speed 1..15) */
#define FN_EAR_MOVE          ((fn_void_u32_t)0x1000CE7Du)     /* ear_move(1=low, 2=mid, 3=high) */
#define FN_MIC_DMA_POS       ((fn_u32_u32_t)0x10006565u)      /* I2S RX DMA pos */
#define FN_SPK_DMA_POS       ((fn_u32_u32_t)0x10006589u)      /* I2S TX DMA pos */
#define FN_CODEC_START       ((fn_u32_u32_t)0x1000674Du)      /* DMA enable */
#define FN_CODEC_STOP        ((fn_u32_u32_t)0x1000675Bu)      /* DMA disable */
#define FN_CODEC_TX_INIT     ((fn_u32_ptr_t)0x10008535u)      /* SNAUD01 DAC+I2S TX init */
#define FN_AUDIO_FIRST_INIT  ((fn_u32_void_t)0x10015B05u)     /* iAudioCodecFirstInit */
#define FN_JPEG_DISPLAY      ((fn_void_ptr_u32_t)0x10015C7Du) /* hw JPEG decode (256x128) -> RGB565 -> LCD swap */
#define FN_FB_SWAP           ((fn_void_ptr_t)0x1001ECBDu)     /* triple-buffer producer swap(&fb_write_ptr) */

/* Verified factory SDRAM / SRAM globals */
#define REG_AUD_BASE         0x30000088u
#define REG_AUD_TASK_RUN     (*(volatile uint8_t  *)(REG_AUD_BASE + 0x00u))
#define REG_AUD_ACTIVE_CNT   (*(volatile uint8_t  *)(REG_AUD_BASE + 0x01u))
#define REG_AUD_CFG_PTR      ((volatile uint8_t   *)(REG_AUD_BASE + 0x04u))
#define REG_AUD_SPK_CH       (*(volatile uint8_t  *)(REG_AUD_BASE + 0x06u))
#define REG_AUD_DMA_BUF      (*(volatile int16_t **)(REG_AUD_BASE + 0x64u))
#define REG_AUD_CODEC_START  (*(volatile uint8_t  *)(REG_AUD_BASE + 0x68u))

#define REG_SAVI_STATE       (*(volatile uint8_t  *)0x30000134u) /* 0=idle, 1=playing, 2=stop/close */
#define REG_FB_WRITE_PTR_ADR 0x30000144u                         /* uint16_t* write framebuffer (256x128 RGB565) */
#define REG_FB_WRITE_PTR     (*(volatile uint16_t **)REG_FB_WRITE_PTR_ADR)
#define REG_SAVI_HANDLE      (*(volatile uint32_t *)0x30000158u) /* TaskHandle_t of SAVI_PROC_TASK (0 when exited) */
#define REG_SAVI_REPEAT      (*(volatile uint8_t  *)0x3000015Du)

#define REG_MIC_DMA_BUF      (*(volatile int16_t **)0x18029580u) /* 1920B SRAM DMA buf */
#define REG_MIC_CH           (*(volatile uint8_t  *)0x18029584u) /* ch=0 */

#define REG_BATT_CV          (*(volatile uint16_t *)0x300001F4u)
#define REG_CUR_VOLUME       (*(volatile uint8_t  *)0x30000240u)
#define REG_CUR_BRIGHTNESS   (*(volatile uint8_t  *)0x30000241u)
#define REG_SPI_BUF_PTR      (*(volatile uint8_t **)0x3000025Cu)
#define REG_SPI_RX_LEN       (*(volatile uint16_t *)0x30000260u)
#define REG_SPI_PKT_TYPE     (*(volatile uint16_t *)0x30000262u)
#define REG_SPI_TX_LEN       (*(volatile uint16_t *)0x30000266u)

/* SPI Custom Packet IDs */
#define PKT_TOM_EXT          0x5361u  /* 'Sa' Core control (bri/mouth/ear/vol/telemetry) */
#define PKT_TOM_SPK          0x5362u  /* 'Sb' Speaker real-time PCM stream */
#define PKT_TOM_MIC          0x5363u  /* 'Sc' Microphone real-time PCM stream */
#define PKT_TOM_LCD          0x5364u  /* 'Sd' Dual-LCD live JPEG / RGB565 frame stream */

#define EXT_VER_MAJOR        3u
#define EXT_VER_MINOR        1u
/* bit0=LivePWM, bit1=Mot1022, bit2=MouthPWM, bit3=SpkPCM, bit4=MicPCM, bit5=LiveLCD, bit6=LiveVol */
#define EXT_FEATURES         0x7Fu

/* Untouched SDRAM workspace (0x30700000..0x3073FFFF = 256 KB; ICACHE starts at 0x30780000) */
#define TOMX_STATE_ADDR      0x30700000u
#define TOMX_SPK_RING_ADDR   0x30700100u
#define TOMX_MIC_RING_ADDR   0x30710100u
#define TOMX_LCD_BUF0_ADDR   0x30720000u  /* 64 KB, 64B-aligned */
#define TOMX_LCD_BUF1_ADDR   0x30730000u  /* 64 KB, 64B-aligned */
#define TOMX_LCD_BUF_MAX     65536u
#define TOMX_STATE_MAGIC     0x544F4D34u  /* "TOM4" (v3.1 struct layout) */

#define SPK_RING_SAMPLES     32768u /* 64 KB = 2.048s @ 16kHz */
#define SPK_RING_MASK        (SPK_RING_SAMPLES - 1u)
#define MIC_RING_SAMPLES     16384u /* 32 KB = 1.024s @ 16kHz */
#define MIC_RING_MASK        (MIC_RING_SAMPLES - 1u)

#define SPK_DMA_SAMPLES      4096u  /* 8192 B inside 9216 B SRAM DMA buf */
#define SPK_DMA_MASK         (SPK_DMA_SAMPLES - 1u)
#define SPK_DMA_TARGET_LEAD  1280u  /* 80ms hardware DMA buffer lead */
#define MIC_DMA_SAMPLES      960u   /* 1920 B existing SRAM DMA buf (60ms @ 16kHz) */

/* Pipelined double-buffer slot states */
#define LCD_BUF_FREE         0u
#define LCD_BUF_READY        1u
#define LCD_BUF_DECODING     2u

typedef struct {
    uint32_t magic;
    uint32_t tick_count;
    uint32_t video_ticks;

    /* Speaker SPSC state */
    volatile uint32_t spk_wpos;
    volatile uint32_t spk_rpos;
    volatile uint16_t spk_req_rate;
    volatile uint8_t  spk_req;           /* 0=none, 1=start, 2=stop */
    volatile uint8_t  spk_lip_sync;      /* 1=auto drive wide jaw from PCM amplitude */
    volatile uint8_t  spk_active;
    volatile uint8_t  spk_lip_div;
    volatile uint16_t spk_dma_wpos;
    volatile uint16_t spk_silence_ticks;
    volatile uint16_t spk_underruns;
    volatile uint32_t spk_total_samples;
    volatile uint8_t  spk_last_init_rc;
    volatile uint8_t  spk_mouth_open;
    uint16_t          _pad0;

    /* Microphone SPSC state */
    volatile uint32_t mic_wpos;
    volatile uint32_t mic_rpos;
    volatile uint8_t  mic_req;           /* 0=none, 1=start, 2=stop */
    volatile uint8_t  mic_active;
    volatile uint16_t mic_dma_rpos;
    volatile uint32_t mic_total_samples;
    volatile uint16_t mic_peak_abs;
    uint16_t          _pad1;

    /* Dual-LCD Live Streaming Pipelined Double-Buffer (SPI -> TOMX_LCD task) */
    volatile uint8_t  lcd_live_mode;     /* 0=normal SAVI, 1=live stream holds LCD */
    volatile uint8_t  lcd_wr_idx;        /* 0 or 1: buffer SPI is filling */
    volatile uint8_t  lcd_buf_state[2];  /* 0=FREE, 1=READY, 2=DECODING */
    volatile uint8_t  lcd_buf_type[2];   /* 1=JPEG 256x128, 2=SolidFill, 3=RGB565 Rect */
    volatile uint8_t  lcd_latest_idx;    /* 0 or 1: newest ready buffer */
    volatile uint8_t  lcd_task_spawned;  /* 0=not yet, 1=spawn attempted */
    volatile int8_t   lcd_task_rc;       /* xTaskCreate return value (1=pdPASS) */
    uint8_t           _pad2[3];
    volatile uint32_t lcd_task_handle;   /* FreeRTOS TaskHandle_t of TOMX_LCD */
    volatile uint32_t lcd_wr_offset;     /* byte offset in active SPI write buffer */
    volatile uint32_t lcd_buf_len[2];    /* committed payload length per buffer */
    volatile uint16_t lcd_fill_left[2];
    volatile uint16_t lcd_fill_right[2];
    volatile uint16_t lcd_rect_x[2];
    volatile uint16_t lcd_rect_y[2];
    volatile uint16_t lcd_rect_w[2];
    volatile uint16_t lcd_rect_h[2];
    volatile uint32_t lcd_frames_shown;
    volatile uint32_t lcd_frames_dropped;
} tomx_state_t;

static inline tomx_state_t *get_state(void) {
    tomx_state_t *st = (tomx_state_t *)TOMX_STATE_ADDR;
    if (st->magic != TOMX_STATE_MAGIC) {
        volatile uint32_t *p = (volatile uint32_t *)TOMX_STATE_ADDR;
        for (uint32_t i = 0; i < (sizeof(tomx_state_t) / 4u); ++i) {
            p[i] = 0u;
        }
        st->spk_req_rate = 16000u;
        st->magic = TOMX_STATE_MAGIC;
    }
    return st;
}

static inline uint8_t *get_lcd_buf(uint8_t idx) {
    return (idx == 0u) ? (uint8_t *)TOMX_LCD_BUF0_ADDR : (uint8_t *)TOMX_LCD_BUF1_ADDR;
}

static inline uint32_t irq_save(void) {
    uint32_t primask;
    __asm__ volatile ("mrs %0, primask\ncpsid i" : "=r"(primask) :: "memory");
    return primask;
}

static inline void irq_restore(uint32_t primask) {
    __asm__ volatile ("msr primask, %0" :: "r"(primask) : "memory");
}

static uint8_t clamp_u8(uint8_t v, uint8_t lo, uint8_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* ==================== [M1] Live Hardware PWM Brightness ==================== */
__attribute__((section(".ext_set_bri"), noinline))
void tom_ext_set_brightness(int32_t val) {
    if (val < 0) val = 0;
    if (val > 100) val = 100;
    REG_CUR_BRIGHTNESS = (uint8_t)val;
    FN_LCD_PWM_SET_DUTY((uint32_t)val);
}

/* ==================== [M3] Speaker & Mic DMA Engines ==================== */
static void spk_hw_stop(tomx_state_t *st) {
    uint8_t ch = REG_AUD_SPK_CH;
    int16_t *dma_buf = (int16_t *)REG_AUD_DMA_BUF;
    if (dma_buf) {
        for (uint32_t i = 0; i < SPK_DMA_SAMPLES; ++i) {
            dma_buf[i] = 0;
        }
    }
    FN_CODEC_STOP((uint32_t)ch);
    REG_AUD_CODEC_START = 0u;
    st->spk_active = 0u;
    st->spk_silence_ticks = 0u;
    if (st->spk_mouth_open) {
        FN_MOUTH_MOVE(235u, 10u);
        st->spk_mouth_open = 0u;
    }
}

static void spk_hw_start(tomx_state_t *st) {
    if (REG_AUD_ACTIVE_CNT != 0u || REG_AUD_TASK_RUN != 0u) {
        return;
    }
    int16_t *dma_buf = (int16_t *)REG_AUD_DMA_BUF;
    if (!dma_buf) {
        FN_AUDIO_FIRST_INIT();
        dma_buf = (int16_t *)REG_AUD_DMA_BUF;
        if (!dma_buf) {
            st->spk_last_init_rc = 0xFEu;
            st->spk_req = 0u;
            return;
        }
    }

    for (uint32_t i = 0; i < SPK_DMA_SAMPLES; ++i) {
        dma_buf[i] = 0;
    }

    uint32_t rate = (uint32_t)st->spk_req_rate;
    if (rate < 8000u || rate > 48000u) rate = 16000u;

    volatile uint8_t *cfg = REG_AUD_CFG_PTR;
    *(volatile uint32_t *)(cfg + 20u) = (uint32_t)dma_buf;
    *(volatile uint16_t *)(cfg + 24u) = (uint16_t)SPK_DMA_SAMPLES;
    *(volatile uint32_t *)(cfg + 36u) = rate;
    *(volatile uint8_t  *)(cfg + 92u) = 1u; /* mono */

    uint32_t rc = FN_CODEC_TX_INIT((void *)cfg);
    st->spk_last_init_rc = (uint8_t)rc;
    if (rc != 0u) {
        st->spk_req = 0u;
        return;
    }

    REG_AUD_CODEC_START = 1u;
    uint32_t hw = FN_SPK_DMA_POS((uint32_t)REG_AUD_SPK_CH) & SPK_DMA_MASK;
    st->spk_dma_wpos = (uint16_t)((hw + 640u) & SPK_DMA_MASK);
    st->spk_silence_ticks = 0u;
    st->spk_lip_div = 0u;
    st->spk_active = 1u;
    st->spk_req = 0u;
}

static void spk_tick_10ms(tomx_state_t *st) {
    if (st->spk_req == 2u) {
        st->spk_rpos = st->spk_wpos;
        if (st->spk_active) spk_hw_stop(st);
        st->spk_req = 0u;
        return;
    }

    if (st->spk_active && (REG_AUD_ACTIVE_CNT != 0u || REG_AUD_TASK_RUN != 0u)) {
        st->spk_active = 0u;
        st->spk_rpos = st->spk_wpos;
        return;
    }

    if (st->spk_req == 1u && !st->spk_active) {
        spk_hw_start(st);
    }

    if (!st->spk_active) return;

    int16_t *dma_buf = (int16_t *)REG_AUD_DMA_BUF;
    if (!dma_buf) {
        spk_hw_stop(st);
        return;
    }

    uint32_t hw = FN_SPK_DMA_POS((uint32_t)REG_AUD_SPK_CH) & SPK_DMA_MASK;
    uint32_t dw = (uint32_t)st->spk_dma_wpos;
    uint32_t queued = (dw - hw) & SPK_DMA_MASK;

    if (queued > 2560u) {
        dw = (hw + 480u) & SPK_DMA_MASK;
        queued = 480u;
        st->spk_underruns++;
    }

    uint32_t need = (queued < SPK_DMA_TARGET_LEAD) ? (SPK_DMA_TARGET_LEAD - queued) : 0u;
    int16_t *ring = (int16_t *)TOMX_SPK_RING_ADDR;
    uint32_t rpos = st->spk_rpos;
    uint32_t wpos = st->spk_wpos;
    uint32_t avail = wpos - rpos;
    if (avail > SPK_RING_SAMPLES) {
        rpos = wpos - SPK_RING_SAMPLES;
        avail = SPK_RING_SAMPLES;
    }

    uint32_t copied = 0u;
    uint32_t abs_sum = 0u;
    while (copied < need && copied < avail) {
        int16_t s = ring[rpos & SPK_RING_MASK];
        dma_buf[dw] = s;
        dw = (dw + 1u) & SPK_DMA_MASK;
        rpos++;
        copied++;
        int32_t a = (s < 0) ? -((int32_t)s) : (int32_t)s;
        abs_sum += (uint32_t)a;
    }
    st->spk_rpos = rpos;
    st->spk_total_samples += copied;

    uint32_t pad = need - copied;
    while (pad--) {
        dma_buf[dw] = 0;
        dw = (dw + 1u) & SPK_DMA_MASK;
    }
    st->spk_dma_wpos = (uint16_t)dw;

    if (copied > 0u) {
        st->spk_silence_ticks = 0u;
        if (st->spk_lip_sync) {
            st->spk_lip_div++;
            if (st->spk_lip_div >= 4u) { /* ~44ms snappy wide jaw updates */
                st->spk_lip_div = 0u;
                uint32_t avg = abs_sum / copied;
                /* Upgraded wide expressive swing: full 65..235 at factory speed 10! */
                uint32_t pwm = 235u;
                if (avg > 280u) {
                    uint32_t open = (avg - 280u) / 14u;
                    if (open > 170u) open = 170u;
                    pwm = 235u - open;
                    st->spk_mouth_open = 1u;
                } else {
                    st->spk_mouth_open = 0u;
                }
                FN_MOUTH_MOVE(pwm, 10u);
            }
        }
    } else {
        st->spk_silence_ticks++;
        if (st->spk_silence_ticks == 8u && st->spk_mouth_open) {
            FN_MOUTH_MOVE(235u, 10u);
            st->spk_mouth_open = 0u;
        }
        if (st->spk_silence_ticks >= 32u) {
            spk_hw_stop(st);
        }
    }
}

/*
 * Lock-safe mic DMA drainer: called from both 10ms tick and SPI handlers.
 */
static void mic_drain_dma(tomx_state_t *st) {
    if (!st->mic_active) return;
    int16_t *mic_dma = (int16_t *)REG_MIC_DMA_BUF;
    if (!mic_dma) return;

    uint32_t pm = irq_save();

    uint8_t mic_ch = REG_MIC_CH;
    uint32_t hw = FN_MIC_DMA_POS((uint32_t)mic_ch) % MIC_DMA_SAMPLES;
    uint32_t r = (uint32_t)st->mic_dma_rpos;
    if (hw != r) {
        uint32_t n = (hw >= r) ? (hw - r) : (MIC_DMA_SAMPLES - r + hw);
        int16_t *ring = (int16_t *)TOMX_MIC_RING_ADDR;
        uint32_t w = st->mic_wpos;
        uint16_t peak = 0u;
        for (uint32_t i = 0; i < n; ++i) {
            int16_t s = mic_dma[r];
            r++;
            if (r >= MIC_DMA_SAMPLES) r = 0u;
            ring[w & MIC_RING_MASK] = s;
            w++;
            int32_t a = (s < 0) ? -((int32_t)s) : (int32_t)s;
            if ((uint16_t)a > peak) peak = (uint16_t)a;
        }
        st->mic_dma_rpos = (uint16_t)r;
        st->mic_wpos = w;
        st->mic_total_samples += n;
        st->mic_peak_abs = peak;
    }

    irq_restore(pm);
}

static void mic_tick_10ms(tomx_state_t *st) {
    if (st->mic_req == 2u) {
        st->mic_active = 0u;
        st->mic_req = 0u;
        return;
    }

    int16_t *mic_dma = (int16_t *)REG_MIC_DMA_BUF;
    uint8_t mic_ch = REG_MIC_CH;

    if (st->mic_req == 1u) {
        if (mic_dma) {
            FN_CODEC_START((uint32_t)mic_ch);
            st->mic_dma_rpos = (uint16_t)(FN_MIC_DMA_POS((uint32_t)mic_ch) % MIC_DMA_SAMPLES);
            st->mic_wpos = 0u;
            st->mic_rpos = 0u;
            st->mic_peak_abs = 0u;
            st->mic_active = 1u;
        }
        st->mic_req = 0u;
    }

    mic_drain_dma(st);
}

/* ==================== [M2] Dedicated Persistent TOMX_LCD Task ==================== */
/*
 * Runs at prio 24 (just below SAVI_PROC_TASK prio 25) with 2048-word stack.
 * Lazily spawned once on first live-LCD request from tom_ext_tick_10ms().
 * Never touches framebuffer/JPEG hardware while SAVI_PROC_TASK is alive.
 */
static void tom_ext_lcd_task(void *arg) {
    (void)arg;
    for (;;) {
        tomx_state_t *st = get_state();
        st->video_ticks++;

        if (!st->lcd_live_mode) {
            FN_VTASK_DELAY(15u);
            continue;
        }

        /* Cleanly let any running SAVI_PROC_TASK close its file and vTaskDelete itself first */
        if (REG_SAVI_HANDLE != 0u || REG_SAVI_STATE != 0u) {
            REG_SAVI_REPEAT = 0u;
            if (REG_SAVI_STATE == 1u) {
                REG_SAVI_STATE = 2u;
            }
            FN_VTASK_DELAY(4u);
            continue;
        }

        /* Claim newest READY buffer atomically */
        uint8_t ridx = 0xFFu;
        uint32_t pm = irq_save();
        uint8_t pref = st->lcd_latest_idx & 1u;
        if (st->lcd_buf_state[pref] == LCD_BUF_READY) {
            ridx = pref;
            st->lcd_buf_state[ridx] = LCD_BUF_DECODING;
        } else if (st->lcd_buf_state[pref ^ 1u] == LCD_BUF_READY) {
            ridx = pref ^ 1u;
            st->lcd_buf_state[ridx] = LCD_BUF_DECODING;
        }
        irq_restore(pm);

        if (ridx != 0xFFu) {
            uint8_t ftype = st->lcd_buf_type[ridx];
            uint32_t rlen = st->lcd_buf_len[ridx];
            uint8_t *rbuf = get_lcd_buf(ridx);

            if (ftype == 1u) {
                /* Hardware JPEG decode (256x128 Baseline YUV420) -> RGB565 -> Triple-Buffer LCD Swap! */
                if (rlen >= 64u && rlen <= TOMX_LCD_BUF_MAX &&
                    rbuf[0] == 0xFFu && rbuf[1] == 0xD8u) {
                    FN_JPEG_DISPLAY((void *)rbuf, rlen);
                    st->lcd_frames_shown++;
                } else {
                    st->lcd_frames_dropped++;
                }
            } else if (ftype == 2u) {
                /* Instant zero-bandwidth Dual-Eye Solid RGB565 Fill */
                uint16_t *fb = (uint16_t *)REG_FB_WRITE_PTR;
                if (fb) {
                    uint16_t cl = st->lcd_fill_left[ridx];
                    uint16_t cr = st->lcd_fill_right[ridx];
                    for (uint32_t y = 0; y < 128u; ++y) {
                        uint16_t *row = fb + y * 256u;
                        for (uint32_t x = 0; x < 128u; ++x) row[x] = cl;
                        for (uint32_t x = 128u; x < 256u; ++x) row[x] = cr;
                    }
                    FN_FB_SWAP((void *)REG_FB_WRITE_PTR_ADR);
                    st->lcd_frames_shown++;
                }
            } else if (ftype == 3u) {
                /* Direct RGB565 Rectangle Blit into 256x128 dual framebuffer */
                uint16_t *fb = (uint16_t *)REG_FB_WRITE_PTR;
                uint32_t rx = st->lcd_rect_x[ridx];
                uint32_t ry = st->lcd_rect_y[ridx];
                uint32_t rw = st->lcd_rect_w[ridx];
                uint32_t rh = st->lcd_rect_h[ridx];
                if (fb && rx < 256u && ry < 128u && rw > 0u && rh > 0u) {
                    if (rx + rw > 256u) rw = 256u - rx;
                    if (ry + rh > 128u) rh = 128u - ry;
                    uint32_t max_px = rlen >> 1;
                    const uint16_t *src = (const uint16_t *)rbuf;
                    uint32_t si = 0u;
                    for (uint32_t y = 0; y < rh && si < max_px; ++y) {
                        uint16_t *dst = fb + (ry + y) * 256u + rx;
                        for (uint32_t x = 0; x < rw && si < max_px; ++x) {
                            dst[x] = src[si++];
                        }
                    }
                    FN_FB_SWAP((void *)REG_FB_WRITE_PTR_ADR);
                    st->lcd_frames_shown++;
                }
            }

            pm = irq_save();
            st->lcd_buf_state[ridx] = LCD_BUF_FREE;
            irq_restore(pm);

            /* Brief 1-tick yield so SPI/audio tasks stay responsive, then check next pipelined frame! */
            FN_VTASK_DELAY(1u);
        } else {
            FN_VTASK_DELAY(2u);
        }
    }
}

/*
 * Hooked at Core 0 main loop dis 0x1d980 (CPU 0x1000d980): replaces `bl xTaskGetTickCount`.
 */
__attribute__((noinline))
uint32_t tom_ext_tick_10ms(void) {
    uint32_t tick = FN_GET_TICK();
    tomx_state_t *st = get_state();
    st->tick_count++;
    spk_tick_10ms(st);
    mic_tick_10ms(st);

    /* Lazily spawn dedicated TOMX_LCD task the first time live LCD mode is requested */
    if (st->lcd_live_mode && !st->lcd_task_spawned) {
        st->lcd_task_spawned = 1u;
        void *h = (void *)0;
        int32_t rc = FN_XTASK_CREATE(tom_ext_lcd_task, "TOMX_LCD", 2048u, (void *)0, 24u, &h);
        st->lcd_task_rc = (int8_t)rc;
        st->lcd_task_handle = (uint32_t)h;
    }
    return tick;
}

/*
 * Hooked at SAVI_PROC_TASK loop dis 0x1f4b2 (CPU 0x1001f4b2): replaces `bl vTaskDelayUntil`.
 * Ensures any active .savi yields the LCD immediately when live mode starts.
 */
__attribute__((noinline))
void tom_ext_video_hook(void *prev_tick_ptr, uint32_t delay_ticks) {
    tomx_state_t *st = get_state();
    if (st->lcd_live_mode && REG_SAVI_STATE == 1u) {
        REG_SAVI_REPEAT = 0u;
        REG_SAVI_STATE = 2u;
        FN_VTASK_DELAY(1u);
        return;
    }
    if (delay_ticks == 0u) delay_ticks = 1u;
    FN_VTASK_DELAY_UNTIL(prev_tick_ptr, delay_ticks);
}

/* ==================== SPI Packet Handlers (0x5361 / 0x5362 / 0x5363 / 0x5364) ==================== */
static void write_hdr4(uint8_t *buf, uint8_t c3, uint8_t sub, uint8_t status) {
    buf[0] = 'T';
    buf[1] = 'O';
    buf[2] = 'M';
    buf[3] = c3;
    buf[4] = EXT_VER_MAJOR;
    buf[5] = EXT_VER_MINOR;
    buf[6] = sub;
    buf[7] = status;
}

static void handle_pkt_ext(uint8_t *buf, uint16_t rx_len, uint16_t tx_len) {
    tomx_state_t *st = get_state();
    if (!buf || rx_len < 1u) {
        if (buf && tx_len >= 8u) write_hdr4(buf, 'X', 0xFFu, 0u);
        return;
    }

    uint8_t sub = buf[0];
    uint8_t p1  = (rx_len >= 2u) ? buf[1] : 0u;
    uint8_t p2  = (rx_len >= 3u) ? buf[2] : 0u;
    uint8_t p3  = (rx_len >= 4u) ? buf[3] : 0u;
    uint8_t p4  = (rx_len >= 5u) ? buf[4] : 0u;
    uint8_t status = 1u;
    uint8_t out_a = 0u, out_b = 0u;

    switch (sub) {
        case 0x00u: /* PING */
            out_a = REG_CUR_VOLUME;
            out_b = st->lcd_live_mode;
            break;
        case 0x01u: { /* SET_BRI */
            uint8_t bri = clamp_u8(p1, 0u, 100u);
            REG_CUR_BRIGHTNESS = bri;
            FN_LCD_PWM_SET_DUTY((uint32_t)bri);
            out_a = bri;
            break;
        }
        case 0x02u: { /* SET_MOUTH */
            uint8_t pwm = clamp_u8(p1, 65u, 235u);
            uint8_t spd = (rx_len >= 3u && p2 > 0u) ? clamp_u8(p2, 1u, 15u) : 10u;
            FN_MOUTH_MOVE((uint32_t)pwm, (uint32_t)spd);
            out_a = pwm;
            out_b = spd;
            break;
        }
        case 0x03u: { /* SET_EAR (1=low, 2=mid, 3=high) */
            uint8_t pos = clamp_u8(p1, 1u, 3u);
            FN_EAR_MOVE((uint32_t)pos);
            out_a = pos;
            break;
        }
        case 0x04u: { /* COMBO */
            if (p1 != 0xFFu) {
                uint8_t bri = clamp_u8(p1, 0u, 100u);
                REG_CUR_BRIGHTNESS = bri;
                FN_LCD_PWM_SET_DUTY((uint32_t)bri);
            }
            if (p2 != 0xFFu) {
                uint8_t pwm = clamp_u8(p2, 65u, 235u);
                uint8_t spd = (p3 != 0xFFu && p3 > 0u) ? clamp_u8(p3, 1u, 15u) : 10u;
                FN_MOUTH_MOVE((uint32_t)pwm, (uint32_t)spd);
            }
            if (p4 >= 1u && p4 <= 3u) {
                FN_EAR_MOVE((uint32_t)p4);
            }
            out_a = REG_CUR_BRIGHTNESS;
            out_b = p4;
            break;
        }
        case 0x05u: { /* SET_VOL (hardware SNAUD01 analog DAC volume 0..100, ZERO SD write!) */
            uint8_t vol = clamp_u8(p1, 0u, 100u);
            REG_CUR_VOLUME = vol;
            FN_CODEC_SET_VOL((uint32_t)vol);
            out_a = vol;
            break;
        }
        case 0x06u: { /* GET_TELEMETRY */
            if (tx_len >= 32u) {
                write_hdr4(buf, 'X', sub, 1u);
                buf[8]  = EXT_FEATURES;
                buf[9]  = REG_CUR_BRIGHTNESS;
                buf[10] = REG_CUR_VOLUME;
                buf[11] = st->lcd_live_mode;
                buf[12] = REG_SAVI_STATE;
                buf[13] = (uint8_t)(REG_BATT_CV & 0xFFu);
                buf[14] = (uint8_t)((REG_BATT_CV >> 8) & 0xFFu);
                buf[15] = (uint8_t)((st->spk_active ? 1u : 0u) |
                                    (st->mic_active ? 2u : 0u) |
                                    (st->lcd_task_handle ? 4u : 0u));
                uint32_t fs = st->lcd_frames_shown;
                uint32_t fd = st->lcd_frames_dropped;
                uint32_t tc = st->tick_count;
                uint32_t vt = st->video_ticks;
                buf[16] = (uint8_t)(fs & 0xFFu); buf[17] = (uint8_t)((fs >> 8) & 0xFFu);
                buf[18] = (uint8_t)((fs >> 16) & 0xFFu); buf[19] = (uint8_t)((fs >> 24) & 0xFFu);
                buf[20] = (uint8_t)(fd & 0xFFu); buf[21] = (uint8_t)((fd >> 8) & 0xFFu);
                buf[22] = (uint8_t)(st->spk_underruns & 0xFFu); buf[23] = (uint8_t)((st->spk_underruns >> 8) & 0xFFu);
                buf[24] = (uint8_t)(tc & 0xFFu); buf[25] = (uint8_t)((tc >> 8) & 0xFFu);
                buf[26] = (uint8_t)((tc >> 16) & 0xFFu); buf[27] = (uint8_t)((tc >> 24) & 0xFFu);
                buf[28] = (uint8_t)(vt & 0xFFu); buf[29] = (uint8_t)((vt >> 8) & 0xFFu);
                buf[30] = (uint8_t)((vt >> 16) & 0xFFu); buf[31] = (uint8_t)((vt >> 24) & 0xFFu);
            }
            return;
        }
        default:
            status = 0u;
            break;
    }

    if (tx_len >= 16u) {
        uint16_t batt = REG_BATT_CV;
        write_hdr4(buf, 'X', sub, status);
        buf[8]  = EXT_FEATURES;
        buf[9]  = out_a;
        buf[10] = out_b;
        buf[11] = REG_CUR_BRIGHTNESS;
        buf[12] = REG_CUR_VOLUME;
        buf[13] = (uint8_t)(batt & 0xFFu);
        buf[14] = (uint8_t)((batt >> 8) & 0xFFu);
        buf[15] = st->lcd_live_mode;
    }
}

static void handle_pkt_spk(uint8_t *buf, uint16_t rx_len, uint16_t tx_len) {
    tomx_state_t *st = get_state();
    mic_drain_dma(st);
    if (!buf || rx_len < 1u) {
        if (buf && tx_len >= 8u) write_hdr4(buf, 'S', 0xFFu, 0u);
        return;
    }

    uint8_t sub = buf[0];
    uint8_t status = 1u;

    if (sub == 0x01u) { /* START */
        uint16_t rate = 16000u;
        if (rx_len >= 3u) {
            rate = (uint16_t)buf[1] | ((uint16_t)buf[2] << 8);
            if (rate < 8000u || rate > 48000u) rate = 16000u;
        }
        st->spk_req_rate = rate;
        st->spk_lip_sync = (rx_len >= 4u) ? (buf[3] ? 1u : 0u) : 1u;
        st->spk_wpos = 0u;
        st->spk_rpos = 0u;
        st->spk_underruns = 0u;
        st->spk_req = 1u;
    } else if (sub == 0x02u) { /* PUSH_PCM */
        if (rx_len >= 4u) {
            uint8_t flags = buf[1];
            uint32_t n_samp = (uint32_t)(rx_len - 2u) >> 1;
            int16_t *ring = (int16_t *)TOMX_SPK_RING_ADDR;
            uint32_t w = st->spk_wpos;
            uint32_t r = st->spk_rpos;
            uint32_t free_s = SPK_RING_SAMPLES - (w - r);
            if (free_s > SPK_RING_SAMPLES) free_s = SPK_RING_SAMPLES;
            if (n_samp > free_s) n_samp = free_s;

            const uint8_t *src = buf + 2u;
            for (uint32_t i = 0; i < n_samp; ++i) {
                int16_t s = (int16_t)((uint16_t)src[i * 2u] | ((uint16_t)src[i * 2u + 1u] << 8));
                ring[w & SPK_RING_MASK] = s;
                w++;
            }
            st->spk_wpos = w;
            st->spk_lip_sync = (flags & 0x02u) ? 1u : 0u;
            if ((flags & 0x01u) && !st->spk_active && st->spk_req == 0u) {
                st->spk_req = 1u;
            }
        } else {
            status = 0u;
        }
    } else if (sub == 0x03u) { /* STOP */
        st->spk_req = 2u;
    } else if (sub != 0x00u) {
        status = 0u;
    }

    if (tx_len >= 16u) {
        uint32_t used = st->spk_wpos - st->spk_rpos;
        if (used > SPK_RING_SAMPLES) used = SPK_RING_SAMPLES;
        uint32_t free_s = SPK_RING_SAMPLES - used;
        write_hdr4(buf, 'S', sub, status);
        buf[8]  = st->spk_active;
        buf[9]  = st->spk_last_init_rc;
        buf[10] = REG_AUD_ACTIVE_CNT;
        buf[11] = REG_AUD_TASK_RUN;
        buf[12] = (uint8_t)(free_s & 0xFFu);
        buf[13] = (uint8_t)((free_s >> 8) & 0xFFu);
        buf[14] = (uint8_t)(used & 0xFFu);
        buf[15] = (uint8_t)((used >> 8) & 0xFFu);
        if (tx_len >= 24u) {
            uint16_t ur = st->spk_underruns;
            uint16_t tc = (uint16_t)(st->tick_count & 0xFFFFu);
            buf[16] = REG_AUD_SPK_CH;
            buf[17] = REG_AUD_CODEC_START;
            buf[18] = (uint8_t)(ur & 0xFFu);
            buf[19] = (uint8_t)((ur >> 8) & 0xFFu);
            buf[20] = (uint8_t)(tc & 0xFFu);
            buf[21] = (uint8_t)((tc >> 8) & 0xFFu);
            buf[22] = (uint8_t)(st->spk_req_rate & 0xFFu);
            buf[23] = (uint8_t)((st->spk_req_rate >> 8) & 0xFFu);
        }
    }
}

static void handle_pkt_mic(uint8_t *buf, uint16_t rx_len, uint16_t tx_len) {
    tomx_state_t *st = get_state();
    mic_drain_dma(st);
    if (!buf || rx_len < 1u) {
        if (buf && tx_len >= 8u) write_hdr4(buf, 'M', 0xFFu, 0u);
        return;
    }

    uint8_t sub = buf[0];
    uint8_t status = 1u;

    if (sub == 0x01u) {
        st->mic_req = 1u;
    } else if (sub == 0x03u) {
        st->mic_req = 2u;
    } else if (sub == 0x02u) {
        uint16_t max_req = 640u;
        if (rx_len >= 3u) {
            max_req = (uint16_t)buf[1] | ((uint16_t)buf[2] << 8);
        }
        uint16_t tx_cap_samples = (tx_len > 16u) ? (uint16_t)((tx_len - 16u) >> 1) : 0u;
        if (max_req > tx_cap_samples) max_req = tx_cap_samples;

        uint32_t w = st->mic_wpos;
        uint32_t r = st->mic_rpos;
        if (w - r > MIC_RING_SAMPLES) {
            r = w - MIC_RING_SAMPLES;
        }
        uint32_t avail = w - r;
        uint32_t take = (avail < max_req) ? avail : max_req;

        int16_t *ring = (int16_t *)TOMX_MIC_RING_ADDR;
        uint8_t *dst = buf + 16u;
        for (uint32_t i = 0; i < take; ++i) {
            int16_t s = ring[r & MIC_RING_MASK];
            dst[i * 2u]      = (uint8_t)(s & 0xFF);
            dst[i * 2u + 1u] = (uint8_t)((s >> 8) & 0xFF);
            r++;
        }
        st->mic_rpos = r;
        uint16_t remain = (uint16_t)(w - r);
        uint16_t peak = st->mic_peak_abs;

        if (tx_len >= 16u) {
            write_hdr4(buf, 'M', sub, status);
            buf[8]  = st->mic_active;
            buf[9]  = REG_MIC_CH;
            buf[10] = (uint8_t)(take & 0xFFu);
            buf[11] = (uint8_t)((take >> 8) & 0xFFu);
            buf[12] = (uint8_t)(remain & 0xFFu);
            buf[13] = (uint8_t)((remain >> 8) & 0xFFu);
            buf[14] = (uint8_t)(peak & 0xFFu);
            buf[15] = (uint8_t)((peak >> 8) & 0xFFu);
        }
        return;
    } else if (sub != 0x00u) {
        status = 0u;
    }

    if (tx_len >= 16u) {
        uint32_t avail = st->mic_wpos - st->mic_rpos;
        if (avail > MIC_RING_SAMPLES) avail = MIC_RING_SAMPLES;
        uint16_t hw = (REG_MIC_DMA_BUF) ? (uint16_t)(FN_MIC_DMA_POS((uint32_t)REG_MIC_CH) % MIC_DMA_SAMPLES) : 0xFFFFu;
        uint16_t peak = st->mic_peak_abs;
        write_hdr4(buf, 'M', sub, status);
        buf[8]  = st->mic_active;
        buf[9]  = REG_MIC_CH;
        buf[10] = (uint8_t)(avail & 0xFFu);
        buf[11] = (uint8_t)((avail >> 8) & 0xFFu);
        buf[12] = (uint8_t)(hw & 0xFFu);
        buf[13] = (uint8_t)((hw >> 8) & 0xFFu);
        buf[14] = (uint8_t)(peak & 0xFFu);
        buf[15] = (uint8_t)((peak >> 8) & 0xFFu);
    }
}

/* Acquire a safe writable buffer index (FREE preferred, else reclaim stale READY) */
static uint8_t lcd_acquire_wr_buf(tomx_state_t *st) {
    uint8_t chosen = 0xFFu;
    uint32_t pm = irq_save();
    if (st->lcd_buf_state[0] == LCD_BUF_FREE) {
        chosen = 0u;
    } else if (st->lcd_buf_state[1] == LCD_BUF_FREE) {
        chosen = 1u;
    } else if (st->lcd_buf_state[0] == LCD_BUF_READY) {
        st->lcd_buf_state[0] = LCD_BUF_FREE;
        st->lcd_frames_dropped++;
        chosen = 0u;
    } else if (st->lcd_buf_state[1] == LCD_BUF_READY) {
        st->lcd_buf_state[1] = LCD_BUF_FREE;
        st->lcd_frames_dropped++;
        chosen = 1u;
    }
    irq_restore(pm);
    return chosen;
}

static void handle_pkt_lcd(uint8_t *buf, uint16_t rx_len, uint16_t tx_len) {
    tomx_state_t *st = get_state();
    mic_drain_dma(st);
    if (!buf || rx_len < 1u) {
        if (buf && tx_len >= 8u) write_hdr4(buf, 'L', 0xFFu, 0u);
        return;
    }

    uint8_t sub = buf[0];
    uint8_t status = 1u;

    if (sub == 0x01u) { /* MODE: [1] = 1(enter live), 0(exit live -> resume SAVI) */
        uint8_t en = (rx_len >= 2u && buf[1] != 0u) ? 1u : 0u;
        st->lcd_live_mode = en;
        st->lcd_wr_offset = 0u;
        if (!en) {
            uint32_t pm = irq_save();
            if (st->lcd_buf_state[0] == LCD_BUF_READY) st->lcd_buf_state[0] = LCD_BUF_FREE;
            if (st->lcd_buf_state[1] == LCD_BUF_READY) st->lcd_buf_state[1] = LCD_BUF_FREE;
            irq_restore(pm);
        }
    } else if (sub == 0x02u) { /* JPEG_CHUNK: [1]=flags(b0=START,b1=COMMIT), [2..3]=u16 clen, [4..]=data */
        if (rx_len >= 4u) {
            uint8_t flags = buf[1];
            uint16_t clen = (uint16_t)buf[2] | ((uint16_t)buf[3] << 8);
            if ((uint32_t)clen + 4u > (uint32_t)rx_len) {
                clen = (uint16_t)(rx_len - 4u);
            }
            if (flags & 0x01u) {
                uint8_t w = lcd_acquire_wr_buf(st);
                if (w != 0xFFu) {
                    st->lcd_wr_idx = w;
                    st->lcd_wr_offset = 0u;
                } else {
                    status = 0u;
                }
            }
            uint8_t widx = st->lcd_wr_idx & 1u;
            if (status == 1u && st->lcd_buf_state[widx] == LCD_BUF_FREE) {
                uint8_t *wbuf = get_lcd_buf(widx);
                uint32_t off = st->lcd_wr_offset;
                if (off + clen <= TOMX_LCD_BUF_MAX) {
                    const uint8_t *src = buf + 4u;
                    for (uint32_t i = 0; i < clen; ++i) {
                        wbuf[off + i] = src[i];
                    }
                    off += clen;
                    st->lcd_wr_offset = off;
                } else {
                    status = 0u;
                }
                if ((flags & 0x02u) && status == 1u) {
                    if (off >= 64u && wbuf[0] == 0xFFu && wbuf[1] == 0xD8u) {
                        uint32_t pm = irq_save();
                        st->lcd_buf_len[widx] = off;
                        st->lcd_buf_type[widx] = 1u;
                        st->lcd_buf_state[widx] = LCD_BUF_READY;
                        st->lcd_latest_idx = widx;
                        st->lcd_live_mode = 1u;
                        st->lcd_wr_offset = 0u;
                        irq_restore(pm);
                    } else {
                        st->lcd_frames_dropped++;
                        st->lcd_wr_offset = 0u;
                    }
                }
            } else {
                status = 0u;
            }
        } else {
            status = 0u;
        }
    } else if (sub == 0x03u) { /* SOLID_FILL: [1..2]=left_rgb565, [3..4]=right_rgb565 */
        if (rx_len >= 5u) {
            uint8_t widx = lcd_acquire_wr_buf(st);
            if (widx != 0xFFu) {
                uint32_t pm = irq_save();
                st->lcd_fill_left[widx]  = (uint16_t)buf[1] | ((uint16_t)buf[2] << 8);
                st->lcd_fill_right[widx] = (uint16_t)buf[3] | ((uint16_t)buf[4] << 8);
                st->lcd_buf_len[widx] = 4u;
                st->lcd_buf_type[widx] = 2u;
                st->lcd_buf_state[widx] = LCD_BUF_READY;
                st->lcd_latest_idx = widx;
                st->lcd_live_mode = 1u;
                irq_restore(pm);
            } else {
                status = 0u;
            }
        } else {
            status = 0u;
        }
    } else if (sub == 0x04u) { /* RGB565_RECT: [1]=flags(b0=START,b1=COMMIT), [2..3]=clen, [4..11]=x,y,w,h (when START), data */
        if (rx_len >= 4u) {
            uint8_t flags = buf[1];
            uint16_t clen = (uint16_t)buf[2] | ((uint16_t)buf[3] << 8);
            uint32_t hdr = 4u;
            if (flags & 0x01u) {
                if (rx_len < 12u) {
                    status = 0u;
                } else {
                    uint8_t w = lcd_acquire_wr_buf(st);
                    if (w != 0xFFu) {
                        st->lcd_wr_idx = w;
                        st->lcd_rect_x[w] = (uint16_t)buf[4]  | ((uint16_t)buf[5]  << 8);
                        st->lcd_rect_y[w] = (uint16_t)buf[6]  | ((uint16_t)buf[7]  << 8);
                        st->lcd_rect_w[w] = (uint16_t)buf[8]  | ((uint16_t)buf[9]  << 8);
                        st->lcd_rect_h[w] = (uint16_t)buf[10] | ((uint16_t)buf[11] << 8);
                        st->lcd_wr_offset = 0u;
                        hdr = 12u;
                    } else {
                        status = 0u;
                    }
                }
            }
            uint8_t widx = st->lcd_wr_idx & 1u;
            if (status == 1u && st->lcd_buf_state[widx] == LCD_BUF_FREE) {
                if ((uint32_t)clen + hdr > (uint32_t)rx_len) {
                    clen = (uint16_t)(rx_len - hdr);
                }
                uint8_t *wbuf = get_lcd_buf(widx);
                uint32_t off = st->lcd_wr_offset;
                if (off + clen <= TOMX_LCD_BUF_MAX) {
                    const uint8_t *src = buf + hdr;
                    for (uint32_t i = 0; i < clen; ++i) {
                        wbuf[off + i] = src[i];
                    }
                    off += clen;
                    st->lcd_wr_offset = off;
                } else {
                    status = 0u;
                }
                if ((flags & 0x02u) && status == 1u) {
                    if (off >= 2u) {
                        uint32_t pm = irq_save();
                        st->lcd_buf_len[widx] = off;
                        st->lcd_buf_type[widx] = 3u;
                        st->lcd_buf_state[widx] = LCD_BUF_READY;
                        st->lcd_latest_idx = widx;
                        st->lcd_live_mode = 1u;
                        st->lcd_wr_offset = 0u;
                        irq_restore(pm);
                    } else {
                        st->lcd_frames_dropped++;
                        st->lcd_wr_offset = 0u;
                    }
                }
            } else {
                status = 0u;
            }
        } else {
            status = 0u;
        }
    } else if (sub != 0x00u) {
        status = 0u;
    }

    if (tx_len >= 16u) {
        uint16_t fs = (uint16_t)(st->lcd_frames_shown & 0xFFFFu);
        uint16_t fd = (uint16_t)(st->lcd_frames_dropped & 0xFFFFu);
        uint16_t vt = (uint16_t)(st->video_ticks & 0xFFFFu);
        uint8_t st_bits = (uint8_t)((st->lcd_buf_state[0] & 3u) |
                                    ((st->lcd_buf_state[1] & 3u) << 2) |
                                    ((REG_SAVI_STATE & 3u) << 4) |
                                    (st->lcd_task_handle ? 0x40u : 0u));
        write_hdr4(buf, 'L', sub, status);
        buf[8]  = st->lcd_live_mode;
        buf[9]  = st_bits;
        buf[10] = (uint8_t)(fs & 0xFFu);
        buf[11] = (uint8_t)((fs >> 8) & 0xFFu);
        buf[12] = (uint8_t)(fd & 0xFFu);
        buf[13] = (uint8_t)((fd >> 8) & 0xFFu);
        buf[14] = (uint8_t)(vt & 0xFFu);
        buf[15] = (uint8_t)((vt >> 8) & 0xFFu);
    }
}

/*
 * Hooked at spi_dispatch entry dis 0x145c4 (CPU 0x100045c4).
 */
__attribute__((noinline))
uint32_t tom_ext_spi_hook(void) {
    uint16_t pkt_type = REG_SPI_PKT_TYPE;
    if (pkt_type < PKT_TOM_EXT || pkt_type > PKT_TOM_LCD) {
        return (uint32_t)pkt_type;
    }

    uint8_t *buf = (uint8_t *)REG_SPI_BUF_PTR;
    uint16_t rx_len = REG_SPI_RX_LEN;
    uint16_t tx_len = REG_SPI_TX_LEN;

    if (pkt_type == PKT_TOM_EXT) {
        handle_pkt_ext(buf, rx_len, tx_len);
    } else if (pkt_type == PKT_TOM_SPK) {
        handle_pkt_spk(buf, rx_len, tx_len);
    } else if (pkt_type == PKT_TOM_MIC) {
        handle_pkt_mic(buf, rx_len, tx_len);
    } else {
        handle_pkt_lcd(buf, rx_len, tx_len);
    }
    return 0u;
}
