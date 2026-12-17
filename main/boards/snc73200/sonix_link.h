/**
 * sonix_link.h - ESP32 <-> Sonix SNC73200 SPI 链路（从机端）
 *
 * 逆向自原厂固件 (factory_0x10000.bin, ESP32) + snc73200 dump 双向对照，
 * 2026-12-15 逐个命令复核后重写。直接放进 ESP-IDF 工程（含 xiaozhi-esp32）可用。
 *
 * 重要：总线角色是 **73200 = SPI 主机（提供 SCLK/CS），ESP32 = SPI 从机**。
 *   原厂 ESP32 用的是 esp-idf 的 spi_slave 驱动（spi_slave.c: spi_slave_transmit）。
 *   引脚（ESP32 视角，spi_bus_config_t / slave config）：
 *     MOSI = GPIO23  （从机数据入，接 73200 的 MOSI/DO）
 *     MISO = GPIO19  （从机数据出，接 73200 的 MISO/DI）
 *     SCLK = GPIO18  （从机时钟入，由 73200 主机输出）
 *     CS   = GPIO5   （从机片选入，由 73200 主机输出；spi_slave_interface_config_t.spics_io_num=5）
 *     REQ  = GPIO4   （从机 -> 73200 的“有帧待发”握手，输出、低有效）
 *
 *   事务节奏也由 73200 掌握：
 *     - ESP32 把一帧放进从机缓冲（spi_slave_queue_trans）后把 REQ 拉低；
 *     - 73200 主循环（约 10ms 一次）读到自己的握手脚为低才发起一次 SPI 事务
 *       （**不存在 500ms 冷却**：0x60093918 的 500 tick 比较只置标志、不拦帧，TomOne-V27 同底包实机验证）；
 *     - 73200 先读 8 字节帧头 + align4(plen) 字节 payload，dispatch 处理完再写回
 *       align4(reply_len) 字节；ESP32 结束后把 REQ 拉高。
 *   所以本文件的 sonix_xfer() 是阻塞的：等 73200 来“取件”+“回件”，正常 10~30ms。
 *   为防止 73200 掉时钟/离线时任务永久挂死，get_trans_result 有界等待 1000ms（照 TomOne-V27 U4），
 *   超时后保留 in-flight 标记，下一次事务前先 reap 旧事务（见 sonix_link_is_down()）。
 *
 * 帧格式（73200 主机视角，小端）：
 *   AA 55 | plen(u16) | cmd(u16) | rlen(u16) | payload[plen]   (magic 字 0x55AA LE)
 *     - plen 最大 0x4070（73200 会截断），payload 从 buf[0] 起（帧头被第二次读覆盖）
 *     - rlen 是 ESP32 期望的回包长度，73200 把它当初始 reply_len：
 *         0x80  普通命令
 *         0x7F8 0x4533 / 0x4534 / 0x4541 / 0x4542（分块拉取类）
 *     - 73200 读 payload 按 4 字节向上对齐；写回包也按 4 字节向上对齐
 *       => 回包在 rx + 8 + plen + pad 处，pad = (4 - plen%4) % 4；
 *          一次事务 ESP32 端长度写成 (8 + plen + rlen) 字节（原厂写法），
 *          能拿到的有效回包字节 = rlen - pad。
 *
 * 典型用法：
 *
 *     sonix_link_init();
 *     sonix_start_tasks();          // 心跳/下行收包任务
 *
 *     sonix_say("hello");           // 同步，说完才返回（阻塞，正常 10~30ms 一次事务）
 *     sonix_animate("WAKE", 1, 0);
 *     sonix_play_effect("ding");
 *     const char *word = sonix_listen_for("hello|hi", 10);
 *
 *     // 打了 flash_svc 补丁后，可直接把数据写进 0x600F0000 起的 960KB 槽外区
 *     sonix_flash_load(0x600F0000, lua_bin, lua_len);
 */
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ *
 * 硬件配置（可改）
 * ------------------------------------------------------------------ */
#ifndef SONIX_PIN_MOSI
#define SONIX_PIN_MOSI   23
#endif
#ifndef SONIX_PIN_MISO
#define SONIX_PIN_MISO   19
#endif
#ifndef SONIX_PIN_SCLK
#define SONIX_PIN_SCLK   18
#endif
/* 从机片选输入（73200 主机 CS 输出） */
#ifndef SONIX_PIN_CS
#define SONIX_PIN_CS     5
#endif
/* 从机 -> 73200 的“有帧待发”握手输出（低有效） */
#ifndef SONIX_PIN_REQ
#define SONIX_PIN_REQ    4
#endif
#ifndef SONIX_SPI_HOST
#include <hal/spi_types.h>
#define SONIX_SPI_HOST   SPI2_HOST   /* ESP32 上 SPI2_HOST = HSPI */
#endif

/* JS 命令行的固定 payload 长度（原厂写死 0x80） */
#define SONIX_CMD_MAX   0x80
/* 分块拉取时回包长度（原厂 0x7F8；有效数据 = rlen-2 = 0x7F6，原厂只消费 0x7EE） */
#define SONIX_BLOCK_MAX 0x7F8
/* 单帧 payload 上限。73200 侧截断到 0x4070；这里限制 0x2000 是为了把
 * 从机 DMA 收发缓冲压在 ~20KB（原厂用 tx/rx 重叠缓冲省内存） */
#define SONIX_PLEN_MAX  0x2000
/* 73200 硬限制：单帧 payload 0x4070；0x4088 是原厂对总长的上限（wifi 已连时） */
#define SONIX_HW_PLEN_MAX 0x4070

/* SPI 事务有界等待（照 TomOne-V27 U4）：queue/reap 100ms，取结果 1000ms。
 * 73200 掉时钟时不再用 portMAX_DELAY 永久卡死；超时后由下一次事务自动 reap。 */
#ifndef SONIX_SPI_QUEUE_TIMEOUT_MS
#define SONIX_SPI_QUEUE_TIMEOUT_MS 100
#endif
#ifndef SONIX_SPI_REAP_TIMEOUT_MS
#define SONIX_SPI_REAP_TIMEOUT_MS  100
#endif
#ifndef SONIX_SPI_XFER_TIMEOUT_MS
#define SONIX_SPI_XFER_TIMEOUT_MS  1000
#endif

/* ------------------------------------------------------------------ *
 * 命令字（2026-12-15 对 73200 SpiCommandDispatch @ 0x600255C0 复核）
 *
 * 73200 的 SpiCommandDispatch 只认这 15 个请求命令：
 *   0x4529 0x4530 0x4533 0x4534 0x4540 0x4541 0x4542
 *   0x5330 0x5331 0x5332 0x5340 0x5341 0x5342 0x5353 0x5354
 *
 * 不是请求命令、但会从 73200 回包/通知里出现的：
 *   0x4532  0x4529 的应答码（32 45 + u32 长度 + 64 字节名）
 *   0x6464  73200 -> ESP32 的恢复出厂通知（负载 64 64 DE AD）
 *   0x4550..0x4553  注入的 flash_svc 应答码（见 flash_write_cmd.md）
 *
 * JS 文本命令全部走 cmd=0x4530，payload = "槽号数字 + 命令文本"（plen 固定 0x80），
 * 例如 "0say(hello)"。不是 cmd=slot！
 * ------------------------------------------------------------------ */
#define SONIX_CMD_RUN_SCRIPT    0x4529  /* 上行：按事件名取/执行脚本；回包 0x4532 */
#define SONIX_CMD_ACTIVITY      0x4530  /* 上行：执行文本命令；下行：<ch><text> / 状态回包 */
#define SONIX_CMD_SCRIPT_INFO   0x4532  /* 下行：脚本元信息（0x4529 应答 / 心跳搭车） */
#define SONIX_CMD_SCRIPT_CHUNK  0x4533  /* 上行：拉脚本分块 {u32 offset,u32 len} -> 回 0x4533+文本 */
#define SONIX_CMD_SCRIPT_END    0x4534  /* 上行：脚本结束 {0,0} -> 回 0x4534 + u32 字节和 */
#define SONIX_CMD_CONTENT_INFO  0x4540  /* 下行：内容文件信息（getContentFile 应答） */
#define SONIX_CMD_CONTENT_CHUNK 0x4541  /* 上行：拉内容分块 {u32 offset,u32 len} -> 回 0x4541+数据 */
#define SONIX_CMD_CONTENT_END   0x4542  /* 上行：内容回读结束 {0,0} -> 回 0x4542 + u32 字节和 */
#define SONIX_CMD_FILE_BEGIN    0x5330  /* 上行：文件接收开始（payload=文件名） */
#define SONIX_CMD_FILE_DATA     0x5331  /* 上行：文件数据块 */
#define SONIX_CMD_FILE_END      0x5332  /* 上行：文件结束（payload=u32 逐字节和） */
#define SONIX_CMD_FW_BEGIN      0x5340  /* 上行：固件包开始（payload=xxx.sfw 文件名） */
#define SONIX_CMD_FW_DATA       0x5341  /* 上行：固件包数据块（首块前 4 字节=长度头 H） */
#define SONIX_CMD_FW_END        0x5342  /* 上行：固件包结束（payload=u32 逐字节和） */
#define SONIX_CMD_HEARTBEAT     0x5353  /* 上行：心跳/状态轮询（8 字节） */
#define SONIX_CMD_MISC          0x5354  /* 上行：ESP ready 通知（73200 置 0x30000232=1，打印 "0x5354 received"；TomOne-V27 启动时发） */
#define SONIX_CMD_FACTORY_RESET 0x6464  /* 下行通知：恢复出厂设置（64 64 DE AD） */

/* 注入的槽外 flash 读写命令（需 B 槽打 flash_svc 补丁，见 flash_write_cmd.md） */
#define SONIX_CMD_FLASH_BEGIN   0x4560  /* {u32 magic,u32 addr,u32 len} -> 50 45 <status> */
#define SONIX_CMD_FLASH_DATA    0x4561  /* {u32 addr,data...} -> 51 45 <status><written u32> */
#define SONIX_CMD_FLASH_END     0x4562  /* {u32 addr,u32 len,u32 sum32} -> 52 45 <status> */
#define SONIX_CMD_FLASH_READ    0x4563  /* {u32 addr,u32 len<=1024} -> 53 45 <data...> */
#define SONIX_CMD_FLASH_INFO    0x4564  /* (无 payload) -> 54 45 <ver u16><area_start u32><area_len u32><max_chunk u16><rsv u16> */
#define SONIX_FLASH_MAGIC       0x464C5348u  /* "FLSH" */

/* ------------------------------------------------------------------ *
 * 事件回调
 * ------------------------------------------------------------------ */
typedef struct {
    /** 收到 0x4530 下行：ch = 0/1（ASCII 槽号 - '0'），text = 命令文本（以 0 结尾） */
    void (*on_activity)(int ch, const char *text);
    /** 收到 0x6464：请自行擦 NVS 并重启 */
    void (*on_factory_reset)(void);
    /** 心跳应答 +15 == 1：73200 侧提示有更新（原厂会调 TryStartUpdateTask） */
    void (*on_update_available)(void);
} sonix_callbacks_t;

/** 注册回调（可选，必须在 sonix_link_init 之后、start_tasks 之前）。 */
void sonix_set_callbacks(const sonix_callbacks_t *cbs);

/* ------------------------------------------------------------------ *
 * 生命周期
 * ------------------------------------------------------------------ */
esp_err_t sonix_link_init(void);
void      sonix_start_tasks(void);
/** 暂停/恢复 SPI 访问（递归锁；同一任务内可嵌套）。 */
void      sonix_lock(void);
void      sonix_unlock(void);
/** 最近一次 SPI 事务是否处于超时/队列失败状态（链路 down）。
 *  1000ms 有界等待失败后置 true；之后成功收到回包或成功 reap 旧事务时清除。 */
bool      sonix_link_is_down(void);

/* ------------------------------------------------------------------ *
 * 原子事务（底层，一般不用直接调）
 *
 *   cmd     命令字（文本命令固定 0x4530，不是 slot）
 *   payload 发送数据（可为 NULL）；73200 内部缓冲里 payload 从 buf[0] 起
 *   plen    发送长度（<= SONIX_PLEN_MAX）
 *   rlen    期望回包长度：0x80（普通）或 0x7F8（0x4533/34/41/42）；写进帧头 rlen 字段
 *   reply   接收缓冲（可为 NULL），拿到的内容含开头的 u16 回包 cmd，长度 = *reply_len
 *           = rlen - pad。注意部分命令回包码与请求码不同，且个别命令没有标准头
 *           （0x5340/0x5342 回 01 00 00 00 / 00 00 00 00），见各封装实现。
 * 一次从机事务缓冲长度 = 8 + plen + rlen 字节；本函数内部串行、递归锁保护。
 * ------------------------------------------------------------------ */
esp_err_t sonix_xfer(uint16_t cmd, const void *payload, uint16_t plen,
                     void *reply, uint16_t rlen, uint16_t *reply_len);

/* ------------------------------------------------------------------ *
 * JS 文本命令（cmd=0x4530 / slot 通道）
 *
 * 全部是同步调用，内部阻塞到 73200 回状态字。
 * 回包格式：30 45 <slot> <u32 value> 00
 *   状态字 = (char)value（rep[3]）：'1' 成功，'0' 失败，
 *   listenComplete 的 'z'(0x7a) = 仍在听，'0' = 超时，'1'..'n' = 命中第 n 个词。
 * 返回 0 = 成功，-1 = 失败/超时。
 * ------------------------------------------------------------------ */
int sonix_send_text(int slot, const char *text);

int sonix_say(const char *name);
int sonix_animate(const char *name, int loop, float delay_sec);
int sonix_queue_animation(const char *name, int loop, float delay_sec);
int sonix_next(const char *name);
int sonix_stop_animation(void);
int sonix_wait_animation_complete(void);   /* 轮询 animComplete() */
int sonix_play_effect(const char *name);
int sonix_play_background_effect(const char *name);
int sonix_stop_background_effects(void);
int sonix_wait_background_effects(void);
int sonix_wait_for_user(void);
int sonix_standby(void);
int sonix_set_volume(int v);
int sonix_get_volume(void);                 /* 返回 0..100（原厂 JS 把 0..10 乘 10） */
int sonix_set_brightness(int v);            /* 73200 命令名表里拼写是 setBrigthness，内部已用正确拼写 */
int sonix_get_brightness(void);             /* getBrigthness()，返回 0..10 */
int sonix_can_interrupt_activity(int id);
int sonix_resume_after_interruption(void);  /* 73200 命令表无此名，回 '0'（返回 -1） */
int sonix_install_firmware_upgrade(void);   /* 73200 命令表无此名，回 '0'（返回 -1） */
int sonix_store_int(const char *key, int v);
int sonix_store_string(const char *key, const char *v);
int sonix_get_int(const char *key);

/**
 * 阻塞式语音识别。
 * @param words   候选词，用 '|' 分隔，例如 "hello|hi|hey"
 * @param timeout 超时秒数
 * @return 命中的词（指向静态缓冲，下次调用会覆盖）；超时返回 "<timeout>"；
 *         通信失败/返回值越界返回 NULL。
 */
const char *sonix_listen_for(const char *words, int timeout);

/* ------------------------------------------------------------------ *
 * 主动发起的流程
 * ------------------------------------------------------------------ */

/** 触发 73200 执行一段活动（slot 1 发 startActivity(handle)）。 */
int sonix_start_activity(const char *handle);

/** 用文本命令 getContentFile(name)（slot 1）请求 73200 回读一个内容文件。
 *  73200 的回包 cmd=0x4540（rep[2..5]=size，rep[6..]=path），随后本函数同步发
 *  0x4541 分块拉取 + 0x4542 校验，最后回调 on_content_file。
 *  成功返回 0；文件不存在/为空/读失败返回 -1。 */
int sonix_get_content_file(const char *name);

/** 同 sonix_get_content_file()（保留旧名；0x4540 不能当请求直接发）。 */
int sonix_request_content(const char *name);

/** 直接发 0x4529 按事件名请求脚本（payload = 事件名 C 串，≤63 字符 + 0）。
 *  同步完成：0x4529 -> 回 0x4532（u32 长度 + 64 字节名；长度 0x30 表示脚本不存在）
 *  -> 0x4533 分块 -> 0x4534 收尾，最后回调 on_script(name, source)。成功返回 0。 */
int sonix_request_script(const char *name);

/** 把一份文件写进 73200 的存储（0x5330/0x5331/0x5332）。
 *  名字直接给最终名（不含 "ym_z" 前缀，73200 自己加）；长度 1..64。
 *  0x5332 payload = u32 逐字节累加和；回包 0x5332 data[0]==1 才成功。 */
esp_err_t sonix_push_file(const char *name, const uint8_t *data, size_t len);

/** 把一份槽镜像 .sfw 推给 73200（0x5340/0x5341/0x5342）。
 *  sfw 给**纯槽镜像**（从槽头 0x60080000 起、到 region 末尾，如 0x33444 字节）。
 *  本函数按 73200 首块长度头规则组装线流：[LE32(len)][sfw][LE32(V)]，其中
 *    V = sum_bytes(sfw) + sum4(LE32(len))（mod 2^32）
 *  0x5342 payload = 全部线流字节的逐字节和 = V + sum4(V)。
 *  73200 校验通过后会把末尾 4 字节改写为 sum_bytes(sfw)、rename 成
 *  6:sonixfw/update.sfw、写 6:boot.bot 并复位刷 B 槽。成功返回 ESP_OK。
 *  注意 name 必须以 ".sfw" 结尾且长度 ≤64。 */
esp_err_t sonix_push_firmware(const char *name, const uint8_t *sfw, size_t len);

/** 通知 73200 "ESP ready"（0x5354 + 8 字节心跳负载）；启动时发一次即可（TomOne-V27 同款）。 */
int sonix_send_esp_ready(void);

/** 上报更新进度（updateStatus(n)，n 0..8）。 */
int sonix_update_status(int step);

/** 上报 Wi-Fi 状态（wifiStatus(n)，n 0..2）。 */
int sonix_wifi_status(int state);

/* ------------------------------------------------------------------ *
 * 槽外 flash 读写（0x4560–0x4563，需要 73200 B 槽打过 flash_svc 补丁）
 *
 * 地址范围：0x600F0000–0x601DFFFF（960KB，全 FF，不参与槽 CRC）。
 * status: 0 成功 / 1 参数非法 / 2 擦写失败 / 3 求和校验不符。
 * 注意：BEGIN 要擦除整段（4KB 扇区），分块限制 0x2000；每次事务有界等待 1000ms。
 * ------------------------------------------------------------------ */
esp_err_t sonix_flash_begin(uint32_t addr, uint32_t len);
/** 写一块：addr 4 字节对齐、len 为 4 的倍数，内部按 0x2000 分块。 */
esp_err_t sonix_flash_write(uint32_t addr, const uint8_t *data, size_t len);
/** 收尾校验：word_sum 是 32 位小端字累加和（不是字节和），读回后比对。 */
esp_err_t sonix_flash_end(uint32_t addr, uint32_t len, uint32_t word_sum);
/** 读回：addr 任意（按字节读），len ≤ 1024。 */
esp_err_t sonix_flash_read(uint32_t addr, void *out, size_t len);
/** 便捷：begin + 分块 write + end，自动把尾部补 0xFF 到 4 字节并算 word sum。 */
esp_err_t sonix_flash_load(uint32_t addr, const uint8_t *data, size_t len);
/** 探活/能力查询（flash_svc v2 0x4564）：确认补丁在位并拿区域范围。 */
typedef struct {
    uint16_t version;       /**< flash_svc 版本（当前 2） */
    uint32_t area_start;    /**< 允许写的区域起点 0x600F0000 */
    uint32_t area_len;      /**< 区域长度 0xF0000（960KB） */
    uint16_t max_chunk;     /**< 0x4561 单块上限 0x2000 */
} sonix_flash_info_t;
esp_err_t sonix_flash_info(sonix_flash_info_t *out);

/* ------------------------------------------------------------------ *
 * 收到的内容文件（0x4540 流程）
 * ------------------------------------------------------------------ */
typedef void (*sonix_file_cb_t)(const char *path, const uint8_t *data, size_t len, bool ok);
void sonix_set_content_file_callback(sonix_file_cb_t cb);

/* ------------------------------------------------------------------ *
 * 脚本（0x4532 流程）
 *
 * 原厂把脚本拼成 "function smarttoyMain() {  " + body + "  } smarttoyMain();"
 * 再交给 Duktape 执行。如果你不跑 JS，可以只注册回调拿到原始文本。
 * ------------------------------------------------------------------ */
typedef void (*sonix_script_cb_t)(const char *name, const char *source);
void sonix_set_script_callback(sonix_script_cb_t cb);

/* ------------------------------------------------------------------ *
 * 音频桥（0x4580 AUDIO_XFER / 0x4581 AUDIO_CTRL）
 *
 * 需要 73200 侧注入 audio_svc（inject/audio_svc.c，直控 SNAUD01、16k 双向）；
 * **不需要去冷却补丁**（原厂不存在 500ms 事务冷却，见 esp32_sonix_protocol.md）。
 * 未注入 audio_svc 时 0x4580/0x4581 会得到无效回包，上层应按降级处理（静音）。
 *
 * 0x4580 请求 payload（plen = 8 + dlen，dlen 为 4 的倍数且 <= 4096）：
 *   +0 u16 seq | +2 u16 dlen | +4 u16 flags | +6 u16 rsv | +8 ddata...
 * 0x4580 回包（rlen 固定填 8 + 4096 = 4104，有效长度按头里的 ulen）：
 *   +0 u16 cmd(0x4580) | +2 u16 seq | +4 u16 ulen | +6 u16 status | +8 udata...
 *   ddata = s16le mono @16000（下行 TTS）；udata = s16le mono @16000（上行 MIC）。
 *   status: bit0 OUT_RUN, bit1 OUT_UNDERRUN, bit2 MIC_OVERFLOW,
 *           bit3 OUT_DROP, bit4 MIC_STALE, bits8..15 下行环水位(已用/256)。
 *
 * 0x4581 请求 payload（plen=4）：u16 op（1 START / 2 STOP / 3 QUERY）, u16 arg。
 * 0x4581 回包（rlen=28，实际 26 字节 + 2 字节对齐填充）：
 *   +0 u16 cmd(0x4581) | +2 u16 op | +4 u16 result | +6 u16 mic_fill
 *   +8 u16 out_fill | +10 u32 mic_blocks | +14 u32 mic_drops
 *   +18 u32 out_drops | +22 u32 underruns
 * ------------------------------------------------------------------ */
#define SONIX_CMD_AUDIO_XFER    0x4580
#define SONIX_CMD_AUDIO_CTRL    0x4581
#define SONIX_AUDIO_FRAME_MAX   4096
#define SONIX_AUDIO_IN_RATE     16000
#define SONIX_AUDIO_OUT_RATE    16000

#define SONIX_AUDIO_FLAG_STREAM_ON   (1u << 0)
#define SONIX_AUDIO_FLAG_FLUSH_OUT   (1u << 1)
#define SONIX_AUDIO_FLAG_MUTE_MIC    (1u << 2)
#define SONIX_AUDIO_FLAG_GREEDY_MIC  (1u << 3)

#define SONIX_AUDIO_CTRL_START  1
#define SONIX_AUDIO_CTRL_STOP   2
#define SONIX_AUDIO_CTRL_QUERY  3

typedef struct {
    uint16_t op;
    uint16_t result;
    uint16_t mic_fill;
    uint16_t out_fill;
    uint32_t mic_blocks;
    uint32_t mic_drops;
    uint32_t out_drops;
    uint32_t underruns;
} sonix_audio_stat_t;

/** 一次双工事务：发 down[0..dlen)（可为 NULL/0），同时取回最多 max_up 字节上行 PCM。
 *  dlen 必须是 4 的倍数（<=4096）；max_up <= 4096。成功返回 ESP_OK，
 *  实际上行字节数写入 *ulen，73200 状态位写入 *status（可为 NULL）。 */
esp_err_t sonix_audio_xfer(uint16_t seq, uint16_t flags,
                           const void *down, uint16_t dlen,
                           void *up, uint16_t max_up, uint16_t *ulen, uint16_t *status);

/** 音频服务控制/查询（op: START/STOP/QUERY）。st 可为 NULL。 */
esp_err_t sonix_audio_ctrl(uint16_t op, uint16_t arg, sonix_audio_stat_t *st);

#ifdef __cplusplus
}
#endif
