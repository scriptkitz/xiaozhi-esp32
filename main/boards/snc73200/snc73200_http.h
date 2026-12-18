#ifndef SNC73200_HTTP_H
#define SNC73200_HTTP_H

#include <atomic>
#include <cstdint>

// 手动 LCD 保持（照片投屏 / 纯色填充）：true 时 TomIdleFace 不自动进入待机表盘。
extern std::atomic<bool> g_snc_manual_lcd_hold;

// 启动板载 HTTP 服务（端口 8080，X-Tom-Token 头或 ?k= 鉴权）：
//   GET  /api/status
//   GET  /api/cmd?cmd=IDLE_FACE:SHOW|REPEATER:START|...
//   GET  /api/lcd/solid?l=<hex565>&r=<hex565>
//   POST /api/lcd/jpeg     （body = 256x128 baseline JPEG，64..64999B）
//   GET  /api/lcd/exit
//   GET  /api/qr
//   POST /api/qr?slot=1..3&label=...&both=0&show=1   （body = QR 内容 1..200B，或 clear=1）
//   POST /api/upload?name=xxx.(savi|mp3|mot)        （<=1.5MB，raw 或 multipart）
void Snc73200HttpInit();
const char* Snc73200HttpToken();

// 显示已保存的用户二维码槽（1..3；传 0 = 第一个可用槽）。成功返回 true。
bool Snc73200ShowQrSlot(int slot_1based);

// 准备进入 LCD live 直控（关闭对话/复读机、退出表盘/信息屏、置 manual hold）。
bool Snc73200PrepareLcdLive();
// 显示左右两个 RGB565 纯色（先调用 Snc73200PrepareLcdLive 或内部自处理）。
bool Snc73200PushLcdSolid(uint16_t left, uint16_t right);
// 退出 live 直控并清除 manual hold（恢复原厂/待机眼睛）。
void Snc73200ExitLcdLive();

#endif  // SNC73200_HTTP_H
