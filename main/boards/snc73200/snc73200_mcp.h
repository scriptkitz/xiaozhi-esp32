#ifndef SNC73200_MCP_H
#define SNC73200_MCP_H

// 注册板级 MCP 工具（self.snc73200.*）：复读机、待机表盘、双屏文字/二维码、
// 唱歌眼、眼睛皮肤、亮度等。需在 Application::Initialize() 注册通用工具前后均可调用。
void Snc73200RegisterMcpTools();

#endif  // SNC73200_MCP_H
