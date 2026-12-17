/**
 * smarttoy_socket.h - 原厂 Socket.IO（Engine.IO v4 over WebSocket）客户端
 *
 * 对应原厂 RunSocketIoLoop / HandleAppMessage / GetSocketIoJoined：
 *   wss://smarttoy-api.humanprogram.com/socket.io/?EIO=4&transport=websocket
 *   鉴权 40{"token":"<token>"}
 *   入房 42["join","<deviceID>"]
 *   下行 activityName / updateProfileJson / ssid+password（见 HandleAppMessage）
 *
 * 复用 xiaozhi 的 NetworkInterface::CreateWebSocket（自带 TLS + 重连由本模块负责）。
 */
#pragma once

#include <string>

namespace smarttoy {

void SocketStart();
void SocketOnNetworkConnected();
void SocketOnNetworkDisconnected();
bool SocketIsConnected();
bool SocketSendRaw(const std::string& frame);
/** 发送 42["<event>", <payloadJson>]（payloadJson 必须是合法 JSON 片段）。 */
bool SocketEmit(const char* event, const std::string& payloadJson);

}  // namespace smarttoy
