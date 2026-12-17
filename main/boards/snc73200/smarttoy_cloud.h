/**
 * smarttoy_cloud.h - 原厂 ESP32 smarttoy 云端模块移植（REST + 内容/脚本同步 + Socket.IO 状态上报）
 *
 * 对应原厂固件 factory_0x10000.bin 里的：
 *   CustomerLogin / CheckContentPacks / DownloadContentPack / DownloadContentZip /
 *   DownloadSonixFirmwareInfo / CheckOsImages / RunSocketIoLoop / HandleAppMessage
 *
 * 与原厂行为对齐的点：
 *   - base URL: https://smarttoy-api.humanprogram.com
 *   - GET  /api/packs                          → allpacks.md5hash + packs[{id,versionId,filesCount}]
 *   - GET  /api/packs/{id}/versions/{ver}      → files[{name,location,hash}]
 *   - GET  /api/zip?zipType=miniz&compress=false&files[]=... → 自定义文件流，经 0x5330/31/32 写入 73200
 *   - GET  /api/sonix-bin-file                 → script.bin 元数据（scriptbin.md5hash + file）
 *   - GET  /api/OSImages?characterID=1         → ESP32 自身固件 [{version,file,date}]
 *   - POST /api/customer-login-or-register     → {"serial","password"} → token/profiles
 *   - GET  /api/customer-get-profiles / POST /api/customer-edit-profile
 *   - Socket.IO（见 smarttoy_socket.cc）与 POST /socketIO {"deviceID","message"}
 *
 * 本地持久状态存在 NVS 命名空间 "smarttoy"（也用于覆盖默认配置）：
 *   base_url, serial, password, token, profiles_json, profile_id, device_id,
 *   character_id, allpacks_md5, scriptbin_hash, os_version, content_version,
 *   allow_esp32_ota (默认 0，避免把原厂 app 刷到小智固件上)
 *
 * 注意：本模块不做 73200 firmware 注入，也不依赖 0x4580 音频桥；
 *       只调用 sonix_link 已有的 0x4530/0x5330/0x5340/0x4540 通道。
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>

namespace smarttoy {

struct Callbacks {
    /** Socket.IO 下行 activityName（原厂 StartActivityFromApp） */
    std::function<void(const std::string& name, const std::string& data)> on_activity;
    /** Socket.IO 下行 updateProfileJson */
    std::function<void(const std::string& json)> on_update_profile;
    /** Socket.IO 下行 ssid + password（App 推送配网） */
    std::function<void(const std::string& ssid, const std::string& password)> on_wifi_credentials;
};

/** 初始化配置、注册 73200 内容回读回调并启动后台同步任务（幂等）。 */
void Init(const Callbacks& callbacks = {});

/** WiFi 连接/断开事件（由板卡在 NetworkEvent 回调里转发）。 */
void OnNetworkConnected(const std::string& ssid = "");
void OnNetworkDisconnected();
bool IsNetworkConnected();

/** 心跳 +15==1（73200 提示有更新）或手动触发一次云同步检查。 */
void RequestUpdateCheck(bool force = false);

/** 原厂 JS native 等价物。 */
bool IsWebSocketConnected();
bool SendWebSocketMessage(const std::string& payload);
/** POST /socketIO {"deviceID":"...","message":"..."}（WebSocket 不可用时的 HTTP 通道）。 */
bool SendAppMessage(const std::string& message);

// ---- 配置/状态读取（smarttoy_socket 与板卡共用） ----
std::string GetBaseUrl();
std::string GetSerial();
std::string GetDeviceId();
std::string GetToken();
int GetProfileId();
std::string GetSsid();
const Callbacks& GetCallbacks();
void SetSocketConnected(bool connected);

int GetFirmwareVersionInt();
int GetContentVersionInt();

// ---- 同步/升级操作（可单独调用） ----
bool LoginOrRegister();
bool FetchProfiles();
bool EditProfile(const std::string& profileJson);
bool CheckContentPacks(bool force = false);
bool CheckSonixBinFile(bool force = false);
bool CheckOsImages(bool allow_upgrade = false);
/**
 * 把 .sfw 推给 73200（0x5340/41/42）。
 * data 既可以是纯槽镜像（以 "SN_FWIN" 开头，内部调用 sonix_push_firmware），
 * 也可以是已经拼好线流的字节（[LE32(len)][sfw][LE32(V)]）。
 */
bool PushSonixFirmware(const std::string& name, const uint8_t* data, size_t len);

// ---- Socket.IO 上行（原厂 OP 码） ----
bool ReportDeviceInfo();                         // OP 1
bool ReportVersion(int acc = -1);                // OP 7（acc>=0 时带 ACC）
bool ReportBattery(int percent, bool charging);  // OP 4
bool ReportPassthrough(const std::string& json); // OP 10
bool ReportUpdateStart();                        // OP 5

/** Socket.IO 收到 40 应答后由 socket 模块回调。 */
void OnSocketJoined();

}  // namespace smarttoy
