#include "smarttoy_socket.h"
#include "smarttoy_cloud.h"

#include "board.h"
#include "network_interface.h"
#include "settings.h"
#include "web_socket.h"

#include <cJSON.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>

#define TAG "SmartToySock"

namespace smarttoy {

namespace {

struct WsEvent {
    enum Type { kData, kConnected, kDisconnected } type;
    std::string data;
};

QueueHandle_t s_queue = nullptr;
std::atomic<bool> s_started{false};
std::atomic<bool> s_net_up{false};
std::atomic<bool> s_connected{false};
std::mutex s_ws_mutex;
WebSocket* s_ws = nullptr;  // owned by socket task; guarded by s_ws_mutex for Send

std::string JsonEscape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (unsigned char c : s) {
        switch (c) {
            case '"':
                out += "\\\"";
                break;
            case '\\':
                out += "\\\\";
                break;
            case '\n':
                out += "\\n";
                break;
            case '\r':
                out += "\\r";
                break;
            case '\t':
                out += "\\t";
                break;
            default:
                if (c < 0x20) {
                    char buf[8];
                    snprintf(buf, sizeof(buf), "\\u%04x", c);
                    out += buf;
                } else {
                    out.push_back(static_cast<char>(c));
                }
                break;
        }
    }
    return out;
}

void PushEvent(WsEvent::Type type, const char* data, size_t len) {
    if (!s_queue) {
        return;
    }
    auto* ev = new WsEvent();
    ev->type = type;
    if (data && len) {
        ev->data.assign(data, len);
    }
    if (xQueueSend(s_queue, &ev, 0) != pdTRUE) {
        delete ev;
    }
}

std::string BuildSocketUrl() {
    std::string base = GetBaseUrl();
    if (base.compare(0, 8, "https://") == 0) {
        base = "wss://" + base.substr(8);
    } else if (base.compare(0, 7, "http://") == 0) {
        base = "ws://" + base.substr(7);
    }
    return base + "/socket.io/?EIO=4&transport=websocket";
}

std::string PrintJson(const cJSON* item) {
    if (!item) {
        return "";
    }
    if (cJSON_IsString(item) && item->valuestring) {
        return item->valuestring;
    }
    char* js = cJSON_PrintUnformatted(item);
    if (!js) {
        return "";
    }
    std::string s(js);
    cJSON_free(js);
    return s;
}

std::string GetStringField(const cJSON* obj, const char* key) {
    const cJSON* item = cJSON_GetObjectItemCaseSensitive(obj, key);
    if (cJSON_IsString(item) && item->valuestring) {
        return item->valuestring;
    }
    return "";
}

void DispatchObject(const cJSON* obj);

void DispatchJsonText(const std::string& text) {
    if (text.empty()) {
        return;
    }
    size_t i = 0;
    while (i < text.size() && (text[i] == ' ' || text[i] == '\t' || text[i] == '\n' || text[i] == '\r')) {
        i++;
    }
    if (i >= text.size() || (text[i] != '{' && text[i] != '[')) {
        return;
    }
    cJSON* root = cJSON_Parse(text.c_str() + i);
    if (!root) {
        return;
    }
    if (cJSON_IsObject(root)) {
        DispatchObject(root);
    } else if (cJSON_IsArray(root)) {
        const cJSON* item = nullptr;
        cJSON_ArrayForEach(item, root) {
            if (cJSON_IsObject(item)) {
                DispatchObject(item);
            } else if (cJSON_IsString(item)) {
                DispatchJsonText(item->valuestring);
            }
        }
    }
    cJSON_Delete(root);
}

// 对应原厂 HandleAppMessage：对象里找 activityName / updateProfileJson / ssid+password / message
void DispatchObject(const cJSON* obj) {
    if (!cJSON_IsObject(obj)) {
        return;
    }
    const auto& cbs = GetCallbacks();
    std::string activity = GetStringField(obj, "activityName");
    std::string handle = GetStringField(obj, "handle");
    std::string profile = PrintJson(cJSON_GetObjectItemCaseSensitive(obj, "updateProfileJson"));
    std::string ssid = GetStringField(obj, "ssid");
    std::string password = GetStringField(obj, "password");
    std::string data_str = PrintJson(cJSON_GetObjectItemCaseSensitive(obj, "data"));

    if (!activity.empty() || !handle.empty()) {
        const std::string& name = !activity.empty() ? activity : handle;
        ESP_LOGI(TAG, "activityName='%s' data='%s'", name.c_str(), data_str.c_str());
        if (cbs.on_activity) {
            cbs.on_activity(name, data_str);
        }
        if (!data_str.empty()) {
            DispatchJsonText(data_str);
        }
        return;
    }
    if (!profile.empty()) {
        ESP_LOGI(TAG, "updateProfileJson: %s", profile.c_str());
        Settings cfg("smarttoy", true);
        cfg.SetString("profiles_json", profile);
        if (cbs.on_update_profile) {
            cbs.on_update_profile(profile);
        }
    }
    if (!ssid.empty() && !password.empty()) {
        ESP_LOGI(TAG, "wifi credentials from app: ssid='%s'", ssid.c_str());
        if (cbs.on_wifi_credentials) {
            cbs.on_wifi_credentials(ssid, password);
        }
    }
    const cJSON* msg = cJSON_GetObjectItemCaseSensitive(obj, "message");
    if (msg) {
        if (cJSON_IsString(msg) && msg->valuestring) {
            DispatchJsonText(msg->valuestring);
        } else if (cJSON_IsObject(msg)) {
            DispatchObject(msg);
        }
    }
}

void DispatchEventPayload(const std::string& payload) {
    cJSON* arr = cJSON_Parse(payload.c_str());
    if (!arr) {
        ESP_LOGD(TAG, "unparsable socket.io packet: %s", payload.substr(0, 80).c_str());
        return;
    }
    if (cJSON_IsArray(arr)) {
        int n = cJSON_GetArraySize(arr);
        std::string event = n > 0 ? PrintJson(cJSON_GetArrayItem(arr, 0)) : "";
        for (int i = 1; i < n; i++) {
            const cJSON* arg = cJSON_GetArrayItem(arr, i);
            if (cJSON_IsObject(arg)) {
                DispatchObject(arg);
            } else if (cJSON_IsString(arg) && arg->valuestring) {
                std::string s = arg->valuestring;
                if (!s.empty() && (s[0] == '{' || s[0] == '[')) {
                    DispatchJsonText(s);
                } else if (event == "activity" || event == "startActivity") {
                    if (GetCallbacks().on_activity) {
                        GetCallbacks().on_activity(s, "");
                    }
                } else if (event == "message" || event == "data") {
                    ESP_LOGI(TAG, "socket text event '%s': %s", event.c_str(), s.c_str());
                }
            }
        }
    } else if (cJSON_IsObject(arr)) {
        DispatchObject(arr);
    }
    cJSON_Delete(arr);
}

void HandleFrame(WebSocket* ws, const std::string& msg) {
    if (msg.empty()) {
        return;
    }
    char t = msg[0];
    if (t == '0') {
        // Engine.IO open packet -> Socket.IO CONNECT with token
        std::string token = GetToken();
        std::string frame = "40";
        if (!token.empty()) {
            frame += "{\"token\":\"" + JsonEscape(token) + "\"}";
        }
        ws->Send(frame);
        ESP_LOGI(TAG, "engine.io open -> sent %s", token.empty() ? "40" : "40{\"token\":...}");
    } else if (t == '2') {
        // ping -> pong（2probe -> 3probe）
        if (msg.compare(0, 6, "2probe") == 0) {
            ws->Send("3probe");
        } else {
            ws->Send("3");
        }
    } else if (msg.compare(0, 2, "40") == 0) {
        // Socket.IO connect ack
        ESP_LOGI(TAG, "socket.io connected: %s", msg.substr(0, 80).c_str());
        std::string device = GetDeviceId();
        SocketEmit("join", "\"" + JsonEscape(device) + "\"");
        OnSocketJoined();
    } else if (msg.compare(0, 2, "41") == 0) {
        ESP_LOGW(TAG, "socket.io disconnect by server");
        ws->Close();
    } else if (msg.compare(0, 2, "42") == 0) {
        DispatchEventPayload(msg.substr(2));
    } else if (t == '4' && msg.size() > 1 && msg[1] == '3') {
        // binary event: ignore
    } else if (t == '1') {
        ESP_LOGW(TAG, "engine.io close packet");
        ws->Close();
    }
}

void SocketTask(void*) {
    int backoff_sec = 2;
    while (true) {
        if (!s_net_up.load()) {
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }
        auto network = Board::GetInstance().GetNetwork();
        if (!network) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        auto ws = network->CreateWebSocket(0);
        if (!ws) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        {
            std::lock_guard<std::mutex> lock(s_ws_mutex);
            s_ws = ws.get();
        }
        // 清掉上一次连接残留的事件，避免新连接被旧的断开事件误判
        {
            WsEvent* stale = nullptr;
            while (xQueueReceive(s_queue, &stale, 0) == pdTRUE) {
                delete stale;
            }
        }
        ws->OnConnected([]() { PushEvent(WsEvent::kConnected, nullptr, 0); });
        ws->OnDisconnected([]() { PushEvent(WsEvent::kDisconnected, nullptr, 0); });
        ws->OnData([](const char* data, size_t len, bool binary) {
            if (!binary) {
                PushEvent(WsEvent::kData, data, len);
            }
        });
        ws->OnError([](const NetworkError& err) {
            ESP_LOGW(TAG, "ws error: %s", err.ToString().c_str());
        });

        std::string url = BuildSocketUrl();
        ESP_LOGI(TAG, "connecting %s", url.c_str());
        auto connected = ws->Connect(url.c_str());
        if (!connected) {
            ESP_LOGW(TAG, "connect failed: %s", connected.error().ToString().c_str());
            {
                std::lock_guard<std::mutex> lock(s_ws_mutex);
                if (s_ws == ws.get()) {
                    s_ws = nullptr;
                }
            }
            ws.reset();
            vTaskDelay(pdMS_TO_TICKS(backoff_sec * 1000));
            backoff_sec = std::min(backoff_sec * 2, 30);
            continue;
        }

        ESP_LOGI(TAG, "websocket connected");
        s_connected.store(true);
        SetSocketConnected(true);
        backoff_sec = 2;
        int64_t last_rx_us = esp_timer_get_time();
        bool running = true;
        while (running) {
            if (!s_net_up.load()) {
                ESP_LOGW(TAG, "network lost, closing socket");
                ws->Close();
                break;
            }
            WsEvent* ev = nullptr;
            if (xQueueReceive(s_queue, &ev, pdMS_TO_TICKS(500)) == pdTRUE) {
                last_rx_us = esp_timer_get_time();
                if (ev->type == WsEvent::kDisconnected) {
                    ESP_LOGW(TAG, "websocket closed");
                    running = false;
                } else if (ev->type == WsEvent::kData) {
                    HandleFrame(ws.get(), ev->data);
                }
                delete ev;
            }
            if (running && !ws->IsConnected()) {
                running = false;
            }
            if (running && (esp_timer_get_time() - last_rx_us) > 90000000LL) {
                ESP_LOGW(TAG, "socket idle timeout, reconnecting");
                ws->Close();
                running = false;
            }
        }

        s_connected.store(false);
        SetSocketConnected(false);
        {
            std::lock_guard<std::mutex> lock(s_ws_mutex);
            if (s_ws == ws.get()) {
                s_ws = nullptr;
            }
        }
        ws->Close();
        ws.reset();
        if (s_net_up.load()) {
            vTaskDelay(pdMS_TO_TICKS(backoff_sec * 1000));
            backoff_sec = std::min(backoff_sec * 2, 30);
        }
    }
}

}  // namespace

void SocketStart() {
    bool expected = false;
    if (!s_started.compare_exchange_strong(expected, true)) {
        return;
    }
    s_queue = xQueueCreate(8, sizeof(WsEvent*));
    xTaskCreate(SocketTask, "smarttoy_ws", 10240, nullptr, 3, nullptr);
}

void SocketOnNetworkConnected() {
    s_net_up.store(true);
}

void SocketOnNetworkDisconnected() {
    s_net_up.store(false);
    std::lock_guard<std::mutex> lock(s_ws_mutex);
    if (s_ws) {
        s_ws->Close();
    }
}

bool SocketIsConnected() {
    return s_connected.load();
}

bool SocketSendRaw(const std::string& frame) {
    std::lock_guard<std::mutex> lock(s_ws_mutex);
    if (!s_ws || !s_connected.load()) {
        return false;
    }
    return s_ws->Send(frame);
}

bool SocketEmit(const char* event, const std::string& payloadJson) {
    if (!event || !s_connected.load()) {
        return false;
    }
    std::string frame = "42[\"" + JsonEscape(event) + "\"";
    if (!payloadJson.empty()) {
        frame += "," + payloadJson;
    }
    frame += "]";
    return SocketSendRaw(frame);
}

}  // namespace smarttoy
