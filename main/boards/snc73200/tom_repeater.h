#ifndef _TOM_REPEATER_H_
#define _TOM_REPEATER_H_

#include <atomic>
#include <cstdint>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

class TomRepeater {
public:
    static TomRepeater& GetInstance() {
        static TomRepeater inst;
        return inst;
    }

    // Enter offline Talking Tom repeater mode (closes AI channel, takes over mic/speaker)
    bool Start();

    // Exit repeater mode cleanly and restore idle AI + WakeNet
    void Stop();

    bool IsActive() const { return active_.load(); }
    uint32_t GetRepeatCount() const { return rep_count_.load(); }

    // Optional offline fallback NVS toggle (default: off)
    static bool IsOfflineAutoEnabled();
    static void SetOfflineAutoEnabled(bool en);

private:
    TomRepeater() = default;
    ~TomRepeater() = default;
    TomRepeater(const TomRepeater&) = delete;
    TomRepeater& operator=(const TomRepeater&) = delete;

    static void TaskEntry(void* arg);
    void TaskLoop();
    void PlayPitchShifted(const int16_t* src, size_t count, float pitch_ratio);

    std::atomic<bool>     active_{false};
    std::atomic<bool>     stop_req_{false};
    std::atomic<uint32_t> rep_count_{0};
    TaskHandle_t          task_handle_ = nullptr;
};

#endif  // _TOM_REPEATER_H_
