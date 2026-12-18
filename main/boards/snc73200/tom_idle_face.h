#ifndef _TOM_IDLE_FACE_H_
#define _TOM_IDLE_FACE_H_

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>

class TomIdleFace {
public:
    static TomIdleFace& GetInstance() {
        static TomIdleFace inst;
        return inst;
    }

    // Initialize NVS settings and allocate 64KB PSRAM framebuffer (driven by TomSpiBridge::IdleTaskLoop — 0B DRAM stack!)
    bool Initialize(std::function<bool()> is_cast_active_cb);

    // Non-blocking periodic tick called every ~20ms from TomSpiBridge::IdleTaskLoop()
    void Tick();

    // Immediately enter idle watchface once Idle (or immediately if already Idle)
    bool ShowNow();

    // Immediately exit idle watchface & restore normal Sonix eyes + brightness (does NOT dismiss active info screen!)
    void Exit(bool cancel_pending = false);
    // [Stage 14] Synchronously exit live Radiant Starlight Stage singing eye & auto-disarm!
    void ExitSingEye();
    bool IsSingEyeActive() const { return sing_active_.load(); }

    // [H1 + H4] High-priority dual-eye info screens (Wi-Fi config, activation code, LAN token, status text)
    void ShowWifiConfig(const std::string& ap_ssid, const std::string& url);
    void ShowActivationCode(const std::string& code);
    void ShowText(const std::string& left_line, const std::string& right_line, int duration_ms = 2500);
    void ShowToken(const std::string& token, int duration_ms = 60000, const std::string& ip = "");
    void ShowWifiOkThenToken(const std::string& ssid, const std::string& token, const std::string& ip = "");
    // [v1.8.13.15] Persistent user-uploaded lossless RGB565 QR code on round eyes (100% brightness!)
    static bool CanEncodeUserQr(const std::string& payload);
    void ShowUserQr(const std::string& payload, const std::string& label = "SCAN ME",
                    bool both_eyes = false, int duration_ms = 0);
    // [P1] Flash red low-battery icon on both eyes for 2s (reuses existing PSRAM fb_, 0 extra RAM)
    void ShowLowBatteryFlash(int bat_pct);
    void HideInfo();
    void HideActivationIfShown();
    bool IsInfoActive() const { return info_mode_.load() != 0; }
    bool IsTokenShown() const { return info_mode_.load() == kInfoToken; }
    bool IsUserQrShown() const { return info_mode_.load() == kInfoUserQr; }
    bool IsNightHoursNow() const;

    // 唱歌眼（Radiant Starlight Stage）状态机：原 TomOne 由 TomSync 根据用户/助手文本自动 arm，
    // 这里保留同样语义的最小子集（由板卡 Display::SetChatMessage → FeedUserText/FeedAssistantText
    // 触发；输出电平由 TomAudioCodec::Write → FeedOutputPcmLevel 喂入）。
    void FeedUserText(const std::string& text);
    void FeedAssistantText(const std::string& text);
    void ArmSingStage(bool en);
    void RefreshSingGraceWindow(int64_t grace_us = 4000000LL);
    bool IsSingStageArmed() const;
    int GetOutputAudioLevel() const { return out_level_avg_.load(); }
    void FeedOutputPcmLevel(const int16_t* pcm, size_t n);

    // Configure auto-enter idle delay in seconds (0 = disable auto-enter; persisted in NVS)
    void SetDelaySeconds(uint16_t sec);
    uint16_t GetDelaySeconds() const { return delay_sec_.load(); }

    // Enable/disable auto night dim (23:00-07:00 -> 20% brightness + sleepy half-closed cat eye)
    void SetNightModeEnabled(bool en);
    bool IsNightModeEnabled() const { return night_en_.load(); }

    // [Stage 13 + v1.8.13.18] Live animated weather right-eye control, status & geo cache reset
    void SetWeatherOverride(const std::string& mode);
    bool ClearWeatherGeoCache();
    // Prevent in-flight geolocation from repopulating the cache during handoff.
    bool TryPauseWeatherSync() { return !wx_sync_in_flight_.exchange(true); }
    void ResumeWeatherSync() { wx_sync_in_flight_.store(false); }
    std::string GetWeatherSummary() const;

    bool IsActive() const { return active_.load(); }
    uint32_t GetFramesSent() const { return frames_sent_.load(); }

private:
    TomIdleFace() = default;
    ~TomIdleFace() = default;
    TomIdleFace(const TomIdleFace&) = delete;
    TomIdleFace& operator=(const TomIdleFace&) = delete;

    void RenderLeftEye(bool has_time, int hour, int min, int month, int day, int wday,
                       bool colon_on, int info_page, int bat_pct, bool charging, bool night_now);
    void RenderRightEye(uint8_t wx_type, int wx_frame, bool wx_valid, int temp_c, bool night_now);
    void RenderInfoScreen(uint8_t mode, const std::string& s1, const std::string& s2, bool blink_on = true);
    void PrepareForInfoOverlay();
    void MaybeStartWeatherSync(int64_t now, bool can_sync);
    static void WeatherSyncTaskEntry(void* arg);
    void RunWeatherSyncOnce();

    bool initialized_ = false;
    uint16_t* fb_ = nullptr;
    std::function<bool()> is_cast_active_cb_;

    // [H1 + H4] Info screen overlay state (takes priority over idle watchface & auto-blink)
    enum : uint8_t {
        kInfoNone       = 0,
        kInfoWifiConfig = 1,
        kInfoActivation = 2,
        kInfoText       = 3,
        kInfoToken      = 4,
        kInfoLowBatt    = 5,
        kInfoUserQr     = 6,
    };
    mutable std::mutex    info_mutex_;
    std::atomic<uint8_t>  info_mode_{kInfoNone};
    std::atomic<bool>     info_dirty_{false};
    uint32_t              info_epoch_ = 0;
    int64_t               info_expire_us_ = 0;
    int64_t               info_next_blink_us_ = 0;
    bool                  info_blink_on_ = true;
    std::atomic<bool>     info_qr_both_{false};
    std::string           info_s1_;
    std::string           info_s2_;
    std::string           info_next_token_;
    std::string           info_next_ip_;
    int                   info_next_token_ms_ = 0;

    // Tick state (run exclusively on TomSpiBridge::IdleTaskLoop; next_check_us_ is atomic for cross-thread wakeups)
    uint32_t face_epoch_     = 0;
    std::atomic<int64_t> next_check_us_{0};
    int64_t  next_wx_anim_us_= 0;
    int64_t  last_push_us_   = 0;
    int      prev_sec_       = -1;
    int      prev_page_      = -1;
    int      prev_bat_       = -2;
    bool     prev_chg_       = false;
    int      prev_wx_type_   = -1;
    int      prev_wx_frame_  = -1;
    int      prev_wx_temp_   = -999;
    bool     prev_wx_valid_  = false;
    bool     prev_night_     = false;
    int      wx_frame_       = 0;

    // [Stage 13] Live weather state (plain HTTP one-shot sync, 0 persistent tasks, 0 TLS)
    mutable std::mutex wx_mutex_;
    bool     wx_geo_done_    = false;
    float    wx_lat_         = 0.0f;
    float    wx_lon_         = 0.0f;
    std::string wx_city_;
    uint8_t  wx_type_        = 0;
    int      wx_temp_c_      = 0;
    bool     wx_valid_       = false;
    int8_t   wx_override_    = -1;  // -1 = AUTO, 0..5 = forced TomWxType
    int64_t  wx_last_sync_us_= 0;
    std::atomic<bool> wx_sync_in_flight_{false};
    std::atomic<bool> wx_force_refresh_{false};
    std::atomic<bool> wx_dirty_{false};

    std::atomic<bool>     active_{false};
    std::atomic<bool>     sing_active_{false};
    std::atomic<bool>     sing_stage_armed_{false};
    std::atomic<bool>     sing_turn_blocked_{false};  // 用户本轮明确“别唱/停止…”→ 助手音乐 cue 不得再 arm
    std::atomic<int64_t>  sing_expire_us_{0};
    std::atomic<int>      out_level_avg_{0};
    int                   prev_app_state_ = -1;
    uint32_t              sing_epoch_ = 0;
    int64_t               last_sing_push_us_ = 0;
    int                   sing_frame_idx_ = 0;
    float                 sing_env_ = 0.0f;
    int64_t               last_ear_beat_us_ = 0;
    bool                  ear_beat_high_ = true;
    int64_t               last_live_heal_us_ = 0;
    std::atomic<bool>     manual_show_{false};
    std::atomic<uint16_t> delay_sec_{60};
    std::atomic<bool>     night_en_{true};
    std::atomic<uint32_t> frames_sent_{0};
};

#endif  // _TOM_IDLE_FACE_H_
