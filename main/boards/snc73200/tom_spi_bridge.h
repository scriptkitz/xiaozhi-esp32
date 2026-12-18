#ifndef _TOM_SPI_BRIDGE_H_
#define _TOM_SPI_BRIDGE_H_

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <driver/spi_slave.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

class TomSpiBridge {
public:
    static TomSpiBridge& GetInstance() {
        static TomSpiBridge inst;
        return inst;
    }

    bool Initialize();
    /** 可选 headless 模式（须在 Initialize 前调用，**默认关闭 = 完整模式**）：
     *  开启后跳过 LCD/上传缓冲分配、V27 开机音/idle 动画任务与低电自动关机，
     *  只保留心跳、0x5362/0x5363 音频、RawXfer 与事件。snc73200 板卡不启用它，
     *  以保留 0x5364 双屏直控（PushLcd*）等 TomOne 扩展功能。 */
    void SetHeadlessMode(bool en) { headless_.store(en); }
    bool IsHeadless() const { return headless_.load(); }
    void SetEarButtonCallback(std::function<void()> cb) { ear_btn_cb_ = std::move(cb); }
    void SetRepeaterCallback(std::function<bool(const std::string&)> cb) { repeater_cb_ = std::move(cb); }
    void SetIdleFaceCallback(std::function<bool(const std::string&)> cb) { idle_face_cb_ = std::move(cb); }
    void SetSysActionCallback(std::function<bool(const std::string&)> cb) { sys_action_cb_ = std::move(cb); }
    void SetIdleTickCallback(std::function<void()> cb) { idle_tick_cb_ = std::move(cb); }
    void SetActivityCallback(std::function<void()> cb) { activity_cb_ = std::move(cb); }
    void SetNightCheckCallback(std::function<bool()> cb) { night_check_cb_ = std::move(cb); }
    void SetLowBattBlockedCallback(std::function<bool()> cb) { low_batt_blocked_cb_ = std::move(cb); }
    void SetLowBattVisualCallback(std::function<void(int)> cb) { low_batt_visual_cb_ = std::move(cb); }
    void SetAutoOffBusyCallback(std::function<bool()> cb) { auto_off_busy_cb_ = std::move(cb); }
    void SetPowerOffStateCallback(std::function<int()> cb) { power_off_state_cb_ = std::move(cb); }
    void SetPowerOffPreCleanCallback(std::function<void()> cb) { power_off_pre_clean_cb_ = std::move(cb); }
    void SetPowerOffPostCallback(std::function<void()> cb) { power_off_post_cb_ = std::move(cb); }
    void SetAutoOffMinutes(uint16_t minutes);
    uint16_t GetAutoOffMinutes() const { return auto_off_min_.load(); }
    void SetLipSyncEnabled(bool en);
    bool IsLipSyncEnabled() const { return lip_sync_en_.load(); }
    // [v1.8.13.9] Default eye animation theme: Sexy Velvet Amethyst cat eyes (true) vs Factory green eyes (false)
    void SetSexyDefaultEyes(bool en);
    bool IsSexyDefaultEyes() const { return sexy_default_.load(); }
    const char* DefaultBlinkAnim() const { return sexy_default_.load() ? "SEXY_BLINK" : "BLINK"; }
    const char* DefaultBlinkCmd() const {
        return sexy_default_.load() ? "animate(SEXY_BLINK,1,0.0)" : "animate(BLINK,1,0.0)";
    }
    int32_t GetPowerIdleSec() const {
        int64_t lp = last_power_act_us_.load();
        if (lp <= 0) return 0;
        int64_t d = esp_timer_get_time() - lp;
        return (d > 0) ? static_cast<int32_t>(d / 1000000LL) : 0;
    }
    void SetRepeaterActive(bool en) { repeater_active_.store(en); }
    bool IsRepeaterActive() const { return repeater_active_.load(); }
    bool IsShowPlaying() const;
    void StopActiveShow(bool with_click = true);
    void ClearPendingForCast();
    void NoteActivity();
    int64_t GetLastActivityUs() const { return last_activity_us_.load(); }
    bool IsIdleFaceAllowed() const;
    bool IsListenEyeAllowed() const;
    bool IsSingEyeAllowed() const;
    bool IsCustomSkinMode() const;
    bool IsInfoOrCastBlocking() const { return low_batt_blocked_cb_ && low_batt_blocked_cb_(); }
    void SetNightDim(bool dim);
    void SetForceFullBrightness(bool en);
    void SetSingBrightness(int pct) { sing_bri_override_.store(pct); }

    // High-level embodied command executor (drop-in replacement for TomSync remote transport!)
    bool ExecuteCommand(const std::string& cmd);
    std::string GetStatusSummary() const;

    // Low-level Sonix command helpers
    bool SendSonixText(const std::string& cmd, uint16_t post_delay_ms = 0);
    bool SendTomExt(uint8_t sub, uint8_t p1 = 0, uint8_t p2 = 0, uint8_t p3 = 0,
                    uint8_t p4 = 0, uint8_t p5 = 0, bool non_blocking = false);

    // ---- 原厂协议通用事务（smarttoy 云端同步/脚本/文件/固件推送用；由 SPI 任务串行执行）----
    // 与 sonix_link 的 sonix_xfer 语义一致：payload/回复小端，回复起点按 payload 4 字节对齐，
    // out_len 返回 reply_len - pad。payload_len <= 6912、reply_len <= 2040（受 DMA_BUF_SIZE=7168 限制）。
    bool RawXfer(uint16_t type, const void* payload, uint16_t payload_len,
                 uint8_t* reply, uint16_t reply_len, uint16_t* out_len = nullptr,
                 uint32_t timeout_ms = 3000);
    // 73200 主动事件（心跳搭车 / 下行 0x4530 活动文本）
    void SetSonixEventCallback(std::function<void(int ch, const std::string& text)> cb) { event_cb_ = std::move(cb); }
    void SetFactoryResetCallback(std::function<void()> cb) { factory_reset_cb_ = std::move(cb); }
    void SetUpdateAvailableCallback(std::function<void()> cb) { update_avail_cb_ = std::move(cb); }
    int GetBrightness() const { return ext_bri_.load(); }

    // Direct 16kHz 16-bit mono PCM audio bridge (SPI 0x5362 Speaker / 0x5363 Mic)
    int PushSpeakerPcm(const int16_t* samples, int count, bool lip_sync = true);
    void StopSpeakerStream();
    void SetMicEnabled(bool enable);
    int ReadMicPcm(int16_t* dest, int max_samples);
    void FlushMicPcm();
    uint32_t GetMicAvailable() const;
    uint32_t GetSpeakerQueued() const;
    // [A1] True while Sonix SNAUD01 DAC is actively playing or still has buffered samples
    bool IsSonixSpeakerBusy() const {
        return sonix_spk_active_.load() || sonix_spk_used_.load() > 0;
    }

    // [TOMX v3.0] Zero-SD-wear Real-Time Dual-LCD Streaming (SPI 0x5364)
    void SetLcdLiveMode(bool enable);
    uint32_t BeginLcdFrameEpoch();
    bool PushLcdSolid(uint16_t left_rgb565, uint16_t right_rgb565);
    bool PushLcdJpeg(const uint8_t* jpg_data, size_t jpg_len);
    bool PushLcdJpegEpoch(const uint8_t* jpg_data, size_t jpg_len, uint32_t epoch);
    // [G1-1 + J2] Full-frame 256x128 RGB565 push guarded by epoch so stale exit frames are dropped!
    bool PushLcdFrame565(const uint16_t* fb256x128, uint32_t epoch);
    bool IsLcdLiveMode() const { return lcd_live_mode_.load(); }
    bool IsLcdJpegPending() const { return lcd_jpg_pending_.load(); }
    uint32_t GetLcdFramesSent() const { return lcd_frames_sent_.load(); }
    uint16_t GetSonixLcdFrames() const { return sonix_lcd_frames_.load(); }
    uint16_t GetSonixLcdDrops() const { return sonix_lcd_drops_.load(); }
    void SetHardwareVolume(int vol);
    int GetHardwareVolume() const { return user_vol_.load(); }
    void SetBrightness(int bri);

    // [L1] Safe synchronous file write to Sonix Drive 6 via 0x5330/0x5331/0x5332 (NEVER 0x534x!)
    enum class SonixWriteResult {
        OK = 0,
        BUSY,
        BAD_NAME,
        OPEN_FAIL,
        DATA_FAIL,
        CLOSE_FAIL,
        TIMEOUT,
        NO_BUF,
    };
    static const char* SonixWriteResultName(SonixWriteResult r);
    static bool SanitizeSonixFilename(const std::string& raw, std::string& clean_out);
    uint8_t* AcquireUploadBuffer(size_t* out_cap, bool* out_busy);
    void ReleaseUploadBuffer();
    SonixWriteResult CommitUploadBuffer(const std::string& name, size_t len, int timeout_ms);
    SonixWriteResult WriteSonixFile(const std::string& name, const uint8_t* data, size_t len, int timeout_ms);
    bool IsUploadBusy() const { return upload_busy_.load(); }
    size_t GetUploadCapacity() const { return upload_buf_cap_; }
    std::string GetUploadLastName() const;
    std::string GetUploadLastResult() const;

    // Telemetry
    bool IsExtReady() const { return ext_ready_.load(); }
    bool IsSonixLinkOk() const { return !sonix_link_down_.load(); }
    int GetBatteryLevel() const { return battery_level_.load(); }
    int GetCalibratedBatteryPct() const;
    int GetCharging() const { return charging_.load(); }
    float GetBatteryVoltage() const { return ext_batt_cv_.load() / 100.0f; }
    // [P1] Low battery telemetry: 0=normal, 1=general (<=15%), 2=severe (<=5%)
    int GetLowBattLevel() const {
        if (charging_.load() > 0) return 0;
        return static_cast<int>(stable_low_batt_lv_.load());
    }
    int32_t GetLastBattWarnSec() const {
        int64_t lw = last_batt_warn_us_.load();
        if (lw <= 0) return -1;
        int64_t diff = esp_timer_get_time() - lw;
        return (diff > 0) ? static_cast<int32_t>(diff / 1000000LL) : 0;
    }
    bool IsMicEnabled() const { return mic_en_.load(); }
    uint32_t GetMicRxSamples() const { return mic_rx_samples_.load(); }
    uint32_t GetMicPktOk() const { return mic_pkt_ok_.load(); }
    uint32_t GetMicPktMiss() const { return mic_pkt_miss_.load(); }
    uint16_t GetMicLastTake() const { return mic_last_take_.load(); }
    uint16_t GetMicLastRem() const { return mic_sonix_remain_.load(); }
    int GetMicLastRms() const { return mic_last_rms_.load(); }
    int GetMicLastDc() const { return mic_last_dc_.load(); }
    int GetMicLastMin() const { return mic_last_min_.load(); }
    int GetMicLastMax() const { return mic_last_max_.load(); }
    int GetMicCleanRms() const { return mic_clean_rms_.load(); }
    uint32_t GetMicReadSamples() const { return mic_read_samples_.load(); }
    uint32_t GetMicFlushes() const { return mic_flushes_.load(); }
    void SetMicCleanRms(int v) { mic_clean_rms_.store(v); }
    void AddMicReadSamples(uint32_t n) { mic_read_samples_.fetch_add(n); }
    void IncMicFlushes() { mic_flushes_.fetch_add(1); }
    int CaptureMicWav(int16_t* dst, int max_samples, int timeout_ms);
    uint32_t GetButtonCount() const { return btn_cnt_.load(); }
    // [v1.3.1 Diagnostics] Sonix main-loop health & audio underrun telemetry
    uint32_t GetSonixTicks() const { return sonix_ticks_.load(); }
    uint32_t GetSonixUnderruns() const { return sonix_underruns_.load(); }
    int GetSonixTickRate() const { return sonix_tick_rate_.load(); }
    int GetSonixTickRateMin() const { return sonix_tick_rate_min_.load(); }
    uint32_t GetSonixStalls() const { return sonix_stalls_.load(); }
    uint32_t GetFactoryAudioPreempts() const { return factory_audio_preempt_.load(); }
    uint32_t GetMouthCmds() const { return mouth_cmds_.load(); }
    uint32_t GetAnimCmds() const { return anim_cmds_.load(); }
    uint32_t GetAnimDuringSpeech() const { return anim_during_speech_.load(); }
    void ResetDiagMin() { sonix_tick_rate_min_.store(999); }
    void NoteSpeakerActive(int64_t now_us) { last_spk_push_us_.store(now_us); }
    void NoteTtsUnderrun() { tts_underruns_.fetch_add(1); }
    uint32_t GetTtsUnderruns() const { return tts_underruns_.load(); }
    std::string GetLastEvent() const { return last_event_; }

private:
    TomSpiBridge() = default;
    ~TomSpiBridge() = default;

    struct CmdItem {
        uint16_t type;
        uint16_t len;
        uint16_t post_delay_ms;
        uint8_t  payload[128];
    };

    static constexpr uint32_t SPK_RING_SAMPLES = 32768;  // 64 KB PSRAM = 2.0s @ 16kHz
    static constexpr uint32_t SPK_RING_MASK    = SPK_RING_SAMPLES - 1;
    static constexpr uint32_t MIC_RING_SAMPLES = 16384;  // 32 KB PSRAM = 1.0s @ 16kHz
    static constexpr uint32_t MIC_RING_MASK    = MIC_RING_SAMPLES - 1;

    static void SpiTaskEntry(void* arg);
    static void IdleTaskEntry(void* arg);
    void SpiTaskLoop();
    void IdleTaskLoop();

    bool SpiExchangeOnce(uint16_t type, const uint8_t* payload, uint16_t payload_len,
                         uint16_t reply_len_override = 0);
    void HandleSonixReply(uint16_t req_type, const uint8_t* rx_reply, uint16_t reply_len);
    void CompletePendingTransfers();
    void UpdateCalibratedBattery(uint16_t raw_cv);
    std::string NormalizeSonixCommand(std::string c) const;
    static bool IsAllowedSonixScript(const std::string& raw, std::string& clean_out);
    void ApplyVolume(int v);
    void SetLightFx(uint8_t fx);
    void StartSkinLoop(const std::string& anim_name, uint8_t fx = 0);
    void StartSkinLoopNow(const std::string& anim_name, uint8_t fx = 0);
    void StartEyeMode(uint8_t mode);
    void CancelChoreo();
    void ScheduleChoreo(int delay_ms, const std::string& sonix_cmd);
    bool EnqueueEyeSequence(const std::string& seq_text);
    bool RunCombo(const std::string& name);
    void FeedSnack(const std::string& snack);
    bool RunActingDrama(const std::string& drama);
    void StartDjParty(const std::string& track);
    void PlayMyMv1(bool loop_mode);
    void FinishTimerLocked();
    void StartTimerTask(uint32_t seconds, const std::string& mode);
    void TapWoodenFish();
    void QueueDeferredSfx(const std::string& sfx_name, bool in_ai_turn);
    bool IsAiTurnActive(int64_t now) const;
    void ProcessPendingFileWrite(int64_t& last_hb_us);
    void ShowPetHud();
    void UpdatePetStats(int d_hunger, int d_mood, int d_aff);
    std::string CurrentPetHudAnim() const;
    static int64_t CustomLoopPeriodUs(const std::string& anim_name);

    bool initialized_ = false;
    uint8_t* tx_buf_ = nullptr;
    uint8_t* rx_buf_ = nullptr;
    int16_t* spk_ring_ = nullptr;
    int16_t* mic_ring_ = nullptr;
    // [U4] Persistent SPI slave transaction descriptor & link health (never stack-allocated across timeouts!)
    spi_slave_transaction_t spi_trans_{};
    bool                  spi_trans_in_flight_ = false;
    uint16_t              spi_inflight_type_ = 0;
    uint16_t              spi_inflight_payload_len_ = 0;
    uint16_t              spi_inflight_reply_len_ = 0;
    uint16_t              spi_inflight_pad_ = 0;
    std::atomic<bool>     sonix_link_down_{false};

    QueueHandle_t cmd_queue_ = nullptr;
    QueueHandle_t raw_queue_ = nullptr;
    TaskHandle_t spi_task_ = nullptr;

    // RawXfer 固定槽（Init 时一次性分配，超时也不释放内存、无 UAF/泄漏）
    // state: 0=FREE, 1=QUEUED/IN_FLIGHT, 2=DONE(等调用者取走), 3=ABANDONED(调用者已超时)
    static constexpr int kRawSlots = 2;
    static constexpr uint16_t RAW_PAYLOAD_MAX = 6912;
    static constexpr uint16_t RAW_REPLY_MAX = 0x7F8;
    struct RawReq {
        std::atomic<uint8_t> state{0};
        uint16_t type = 0;
        uint16_t payload_len = 0;
        uint16_t reply_len = 0;
        uint16_t out_len = 0;
        bool     ok = false;
        uint8_t* payload = nullptr;
        uint8_t* reply = nullptr;
        SemaphoreHandle_t done = nullptr;
    };
    RawReq raw_slots_[kRawSlots];
    std::atomic<bool> headless_{false};
    std::function<void(int, const std::string&)> event_cb_;
    std::function<void()> factory_reset_cb_;
    std::function<void()> update_avail_cb_;
    TaskHandle_t idle_task_ = nullptr;
    std::function<void()> ear_btn_cb_;
    std::function<bool(const std::string&)> repeater_cb_;
    std::function<bool(const std::string&)> idle_face_cb_;
    std::function<bool(const std::string&)> sys_action_cb_;
    std::function<void()> idle_tick_cb_;
    std::function<void()> activity_cb_;
    std::function<bool()> night_check_cb_;
    std::function<bool()> low_batt_blocked_cb_;
    std::function<void(int)> low_batt_visual_cb_;
    std::function<bool()> auto_off_busy_cb_;
    std::function<int()> power_off_state_cb_;
    std::function<void()> power_off_pre_clean_cb_;
    std::function<void()> power_off_post_cb_;
    std::atomic<bool> repeater_active_{false};
    std::atomic<int64_t> last_activity_us_{0};
    std::atomic<int64_t> last_power_act_us_{0};
    std::atomic<uint16_t> auto_off_min_{30};
    std::atomic<bool> auto_off_triggered_{false};
    std::atomic<bool> lip_sync_en_{true};
    int64_t last_sonix_ka_us_ = 0;
    std::atomic<bool> night_dim_{false};
    std::atomic<bool> force_full_bri_{false};

    // SPSC Audio ring indices (spk_rpos_ written ONLY by SPI task!)
    std::atomic<uint32_t> spk_wpos_{0};
    std::atomic<uint32_t> spk_rpos_{0};
    std::atomic<bool>     spk_lip_sync_{false};
    std::atomic<bool>     spk_stop_req_{false};
    std::atomic<bool>     spk_flush_pending_{false};
    std::atomic<uint32_t> spk_flush_target_{0};
    std::atomic<bool>     sonix_spk_active_{false};
    std::atomic<uint16_t> sonix_spk_used_{0};
    // Lock-free instant jaw command ((steps<<8)|pwm) serviced immediately alongside speaker PCM
    std::atomic<uint16_t> mouth_req_{0};
    std::atomic<int64_t>  last_mouth_open_us_{0};
    std::atomic<bool>     mouth_is_open_{false};
    // [D1] Deferred safety close timestamp when hardware lip-sync finishes on Sonix
    std::atomic<int64_t>  pending_hw_close_us_{0};

    // [TOMX v3.0] Dual-LCD Live Streaming staging buffers (PSRAM)
    static constexpr size_t LCD_JPG_MAX = 65536;
    uint8_t*              lcd_jpg_buf_ = nullptr;
    std::atomic<uint32_t> lcd_jpg_len_{0};
    std::atomic<bool>     lcd_jpg_pending_{false};
    std::atomic<uint8_t>  lcd_pending_kind_{0};  // 0=none, 1=jpeg, 2=rgb565_rect
    std::atomic<uint32_t> lcd_frame_epoch_{0};
    std::atomic<uint32_t> lcd_pending_epoch_{0};
    std::atomic<bool>     lcd_live_mode_{false};
    std::atomic<int>      lcd_mode_req_{0};  // 1=enter, 2=exit
    std::atomic<bool>     lcd_solid_pending_{false};
    std::atomic<uint32_t> lcd_solid_colors_{0};  // (right<<16)|left
    std::atomic<uint32_t> lcd_frames_sent_{0};
    std::atomic<uint16_t> sonix_lcd_frames_{0};
    std::atomic<uint16_t> sonix_lcd_drops_{0};
    SemaphoreHandle_t     lcd_mutex_ = nullptr;

    std::atomic<uint32_t> mic_wpos_{0};
    std::atomic<uint32_t> mic_rpos_{0};
    std::atomic<bool>     mic_en_{false};
    std::atomic<int>      mic_ctrl_req_{0};  // 1=start, 2=stop

    // Sonix state & script fetch tracking
    bool fetching_script_ = false;
    uint32_t fetch_total_ = 0;
    uint32_t fetch_offset_ = 0;
    int64_t fetch_start_us_ = 0;
    uint32_t fetch_rounds_ = 0;
    char fetch_name_[64] = {0};

    std::atomic<uint32_t> sonix_fw_{0};
    std::atomic<int>      battery_level_{-1};
    std::atomic<int>      charging_{-1};
    std::atomic<bool>     ext_ready_{false};
    std::atomic<uint16_t> ext_ver_{0};
    std::atomic<uint8_t>  ext_bri_{100};
    std::atomic<uint16_t> ext_batt_cv_{0};
    std::atomic<int>      cal_batt_pct_{-1};
    float                 batt_ema_pct_ = -1.0f;
    std::atomic<int>      pending_ear_btn_{0};
    std::atomic<bool>     pending_power_off_{false};
    std::atomic<bool>     boot_chime_done_{false};
    std::atomic<uint32_t> mic_rx_samples_{0};
    std::atomic<uint32_t> mic_pkt_ok_{0};
    std::atomic<uint32_t> mic_pkt_miss_{0};
    std::atomic<uint16_t> mic_last_take_{0};
    std::atomic<int>      mic_last_rms_{0};
    std::atomic<int>      mic_last_dc_{0};
    std::atomic<int>      mic_last_min_{0};
    std::atomic<int>      mic_last_max_{0};
    std::atomic<int>      mic_clean_rms_{0};
    std::atomic<uint32_t> mic_read_samples_{0};
    std::atomic<uint32_t> mic_flushes_{0};
    std::atomic<uint16_t> mic_sonix_remain_{0};
    int16_t*              cap_buf_ = nullptr;
    std::atomic<int>      cap_max_{0};
    std::atomic<int>      cap_pos_{0};
    std::atomic<bool>     cap_active_{false};
    std::atomic<uint32_t> btn_cnt_{0};
    std::atomic<int64_t>  last_btn_us_{0};
    std::atomic<uint32_t> sonix_ticks_{0};
    std::atomic<uint32_t> sonix_underruns_{0};
    std::atomic<int>      sonix_tick_rate_{0};
    std::atomic<int>      sonix_tick_rate_min_{999};
    std::atomic<uint32_t> sonix_stalls_{0};
    std::atomic<uint32_t> factory_audio_preempt_{0};
    std::atomic<uint32_t> mouth_cmds_{0};
    std::atomic<uint32_t> anim_cmds_{0};
    std::atomic<uint32_t> anim_during_speech_{0};
    std::atomic<int64_t>  last_spk_push_us_{0};
    std::atomic<uint32_t> tts_underruns_{0};
    uint32_t              diag_prev_ticks_ = 0;
    int64_t               diag_prev_us_ = 0;
    uint32_t              diag_prev_underruns_ = 0;
    bool                  diag_prev_task_run_ = false;
    char                  last_event_[64] = {0};

    // Eye & Hardware PWM Light FX state
    std::atomic<uint8_t>  eye_mode_{1};  // 0=manual, 1=alive, 2=cute, 3=playful, 4=sleepy, 5=drama, 7=est666_once, 8=custom_loop, 9=dj_dance, 10=my_mv1
    std::atomic<bool>     sexy_default_{true};  // NVS tom_cfg:sexy_default (1=Velvet Amethyst sexy eyes default, 0=factory eyes)
    std::atomic<uint8_t>  light_fx_{0};  // 0=solid, 1=breath, 2=heartbeat, 3=party, 4=sleepy
    std::atomic<int>      user_bri_{100};
    std::atomic<int>      sing_bri_override_{0};
    std::atomic<int>      user_vol_{80};
    std::atomic<int64_t>  ai_busy_until_us_{0};
    std::string           custom_loop_anim_;
    std::string           last_vol_cmd_;
    int                   last_fx_bri_ = -1;

    // [E1] Non-blocking timed state machine (processed on IdleTaskLoop, never stalls SPI audio!)
    struct ChoreoStep {
        int64_t due_us = 0;
        char    cmd[48] = {0};
    };
    static constexpr int  kMaxChoreoSteps = 14;
    SemaphoreHandle_t     state_mutex_ = nullptr;
    ChoreoStep            choreo_steps_[kMaxChoreoSteps] = {};
    int                   choreo_count_ = 0;
    int64_t               next_auto_us_ = 0;
    int64_t               idle_resume_us_ = 0;
    bool                  est666_greeted_ = false;

    // Game delayed reveal (e.g. DICE_ROLL -> D_d1_d2 after 1.1s)
    bool                  game_reveal_pending_ = false;
    int64_t               game_reveal_us_ = 0;
    std::string           game_reveal_anim_;

    // DJ Party beat & track loop
    std::string           dj_track_;
    int64_t               dj_next_track_us_ = 0;
    int64_t               dj_next_beat_us_ = 0;
    uint32_t              dj_beat_step_ = 0;

    // On-board countdown timer / 5-stage Pomodoro / sleep-off
    bool                  timer_active_ = false;
    uint32_t              timer_total_sec_ = 0;
    int64_t               timer_end_us_ = 0;
    std::string           timer_mode_;
    uint8_t               pomo_stage_ = 5;
    std::string           timer_skin_;
    int                   timer_saved_fx_ = -1;
    std::atomic<int64_t>  alarm_fx_until_us_{0};

    // Virtual pet & wooden fish counters (in-memory, zero flash wear)
    bool                  muyu_mode_ = false;
    uint32_t              muyu_merit_ = 0;
    int                   pet_hunger_ = 80;
    int                   pet_mood_ = 85;
    int                   pet_aff_ = 40;
    int64_t               last_pet_decay_us_ = 0;

    // [M1] Deferred factory SFX (waits for AI TTS reply to finish so playEffect never preempts TTS!)
    std::atomic<bool>     ai_speaking_{false};
    std::atomic<bool>     think_fx_active_{false};
    std::string           pending_sfx_;
    int64_t               pending_sfx_queued_us_ = 0;
    bool                  pending_sfx_saw_speech_ = false;
    // [Stage 12] Deferred speaking emotion animation (flushed at sentence pause, 0 SD-NAND stall during TTS!)
    std::string           pending_emo_anim_;
    int64_t               pending_emo_us_ = 0;
    // [T1 v1.8.5] Deferred custom skin during speech & pause/resume active EYE_CUSTOM across speech!
    std::string           pending_skin_anim_;
    uint8_t               pending_skin_fx_ = 0;
    int64_t               pending_skin_us_ = 0;
    std::atomic<bool>     skin_paused_{false};
    std::atomic<bool>     skin_resume_pending_{false};

    // [L1] Dedicated PSRAM buffer & SPI write state for Sonix Drive 6 upload (0x5330/0x5331/0x5332)
    static constexpr size_t UPLOAD_BUF_MAX = 1572864;  // 1.5 MB PSRAM, never degrades
    uint8_t*              upload_buf_ = nullptr;
    size_t                upload_buf_cap_ = 0;
    std::atomic<bool>     upload_busy_{false};
    std::atomic<bool>     upload_req_active_{false};
    char                  upload_path_[48] = {0};
    size_t                upload_len_ = 0;
    SonixWriteResult      upload_res_ = SonixWriteResult::OK;
    SemaphoreHandle_t     upload_done_sem_ = nullptr;
    std::atomic<int>      write_open_ack_{-1};
    std::atomic<int>      write_close_ack_{-1};
    std::string           upload_last_name_;
    std::string           upload_last_result_;

    // [P1] Low battery warning & imminent power-off handling (runs in IdleTaskLoop, 0 extra DRAM/tasks)
    std::atomic<uint8_t>  pending_low_batt_{0};      // 0=none, 1=low_battery, 2=battery.low (imminent)
    std::atomic<uint8_t>  stable_low_batt_lv_{0};    // 0=ok, 1=<=15%, 2=<=5% (3 consecutive heartbeats)
    uint8_t               hb_bat_cand_lv_ = 0;
    uint8_t               hb_bat_streak_ = 0;
    std::atomic<int64_t>  last_batt_warn_us_{0};
    uint8_t               last_batt_warn_lv_ = 0;
    uint8_t               deferred_low_batt_ev_ = 0;
    uint8_t               deferred_low_batt_eyes_lv_ = 0;
    int64_t               deferred_low_batt_eyes_us_ = 0;
    bool                  imminent_power_handled_ = false;
};

#endif  // _TOM_SPI_BRIDGE_H_
