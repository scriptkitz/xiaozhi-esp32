#ifndef _SONIX_AUDIO_CODEC_H
#define _SONIX_AUDIO_CODEC_H

#include "audio_codec.h"

#include <atomic>
#include <cstdint>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

/**
 * AudioCodec bridged to the SNC73200 audio subsystem over SPI (0x4580/0x4581).
 *
 * Uplink   : 16 kHz / mono / s16le  <- 73200 mic ring   (Read)
 * Downlink : 22.05 kHz / mono / s16le -> 73200 out ring (Write)
 *
 * One PumpTask performs half-duplex-free SPI transactions (down + up in the
 * same 0x4580 frame). If the 73200 audio_svc stub is absent the codec stays in
 * degraded mode: Read returns silence, Write drops data, xiaozhi keeps running.
 */
class SonixAudioCodec : public AudioCodec {
public:
    explicit SonixAudioCodec(int input_sample_rate = 16000, int output_sample_rate = 22050);
    ~SonixAudioCodec() override;

    void Start() override;
    void SetOutputVolume(int volume) override;
    void EnableInput(bool enable) override;
    void EnableOutput(bool enable) override;

protected:
    int Read(int16_t* dest, int samples) override;
    int Write(const int16_t* data, int samples) override;

private:
    struct Ring {
        uint8_t* buf = nullptr;
        uint32_t cap = 0;
        uint32_t head = 0;
        uint32_t tail = 0;
        uint32_t used = 0;
        SemaphoreHandle_t lock = nullptr;
    };

    bool InitRing(Ring& ring, uint32_t cap);
    void FreeRing(Ring& ring);
    uint32_t RingWrite(Ring& ring, const uint8_t* data, uint32_t len, bool drop_oldest);
    uint32_t RingRead(Ring& ring, uint8_t* out, uint32_t len);
    void RingClear(Ring& ring);
    void PushMic(const uint8_t* data, uint32_t len);

    static void PumpTaskEntry(void* arg);
    void PumpTask();

    Ring mic_ring_;
    Ring out_ring_;
    uint8_t* down_buf_ = nullptr;
    uint8_t* up_buf_ = nullptr;
    SemaphoreHandle_t mic_sem_ = nullptr;
    TaskHandle_t pump_task_ = nullptr;
    std::atomic<bool> running_{false};
    std::atomic<bool> flush_out_{false};
    uint16_t seq_ = 0;
    uint32_t tx_frames_ = 0;
    uint32_t tx_errors_ = 0;
};

#endif // _SONIX_AUDIO_CODEC_H
