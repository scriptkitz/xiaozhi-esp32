#ifndef _TOM_SPI_AUDIO_CODEC_H_
#define _TOM_SPI_AUDIO_CODEC_H_

#include "audio_codec.h"
#include <atomic>
#include <cstdint>

/**
 * TomSpiAudioCodec — Zero-external-hardware AudioCodec for Talking Tom V27!
 * Streams 16kHz 16-bit mono PCM directly over internal PCB SPI3 between
 * onboard ESP32-WROVER-E and custom Sonix SN73200M1N (TOMX v3.1 + SNAUD01).
 */
class TomSpiAudioCodec : public AudioCodec {
public:
    TomSpiAudioCodec();
    ~TomSpiAudioCodec() override = default;

    void Start() override;
    void SetOutputVolume(int volume) override;
    void EnableInput(bool enable) override;
    void EnableOutput(bool enable) override;

protected:
    int Read(int16_t* dest, int samples) override;
    int Write(const int16_t* data, int samples) override;

private:
    int64_t next_tx_us_ = 0;
    std::atomic<int64_t> last_tx_us_{0};
    std::atomic<int> tx_burst_samples_{0};
    std::atomic<bool> last_tx_was_tts_{false};
    std::atomic<bool> spk_playing_{false};
};

#endif  // _TOM_SPI_AUDIO_CODEC_H_
