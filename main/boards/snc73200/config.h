#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

#include <driver/gpio.h>

/*
 * SNC73200 board (classic ESP32, no display).
 *
 * Audio is NOT wired to ESP32 I2S: MIC/SPK are on the SNC73200 codec/audio
 * subsystem. SonixAudioCodec bridges PCM over the existing SPI link
 * (MOSI=23 / MISO=19 / SCLK=18 / CS=5 / REQ=4, see sonix_link.h) using the
 * injected 0x4580 AUDIO_XFER / 0x4581 AUDIO_CTRL commands.
 */
#define AUDIO_INPUT_SAMPLE_RATE   16000
#define AUDIO_OUTPUT_SAMPLE_RATE  22050

#define BOOT_BUTTON_GPIO          GPIO_NUM_0
#define BUILTIN_LED_GPIO          GPIO_NUM_2

#endif // _BOARD_CONFIG_H_
