#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

#include <driver/gpio.h>

/*
 * SNC73200 board (classic ESP32, no display).
 *
 * Audio is NOT wired to ESP32 I2S: MIC/SPK are on the SNC73200 codec/audio
 * subsystem. TomSpiAudioCodec/TomSpiBridge stream 16k mono PCM over the
 * internal SPI3 link (MOSI=23 / MISO=19 / SCLK=18 / CS=5 / REQ=4) using
 * TOMX v3.1 commands 0x5362 (SPK) / 0x5363 (MIC).
 */
#define AUDIO_INPUT_SAMPLE_RATE   16000
#define AUDIO_OUTPUT_SAMPLE_RATE  16000

#define TOM_SPI_MOSI_GPIO         GPIO_NUM_23
#define TOM_SPI_MISO_GPIO         GPIO_NUM_19
#define TOM_SPI_SCLK_GPIO         GPIO_NUM_18
#define TOM_SPI_CS_GPIO           GPIO_NUM_5
#define TOM_SPI_HANDSHAKE_GPIO    GPIO_NUM_4

#define BOOT_BUTTON_GPIO          GPIO_NUM_0
#define BUILTIN_LED_GPIO          GPIO_NUM_2

#endif // _BOARD_CONFIG_H_
