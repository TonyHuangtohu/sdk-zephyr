/*
 * TLV320 (DAC3100 class) codec + nRF I2S0 playback for the nRF52840 A2DP sink.
 * The nRF is I2S slave, the codec generates BCLK/LRCK from the 4 MHz MCK.
 */
#ifndef AUDIO_OUT_H_
#define AUDIO_OUT_H_

#include <stdint.h>
#include <stdbool.h>

/* Bring up HFXO, codec reset, I2S (MCK on) and the codec at 48 kHz, play a short beep. */
int audio_out_init(void);

/* Reconfigure the codec clocks for 44100 or 48000 Hz (blocking, ~350 ms). */
int audio_out_set_rate(uint32_t fs);

/* Queue interleaved L/R frames (packed 16 bit) into the playback ring.
 * Returns the number of frames accepted. */
uint32_t audio_out_write(const int16_t *lr, uint32_t frames);

/* Queue silence. */
uint32_t audio_out_write_silence(uint32_t frames);

/* Flush the ring and wait for a new prefill before playing again. */
void audio_out_flush(void);

/* Ring fill in frames and ring capacity in frames. */
uint32_t audio_out_fill(void);
uint32_t audio_out_capacity(void);

/* Statistics: I2S blocks served, underruns (blocks of silence while a stream was active). */
uint32_t audio_out_blocks(void);
uint32_t audio_out_underruns(void);

/* Mark a stream as active so that underruns are counted. */
void audio_out_set_active(bool active);

/* Volume in 0.5 dB steps: 0 .. -100 (codec regs 0x41/0x42 as in the sample). */
void audio_out_volume_step(int delta);

/* Frequency servo, call about once per second: trims the codec PLL fraction so the I2S block
 * rate (measured against the 32 kHz crystal) equals the nominal rate plus bias_ppm.
 * Returns the measured error in ppm (> 0 = codec too fast), 0 if no new measurement. */
int32_t audio_out_servo(int32_t bias_ppm);

#endif /* AUDIO_OUT_H_ */
