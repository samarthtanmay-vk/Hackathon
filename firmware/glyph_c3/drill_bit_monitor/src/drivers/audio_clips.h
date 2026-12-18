// Spoken announcement clips for the speaker (8 kHz, unsigned 8-bit mono PCM).
// EMPTY BY DEFAULT: the speaker plays distinct tone sequences instead, and the
// dashboard speaks the words with the browser's text-to-speech.
//
// To add real speech: record "Drilling stop" and "Change the drill tip" (phone is
// fine), then run
//   python tools/wav_to_header.py drilling_stop.wav change_tip.wav
//     > firmware/glyph_c3/drill_bit_monitor/src/drivers/audio_clips.h
// ~1.5 s per clip = ~12 KB flash each. Needs ENABLE_SPEAKER_OUTPUT=1 and test T6.
#pragma once
#include <stdint.h>

static const uint8_t kClipDrillingStop[1] = {128};
static const uint32_t kClipDrillingStopLen = 0;
static const uint8_t kClipChangeTip[1] = {128};
static const uint32_t kClipChangeTipLen = 0;
