#pragma once
#include <stdint.h>

// Talks to a DFPlayer Mini over one wire (ESP32 TX -> DFPlayer RX).
// We only send; we never read replies, so nothing here can block or fail late.
//
// SD card layout this expects:
//     /01/001.mp3 .. /05/001.mp3   five music playlists, one long MP3 each
//
// Voice commands deliberately make no sound; the DFPlayer is only used for
// music, triggered from the phone page (webui.c).

// Sets up the UART and, 2 seconds later (the module's boot time), selects the
// SD card and sets the volume. Safe to call even if no DFPlayer is wired up.
void dfplayer_init(void);

void dfplayer_set_volume(uint8_t vol);              // 0..30 (18 is a good start)
void dfplayer_play(uint8_t folder, uint8_t track);  // /01/003.mp3 -> (1, 3)

// Plays the Nth file on the whole card, ignoring folders entirely. This is the
// oldest and most widely supported DFPlayer command, so it is the best way to
// prove the module, speaker and card work before blaming folder addressing.
void dfplayer_play_track(uint16_t n);
void dfplayer_loop_folder(uint8_t folder);          // play a whole folder, repeating
void dfplayer_next(void);                           // skip to the next track
void dfplayer_prev(void);                           // back to the previous track
void dfplayer_stop(void);
