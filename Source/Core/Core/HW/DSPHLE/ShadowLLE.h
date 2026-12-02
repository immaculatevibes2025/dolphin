// Copyright 2026 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

// Shadow LLE: runs a second, hidden low-level DSP alongside DSP HLE, fed the same
// CPU->DSP mails and control writes, so both produce audio for the same frames.
// The shadow never touches emulated state: its interrupts are dropped, its DMA
// writes to main memory are discarded (except audio output, which is captured),
// and its mails to the CPU are acknowledged internally.
//
// Output (User/Dump/Audio):
//   shadow_hle.wav  - what DSP HLE produced, frame by frame
//   shadow_lle.wav  - what the real ucode produced for the same frames
// Files are named shadow_<game id>_<date-time>_{hle,lle,buses}.wav.
// Enable with [DSP] ShadowLLE = True in Dolphin.ini. Covers the AX (GameCube),
// AXWii and Zelda-family ucodes.

#pragma once

#include <memory>

#include "Common/CommonTypes.h"

namespace DSPHLE::Shadow
{
bool IsEnabled();

// Called from DSPHLE.
void Initialize();
void Shutdown();
void OnControlWrite(u16 value);
void OnMailWrite(u32 mail);
void OnUpdate(int cycles);

// Called by an HLE ucode when it writes a finished output frame.
// samples: interleaved big-endian s16 R,L pairs as written to emulated memory.
void OnHLEOutput(u32 addr, const s16* samples_be, u32 num_frames);

// Same, for ucodes that write separate left and right buffers (Zelda family).
// left/right: host-order s16 samples.
void OnHLEOutputSplit(u32 l_addr, u32 r_addr, const s16* left, const s16* right, u32 num_samples);

// Called from DSP::Host::DMAToDSP while the shadow runs.
void OnShadowDMAToDSP(u16* dst, u32 addr, u32 size);

// Called by HLE AX once per frame in DPL2 mode with its internal buses, each
// 160 samples: main L, main R (before AUXB is mixed in), AUXB L/R as uploaded
// to the CPU, AUXB L/R as returned by the CPU. Written to shadow_hle_buses.wav.
void OnHLEBuses(const int* const bufs[6]);

// True while the shadow core is executing (used to redirect DSP::Host calls).
bool IsRunning();
// Called from DSP::Host::DMAFromDSP while the shadow runs.
void OnShadowDMAFromDSP(const u16* src, u32 addr, u32 size);
}  // namespace DSPHLE::Shadow
