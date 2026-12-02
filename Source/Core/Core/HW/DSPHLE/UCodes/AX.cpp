// Copyright 2008 Dolphin Emulator Project
// SPDX-License-Identifier: GPL-2.0-or-later

#include "Core/HW/DSPHLE/UCodes/AX.h"
#include "Core/HW/DSPHLE/ShadowLLE.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iterator>

#include "Common/ChunkFile.h"
#include "Common/CommonTypes.h"
#include "Common/FileUtil.h"
#include "Common/Hash.h"
#include "Common/IOFile.h"
#include "Common/Logging/Log.h"
#include "Common/Swap.h"
#include "Core/Core.h"
#include "Core/DolphinAnalytics.h"
#include "Core/HW/DSP.h"
#include "Core/HW/DSPHLE/DSPHLE.h"
#include "Core/HW/DSPHLE/MailHandler.h"
#include "Core/HW/DSPHLE/UCodes/AXStructs.h"
#include "Core/HW/Memmap.h"

#define AX_GC
#include "Core/HW/DSPHLE/UCodes/AXVoice.h"

namespace DSP::HLE
{
AXUCode::AXUCode(DSPHLE* dsphle, u32 crc, bool dummy) : UCodeInterface(dsphle, crc)
{
}

AXUCode::AXUCode(DSPHLE* dsphle, u32 crc) : AXUCode(dsphle, crc, false)
{
  INFO_LOG_FMT(DSPHLE, "Instantiating AXUCode: crc={:08x}", crc);

  m_accelerator = std::make_unique<HLEAccelerator>(dsphle->GetSystem().GetDSP());
}

AXUCode::~AXUCode() = default;

void AXUCode::Initialize()
{
  InitializeShared();
}

void AXUCode::InitializeShared()
{
  m_mail_handler.PushMail(DSP_INIT, true);

  LoadResamplingCoefficients(false, 0);
}

bool AXUCode::LoadResamplingCoefficients(bool require_same_checksum, u32 desired_checksum)
{
  constexpr size_t raw_coeffs_size = 0x800 * 2;
  m_coeffs_checksum = std::nullopt;

  const std::array<std::string, 2> filenames{
      File::GetUserPath(D_GCUSER_IDX) + "dsp_coef.bin",
      File::GetSysDirectory() + "/GC/dsp_coef.bin",
  };

  for (const std::string& filename : filenames)
  {
    INFO_LOG_FMT(DSPHLE, "Checking for polyphase resampling coeffs at {}", filename);

    if (File::GetSize(filename) != raw_coeffs_size)
      continue;

    File::IOFile fp(filename, "rb");
    std::array<u8, raw_coeffs_size> raw_coeffs;
    fp.ReadBytes(raw_coeffs.data(), raw_coeffs_size);

    u32 checksum = Common::HashAdler32(raw_coeffs.data(), raw_coeffs_size);
    if (require_same_checksum && checksum != desired_checksum)
      continue;

    std::memcpy(m_coeffs.data(), raw_coeffs.data(), raw_coeffs_size);
    for (auto& coef : m_coeffs)
      coef = Common::swap16(coef);

    INFO_LOG_FMT(DSPHLE, "Using polyphase resampling coeffs from {}", filename);
    m_coeffs_checksum = checksum;
    return true;
  }

  return false;
}

void AXUCode::SignalWorkEnd()
{
  // Signal end of processing
  // TODO: figure out how many cycles this is actually supposed to take

  // The Clone Wars hangs upon initial boot if this interrupt happens too quickly after submitting a
  // command list. When played in DSP-LLE, the interrupt lags by about 160,000 cycles, though any
  // value greater than or equal to 814 will work here. In other games, the lag can be as small as
  // 50,000 cycles (in Metroid Prime) and as large as 718,092 cycles (in Tales of Symphonia!).

  // On the PowerPC side, hthh_ discovered that The Clone Wars tracks a "AXCommandListCycles"
  // variable which matches the aforementioned 160,000 cycles. It's initialized to ~2500 cycles for
  // a minimal, empty command list, so that should be a safe number for pretty much anything a game
  // does.

  // For more information, see https://bugs.dolphin-emu.org/issues/10265.
  constexpr int AX_EMPTY_COMMAND_LIST_CYCLES = 2500;

  m_mail_handler.PushMail(DSP_YIELD, true, AX_EMPTY_COMMAND_LIST_CYCLES);
}

void AXUCode::HandleCommandList()
{
  // Temp variables for addresses computation
  u16 addr_hi, addr_lo;
  u16 addr2_hi, addr2_lo;
  u16 size;

  u32 pb_addr = 0;

  u32 curr_idx = 0;
  bool end = false;
  while (!end)
  {
    u16 cmd = m_cmdlist[curr_idx++];
    if (cmd < 32)
      m_dbg_cmds |= 1u << cmd;
    if (m_prev_dpl2_frame && m_dbg_order_logs < 20)
      m_dbg_order.push_back(cmd);

    switch (cmd)
    {
      // Some of these commands are unknown, or unused in this AX HLE.
      // We still need to skip their arguments using "curr_idx += N".

    case CMD_SETUP:
      addr_hi = m_cmdlist[curr_idx++];
      addr_lo = m_cmdlist[curr_idx++];
      SetupProcessing(HILO_TO_32(addr));
      break;

    case CMD_DL_AND_VOL_MIX:
    {
      addr_hi = m_cmdlist[curr_idx++];
      addr_lo = m_cmdlist[curr_idx++];
      u16 vol_main = m_cmdlist[curr_idx++];
      u16 vol_auxa = m_cmdlist[curr_idx++];
      u16 vol_auxb = m_cmdlist[curr_idx++];
      DownloadAndMixWithVolume(HILO_TO_32(addr), vol_main, vol_auxa, vol_auxb);
      break;
    }

    case CMD_PB_ADDR:
      addr_hi = m_cmdlist[curr_idx++];
      addr_lo = m_cmdlist[curr_idx++];
      pb_addr = HILO_TO_32(addr);
      break;

    case CMD_PROCESS:
      ProcessPBList(pb_addr);
      break;

    case CMD_MIX_AUXA:
    case CMD_MIX_AUXB:
      // These two commands are handled almost the same internally.
      addr_hi = m_cmdlist[curr_idx++];
      addr_lo = m_cmdlist[curr_idx++];
      addr2_hi = m_cmdlist[curr_idx++];
      addr2_lo = m_cmdlist[curr_idx++];
      MixAUXSamples(cmd - CMD_MIX_AUXA, HILO_TO_32(addr), HILO_TO_32(addr2));
      break;

    case CMD_UPLOAD_LRS:
      addr_hi = m_cmdlist[curr_idx++];
      addr_lo = m_cmdlist[curr_idx++];
      UploadLRS(HILO_TO_32(addr));
      break;

    case CMD_SET_LR:
      addr_hi = m_cmdlist[curr_idx++];
      addr_lo = m_cmdlist[curr_idx++];
      SetMainLR(HILO_TO_32(addr));
      break;

    case CMD_UNK_08:
      DolphinAnalytics::Instance().ReportGameQuirk(GameQuirk::UsesUnimplementedAXCommand);
      curr_idx += 10;
      break;  // TODO: check

    case CMD_MIX_AUXB_NOWRITE:
      addr_hi = m_cmdlist[curr_idx++];
      addr_lo = m_cmdlist[curr_idx++];
      MixAUXSamples(1, 0, HILO_TO_32(addr));
      break;

    case CMD_UNK_0A:
    case CMD_UNK_0B:
    case CMD_UNK_0C:
      // nop in all 6 known ucodes we handle here
      break;

    case CMD_MORE:
      addr_hi = m_cmdlist[curr_idx++];
      addr_lo = m_cmdlist[curr_idx++];
      size = m_cmdlist[curr_idx++];

      CopyCmdList(HILO_TO_32(addr), size);
      curr_idx = 0;
      break;

    case CMD_OUTPUT:
      addr_hi = m_cmdlist[curr_idx++];
      addr_lo = m_cmdlist[curr_idx++];
      addr2_hi = m_cmdlist[curr_idx++];
      addr2_lo = m_cmdlist[curr_idx++];
      OutputSamples(HILO_TO_32(addr2), HILO_TO_32(addr));
      break;

    case CMD_END:
      end = true;
      break;

    case CMD_MIX_AUXB_LR:
      addr_hi = m_cmdlist[curr_idx++];
      addr_lo = m_cmdlist[curr_idx++];
      addr2_hi = m_cmdlist[curr_idx++];
      addr2_lo = m_cmdlist[curr_idx++];
      MixAUXBLR(HILO_TO_32(addr), HILO_TO_32(addr2));
      break;

    case CMD_SET_OPPOSITE_LR:
      addr_hi = m_cmdlist[curr_idx++];
      addr_lo = m_cmdlist[curr_idx++];
      SetOppositeLR(HILO_TO_32(addr));
      break;

    case CMD_COMPRESSOR:
    {
      // 0x4e8a8b21 doesn't have this command, but it doesn't range-check
      // the value properly and ends up jumping into a mixer function
      ASSERT(m_crc != 0x4e8a8b21);
      u16 threshold = m_cmdlist[curr_idx++];
      u16 frames = m_cmdlist[curr_idx++];
      addr_hi = m_cmdlist[curr_idx++];
      addr_lo = m_cmdlist[curr_idx++];
      RunCompressor(threshold, frames, HILO_TO_32(addr), 5);
      break;
    }

    // Send the contents of AUXA LRS and AUXB S to RAM, and
    // mix data to MAIN LR and AUXB LR.
    case CMD_SEND_AUX_AND_MIX:
    {
      // Address for AUXA LRS upload
      u16 auxa_lrs_up_hi = m_cmdlist[curr_idx++];
      u16 auxa_lrs_up_lo = m_cmdlist[curr_idx++];

      // Address for AUXB S upload
      u16 auxb_s_up_hi = m_cmdlist[curr_idx++];
      u16 auxb_s_up_lo = m_cmdlist[curr_idx++];

      // Address to read data for Main L
      u16 main_l_dl_hi = m_cmdlist[curr_idx++];
      u16 main_l_dl_lo = m_cmdlist[curr_idx++];

      // Address to read data for Main R
      u16 main_r_dl_hi = m_cmdlist[curr_idx++];
      u16 main_r_dl_lo = m_cmdlist[curr_idx++];

      // Address to read data for AUXB L
      u16 auxb_l_dl_hi = m_cmdlist[curr_idx++];
      u16 auxb_l_dl_lo = m_cmdlist[curr_idx++];

      // Address to read data for AUXB R
      u16 auxb_r_dl_hi = m_cmdlist[curr_idx++];
      u16 auxb_r_dl_lo = m_cmdlist[curr_idx++];

      SendAUXAndMix(HILO_TO_32(auxa_lrs_up), HILO_TO_32(auxb_s_up), HILO_TO_32(main_l_dl),
                    HILO_TO_32(main_r_dl), HILO_TO_32(auxb_l_dl), HILO_TO_32(auxb_r_dl));
      break;
    }

    default:
      ERROR_LOG_FMT(DSPHLE, "Unknown command in AX command list: {:04x}", cmd);
      end = true;
      break;
    }
  }
}

AXMixControl AXUCode::ConvertMixerControl(u32 mixer_control)
{
  u32 ret = 0;

  // TODO: find other UCode versions with different mixer_control values
  if (m_crc == 0x4e8a8b21)
  {
    if (mixer_control & 0x0010)
    {
      // DPL2 mixing
      ret |= MIX_MAIN_L | MIX_MAIN_R;
      if ((mixer_control & 0x0006) == 0)
        ret |= MIX_AUXB_L | MIX_AUXB_R;
      if ((mixer_control & 0x0007) == 1)
        ret |= MIX_AUXA_L | MIX_AUXA_R | MIX_AUXA_S;
    }
    else
    {
      // non-DPL2 mixing
      ret |= MIX_MAIN_L | MIX_MAIN_R;
      if (mixer_control & 0x0001)
        ret |= MIX_AUXA_L | MIX_AUXA_R;
      if (mixer_control & 0x0002)
        ret |= MIX_AUXB_L | MIX_AUXB_R;
      if (mixer_control & 0x0004)
      {
        ret |= MIX_MAIN_S;
        if (ret & MIX_AUXA_L)
          ret |= MIX_AUXA_S;
        if (ret & MIX_AUXB_L)
          ret |= MIX_AUXB_S;
      }
    }
    if (mixer_control & 0x0008)
      ret |= MIX_ALL_RAMPS;
  }
  else
  {
    // newer GameCube ucodes
    if (mixer_control & 0x0001)
      ret |= MIX_MAIN_L;
    if (mixer_control & 0x0002)
      ret |= MIX_MAIN_R;
    if (mixer_control & 0x0004)
      ret |= MIX_MAIN_S;
    if (mixer_control & 0x0008)
      ret |= MIX_MAIN_L_RAMP | MIX_MAIN_R_RAMP | MIX_MAIN_S_RAMP;

    if (mixer_control & 0x0010)
      ret |= MIX_AUXA_L;
    if (mixer_control & 0x0020)
      ret |= MIX_AUXA_R;
    if (mixer_control & 0x0040)
      ret |= MIX_AUXA_L_RAMP | MIX_AUXA_R_RAMP;
    if (mixer_control & 0x0080)
      ret |= MIX_AUXA_S;
    if (mixer_control & 0x0100)
      ret |= MIX_AUXA_S_RAMP;

    if (mixer_control & 0x0200)
      ret |= MIX_AUXB_L;
    if (mixer_control & 0x0400)
      ret |= MIX_AUXB_R;
    if (mixer_control & 0x0800)
      ret |= MIX_AUXB_L_RAMP | MIX_AUXB_R_RAMP;
    if (mixer_control & 0x1000)
      ret |= MIX_AUXB_S;
    if (mixer_control & 0x2000)
      ret |= MIX_AUXB_S_RAMP;

    // TODO: 0x4000 is used for Dolby Pro 2 sound mixing
    // It selects the input surround channel for all AUXB mixing channels.
    // This will only matter once we have ITD support.
  }

  return (AXMixControl)ret;
}

void AXUCode::SetupProcessing(u32 init_addr)
{
  m_dpl2_rears = false;
  m_prev_dpl2_frame = m_old_dpl2_frame;
  if (m_old_dpl2_frame)
    m_dpl2_hold = 64;  // ~320 ms
  else if (m_dpl2_hold > 0)
    --m_dpl2_hold;
  m_old_dpl2_frame = false;
  m_auxb_dpl2_mixed = false;
  const std::array<BufferDesc, 9> buffers = {{
      {m_samples_main_left, 32},
      {m_samples_main_right, 32},
      {m_samples_main_surround, 32},
      {m_samples_auxA_left, 32},
      {m_samples_auxA_right, 32},
      {m_samples_auxA_surround, 32},
      {m_samples_auxB_left, 32},
      {m_samples_auxB_right, 32},
      {m_samples_auxB_surround, 32},
  }};
  InitMixingBuffers<5 /*ms*/>(init_addr, buffers);
}

void AXUCode::DownloadAndMixWithVolume(u32 addr, u16 vol_main, u16 vol_auxa, u16 vol_auxb)
{
  int* buffers_main[3] = {m_samples_main_left, m_samples_main_right, m_samples_main_surround};
  int* buffers_auxa[3] = {m_samples_auxA_left, m_samples_auxA_right, m_samples_auxA_surround};
  int* buffers_auxb[3] = {m_samples_auxB_left, m_samples_auxB_right, m_samples_auxB_surround};
  int** buffers[3] = {buffers_main, buffers_auxa, buffers_auxb};
  u16 volumes[3] = {vol_main, vol_auxa, vol_auxb};

  auto& memory = m_dsphle->GetSystem().GetMemory();
  for (u32 i = 0; i < 3; ++i)
  {
    int* ptr = reinterpret_cast<int*>(memory.GetPointerForRange(addr, 3 * 5 * 32 * sizeof(int)));
    u16 volume = volumes[i];
    for (u32 j = 0; j < 3; ++j)
    {
      int* buffer = buffers[i][j];
      for (u32 k = 0; k < 5 * 32; ++k)
      {
        s64 sample = (s64)(s32)Common::swap32(*ptr++);
        sample *= volume;
        buffer[k] += (s32)(sample >> 15);
      }
    }
  }
}

// Determines if this version of the UCode has a PBLowPassFilter in its AXPB layout.
static bool HasLpf(u32 crc)
{
  return crc != 0x4E8A8B21;
}

// Read a PB from MRAM/ARAM
void AXUCode::ReadPB(Memory::MemoryManager& memory, u32 addr, AXPB& pb)
{
  if (HasLpf(m_crc))
  {
    u16* dst = (u16*)&pb;
    memory.CopyFromEmuSwapped<u16>(dst, addr, sizeof(pb));
  }
  else
  {
    // Skip lpf field.

    char* dst = (char*)&pb;

    constexpr size_t lpf_off = offsetof(AXPB, lpf);
    constexpr size_t lc_off = offsetof(AXPB, loop_counter);

    memory.CopyFromEmuSwapped<u16>((u16*)dst, addr, lpf_off);
    memset(dst + lpf_off, 0, lc_off - lpf_off);
    memory.CopyFromEmuSwapped<u16>((u16*)(dst + lc_off), addr + lpf_off, sizeof(pb) - lc_off);
  }
}

// Write a PB back to MRAM/ARAM
void AXUCode::WritePB(Memory::MemoryManager& memory, u32 addr, const AXPB& pb)
{
  if (HasLpf(m_crc))
  {
    const u16* src = (const u16*)&pb;
    memory.CopyToEmuSwapped<u16>(addr, src, sizeof(pb));
  }
  else
  {
    // We skip lpf in this layout.

    const char* src = (const char*)&pb;
    constexpr size_t lpf_off = offsetof(AXPB, lpf);
    constexpr size_t lc_off = offsetof(AXPB, loop_counter);

    memory.CopyToEmuSwapped<u16>(addr, (const u16*)src, lpf_off);
    memory.CopyToEmuSwapped<u16>(addr + lpf_off, (const u16*)(src + lc_off), sizeof(pb) - lc_off);
  }
}

void AXUCode::ProcessPBList(u32 pb_addr)
{
  // Samples per millisecond. In theory DSP sampling rate can be changed from
  // 32KHz to 48KHz, but AX always process at 32KHz.
  constexpr u32 spms = 32;

  AXPB pb;

  auto& memory = m_dsphle->GetSystem().GetMemory();
  while (pb_addr)
  {
    AXBuffers buffers = {{m_samples_main_left, m_samples_main_right, m_samples_main_surround,
                          m_samples_auxA_left, m_samples_auxA_right, m_samples_auxA_surround,
                          m_samples_auxB_left, m_samples_auxB_right, m_samples_auxB_surround}};

    ReadPB(memory, pb_addr, pb);
    if (pb.running)
    {
      m_dbg_mixctl |= pb.mixer_control;
      // DPL2 voice: old GC ucode signals it with 0x0010, newer ones with 0x4000.
      if (m_crc == 0x4e8a8b21 ? (pb.mixer_control & 0x0010) : (pb.mixer_control & 0x4000))
        m_old_dpl2_frame = true;
      // Temporary: per-voice volumes for DPL2-mode voices, rate limited.
      if ((pb.mixer_control & 0x0600) && (pb.mixer_control & 0x4000) && m_dbg_voice_logs < 3000)
      {
        ++m_dbg_voice_logs;
        const auto& mx = pb.mixer;
        NOTICE_LOG_FMT(DSPHLE,
                       "SURROUNDVOICE pb={:08x} mixctl={:04x} itd={} main={:04x}/{:04x} "
                       "auxA={:04x}/{:04x} auxB={:04x}/{:04x} S main={:04x} auxA={:04x} auxB={:04x}",
                       pb_addr, pb.mixer_control, pb.initial_time_delay.on, mx.main_left.volume,
                       mx.main_right.volume, mx.auxA_left.volume, mx.auxA_right.volume,
                       mx.auxB_left.volume, mx.auxB_right.volume,
                       mx.main_surround.volume, mx.auxA_surround.volume,
                       mx.auxB_surround.volume);
      }
    }

    PBUpdateData updates = LoadPBUpdates(memory, pb);

    for (int curr_ms = 0; curr_ms < 5; ++curr_ms)
    {
      ApplyUpdatesForMs(curr_ms, pb, pb.updates.num_updates, updates);

      ProcessVoice(static_cast<HLEAccelerator*>(m_accelerator.get()), pb, buffers, spms,
                   ConvertMixerControl(pb.mixer_control),
                   m_coeffs_checksum ? m_coeffs.data() : nullptr, false);

      // Forward the buffers
      for (auto& ptr : buffers.ptrs)
        ptr += spms;
    }

    WritePB(memory, pb_addr, pb);
    pb_addr = HILO_TO_32(pb.next_pb);
  }
}

void AXUCode::MixAUXSamples(int aux_id, u32 write_addr, u32 read_addr)
{
  int* buffers[3] = {nullptr};

  switch (aux_id)
  {
  case 0:
    buffers[0] = m_samples_auxA_left;
    buffers[1] = m_samples_auxA_right;
    buffers[2] = m_samples_auxA_surround;
    break;

  case 1:
    buffers[0] = m_samples_auxB_left;
    buffers[1] = m_samples_auxB_right;
    buffers[2] = m_samples_auxB_surround;
    break;
  }

  // First, we need to send the contents of our AUX buffers to the CPU.
  auto& memory = m_dsphle->GetSystem().GetMemory();
  if (write_addr)
  {
    for (auto& buffer : buffers)
    {
      memory.CopyToEmuSwapped(write_addr, buffer, 5 * 32 * sizeof(int));
      write_addr += 5 * 32 * sizeof(int);
    }
  }

  // Then, we read the new temp from the CPU and add to our current
  // temp.
  int* ptr = reinterpret_cast<int*>(memory.GetPointerForRange(
      read_addr, sizeof(m_samples_main_left) + sizeof(m_samples_main_right) +
                     sizeof(m_samples_main_surround)));

  for (auto& sample : m_samples_main_left)
    sample += (int)Common::swap32(*ptr++);
  for (auto& sample : m_samples_main_right)
    sample += (int)Common::swap32(*ptr++);
  for (auto& sample : m_samples_main_surround)
    sample += (int)Common::swap32(*ptr++);
}

void AXUCode::UploadLRS(u32 dst_addr)
{
  auto& memory = m_dsphle->GetSystem().GetMemory();

  for (const auto& samples : {m_samples_main_left, m_samples_main_right, m_samples_main_surround})
  {
    memory.CopyToEmuSwapped(dst_addr, samples, 5 * 32 * sizeof(int));
    dst_addr += 5 * 32 * sizeof(int);
  }
}

void AXUCode::SetMainLR(u32 src_addr)
{
  auto& memory = m_dsphle->GetSystem().GetMemory();
  int* ptr = reinterpret_cast<int*>(memory.GetPointerForRange(src_addr, 5 * 32 * sizeof(int)));
  for (u32 i = 0; i < 5 * 32; ++i)
  {
    int samp = (int)Common::swap32(*ptr++);
    m_samples_main_left[i] = samp;
    m_samples_main_right[i] = samp;
    m_samples_main_surround[i] = 0;
  }
}

void AXUCode::RunCompressor(u16 threshold, u16 release_frames, u32 table_addr, u32 millis)
{
  // check for L/R samples exceeding the threshold
  bool triggered = false;
  for (u32 i = 0; i < 32 * millis; ++i)
  {
    if (std::abs(m_samples_main_left[i]) > int(threshold) ||
        std::abs(m_samples_main_right[i]) > int(threshold))
    {
      triggered = true;
      break;
    }
  }

  const u32 frame_byte_size = 32 * millis * sizeof(s16);
  u32 table_offset = 0;
  if (triggered)
  {
    // one attack frame based on previous frame
    table_offset = m_compressor_pos * frame_byte_size;
    // next frame will start release
    m_compressor_pos = release_frames;
  }
  else if (m_compressor_pos)
  {
    // release
    --m_compressor_pos;
    // the release ramps are located after the attack ramps
    constexpr u32 ATTACK_ENTRY_COUNT = 11;
    table_offset = (ATTACK_ENTRY_COUNT + m_compressor_pos) * frame_byte_size;
  }
  else
  {
    return;
  }

  // apply the selected ramp
  auto& memory = m_dsphle->GetSystem().GetMemory();
  u16* ramp = reinterpret_cast<u16*>(
      memory.GetPointerForRange(table_addr + table_offset, 32 * millis * sizeof(u16)));
  for (u32 i = 0; i < 32 * millis; ++i)
  {
    u16 coef = Common::swap16(*ramp++);
    m_samples_main_left[i] = (s64(m_samples_main_left[i]) * coef) >> 15;
    m_samples_main_right[i] = (s64(m_samples_main_right[i]) * coef) >> 15;
  }
}

namespace
{
constexpr float kChainA[4] = {0.6923878f * 0.6923878f, 0.9360654322959f * 0.9360654322959f,
                              0.9882295226860f * 0.9882295226860f,
                              0.9987488452737f * 0.9987488452737f};
constexpr float kChainB[4] = {0.4021921162426f * 0.4021921162426f,
                              0.8561710882420f * 0.8561710882420f,
                              0.9722909545651f * 0.9722909545651f,
                              0.9952884791278f * 0.9952884791278f};
}  // namespace

float AXUCode::DPL2Shifter::Chain::Process(float in, const float* a2)
{
  float v = in;
  for (int k = 0; k < 4; ++k)
  {
    // y[n] = a^2 * (x[n] + y[n-2]) - x[n-2]
    const float y = a2[k] * (v + y2[k]) - x2[k];
    x2[k] = x1[k];
    x1[k] = v;
    y2[k] = y1[k];
    y1[k] = y;
    v = y;
  }
  return v;
}

void AXUCode::DPL2Shifter::Reset()
{
  ml = mr = sl = sr = Chain{};
  sl_delay = sr_delay = 0.0f;
}

void AXUCode::DPL2Shifter::Process(float ml_in, float mr_in, float sl_in, float sr_in,
                                   float* oml, float* omr, float* osl, float* osr)
{
  // Chain A output delayed one sample, against chain B, gives a steady
  // 90-degree difference (checked numerically from 20 Hz to 14 kHz at 32 kHz).
  *oml = sl_delay;
  *omr = sr_delay;
  sl_delay = ml.Process(ml_in, kChainA);
  sr_delay = mr.Process(mr_in, kChainA);
  *osl = sl.Process(sl_in, kChainB);
  *osr = sr.Process(sr_in, kChainB);
}

void AXUCode::OutputSamples(u32 lr_addr, u32 surround_addr)
{
  // SEND_AUX_AND_MIX can run after MIX_AUXB_LR (Soul Calibur 2 does), so it
  // may have turned the encode back on; the ucode-style mix takes priority.
  if (m_auxb_dpl2_mixed)
    m_dpl2_rears = false;
  if (m_dpl2_rears != m_dpl2_shift.active)
  {
    m_dpl2_shift.Reset();
    m_dpl2_shift.active = m_dpl2_rears;
  }
  {
    const int* bufs[9] = {m_samples_main_left,  m_samples_main_right,  m_samples_main_surround,
                          m_samples_auxA_left,  m_samples_auxA_right,  m_samples_auxA_surround,
                          m_samples_auxB_left,  m_samples_auxB_right,  m_samples_auxB_surround};
    for (int b = 0; b < 9; ++b)
      for (u32 i = 0; i < 5 * 32; ++i)
        m_dbg_peak[b] = std::max(m_dbg_peak[b], std::abs(bufs[b][i]));
    ++m_dbg_frames;
    if (m_dbg_cmds != m_dbg_last_cmds || m_dbg_frames >= 100)
    {
      NOTICE_LOG_FMT(DSPHLE,
                     "SURROUNDDBG crc={:08x} cmds={:08x} mixctl={:04x} dpl2rears={} "
                     "peak mainLRS={} {} {} auxA={} {} {} auxB={} {} {}",
                     m_crc, m_dbg_cmds, m_dbg_mixctl, m_dpl2_rears, m_dbg_peak[0], m_dbg_peak[1],
                     m_dbg_peak[2], m_dbg_peak[3], m_dbg_peak[4], m_dbg_peak[5], m_dbg_peak[6],
                     m_dbg_peak[7], m_dbg_peak[8]);
      m_dbg_last_cmds = m_dbg_cmds;
      m_dbg_frames = 0;
      m_dbg_mixctl = 0;
      for (int& p : m_dbg_peak)
        p = 0;
    }
    m_dbg_cmds = 0;
    if (!m_dbg_order.empty())
    {
      std::string seq;
      for (u16 c : m_dbg_order)
        seq += fmt::format("{:02x} ", c);
      NOTICE_LOG_FMT(DSPHLE, "SURROUNDORDER cmds: {} (dpl2 voices this frame={})", seq,
                     m_old_dpl2_frame);
      m_dbg_order.clear();
      ++m_dbg_order_logs;
    }
  }

  auto& memory = m_dsphle->GetSystem().GetMemory();
  memory.CopyToEmuSwapped(surround_addr, m_samples_main_surround, 5 * 32 * sizeof(int));

  // 32 samples per ms, 5 ms, 2 channels
  short buffer[5 * 32 * 2];

  // Output samples clamped to 16 bits and interlaced RLRLRLRLRL...
  for (u32 i = 0; i < 5 * 32; ++i)
  {
    // HLE surround: matrix-encode the surround bus anti-phase into L/R so a
    // Pro Logic (II) decoder steers it to the rear speakers. 0.7071 = -3 dB.
    const s64 s = (s64(m_samples_main_surround[i]) * 23170) >> 15;
    s64 l = s64(m_samples_main_left[i]) - s;
    s64 r = s64(m_samples_main_right[i]) + s;
    if (m_dpl2_rears)
    {
      // DPL2: the AX library has already computed the surround amounts for each
      // output (e.g. rear-left = AUXB 0.816 L / 0.577 R), so AUXB L/R are the
      // Lt/Rt surround components, not rear-left/rear-right channels. The ucode
      // phase-shifts them by -90/+90 degrees relative to the fronts.
      float ml, mr, sl, sr;
      m_dpl2_shift.Process(float(l), float(r), float(m_samples_auxB_left[i]),
                           float(m_samples_auxB_right[i]), &ml, &mr, &sl, &sr);
      l = s64(ml - sl);
      r = s64(mr + sr);
    }
    s16 left = ClampS16(l);
    s16 right = ClampS16(r);

    buffer[2 * i + 0] = Common::swap16(right);
    buffer[2 * i + 1] = Common::swap16(left);
  }

  memory.CopyToEmu(lr_addr, buffer, sizeof(buffer));
  ::DSPHLE::Shadow::OnHLEOutput(lr_addr, reinterpret_cast<const s16*>(buffer), 5 * 32);
  // One bus frame per output frame (zeros when this frame had no DPL2 mix).
  if (!m_bus_valid)
  {
    std::fill(std::begin(m_bus_main_l), std::end(m_bus_main_l), 0);
    std::fill(std::begin(m_bus_main_r), std::end(m_bus_main_r), 0);
    std::fill(std::begin(m_bus_sent_l), std::end(m_bus_sent_l), 0);
    std::fill(std::begin(m_bus_sent_r), std::end(m_bus_sent_r), 0);
    std::fill(std::begin(m_bus_ret_l), std::end(m_bus_ret_l), 0);
    std::fill(std::begin(m_bus_ret_r), std::end(m_bus_ret_r), 0);
  }
  const int* const buses[6] = {m_bus_main_l, m_bus_main_r, m_bus_sent_l,
                               m_bus_sent_r, m_bus_ret_l,  m_bus_ret_r};
  ::DSPHLE::Shadow::OnHLEBuses(buses);
  m_bus_valid = false;
}

void AXUCode::MixAUXBLR(u32 ul_addr, u32 dl_addr)
{
  // Upload AUXB L/R
  auto& memory = m_dsphle->GetSystem().GetMemory();
  memory.CopyToEmuSwapped(ul_addr, m_samples_auxB_left, sizeof(m_samples_auxB_left));
  memory.CopyToEmuSwapped(ul_addr + sizeof(m_samples_auxB_left), m_samples_auxB_right,
                          sizeof(m_samples_auxB_right));

  // HLE surround: in old-ucode DPL2 mode AUXB L/R are the rear channels.
  // Keep them separate so OutputSamples encodes them as rears instead of
  // adding them to the fronts.
  const bool as_rears = m_old_dpl2_frame || m_prev_dpl2_frame || m_dpl2_hold > 0;
  const bool old_ucode = m_crc == 0x4e8a8b21;
  // The surround components are mixed here, so OutputSamples must not encode
  // AUXB a second time.
  if (as_rears)
    m_auxb_dpl2_mixed = true;

  // Temporary: compare AUXB sent to the CPU with what comes back.
  if (as_rears && m_dbg_auxbret_logs < 2000)
  {
    const int* chk =
        reinterpret_cast<int*>(memory.GetPointerForRange(dl_addr, 2 * 5 * 32 * sizeof(int)));
    double sl = 0, rl = 0, slrl = 0, sr = 0, rr = 0, srrr = 0, rlrr = 0;
    for (u32 i = 0; i < 5 * 32; ++i)
    {
      const double a = m_samples_auxB_left[i], b = (int)Common::swap32(chk[i]);
      const double c = m_samples_auxB_right[i], d = (int)Common::swap32(chk[160 + i]);
      sl += a * a; rl += b * b; slrl += a * b;
      sr += c * c; rr += d * d; srrr += c * d; rlrr += b * d;
    }
    if (sl > 1e6)
    {
      ++m_dbg_auxbret_logs;
      NOTICE_LOG_FMT(DSPHLE,
                     "SURROUNDRET sentL={:.0f} retL={:.0f} corrL={:+.2f} sentR={:.0f} retR={:.0f} "
                     "corrR={:+.2f} retLvsR={:+.2f}",
                     std::sqrt(sl / 160), std::sqrt(rl / 160), slrl / std::sqrt(sl * rl + 1),
                     std::sqrt(sr / 160), std::sqrt(rr / 160), srrr / std::sqrt(sr * rr + 1),
                     rlrr / std::sqrt(rl * rr + 1));
    }
  }

  // Shadow comparison: keep this frame's buses before they are mixed.
  if (as_rears)
  {
    std::copy(std::begin(m_samples_main_left), std::end(m_samples_main_left), m_bus_main_l);
    std::copy(std::begin(m_samples_main_right), std::end(m_samples_main_right), m_bus_main_r);
    std::copy(std::begin(m_samples_auxB_left), std::end(m_samples_auxB_left), m_bus_sent_l);
    std::copy(std::begin(m_samples_auxB_right), std::end(m_samples_auxB_right), m_bus_sent_r);
    const int* ret = reinterpret_cast<int*>(memory.GetPointerForRange(dl_addr, 2 * 5 * 32 * sizeof(int)));
    for (u32 i = 0; i < 5 * 32; ++i)
    {
      m_bus_ret_l[i] = (int)Common::swap32(ret[i]);
      m_bus_ret_r[i] = (int)Common::swap32(ret[160 + i]);
    }
    m_bus_valid = true;
  }

  // Mix AUXB L/R to MAIN L/R, and replace AUXB L/R
  int* ptr = reinterpret_cast<int*>(memory.GetPointerForRange(dl_addr, 2 * 5 * 32 * sizeof(int)));
  for (u32 i = 0; i < 5 * 32; ++i)
  {
    int samp = Common::swap32(*ptr++);
    m_samples_auxB_left[i] = samp;
    // DPL2: the returned AUXB L/R are the Lt/Rt surround components, mixed in
    // anti-phase. The newer ucodes (07f88145 @ 0x0dcc) add L and subtract R,
    // which a shadow-LLE comparison in Soul Calibur 2 confirms (rear L/R
    // correlation -0.94/-0.92, matching LLE). The old ucode (Rogue Squadron 2)
    // matched LLE with the opposite polarity.
    if (as_rears && !old_ucode)
      m_samples_main_left[i] += samp;
    else if (as_rears)
      m_samples_main_left[i] -= samp;
    else
      m_samples_main_left[i] += samp;
  }
  for (u32 i = 0; i < 5 * 32; ++i)
  {
    int samp = Common::swap32(*ptr++);
    m_samples_auxB_right[i] = samp;
    if (as_rears && !old_ucode)
      m_samples_main_right[i] -= samp;
    else
      m_samples_main_right[i] += samp;
  }
}

void AXUCode::SetOppositeLR(u32 src_addr)
{
  auto& memory = m_dsphle->GetSystem().GetMemory();
  int* ptr = reinterpret_cast<int*>(memory.GetPointerForRange(src_addr, 5 * 32 * sizeof(int)));
  for (u32 i = 0; i < 5 * 32; ++i)
  {
    int inp = Common::swap32(*ptr++);
    m_samples_main_left[i] = -inp;
    m_samples_main_right[i] = inp;
    m_samples_main_surround[i] = 0;
  }
}

void AXUCode::SendAUXAndMix(u32 auxa_lrs_up, u32 auxb_s_up, u32 main_l_dl, u32 main_r_dl,
                            u32 auxb_l_dl, u32 auxb_r_dl)
{
  // Upload AUXA LRS
  auto& memory = m_dsphle->GetSystem().GetMemory();
  memory.CopyToEmuSwapped(auxa_lrs_up, m_samples_auxA_left, 32 * 5 * sizeof(int));
  memory.CopyToEmuSwapped(auxa_lrs_up + 32 * 5 * sizeof(int), m_samples_auxA_right,
                          32 * 5 * sizeof(int));
  memory.CopyToEmuSwapped(auxa_lrs_up + 2 * 32 * 5 * sizeof(int), m_samples_auxA_surround,
                          32 * 5 * sizeof(int));

  m_dpl2_rears = true;

  // Upload AUXB S
  memory.CopyToEmuSwapped(auxb_s_up, m_samples_auxB_surround, sizeof(m_samples_auxB_surround));

  // Download buffers and addresses
  const std::array<int*, 4> dl_buffers{
      m_samples_main_left,
      m_samples_main_right,
      m_samples_auxB_left,
      m_samples_auxB_right,
  };
  const std::array<u32, 4> dl_addrs{
      main_l_dl,
      main_r_dl,
      auxb_l_dl,
      auxb_r_dl,
  };

  // Download and mix
  int pre[4] = {}, dl[4] = {};
  int auxb_s_peak = 0;
  for (size_t j = 0; j < 32 * 5; ++j)
    auxb_s_peak = std::max(auxb_s_peak, std::abs(m_samples_auxB_surround[j]));
  for (size_t i = 0; i < dl_buffers.size(); ++i)
  {
    const int* dl_src =
        reinterpret_cast<int*>(memory.GetPointerForRange(dl_addrs[i], 32 * 5 * sizeof(int)));
    for (size_t j = 0; j < 32 * 5; ++j)
    {
      const int v = (int)Common::swap32(*dl_src++);
      pre[i] = std::max(pre[i], std::abs(dl_buffers[i][j]));
      dl[i] = std::max(dl[i], std::abs(v));
      dl_buffers[i][j] += v;
    }
  }
  if ((pre[2] | pre[3] | dl[2] | dl[3]) && m_dbg_sendaux_logs < 3000)
  {
    ++m_dbg_sendaux_logs;
    NOTICE_LOG_FMT(DSPHLE,
                   "SURROUNDSEND voiceMix mainLR={} {} auxBLR={} {} auxBS(up)={} | "
                   "cpuDownload mainLR={} {} auxBLR={} {}",
                   pre[0], pre[1], pre[2], pre[3], auxb_s_peak, dl[0], dl[1], dl[2], dl[3]);
  }
}

void AXUCode::HandleMail(u32 mail)
{
  if (m_upload_setup_in_progress)
  {
    PrepareBootUCode(mail);
    return;
  }

  switch (m_mail_state)
  {
  case MailState::WaitingForCmdListSize:
    if ((mail & MAIL_CMDLIST_MASK) == MAIL_CMDLIST)
    {
      // A command list address is going to be sent next.
      m_cmdlist_size = static_cast<u16>(mail & ~MAIL_CMDLIST_MASK);
      m_mail_state = MailState::WaitingForCmdListAddress;
    }
    else
    {
      ERROR_LOG_FMT(DSPHLE, "Unknown mail sent to AX::HandleMail; expected command list: {:08x}",
                    mail);
    }
    break;

  case MailState::WaitingForCmdListAddress:
    CopyCmdList(mail, m_cmdlist_size);
    HandleCommandList();
    m_cmdlist_size = 0;
    SignalWorkEnd();
    m_mail_state = MailState::WaitingForNextTask;
    break;

  case MailState::WaitingForNextTask:
    if ((mail & TASK_MAIL_MASK) != TASK_MAIL_TO_DSP)
    {
      WARN_LOG_FMT(DSPHLE, "Rendering task without prefix CDD1: {:08x}", mail);
      mail = TASK_MAIL_TO_DSP | (mail & ~TASK_MAIL_MASK);
      // The actual uCode does not check for the CDD1 prefix.
    }

    switch (mail)
    {
    case MAIL_RESUME:
      // Acknowledge the resume request
      m_mail_handler.PushMail(DSP_RESUME, true);
      m_mail_state = MailState::WaitingForCmdListSize;
      break;

    case MAIL_NEW_UCODE:
      m_upload_setup_in_progress = true;
      // Relevant when this uCode is resumed after switching.
      // The resume mail is sent via the NeedsResumeMail() check above
      // (and the flag corresponding to it is set by PrepareBootUCode).
      m_mail_state = MailState::WaitingForCmdListSize;
      break;

    case MAIL_RESET:
      m_dsphle->SetUCode(UCODE_ROM);
      break;

    case MAIL_CONTINUE:
      // We don't have to do anything here - the CPU does not wait for a ACK
      // and sends a cmdlist mail just after.
      m_mail_state = MailState::WaitingForCmdListSize;
      break;

    default:
      WARN_LOG_FMT(DSPHLE, "Unknown task mail: {:08x}", mail);
      break;
    }
    break;
  }
}

void AXUCode::CopyCmdList(u32 addr, u16 size)
{
  if (size >= std::size(m_cmdlist))
  {
    ERROR_LOG_FMT(DSPHLE, "Command list at {:08x} is too large: size={}", addr, size);
    return;
  }

  auto& memory = m_dsphle->GetSystem().GetMemory();
  memory.CopyFromEmuSwapped(m_cmdlist, addr, size * sizeof(u16));
}

void AXUCode::Update()
{
  // Used for UCode switching.
  if (NeedsResumeMail())
  {
    m_mail_handler.PushMail(DSP_RESUME, true);
  }
}

void AXUCode::DoAXState(PointerWrap& p)
{
  p.Do(m_cmdlist);
  p.Do(m_cmdlist_size);
  p.Do(m_mail_state);

  p.Do(m_samples_main_left);
  p.Do(m_samples_main_right);
  p.Do(m_samples_main_surround);
  p.Do(m_samples_auxA_left);
  p.Do(m_samples_auxA_right);
  p.Do(m_samples_auxA_surround);
  p.Do(m_samples_auxB_left);
  p.Do(m_samples_auxB_right);
  p.Do(m_samples_auxB_surround);

  auto old_checksum = m_coeffs_checksum;
  p.Do(m_coeffs_checksum);

  if (p.IsReadMode() && m_coeffs_checksum && old_checksum != m_coeffs_checksum)
  {
    if (!LoadResamplingCoefficients(true, *m_coeffs_checksum))
    {
      Core::DisplayMessage("Could not find the DSP polyphase resampling coefficients used by the "
                           "savestate. Aborting load state.",
                           3000);
      p.SetVerifyMode();
      return;
    }
  }

  p.Do(m_compressor_pos);

  m_accelerator->DoState(p);
}

void AXUCode::DoState(PointerWrap& p)
{
  DoStateShared(p);
  DoAXState(p);
}
}  // namespace DSP::HLE
