// SPDX-License-Identifier: BSD-2-Clause-Patent
// Speaker playback on the sheng board (boot argument sheng-audio, bits: 1 serve, 2 play a test tone first, 4 bring up the microphone
// path, 8 press the power button once at 150 s for the lock sound; needs sheng-adsp=2). One kernel thread brings the path up in order:
//   1  pass-through stream mapping in the apps SMMU for the DSP's audio streams, and the DSP's period buffers
//   2  pins: secondary MI2S to the LPASS function, the two amplifier I2C buses, the shared amplifier reset (low 2 ms, then high)
//   3  QUP clocks and the two GENI I2C engines (QUP1 SE5, QUP2 SE0) at 400 kHz from the 19.2 MHz DFS level
//   4  the six CS35L43 amplifiers: identity and configuration (ShengCs35l43.c)
//   5  the audio DSP: "adsp_apps" packet router channel, framework readiness, speaker device and playback stream graphs
//      (ShengAudioReach.c), buffer mapping
//   6  the audio service (ShengAudioService.cpp) that iOS's audio server plug-in opens; with sheng-audio=2 a 750 Hz test tone plays first
//      for sheng-audio-tone-ms (default 1500), attenuated by sheng-audio-atten dB (default 30)
// Then the thread serves the plug-in: on start it powers the amplifiers up, prepares and starts both graphs and keeps four 10 ms
// periods queued at the DSP, each copied from the shared playback ring (ShengAudioAbi.h) as the previous one returns; on stop it stops
// the graphs and powers the amplifiers down. Once the microphone test passed, input requests start and stop the capture graphs the same
// way, and each returned capture period is copied into the shared capture ring. Waiting happens only on this thread: the DSP thread's
// callbacks copy each answer into a ring and wake it.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <libkern/c++/OSSharedPtr.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include "AppsSmmuLock.h"
#include <string.h>
extern "C" {
#include "ShengAdsp.h"
#include "ShengGpr.h"
#include "ShengAudioReach.h"
#include "ShengTfa9874.h"
#include "GeniI2c.h"
#include "TouchBoard.h"
#include "SmmuBypass.h"
#include "QcomRpmh.h"
#include "ShengAudioAbi.h"
#include "NativeIOA2Audio.h"
}
#include <IOKit/IOService.h>
#include <libkern/OSKextLib.h>
#include <mach/kmod.h>

extern kmod_info_t g_kernel_kmod_info;
extern "C" bool sm8550_gcc_update32(volatile uint32_t *,uint32_t,uint32_t) __attribute__((weak_import));

extern "C" ShengAdspChannel *sheng_adsp_channel(const char *, uint32_t, uint32_t, int, const ShengAdspClient *, void *) __attribute__((weak_import));
extern "C" int sheng_adsp_send(ShengAdspChannel *, const void *, uint32_t) __attribute__((weak_import));
// [0] stage (see the list above, x10 for sub-steps, 60 serving; negative: the step that failed), [1] last DSP status, [2] DSP
// answers, [3] buffer map handle, [4] periods sent, [5] periods returned, [6] amplifiers identified (bit per amplifier),
// [7] amplifiers with the PLL locked, [8] amplifiers reporting errors, [9] SMMU result (bit per stream, or an error code << 8),
// [10] bus 0 engine (proto << 24 | clock config), [11] bus 1 engine, [12] last opcode received, [13] I2C failures,
// [14] output starts | stops << 16, [15] ms from start to serving
extern "C" {volatile int32_t native_audio_stats[16];}
extern "C" {volatile int32_t native_audio_passed;}   // buffer answers command() passed on to handle()
// Per amplifier: I2C address, init STATUS0, playing STATUS0, reserved.
extern "C" {volatile uint32_t native_audio_amps[TFA9874_AMPS][4];}
// TFA9874 playing-state register dump (0x00..0x15) per amplifier, for SHLOG001 diagnostics.
extern "C" {volatile uint16_t native_audio_tfa_regs[TFA9874_AMPS][22];}
// Extended TFA9874 dump: 0x20..0x27 (0..7), 0x50..0x58 (8..16), 0x60..0x76 (17..39).
extern "C" {volatile uint16_t native_audio_tfa_ext[TFA9874_AMPS][40];}
// NativeIOA2Audio state snapshot for BootLog [audio-ioa2]:
// [0] published, [1] speaker_running, [2] speaker_starts, [3] control_sets,
// [4] speaker_volume, [5] output_epoch, [6] STATUS0.AMPS mask, [7] MANSCONF rewrite mask.
extern "C" {volatile uint32_t native_audio_ioa2[8];}
static NativeIOA2SharedState gIoa2;
// The microphone path (sheng-audio bit 2, after the speaker graphs): [0] stage (positive progress, negative the step that failed), [1] last PRM
// status, [2] codec rail (bit 0 found, bit 1 voted), [3] TX SoundWire master version, [4] its link status, [5] device status register
// (2 bits per device number), [6] device 1 id bytes 5..4 | 3..0 low word, [7] high word, [8] the codec's efuse register, [9] its chip
// id registers, [10] TX macro MCLK control, [11] VA macro MCLK control, [12] master interrupt status, [13] component parameters,
// [14] reads that timed out, [15] ms the stage took
extern "C" {volatile int32_t native_mic_stats[16];}
// After the TX master start: TX macro 0x0/0x4/0x8/0x90, VA macro 0x0/0x4/0x80, master 0x4/0x18/0x1044/0x104c/0x5060/0x5064/0x5000, the TX
// SoundWire clock pin configuration, the slew register
extern "C" {volatile uint32_t native_mic_regs[16];}
extern "C" {volatile uint64_t native_audio_pa;}   // the DSP period buffer

namespace {
constexpr uint32_t kIntentSize = 512, kIntentCount = 20, kRing = 16, kMessage = 128;
constexpr uint32_t kPort = 0x2001;                   // our GPR port; every answer comes back to it
constexpr uint32_t kRate = SHENG_AUDIO_RATE, kChannels = SHENG_AUDIO_OUT_CHANNELS, kPeriodFrames = SHENG_AUDIO_PERIOD_FRAMES;
constexpr uint32_t kPeriodBytes = kPeriodFrames * kChannels * 2, kSlots = 8, kBufferBytes = 64 * 1024, kRingFrames = SHENG_AUDIO_RING_FRAMES;
// kLeadFrames: the least lead the plug-in is given (300 ms), so the audio server writes that far ahead. Its IO cycles come up to 157 ms
// late (i539: write-ahead -734..6738 frames with a 120 ms safety offset), and each late cycle was a gap; a run raises it when the DSP's
// queue needs more (syncPlayback).
constexpr uint32_t kInFlight = 4, kLeadFrames = 30 * kPeriodFrames, kKeepMs = 5000;
// Capture periods (mono) live in the second half of the DSP buffer; the microphone graphs start in this order and stop in reverse.
constexpr uint32_t kCapBytes = kPeriodFrames * 2, kCapOffset = 32 * 1024, kCapSlots = 8;
const uint32_t kMicUp[2] = {AR_SG_MIC, AR_SG_CAPTURE}, kMicDown[2] = {AR_SG_CAPTURE, AR_SG_MIC};
constexpr uint64_t kGcc = 0x00100000ULL, kTlmm = 0x0f100000ULL, kSmmu = 0x15000000ULL;
constexpr uint64_t kSe[2] = {0x00a98000ULL, 0x00a98000ULL};
// GCC (gcc-sm8550.c): vote registers and bits, branch halt registers, the engines' DFS clock sources.
constexpr uint32_t kVote1 = 0x52008, kVote1Bits = (1u << 18) | (1u << 19) | (1u << 20) | (1u << 21) | (1u << 28);
constexpr uint32_t kVote2 = 0x52010, kVote2Bits = 0u;
constexpr uint32_t kHalts[] = {0x2327c, 0x23280, 0x23284, 0x23294, 0x18754};
constexpr uint32_t kRcg[2] = {0x18760, 0x18760};
// TLMM pins: secondary MI2S (function 1, 8 mA), QUP1 SE6 I2C (gpio48 SDA func 2, gpio49 SCL func 1, pull-up), dual TFA9874 reset.
constexpr unsigned kI2sPins[] = {121, 122, 123, 124}, kI2cSdaPin = 48, kI2cSclPin = 49, kResetPins[TFA9874_AMPS] = {50, 173};
constexpr uint16_t kStreams[] = {0x1001, 0x1081, 0x1061};
// GENI I2C at 400 kHz from 19.2 MHz (i2c-qcom-geni.c): divider 2, high 5, low 11, cycle 22.
constexpr uint32_t kSclCounters = 5u << 20 | 11u << 10 | 22u, kClkCfg = 2u << 4 | 1u;
const int16_t kSine[64] = {0, 3212, 6393, 9512, 12539, 15446, 18204, 20787, 23170, 25329, 27245, 28898, 30273, 31356, 32137, 32609,
    32767, 32609, 32137, 31356, 30273, 28898, 27245, 25329, 23170, 20787, 18204, 15446, 12539, 9512, 6393, 3212, 0, -3212, -6393, -9512,
    -12539, -15446, -18204, -20787, -23170, -25329, -27245, -28898, -30273, -31356, -32137, -32609, -32767, -32609, -32137, -31356, -30273,
    -28898, -27245, -25329, -23170, -20787, -18204, -15446, -12539, -9512, -6393, -3212};

struct Region {OSSharedPtr<IOMemoryMap> keep; uintptr_t va = 0;};
bool mapRegion(uint64_t phys, uint64_t length, Region &region, IOOptionBits cache = kIOMapInhibitCache) {
    IODeviceMemory *memory = IODeviceMemory::withRange(phys, length);
    if (!memory) return false;
    region.keep = OSSharedPtr<IOMemoryMap>(memory->map(kIOMapAnywhere | cache), OSNoRetain);
    memory->release();
    region.va = region.keep ? static_cast<uintptr_t>(region.keep->getVirtualAddress()) : 0;
    return region.va != 0;
}
uint32_t rd32(uintptr_t base, uint32_t reg) {return *reinterpret_cast<volatile uint32_t *>(base + reg);}
void wr32(uintptr_t base, uint32_t reg, uint32_t value) {
    *reinterpret_cast<volatile uint32_t *>(base + reg) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}
void cacheClean(const void *p, size_t len) {
    uint64_t ctr;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const size_t line = 4u << ((ctr >> 16) & 15);
    for (uintptr_t a = reinterpret_cast<uintptr_t>(p) & ~(line - 1), end = reinterpret_cast<uintptr_t>(p) + len; a < end; a += line)
        __asm__ volatile("dc cvac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}
uint32_t ioRd(void *ctx, uint32_t reg) {return rd32(reinterpret_cast<uintptr_t>(ctx), reg);}
void ioWr(void *ctx, uint32_t reg, uint32_t value) {wr32(reinterpret_cast<uintptr_t>(ctx), reg, value);}
uint32_t smmuRd(void *ctx, unsigned o) {return rd32(reinterpret_cast<uintptr_t>(ctx), o);}
void smmuWr(void *ctx, unsigned o, uint32_t v) {wr32(reinterpret_cast<uintptr_t>(ctx), o, v);}
int32_t smmuErrorCode(const char *e) {
    static const char *const names[] = {"SMMU AArch64 stage 1 unsupported", "DMA exceeds SMMU address width", "unsupported SMMU geometry",
        "conflicting stream mapping", "reserved context bank is not a bypass bank", "no free stream-match group",
        "SMMU bypass bank readback", "SMMU stream context readback", "SMMU stream mapping readback", "no free context bank", "bad window",
        "SMMU window bank readback", "SMMU window stream readback"};
    for (unsigned i = 0; i < sizeof names / sizeof *names; ++i) if (strcmp(e, names[i]) == 0) return static_cast<int32_t>(i) + 1;
    return 99;
}
uint64_t nowMs() {uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000000;}
void fail(int step) {native_audio_stats[0] = -step;}
void stage(int step) {native_audio_stats[0] = step;}

struct Audio {
    Region gccLow, gcc18, gcc1e, gcc23, gccVote, smmu, se[2];
    Region pins[16];
    unsigned pinCount;
    GeniI2c bus[2];
    OSSharedPtr<IOBufferMemoryDescriptor> buffer;
    uint8_t *bufferVa;
    uint64_t bufferPa;
    Region low;
    uint64_t dspAddr;   // the buffer as the DSP takes it
    ShengAdspChannel *channel;
    IOLock *lock;
    IOSimpleLock *ringLock;
    struct {uint32_t length; uint8_t data[kMessage];} ring[kRing];
    uint32_t ringHead, ringCount, token, handle;
    volatile uint32_t up;
    uint32_t toneMs, atten, mode;
    // The shared memory of the service (ShengAudioAbi.h).
    OSSharedPtr<IOBufferMemoryDescriptor> control, outRing, inRing;
    ShengAudioControl *ctl;
    int16_t *out;
    volatile uint32_t want;            // ShengAudioOutputRunning / ShengAudioInputRunning as the plug-in asks
    volatile uint32_t serving;         // the service accepts requests
    bool running, statusRead, tone;
    uint64_t next, done, first;        // playback periods: next to send, returned so far, the first of this run (all absolute)
    uint64_t stopAsked;                // ms when the plug-in stopped output; the path stays up kKeepMs longer
    uint32_t inFlight, lastEpoch;
    // Capture for the plug-in's input stream, once the microphone test passed: periods read from the DSP land in the capture ring at
    // capPos, which advances by the frames each one carries (both directions share one clock); syncCapture moves it when the DSP's clock
    // drifts from the host's.
    int16_t *in;
    bool micReady, capturing;
    uint64_t capNext, capDone, capPos;   // capture periods asked and returned; the timeline frame the next captured sample goes to
    uint32_t capInFlight;
};
Audio gAudio;

// DSP thread: copy and wake, nothing else.
void dspState(void *, int up) {
    __atomic_store_n(&gAudio.up, up ? 1u : 0u, __ATOMIC_RELEASE);
    IOLockWakeup(gAudio.lock, &gAudio.ringCount, false);
}
void dspReceive(void *, const uint8_t *data, uint32_t length) {
    IOSimpleLockLock(gAudio.ringLock);
    if (gAudio.ringCount < kRing) {
        auto &slot = gAudio.ring[(gAudio.ringHead + gAudio.ringCount) % kRing];
        slot.length = length < kMessage ? length : kMessage;
        memcpy(slot.data, data, slot.length);
        gAudio.ringCount++;
    }
    IOSimpleLockUnlock(gAudio.ringLock);
    IOLockWakeup(gAudio.lock, &gAudio.ringCount, false);
}
// The next answer, waiting up to ms; false on timeout.
bool nextAnswer(ArAnswer &a, uint32_t ms) {
    const uint64_t end = nowMs() + ms;
    for (;;) {
        uint8_t data[kMessage];
        uint32_t length = 0;
        IOSimpleLockLock(gAudio.ringLock);
        if (gAudio.ringCount) {
            auto &slot = gAudio.ring[gAudio.ringHead];
            length = slot.length;
            memcpy(data, slot.data, length);
            gAudio.ringHead = (gAudio.ringHead + 1) % kRing;
            gAudio.ringCount--;
        }
        IOSimpleLockUnlock(gAudio.ringLock);
        if (length) {
            if (ar_parse(data, length, &a) == ArBad) continue;
            native_audio_stats[2] = native_audio_stats[2] + 1;
            native_audio_stats[12] = (int32_t)a.opcode;
            return true;
        }
        const uint64_t now = nowMs();
        if (now >= end) return false;
        uint64_t deadline;
        clock_interval_to_deadline((uint32_t)(end - now), kMillisecondScale, &deadline);
        IOLockLock(gAudio.lock);
        if (!gAudio.ringCount) IOLockSleepDeadline(gAudio.lock, &gAudio.ringCount, deadline, THREAD_UNINT);
        IOLockUnlock(gAudio.lock);
    }
}
bool send(const uint8_t *packet, uint32_t length) {return length && sheng_adsp_send(gAudio.channel, packet, length) == 0;}
// Sends an APM command and waits for its basic result (or, for the map, the handle).
// Buffer answers that arrive while a command waits for its result belong to the running streams: once the service runs they go to handle()
// ([audio-sync] passed=). Dropping them (until i537) left inFlight / capInFlight counting buffers the DSP had returned, so every graph
// command during playback or capture shrank the DSP's queue until the stream starved: the stutter of playback and recordings.
void handle(const ArAnswer &a);
bool command(uint32_t length, const uint8_t *packet, uint32_t opcode) {
    if (!send(packet, length)) return false;
    ArAnswer a;
    const uint64_t end = nowMs() + 2000;
    while (nowMs() < end) {
        if (!nextAnswer(a, 2000)) break;
        if (a.opcode == AR_OP_MEM_MAP_DONE && opcode == AR_OP_MEM_MAP) {gAudio.handle = a.handle; native_audio_stats[3] = (int32_t)a.handle; return true;}
        if (a.opcode == GPR_OP_BASIC_RESULT && a.result_opcode == opcode) {native_audio_stats[1] = (int32_t)a.status; return a.status == 0;}
        if ((a.opcode == AR_OP_PRM_REQUEST_DONE && opcode == AR_OP_PRM_REQUEST) || (a.opcode == AR_OP_PRM_RELEASE_DONE && opcode == AR_OP_PRM_RELEASE)) {
            native_mic_stats[1] = (int32_t)a.status;
            return a.status == 0;
        }
        if (gAudio.serving && (a.opcode == AR_OP_WRITE_DONE || a.opcode == AR_OP_READ_DONE)) {
            handle(a);
            native_audio_passed = native_audio_passed + 1;
        }
    }
    native_audio_stats[1] = -60;
    return false;
}

// One I2C transfer on bus 0 (QUP1 SE6), waiting by polling (20 us steps, 20 ms per stage of the timeout ladder).
bool tfaTransfer(uint8_t address, const uint8_t *bytes, unsigned length, unsigned readLength, uint16_t *value) {
    GeniI2c &g = gAudio.bus[0];
    g.address = address;
    const int started = readLength ? geni_i2c_start_read_bytes(&g, bytes, length, readLength)
                                   : geni_i2c_start_write_bytes(&g, bytes, length);
    if (started) return false;
    for (int stageLeft = 3; stageLeft > 0; ) {
        for (unsigned i = 0; i < 1000; ++i) {
            const int r = geni_i2c_poll(&g);
            if (r == GeniDone) {if (value) *value = tfa9874_wire_to_u16(g.rx); return true;}
            if (r == GeniFailed) {native_audio_stats[13] = native_audio_stats[13] + 1; return false;}
            IODelay(20);
        }
        const int r = geni_i2c_timeout(&g);
        if (r != GeniPending) break;
        --stageLeft;
    }
    native_audio_stats[13] = native_audio_stats[13] + 1;
    return false;
}
bool tfaWriteReg(uint8_t address, uint8_t reg, uint16_t val) {
    uint8_t tx[3];
    tfa9874_encode_write(reg, val, tx);
    return tfaTransfer(address, tx, 3, 0, nullptr);
}
bool tfaReadReg(uint8_t address, uint8_t reg, uint16_t *val) {
    return tfaTransfer(address, &reg, 1, 2, val);
}
// Runs a TFA9874 operation sequence on one amplifier; false on the first failed transfer.
bool runTfaOps(unsigned amp, const Tfa9874Op *ops, size_t count) {
    const uint8_t address = tfa9874_amp_address(amp);
    for (size_t i = 0; i < count; ++i) {
        const Tfa9874Op &op = ops[i];
        if (op.kind == TFA9874_OP_DELAY) {
            if (op.value >= 1000u) IOSleep(op.value / 1000u);
            if (op.value % 1000u) IODelay(op.value % 1000u);
            continue;
        }
        if (op.kind == TFA9874_OP_WRITE) {
            if (!tfaWriteReg(address, op.reg, op.value)) return false;
            continue;
        }
        uint16_t oldVal = 0;
        if (!tfaReadReg(address, op.reg, &oldVal)) return false;
        const uint16_t newVal = static_cast<uint16_t>((oldVal & static_cast<uint16_t>(~op.mask)) | (op.value & op.mask));
        if (!tfaWriteReg(address, op.reg, newVal)) return false;
    }
    return true;
}

// The DSP's audio streams in pass-through (the bypass bank the storage and touch drivers share). Programming a translating context for
// them reset the board every time (i496 to i502, whatever bank or table): the hypervisor does not let the kernel translate them.
bool setupSmmu() {
    if (!mapRegion(kSmmu, TB_APPS_SMMU_SIZE, gAudio.smmu)) return false;
    struct smmu_io io = {reinterpret_cast<void *>(gAudio.smmu.va), smmuRd, smmuWr};
    AppsSmmuLock smmuGuard;
    if (!smmuGuard.ready()) return false;
    int32_t result = 0;
    for (unsigned i = 0; i < sizeof kStreams / sizeof *kStreams; ++i) {
        struct smmu_plan plan = smmu_plan_bypass(&io, kStreams[i], gAudio.bufferPa, kBufferBytes);
        const char *e = plan.error ? plan.error : smmu_configure_bypass(&io, &plan, kStreams[i]);
        if (!e) result |= 1 << i;
        else if (!(result >> 8)) result |= smmuErrorCode(e) << 8;
    }
    native_audio_stats[9] = result;
    return (result & 1) != 0;
}

// The DSP takes 32-bit buffer addresses (its client hands it 32-bit IOVAs; i491 to i495: a buffer above 4 GiB was refused with status 1),
// and every page the kernel owns lies above 4 GiB. The buffer is 64 KiB of low DRAM the UEFI memory map leaves conventional and nothing
// uses after boot (the gap 0xCCF80000 to 0xD8000000; sheng-audio-pa moves it), mapped write-combined (normal non-cacheable: memset and
// memcpy need normal memory). The DSP takes it as address | stream index << 32: index 1 of the audio streams (0x1001 & 0xf), as its
// client sends it; i491 to i495 sent a 36-bit address, whose upper word the DSP read as stream 8 and refused with status 1.
constexpr uint64_t kLowBuffer = 0xd0000000ULL;
bool setupBuffer() {
    uint64_t pa = kLowBuffer;
    PE_parse_boot_argn("sheng-audio-pa", &pa, sizeof pa);
    if ((pa & 0xfff) || pa + kBufferBytes > 0x100000000ULL || !mapRegion(pa, kBufferBytes, gAudio.low, kIOMapWriteCombineCache)) return false;
    gAudio.bufferPa = pa;
    gAudio.dspAddr = pa | 1ull << 32;
    gAudio.bufferVa = reinterpret_cast<uint8_t *>(gAudio.low.va);
    native_audio_pa = gAudio.bufferPa;
    memset(gAudio.bufferVa, 0, kBufferBytes);
    return true;
}

bool setupPins() {
    auto pin = [](unsigned gpio) -> uintptr_t {
        if (gAudio.pinCount >= 16 || !mapRegion(kTlmm + tb_tlmm_ctl(gpio), 0x1000, gAudio.pins[gAudio.pinCount])) return 0;
        return gAudio.pins[gAudio.pinCount++].va;
    };
    for (unsigned g : kI2sPins) {uintptr_t p = pin(g); if (!p) return false; wr32(p, 0, 1u << 2 | 3u << 6);}
    uintptr_t sda = pin(kI2cSdaPin), scl = pin(kI2cSclPin);
    if (!sda || !scl) return false;
    wr32(sda, 0, (2u << 2) | 3u);            // gpio48: qup1_se6_l0 (SDA), pull-up
    wr32(scl, 0, (1u << 2) | 3u);            // gpio49: qup1_se6_l1 (SCL), pull-up
    uintptr_t resets[TFA9874_AMPS] = {};
    for (unsigned i = 0; i < TFA9874_AMPS; ++i) {
        resets[i] = pin(kResetPins[i]);
        if (!resets[i]) return false;
        wr32(resets[i], 4, 1u << 1);         // active-high reset asserted
        wr32(resets[i], 0, 1u << 9);         // GPIO, output enabled, 2 mA, no pull
    }
    IOSleep(2);
    for (unsigned i = 0; i < TFA9874_AMPS; ++i) wr32(resets[i], 4, 0);   // release reset
    IOSleep(5);
    return true;
}

bool setupClocks() {
    if (!mapRegion(kGcc, 0x1000, gAudio.gccLow) || !mapRegion(kGcc + 0x18000, 0x1000, gAudio.gcc18) ||
        !mapRegion(kGcc + 0x1e000, 0x1000, gAudio.gcc1e) || !mapRegion(kGcc + 0x23000, 0x1000, gAudio.gcc23) ||
        !mapRegion(kGcc + 0x52000, 0x1000, gAudio.gccVote)) return false;
    wr32(gAudio.gccVote.va, TB_GCC_GPLL0_ENABLE & 0xfff, rd32(gAudio.gccVote.va, TB_GCC_GPLL0_ENABLE & 0xfff) | 1u);
    for (unsigned i = 0; i < 10000 && !(rd32(gAudio.gccLow.va, TB_GCC_GPLL0_MODE) & (1u << 31)); ++i) IODelay(10);
    wr32(gAudio.gccVote.va, kVote1 & 0xfff, rd32(gAudio.gccVote.va, kVote1 & 0xfff) | kVote1Bits);
    if (sm8550_gcc_update32) {
        if (!sm8550_gcc_update32(reinterpret_cast<volatile uint32_t *>(gAudio.gccVote.va + (kVote2 & 0xfff)),0,kVote2Bits)) return false;
    } else wr32(gAudio.gccVote.va, kVote2 & 0xfff, rd32(gAudio.gccVote.va, kVote2 & 0xfff) | kVote2Bits);
    auto halt = [](uint32_t reg) -> uint32_t {
        const uintptr_t page = (reg >> 12) == 0x18 ? gAudio.gcc18.va : (reg >> 12) == 0x1e ? gAudio.gcc1e.va : gAudio.gcc23.va;
        return rd32(page, reg & 0xfff);
    };
    bool ok = false;
    for (unsigned i = 0; i < 2000 && !ok; ++i) {
        ok = true;
        for (uint32_t reg : kHalts) {const uint32_t v = halt(reg); if ((v & TB_CBCR_CLK_OFF) && !(v & 2u)) ok = false;}
        if (!ok) IODelay(10);
    }
    return ok;   // never touch an engine without running clocks
}

// Brings one engine to I2C at 400 kHz if the boot loader left it unconfigured, then hands it to the transfer core.
bool setupBus(unsigned b) {
    if (b != 0) return true;
    if (!mapRegion(kSe[b], TB_SE_SIZE, gAudio.se[b])) return false;
    const uintptr_t se = gAudio.se[b].va;
    const uintptr_t rcg = (b == 0 ? gAudio.gcc18.va : gAudio.gcc1e.va) + (kRcg[b] & 0xfff);
    unsigned level = 0xff;
    for (unsigned l = 0; l < TB_DFS_LEVELS && level == 0xff; ++l) {
        const uint64_t hz = tb_dfs_level_hz(rd32(rcg, TB_RCG_PERF_CFG(l)), rd32(rcg, TB_RCG_PERF_M(l)), rd32(rcg, TB_RCG_PERF_N(l)));
        if (hz == 19200000ULL) level = l;
    }
    const uint32_t proto = (rd32(se, GENI_FW_REVISION) >> 8) & 0xff;
    native_audio_stats[10 + b] = (int32_t)(proto << 24 | (rd32(se, GENI_CLK_CFG) & 0xffffff));
    if (proto != GENI_PROTO_I2C) return false;
    if (!(rd32(se, GENI_CLK_CFG) & 1u) || !rd32(se, GENI_SCL_COUNTERS)) {
        if (level == 0xff) return false;
        wr32(se, 0x28, rd32(se, 0x28) | 0x7fu);             // clock gating controls on
        wr32(se, 0xe30, rd32(se, 0xe30) | 0xfu);            // DMA clock gating controls on
        wr32(se, 0x24, 0x7fu);                              // default output control
        wr32(se, 0x20, 1u);                                 // force default
        wr32(se, 0xe18, 0);                                 // no GSI events
        wr32(se, 0x7c, level);
        wr32(se, GENI_CLK_CFG, kClkCfg);
        wr32(se, GENI_SCL_COUNTERS, kSclCounters);
    }
    const GeniIo io = {ioRd, ioWr, reinterpret_cast<void *>(se)};
    uint32_t config = 0;
    if (geni_i2c_prepare(&gAudio.bus[b], &io, 0x40, &config)) return false;
    native_audio_stats[10 + b] = (int32_t)config;
    return true;
}

bool setupAmps() {
    int32_t found = 0;
    for (unsigned amp = 0; amp < TFA9874_AMPS; ++amp) {
        size_t n = 0;
        const Tfa9874Op *ops = tfa9874_init_ops(amp, &n);
        if (!runTfaOps(amp, ops, n)) continue;
        const uint8_t address = tfa9874_amp_address(amp);
        uint16_t status = 0;
        tfaReadReg(address, TFA9874_REG_STATUS0, &status);
        native_audio_amps[amp][0] = address;
        native_audio_amps[amp][1] = status;
        found |= 1 << amp;
    }
    native_audio_stats[6] = found;
    return found != 0;
}

void readAmpStatus() {
    int32_t locked = 0;
    uint32_t ampsReady = 0;
    uint32_t r01Fixed = 0;
    for (unsigned amp = 0; amp < TFA9874_AMPS; ++amp) {
        if (!(native_audio_stats[6] & (1 << amp))) continue;
        const uint8_t address = tfa9874_amp_address(amp);
        uint16_t status = 0;
        if (!tfaReadReg(address, TFA9874_REG_STATUS1, &status)) continue;
        if (!(status & TFA9874_STATUS1_AMPS)) {
            uint16_t r01 = 0;
            if (tfaReadReg(address, 0x01, &r01) && !(r01 & 0x0004u)) {
                if (tfaWriteReg(address, 0x01, static_cast<uint16_t>(r01 | 0x0004u))) {
                    r01Fixed |= 1u << amp;
                    IOSleep(25);
                    tfaReadReg(address, TFA9874_REG_STATUS1, &status);
                }
            }
        }
        native_audio_amps[amp][2] = status;
        native_audio_amps[amp][3] = (status & TFA9874_STATUS1_AMPS) ? 1u : 0u;
        if (status & TFA9874_STATUS1_CLKS) locked |= 1 << amp;
        if (status & TFA9874_STATUS1_AMPS) ampsReady |= 1u << amp;
        for (unsigned r = 0; r < 22; ++r) {
            uint16_t val = 0;
            if (tfaReadReg(address, static_cast<uint8_t>(r), &val)) {
                native_audio_tfa_regs[amp][r] = val;
            }
        }
        for (unsigned i = 0; i < 8; ++i) {
            uint16_t val = 0;
            if (tfaReadReg(address, static_cast<uint8_t>(0x20 + i), &val)) native_audio_tfa_ext[amp][i] = val;
        }
        for (unsigned i = 0; i < 9; ++i) {
            uint16_t val = 0;
            if (tfaReadReg(address, static_cast<uint8_t>(0x50 + i), &val)) native_audio_tfa_ext[amp][8 + i] = val;
        }
        for (unsigned i = 0; i < 23; ++i) {
            uint16_t val = 0;
            if (tfaReadReg(address, static_cast<uint8_t>(0x60 + i), &val)) native_audio_tfa_ext[amp][17 + i] = val;
        }
        IOLog("[tfa%x] 00:%04x 01:%04x 02:%04x 04:%04x 0f:%04x 10:%04x 11:%04x 12:%04x 13:%04x 14:%04x 15:%04x\n",
              address, native_audio_tfa_regs[amp][0x00], native_audio_tfa_regs[amp][0x01],
              native_audio_tfa_regs[amp][0x02], native_audio_tfa_regs[amp][0x04],
              native_audio_tfa_regs[amp][0x0f], native_audio_tfa_regs[amp][0x10],
              native_audio_tfa_regs[amp][0x11], native_audio_tfa_regs[amp][0x12],
              native_audio_tfa_regs[amp][0x13], native_audio_tfa_regs[amp][0x14],
              native_audio_tfa_regs[amp][0x15]);
    }
    native_audio_stats[7] = locked;
    native_audio_stats[8] = static_cast<int32_t>(static_cast<uint32_t>(native_audio_stats[6]) & ~ampsReady);
    native_audio_ioa2[6] = ampsReady;
    native_audio_ioa2[7] = r01Fixed;
}

void powerDownAmps() {
    for (unsigned amp = 0; amp < TFA9874_AMPS; ++amp) {
        if (!(native_audio_stats[6] & (1 << amp))) continue;
        size_t n = 0;
        const Tfa9874Op *ops = tfa9874_power_down_ops(amp, &n);
        runTfaOps(amp, ops, n);
    }
}

bool waitUp(uint32_t ms) {
    const uint64_t end = nowMs() + ms;
    while (!__atomic_load_n(&gAudio.up, __ATOMIC_ACQUIRE)) {
        if (nowMs() >= end) return false;
        IOSleep(10);
    }
    return true;
}

// Asks until the framework manager says ready (status 1), 100 ms apart, at most 100 times.
bool dspReady() {
    uint8_t b[GPR_MAX_PACKET];
    for (unsigned query = 0; query < 100; ++query) {
        const GprPacket q = {.dst_domain = GPR_DOMAIN_ADSP, .src_domain = GPR_DOMAIN_APPS, .src_port = kPort, .dst_port = GPR_PORT_APM,
                             .token = ++gAudio.token, .opcode = GPR_OP_APM_GET_SPF_STATE};
        if (send(b, gpr_encode(b, sizeof b, &q, nullptr, 0))) {
            const uint64_t end = nowMs() + 1000;
            ArAnswer a;
            while (nowMs() < end && nextAnswer(a, 1000)) {
                if (a.opcode == GPR_OP_APM_SPF_STATE) {native_audio_stats[1] = (int32_t)a.status; if (a.status == 1) return true; break;}
                if (a.opcode == GPR_OP_BASIC_RESULT && a.result_opcode == GPR_OP_APM_GET_SPF_STATE) {native_audio_stats[1] = (int32_t)a.status; break;}
            }
        }
        IOSleep(100);
    }
    fail(51);
    return false;
}

bool setupShared() {
    const IOOptionBits shared = static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryKernelUserShared);
    gAudio.control = OSSharedPtr<IOBufferMemoryDescriptor>(IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, 4096, 4096), OSNoRetain);
    gAudio.outRing = OSSharedPtr<IOBufferMemoryDescriptor>(IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared,
        kRingFrames * SHENG_AUDIO_OUT_CHANNELS * 2, 4096), OSNoRetain);
    gAudio.inRing = OSSharedPtr<IOBufferMemoryDescriptor>(IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared,
        kRingFrames * SHENG_AUDIO_IN_CHANNELS * 2, 4096), OSNoRetain);
    if (!gAudio.control || !gAudio.outRing || !gAudio.inRing) return false;
    gAudio.ctl = static_cast<ShengAudioControl *>(gAudio.control->getBytesNoCopy());
    gAudio.out = static_cast<int16_t *>(gAudio.outRing->getBytesNoCopy());
    gAudio.in = static_cast<int16_t *>(gAudio.inRing->getBytesNoCopy());
    memset(gAudio.ctl, 0, 4096);
    memset(gAudio.out, 0, kRingFrames * SHENG_AUDIO_OUT_CHANNELS * 2);
    memset(gAudio.inRing->getBytesNoCopy(), 0, kRingFrames * SHENG_AUDIO_IN_CHANNELS * 2);
    mach_timebase_info_data_t tb;
    clock_timebase_info(&tb);
    ShengAudioControl *c = gAudio.ctl;
    c->rate = kRate; c->out_channels = SHENG_AUDIO_OUT_CHANNELS; c->in_channels = SHENG_AUDIO_IN_CHANNELS;
    c->period_frames = kPeriodFrames; c->ring_frames = kRingFrames; c->lead_frames = kLeadFrames;
    // 128-bit: with the 19.2 MHz timer (timebase 625/12) 1e9 * 12 << 32 overflows 64 bits, which made the shared timeline run 3.5 times
    // too fast for the plug-in and the audio server (113.7 ticks per frame instead of 400): choppy playback and capture until i535.
    c->ticks_per_frame_q32 = (uint64_t)(((__uint128_t)1000000000ULL * tb.denom << 32) / ((uint64_t)kRate * tb.numer));
    c->out_anchor_host = mach_absolute_time();
    c->in_anchor_host = c->out_anchor_host;
    c->version = SHENG_AUDIO_VERSION;
    __atomic_store_n(&c->magic, SHENG_AUDIO_MAGIC, __ATOMIC_RELEASE);
    return true;
}

// [audio-service] peak=: the largest sample magnitude the plug-in's playback (low half) and capture (high half) carried; the boot's test
// tone is not counted.
extern "C" volatile int32_t native_audio_service[8];
void notePeak(const int16_t *p, uint32_t count, unsigned shift) {
    int32_t peak = 0;
    for (uint32_t i = 0; i < count; ++i) {const int32_t v = p[i] < 0 ? -p[i] : p[i]; if (v > peak) peak = v;}
    if (peak > 0x7fff) peak = 0x7fff;
    const uint32_t now = (uint32_t)native_audio_service[7], mine = (now >> shift) & 0xffffu;
    if ((uint32_t)peak > mine) native_audio_service[7] = (int32_t)((now & ~(0xffffu << shift)) | (uint32_t)peak << shift);
}

// The frame of the shared timeline that plays now.
uint64_t framesNow() {
    const uint64_t now = mach_absolute_time(), anchor = gAudio.ctl->out_anchor_host;
    return now > anchor ? (uint64_t)(((__uint128_t)(now - anchor) << 32) / gAudio.ctl->ticks_per_frame_q32) : 0;
}

// [audio-sync]: playback resyncs, the least and most drift of playback from its steady lead (frames), capture resyncs.
extern "C" {volatile int32_t native_audio_sync[5] = {0, 0x7fffffff, -0x7fffffff, 0, 0};}
// The DSP answers a buffer once it has copied it into its own queue, so the steady distance between the next period and the play position
// is whatever the run settles at (i534: 200 to 870 frames, not kInFlight periods). Each run takes it once the queue has filled; when the
// DSP's clock and the host's have drifted three periods from it, the next period is set back to it (one click).
constexpr int64_t kDriftLimit = 3 * kPeriodFrames;
int64_t gBaseLead, gBaseCapture;
void syncPlayback() {
    const uint64_t now = framesNow(), played = gAudio.done - gAudio.first;
    const int64_t lead = (int64_t)(gAudio.next * kPeriodFrames) - (int64_t)now;
    if (played < 2 * kInFlight) return;
    if (played == 2 * kInFlight) {
        // The DSP takes buffers into a queue of its own before it answers, so a period is taken about gBaseLead before it plays. The
        // audio server must have written it by then: the published lead (the plug-in's latency and safety offset follow it) is that
        // plus two periods (i537: with a fixed 3360-frame safety offset 2233 periods were taken before they were written).
        gBaseLead = lead;
        native_audio_sync[4] = (int32_t)lead;
        const int64_t want = lead + 2 * (int64_t)kPeriodFrames;
        gAudio.ctl->lead_frames = (uint32_t)(want < (int64_t)kLeadFrames ? kLeadFrames : want > 24000 ? 24000 : want);
        return;
    }
    const int64_t drift = lead - gBaseLead;
    if (drift < native_audio_sync[1]) native_audio_sync[1] = (int32_t)drift;
    if (drift > native_audio_sync[2]) native_audio_sync[2] = (int32_t)drift;
    if (drift > kDriftLimit || drift < -kDriftLimit) {
        gAudio.next = (uint64_t)((int64_t)now + gBaseLead + kPeriodFrames / 2) / kPeriodFrames;
        native_audio_sync[0] = native_audio_sync[0] + 1;
    }
}
// The same for capture: the distance between the capture position and the play position settles once per run; capPos follows when it
// drifts three periods from that.
void syncCapture() {
    const int64_t gap = (int64_t)framesNow() - (int64_t)gAudio.capPos;
    if (gAudio.capDone < 2 * kInFlight) return;
    if (gAudio.capDone == 2 * kInFlight) {gBaseCapture = gap; return;}
    if (gap - gBaseCapture > kDriftLimit || gBaseCapture - gap > kDriftLimit) {
        gAudio.capPos = (uint64_t)((int64_t)gAudio.capPos + gap - gBaseCapture);
        native_audio_sync[3] = native_audio_sync[3] + 1;
    }
}

// Sends period n (timeline frames n * kPeriodFrames on) from the playback ring through DSP slot n % kSlots. The ring is not a multiple
// of the period, so a period can wrap; outside the test tone the frames taken are cleared, so a frame the plug-in did not write in time
// plays as silence instead of what the ring held one turn earlier (i531: periods past the ring's end read beyond it).
bool submit(uint64_t n) {
    uint8_t b[GPR_MAX_PACKET];
    const uint32_t slot = (uint32_t)(n % kSlots);
    int16_t *dst = reinterpret_cast<int16_t *>(gAudio.bufferVa + slot * kPeriodBytes);
    const bool ioa2Active = !gAudio.tone && gIoa2.speaker_ring && __atomic_load_n(&gIoa2.speaker_running, __ATOMIC_ACQUIRE);
    if (ioa2Active) {
        const uint32_t scaleQ15 = native_ioa2_volume_q15(__atomic_load_n(&gIoa2.speaker_volume, __ATOMIC_RELAXED));
        const uint32_t ringAt = (uint32_t)(((n - gAudio.first) * kPeriodFrames) % NATIVE_IOA2_RING_FRAMES);
        int16_t *ring = gIoa2.speaker_ring;
        for (uint32_t i = 0; i < kPeriodFrames; ++i) {
            const uint32_t idx = ((ringAt + i) % NATIVE_IOA2_RING_FRAMES) * kChannels;
            for (uint32_t ch = 0; ch < kChannels; ++ch) {
                const int32_t raw = ring[idx + ch];
                ring[idx + ch] = 0;
                const int32_t scaled = (raw * (int32_t)scaleQ15) >> 15;
                dst[i * kChannels + ch] = (int16_t)(scaled > 32767 ? 32767 : scaled < -32768 ? -32768 : scaled);
            }
        }
        notePeak(dst, kPeriodFrames * kChannels, 0);
    } else {
        const uint32_t at = (uint32_t)((n * kPeriodFrames) % kRingFrames), head = kRingFrames - at < kPeriodFrames ? kRingFrames - at : kPeriodFrames;
        memcpy(dst, gAudio.out + at * kChannels, head * kChannels * 2);
        if (head < kPeriodFrames) memcpy(dst + head * kChannels, gAudio.out, (kPeriodFrames - head) * kChannels * 2);
        if (!gAudio.tone) {
            memset(gAudio.out + at * kChannels, 0, head * kChannels * 2);
            if (head < kPeriodFrames) memset(gAudio.out, 0, (kPeriodFrames - head) * kChannels * 2);
            // Late: the audio server is running and had not written the period yet (the five seconds kept after a stop do not count).
            uint64_t recent = 0;
            nanoseconds_to_absolutetime(100000000ULL, &recent);
            if ((gAudio.want & ShengAudioOutputRunning) && mach_absolute_time() - gAudio.ctl->out_written_host < recent &&
                gAudio.ctl->out_written < (n + 1) * kPeriodFrames) {
                gAudio.ctl->out_late = gAudio.ctl->out_late + 1;
            }
            // A hole: a period the plug-in had written past that still holds 64 silent frames in a row while sound was playing.
            else if ((gAudio.want & ShengAudioOutputRunning) && gAudio.ctl->out_written >= (n + 1) * kPeriodFrames) {
                uint32_t run = 0, longest = 0, loud = 0;
                for (uint32_t i = 0; i < kPeriodFrames; ++i) {
                    const bool quiet = dst[2 * i] == 0 && dst[2 * i + 1] == 0;
                    run = quiet ? run + 1 : 0;
                    if (run > longest) longest = run;
                    if (!quiet) loud++;
                }
                if (longest >= 64 && loud) gAudio.ctl->out_holes = gAudio.ctl->out_holes + 1;
            }
            notePeak(dst, kPeriodFrames * kChannels, 0);
        }
    }
    cacheClean(dst, kPeriodBytes);
    if (!send(b, ar_write(b, sizeof b, kPort, (uint32_t)n, gAudio.dspAddr + slot * kPeriodBytes, gAudio.handle, kPeriodBytes))) return false;
    native_audio_stats[4] = native_audio_stats[4] + 1;
    gAudio.inFlight++;
    return true;
}

bool graphs(uint32_t opcode) {
    uint8_t b[GPR_MAX_PACKET];
    const uint32_t first = opcode == AR_OP_GRAPH_STOP ? AR_SG_PLAY : AR_SG_SPEAKER, second = first == AR_SG_PLAY ? AR_SG_SPEAKER : AR_SG_PLAY;
    const bool a = command(ar_graph_command(b, sizeof b, kPort, ++gAudio.token, opcode, first), b, opcode);
    const bool c = command(ar_graph_command(b, sizeof b, kPort, ++gAudio.token, opcode, second), b, opcode);
    return a && c;
}

void powerUpAmps() {
    for (unsigned amp = 0; amp < TFA9874_AMPS; ++amp) {
        if (!(native_audio_stats[6] & (1 << amp))) continue;
        size_t n = 0;
        const Tfa9874Op *ops = tfa9874_power_up_ops(amp, &n);
        runTfaOps(amp, ops, n);
    }
}

void enableAmpsAfterClock() {
    for (unsigned amp = 0; amp < TFA9874_AMPS; ++amp) {
        if (!(native_audio_stats[6] & (1 << amp))) continue;
        const uint8_t address = tfa9874_amp_address(amp);
        uint16_t status = 0;
        for (unsigned tries = 0; tries < 10; ++tries) {
            if (tfaReadReg(address, TFA9874_REG_STATUS1, &status) && (status & TFA9874_STATUS1_CLKS)) break;
            IOSleep(5);
        }
        uint16_t r00 = 0;
        if (tfaReadReg(address, 0x00, &r00)) {
            tfaWriteReg(address, 0x00, static_cast<uint16_t>((r00 & ~0x0001u) | 0x0018u));
        }
        uint16_t r01 = 0;
        if (tfaReadReg(address, 0x01, &r01) && !(r01 & 0x0004u)) {
            tfaWriteReg(address, 0x01, static_cast<uint16_t>(r01 | 0x0004u));
            native_audio_ioa2[7] = native_audio_ioa2[7] | (1u << amp);
        }
    }
    IOSleep(25);
    readAmpStatus();
}

void startOutput() {
    if (gAudio.running) return;
    if (!graphs(AR_OP_GRAPH_PREPARE) || !graphs(AR_OP_GRAPH_START)) return;
    // The DSP plays the first period at once, so it is the period of the timeline that plays now; the ones queued behind it follow in
    // order. (i533 labelled it kLeadFrames later, so every period was taken before the audio server wrote it: gaps, stutter and pops.)
    ShengAudioControl *c = gAudio.ctl;
    // The plug-in adds each IO context's mix to the ring, so frames left from the last run must not be in it.
    if (!gAudio.tone) memset(gAudio.out, 0, kRingFrames * kChannels * 2);
    gAudio.next = gAudio.done = gAudio.first = (framesNow() + kPeriodFrames - 1) / kPeriodFrames;
    gAudio.lastEpoch = __atomic_load_n(&gIoa2.output_epoch, __ATOMIC_ACQUIRE);
    c->out_frames = 0;
    gAudio.inFlight = 0;
    gAudio.statusRead = false;
    gAudio.running = true;
    while (gAudio.inFlight < kInFlight && submit(gAudio.next)) gAudio.next++;
    // Bring up TFA9874 amps only after MI2S clocks and initial PCM periods are running.
    powerUpAmps();
    enableAmpsAfterClock();
    __atomic_or_fetch(&c->state, ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
    native_audio_stats[14] = native_audio_stats[14] + 1;
}

void stopOutput() {
    if (!gAudio.running) return;
    gAudio.running = false;
    graphs(AR_OP_GRAPH_STOP);
    powerDownAmps();
    __atomic_and_fetch(&gAudio.ctl->state, ~ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
    native_audio_stats[14] = native_audio_stats[14] + (1 << 16);
}

extern "C" {extern volatile int32_t native_mic_capture[8];}
// Asks the DSP to fill capture period n.
bool askCapture(uint64_t n) {
    uint8_t b[GPR_MAX_PACKET];
    const uint32_t slot = (uint32_t)(n % kCapSlots);
    if (!send(b, ar_read(b, sizeof b, kPort, (uint32_t)n, gAudio.dspAddr + kCapOffset + slot * kCapBytes, gAudio.handle, kCapBytes))) return false;
    gAudio.capInFlight++;
    return true;
}

void startInput() {
    if (gAudio.capturing || !gAudio.micReady) return;
    uint8_t b[GPR_MAX_PACKET];
    for (uint32_t sg : kMicUp) command(ar_graph_command(b, sizeof b, kPort, ++gAudio.token, AR_OP_GRAPH_PREPARE, sg), b, AR_OP_GRAPH_PREPARE);
    for (uint32_t sg : kMicUp)
        if (!command(ar_graph_command(b, sizeof b, kPort, ++gAudio.token, AR_OP_GRAPH_START, sg), b, AR_OP_GRAPH_START)) return;
    ShengAudioControl *c = gAudio.ctl;
    gAudio.capPos = framesNow();
    c->in_written = gAudio.capPos;
    c->in_frames = 0;
    memset(gAudio.in, 0, kRingFrames * 2);
    gAudio.capNext = gAudio.capDone = 0;
    gAudio.capInFlight = 0;
    gAudio.capturing = true;
    while (gAudio.capInFlight < kInFlight && askCapture(gAudio.capNext)) gAudio.capNext++;
    __atomic_or_fetch(&c->state, ShengAudioInputRunning, __ATOMIC_ACQ_REL);
    native_audio_stats[14] = native_audio_stats[14] + (1 << 8);
}

void stopInput() {
    if (!gAudio.capturing) return;
    gAudio.capturing = false;
    uint8_t b[GPR_MAX_PACKET];
    for (uint32_t sg : kMicDown) command(ar_graph_command(b, sizeof b, kPort, ++gAudio.token, AR_OP_GRAPH_STOP, sg), b, AR_OP_GRAPH_STOP);
    __atomic_and_fetch(&gAudio.ctl->state, ~ShengAudioInputRunning, __ATOMIC_ACQ_REL);
    native_audio_stats[14] = native_audio_stats[14] + (1 << 24);
}

// A returned capture buffer goes to the capture ring at the capture position. The DSP fills a buffer with whole frames of its own and may
// return fewer bytes than asked, from an offset into the buffer (i514: 956.6 bytes on average for 960); only those samples are taken, and
// the position advances by them. Copying whole periods put a few stale samples into every short one: the clicks of the recordings.
void captured(const ArAnswer &a) {
    if (gAudio.capInFlight) gAudio.capInFlight--;
    const uint32_t slot = (uint32_t)((a.address - (gAudio.dspAddr + kCapOffset)) / kCapBytes) % kCapSlots;
    const uint32_t offset = a.offset < kCapBytes ? a.offset & ~1u : 0, bytes = a.data_bytes < kCapBytes - offset ? a.data_bytes : kCapBytes - offset;
    const int16_t *src = reinterpret_cast<const int16_t *>(gAudio.bufferVa + kCapOffset + slot * kCapBytes + offset);
    const uint32_t count = bytes / 2;
    syncCapture();
    const uint64_t t = gAudio.capPos;
    for (uint32_t i = 0; i < count; ++i) gAudio.in[(t + i) % kRingFrames] = src[i];
    if (count) notePeak(src, count, 16);
    gAudio.capPos = t + count;
    gAudio.ctl->in_written = gAudio.capPos;
    if (count < kPeriodFrames) native_audio_sync[3] = native_audio_sync[3] + (1 << 16);
    gAudio.capDone++;
    gAudio.ctl->in_frames = gAudio.ctl->in_frames + count;
    native_mic_capture[3] = native_mic_capture[3] + 1;
    if (gAudio.capturing) while (gAudio.capInFlight < kInFlight && askCapture(gAudio.capNext)) gAudio.capNext++;
}

void handle(const ArAnswer &a) {
    if (a.opcode == AR_OP_WRITE_DONE) {
        native_audio_stats[5] = native_audio_stats[5] + 1;
        if (a.status) native_audio_stats[1] = (int32_t)a.status;
        if (gAudio.inFlight) gAudio.inFlight--;
        gAudio.done++;
        gAudio.ctl->out_frames = (gAudio.done - gAudio.first) * kPeriodFrames;
        if (gAudio.running) {
            if (!gAudio.tone && __atomic_load_n(&gIoa2.published, __ATOMIC_ACQUIRE)) {
                native_ioa2_on_output_dma(NATIVE_IOA2_ROUTE_SPEAKER, (gAudio.done - gAudio.first) * kPeriodFrames, mach_absolute_time());
            } else if (!gAudio.tone) {
                syncPlayback();
            }
            while (gAudio.inFlight < kInFlight && submit(gAudio.next)) gAudio.next++;
        }
        if (gAudio.running && !gAudio.statusRead && gAudio.done - gAudio.first == 10) {readAmpStatus(); gAudio.statusRead = true;}
    } else if (a.opcode == AR_OP_READ_DONE) {
        captured(a);
    } else if (a.opcode == GPR_OP_BASIC_RESULT && a.status) {
        native_audio_stats[1] = (int32_t)a.status;
    }
}

// Serves requests and answers until the end of time; with ms > 0 it returns after ms (the test tone).
void serve(uint32_t ms) {
    const uint64_t end = ms ? nowMs() + ms : 0;
    for (;;) {
        const uint32_t want = __atomic_load_n(&gAudio.want, __ATOMIC_ACQUIRE);
        if (!ms) {
            const bool ioa2Want = __atomic_load_n(&gIoa2.speaker_running, __ATOMIC_ACQUIRE) != 0;
            // The path stays up kKeepMs after the plug-in stops: the amplifiers' power-up would cut the start of the next sound.
            if (ioa2Want || (want & ShengAudioOutputRunning)) {gAudio.stopAsked = 0; if (!gAudio.running) startOutput();}
            else if (gAudio.running && !gAudio.stopAsked) gAudio.stopAsked = nowMs();
            else if (gAudio.running && nowMs() - gAudio.stopAsked >= kKeepMs) {gAudio.stopAsked = 0; stopOutput();}
            if ((want & ShengAudioInputRunning) && !gAudio.capturing) startInput();
            if (!(want & ShengAudioInputRunning) && gAudio.capturing) stopInput();
            if (__atomic_load_n(&gIoa2.published, __ATOMIC_ACQUIRE)) native_ioa2_audio_tick();
            const uint32_t curEpoch = __atomic_load_n(&gIoa2.output_epoch, __ATOMIC_ACQUIRE);
            if (curEpoch != gAudio.lastEpoch) {
                gAudio.lastEpoch = curEpoch;
                if (gAudio.running) gAudio.first = gAudio.done;
            }
            native_audio_ioa2[0] = __atomic_load_n(&gIoa2.published, __ATOMIC_ACQUIRE);
            native_audio_ioa2[1] = __atomic_load_n(&gIoa2.speaker_running, __ATOMIC_ACQUIRE);
            native_audio_ioa2[2] = __atomic_load_n(&gIoa2.speaker_starts, __ATOMIC_RELAXED);
            native_audio_ioa2[3] = __atomic_load_n(&gIoa2.control_sets, __ATOMIC_RELAXED);
            native_audio_ioa2[4] = __atomic_load_n(&gIoa2.speaker_volume, __ATOMIC_RELAXED);
            native_audio_ioa2[5] = curEpoch;
        }
        ArAnswer a;
        if (nextAnswer(a, gAudio.running || gAudio.capturing ? 100 : 1000)) handle(a);
        if (end && nowMs() >= end) return;
    }
}

void playTone() {
    const unsigned shift = gAudio.atten / 6 > 15 ? 15 : gAudio.atten / 6;
    for (uint32_t i = 0; i < kRingFrames; ++i) gAudio.out[2 * i] = gAudio.out[2 * i + 1] = (int16_t)(kSine[i % 64] >> shift);
    gAudio.tone = true;
    startOutput();
    serve(gAudio.toneMs);
    // Silence through the DSP's queue before the amplifiers power down, so the tone does not end in a click.
    memset(gAudio.out, 0, kRingFrames * kChannels * 2);
    serve(80);
    stopOutput();
    gAudio.tone = false;
    memset(gAudio.out, 0, kRingFrames * kChannels * 2);
    native_audio_service[7] = 0;
    stage(57);
}

// sheng-audio bit 8: an unattended check of the iOS output path. At 150 s of uptime one synthetic power button press locks the screen,
// and SpringBoard plays its lock sound through the audio server, the plug-in and this service; [audio-service] then counts the requests.
extern "C" bool sheng_buttons_press(uint32_t mask, uint32_t ms) __attribute__((weak_import));
void lockSoundThread(void *, wait_result_t) {
    uint64_t up = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &up);
    const uint64_t at = 150ull * 1000000000ull;
    if (up < at) IOSleep((uint32_t)((at - up) / 1000000ull));
    native_audio_service[6] = sheng_buttons_press && sheng_buttons_press(1u << 1, 150) ? 1 : -1;
}

bool openGraphs() {
    uint8_t b[GPR_MAX_PACKET];
    const ArFormat f = {kRate, 16, kChannels};
    if (!command(ar_open_speaker_device(b, sizeof b, kPort, ++gAudio.token), b, AR_OP_GRAPH_OPEN)) {fail(54); return false;}
    if (!command(ar_config_speaker_device(b, sizeof b, kPort, ++gAudio.token, &f), b, AR_OP_SET_CFG)) {fail(55); return false;}
    if (!command(ar_open_playback_stream(b, sizeof b, kPort, ++gAudio.token), b, AR_OP_GRAPH_OPEN)) {fail(56); return false;}
    if (!command(ar_config_playback_stream(b, sizeof b, kPort, ++gAudio.token, &f), b, AR_OP_SET_CFG)) {fail(57); return false;}
    if (!command(ar_config_playback_shmem(b, sizeof b, kPort, ++gAudio.token, &f), b, AR_OP_SET_CFG)) {fail(58); return false;}
    if (!command(ar_map(b, sizeof b, kPort, ++gAudio.token, gAudio.dspAddr, kBufferBytes), b, AR_OP_MEM_MAP)) {fail(53); return false;}
    return true;
}

// ---- the microphones (sheng-audio bit 2) ----
// The codec (WCD938x) sits on the TX SoundWire master of the low power audio subsystem. Every LPASS register below (pins, VA and TX
// macros, SoundWire) is unclocked until the DSP's PRM grants the macro and digital codec votes: they are touched only after those succeed.
constexpr uint64_t kLpassTlmm = 0x06e80000ULL, kLpassSlew = 0x07250000ULL + 0xa000, kTxMacro = 0x06ae0000ULL, kVaMacro = 0x06d44000ULL,
    kSwrTx = 0x06d30000ULL;
constexpr unsigned kWcdResetPin = 108;
void micStage(int s) {native_mic_stats[0] = s;}
void micFail(int s) {native_mic_stats[0] = -s;}

// The codec's 1.8 V rail (vreg_l15b_1p8) through active TCS 2 of the apps RSC (0: the WiFi bring-up, 1: the DSP's proxy votes).
bool micRail() {
    // A copy of the command database, held only while the rail is voted (a static copy would sit in the kernel's __DATA).
    constexpr size_t kDbSize = 0x20000;
    struct CmdDbCopy {uint8_t *bytes = static_cast<uint8_t *>(IOMallocData(kDbSize)); ~CmdDbCopy() {if (bytes) IOFreeData(bytes, kDbSize);}} copy;
    uint8_t *const db = copy.bytes;
    if (!db) return false;
    Region dbw, rsc;
    if (!mapRegion(0x81c60000ULL, kDbSize, dbw)) return false;
    for (size_t i = 0; i < kDbSize; i += 4) {const uint32_t w = rd32(dbw.va, (uint32_t)i); memcpy(db + i, &w, 4);}
    QcomRpmhResource res;
    if (qcom_cmd_db_find(db, kDbSize, "ldob15", &res)) return false;
    native_mic_stats[2] = 1;
    if (!mapRegion(0x17a20000ULL, 0x10000, rsc)) return false;
    const QcomRscLayout layout = qcom_rsc_layout(rd32(rsc.va, 0));
    AppsSmmuLock tcsOwner;   // TCS 2 is shared with the USB rails
    auto send = [&](uint32_t address, uint32_t value) {
        QcomRpmhWrite writes[16];
        const unsigned n = qcom_rpmh_active_request(&layout, 2, &address, &value, 1, writes, 16);
        for (unsigned i = 0; i < n; ++i) wr32(rsc.va, 0xd00 + writes[i].offset, writes[i].value);
        IOSleep(2);
        const unsigned m = qcom_rpmh_finish(&layout, 2, writes, 16);
        for (unsigned i = 0; i < m; ++i) wr32(rsc.va, 0xd00 + writes[i].offset, writes[i].value);
    };
    send(res.address + 8, 7);       // high power mode
    send(res.address, 1800);
    send(res.address + 4, 1);
    native_mic_stats[2] = 3;
    return true;
}

// The PRM commands go out from the PRM's own port, as its client sends them (i504: from our port the first vote was refused with status 1).
// [1] the three results: status of the macro vote | digital codec vote << 8 | clock request << 16 (0xff: no answer).
bool micPrm() {
    uint8_t b[GPR_MAX_PACKET];
    uint32_t statuses = 0;
    auto run = [&](uint32_t n) {
        native_mic_stats[1] = -1;
        const bool done = command(n, b, AR_OP_PRM_REQUEST);
        return done ? 0u : native_mic_stats[1] == -1 ? 0xffu : ((uint32_t)native_mic_stats[1] & 0xffu ? (uint32_t)native_mic_stats[1] & 0xffu : 0xfeu);
    };
    statuses |= run(ar_prm_vote(b, sizeof b, AR_PRM_IID, ++gAudio.token, AR_HW_MACRO, 1));
    statuses |= run(ar_prm_vote(b, sizeof b, AR_PRM_IID, ++gAudio.token, AR_HW_DCODEC, 1)) << 8;
    // The TX core clock: 19.2 MHz "couple no" as the macro drivers ask, else 9.6 MHz, else attribute 0 (i505 refused the first with 1).
    // [1] bits 31:24 say which one the DSP took (1 to 3, 0 none).
    static const struct {uint32_t hz, attribute;} clocks[] = {{19200000, 1}, {9600000, 1}, {19200000, 0}};
    uint32_t taken = 0, clock = 0;
    for (unsigned i = 0; i < 3 && !taken; ++i) {
        clock = run(ar_prm_clock_attr(b, sizeof b, AR_PRM_IID, ++gAudio.token, AR_CLK_TX_CORE_MCLK, clocks[i].hz, clocks[i].attribute));
        if (!clock) taken = i + 1;
    }
    statuses |= clock << 16 | taken << 24;
    native_mic_stats[1] = (int32_t)statuses;
    return (statuses & 0xffffu) == 0;   // register access needs the two votes; the clock only drives the bus
}

// SoundWire command FIFO of the TX master (v2.0 layout).
struct Swr {Region r; uint8_t id;};
Swr gSwr;
uint32_t swrPack(uint8_t data, uint8_t dev, uint8_t id, uint16_t reg) {return reg | (uint32_t)id << 16 | (uint32_t)dev << 20 | (uint32_t)data << 24;}
uint8_t nextId() {gSwr.id = gSwr.id < 14 ? gSwr.id + 1 : 0; return gSwr.id;}
bool swrWrite(uint8_t dev, uint16_t reg, uint8_t value) {
    for (unsigned i = 0; i < 100 && ((rd32(gSwr.r.va, 0x5050) >> 8) & 0x1f) >= 8; ++i) IODelay(50);
    wr32(gSwr.r.va, 0x5020, swrPack(value, dev, nextId(), reg));
    return true;
}
bool swrRead(uint8_t dev, uint16_t reg, uint8_t *value) {
    const uint8_t id = nextId();
    wr32(gSwr.r.va, 0x5024, swrPack(1, dev, id, reg));
    for (unsigned i = 0; i < 200; ++i) {
        if ((rd32(gSwr.r.va, 0x5050) >> 16) & 0x1f) {
            const uint32_t v = rd32(gSwr.r.va, 0x5040);
            if (((v >> 8) & 0xf) == id) {*value = (uint8_t)v; return true;}
            wr32(gSwr.r.va, 0x308, 1);   // flush and give up on a stale answer
            break;
        }
        IODelay(50);
    }
    native_mic_stats[14] = native_mic_stats[14] + 1;
    return false;
}

// The capture stream of one microphone (the board's "Mic1" route: AMIC3 on micbias 3 into ADC2, slave data port 1 channel 2, master
// port 2, TX decimator 0 from SWR_MIC1, codec DMA TX3) for sheng-audio bit 2, run for about two seconds: [0] stage (positive progress,
// negative the failing step), [1] last DSP status, [2] periods asked, [3] periods returned, [4] bytes, [5] peak, [6] mean absolute value,
// [7] non-zero samples
extern "C" {volatile int32_t native_mic_capture[8];}
bool swrUpdate(uint8_t dev, uint16_t reg, uint8_t mask, uint8_t value) {
    uint8_t v = 0;
    if (!swrRead(dev, reg, &v)) return false;
    return swrWrite(dev, reg, (uint8_t)((v & ~mask) | (value & mask)));
}
void capStage(int s) {native_mic_capture[0] = s;}
bool micStream(uint8_t dev, uintptr_t tx, uintptr_t m) {
    capStage(1);
    // Codec start (the codec driver's io_init), with the hardware's 1 ms and 10 ms waits.
    bool ok = swrUpdate(dev, 0x3103, 0x0e, 0x0e) && swrUpdate(dev, 0x3103, 0x80, 0x80);
    IOSleep(1);
    ok = ok && swrUpdate(dev, 0x3103, 0x40, 0x40);
    IOSleep(1);
    ok = ok && swrUpdate(dev, 0x312a, 0x10, 0) && swrUpdate(dev, 0x3029, 0xf0, 0x80) && swrUpdate(dev, 0x3001, 0x80, 0x80) &&
         swrUpdate(dev, 0x3001, 0x40, 0x40);
    IOSleep(10);
    ok = ok && swrUpdate(dev, 0x3001, 0x40, 0) && swrUpdate(dev, 0x345b, 0x02, 0x02) && swrUpdate(dev, 0x31e1, 0xff, 0x14) &&
         swrUpdate(dev, 0x31df, 0x1f, 0x08);
    static const uint8_t fb[5] = {0x55, 0x44, 0x11, 0, 0};
    for (unsigned i = 0; i < 5 && ok; ++i) ok = swrWrite(dev, (uint16_t)(0x34d0 + i), fb[i]);
    for (uint16_t r : (const uint16_t[]){0x306b, 0x306e, 0x3071, 0x3074}) ok = ok && swrUpdate(dev, r, 0xe0, 0xe0);
    ok = ok && swrUpdate(dev, 0x308f, 0x01, 0);
    if (!ok) {capStage(-1); return false;}
    capStage(2);
    // Micbias 3 at 2.75 V, then on; ADC2 from INP3 (AMIC3); the ADC clocks; ADC2 request in normal mode; ADC2 gain 18 (of 20; recordings
    // at 10 were quiet, i533).
    ok = swrUpdate(dev, 0x3025, 0x3f, 0x23) && swrUpdate(dev, 0x3409, 0xf0, 0xf0) && swrUpdate(dev, 0x3408, 0x10, 0x10) &&
         swrUpdate(dev, 0x3417, 0x01, 0x01) && swrUpdate(dev, 0x3025, 0xc0, 0x40) && swrUpdate(dev, 0x3127, 0x80, 0x80) &&
         swrUpdate(dev, 0x3408, 0x18, 0x18) && swrUpdate(dev, 0x3457, 0x03, 0x02) && swrUpdate(dev, 0x300f, 0x20, 0x20) &&
         swrUpdate(dev, 0x3410, 0xf0, 0x30) && swrUpdate(dev, 0x3409, 0x20, 0x20) && swrUpdate(dev, 0x300f, 0x20, 0) &&
         swrUpdate(dev, 0x300f, 0x1f, 18);
    if (!ok) {capStage(-2); return false;}
    capStage(3);
    // Slave data port 1 (ADC1/ADC2), channel 2, both banks: isochronous normal mode, 1 bit per sample, sample interval 2, offsets 0,
    // horizontal start and stop 15, lane 2; then prepare and enable the channel.
    for (uint16_t bank = 0; bank <= 0x10 && ok; bank += 0x10)
        ok = swrWrite(dev, (uint16_t)(0x122 + bank), 1) && swrWrite(dev, (uint16_t)(0x123 + bank), 0) && swrWrite(dev, (uint16_t)(0x124 + bank), 0) &&
             swrWrite(dev, (uint16_t)(0x125 + bank), 0) && swrWrite(dev, (uint16_t)(0x126 + bank), 0xff) && swrWrite(dev, (uint16_t)(0x128 + bank), 2);
    ok = ok && swrWrite(dev, 0x102, 0) && swrWrite(dev, 0x103, 0) && swrWrite(dev, 0x105, 0x02);
    for (uint16_t bank = 0; bank <= 0x10 && ok; bank += 0x10) ok = swrWrite(dev, (uint16_t)(0x120 + bank), 0x02);
    if (!ok) {capStage(-3); return false;}
    // Master data port 2 in both banks: sample interval 1 (the device tree's value), offsets 0, lane 2, horizontal 0 to 15, word length 1,
    // channel 2 enabled.
    for (uint32_t bank = 0; bank < 2; ++bank) {
        wr32(m, 0x1224 + 0x40 * bank, 0x01u | 0x02u << 24);
        wr32(m, 0x1228 + 0x40 * bank, 0x02);
        wr32(m, 0x1234 + 0x40 * bank, 0xf0);
    }
    wr32(m, 0x122c, 0);
    capStage(4);
    // TX macro decimator 0: SWR_MIC1 through SWR_MIC, 48 kHz, 150 Hz high-pass, clock on, muted until the analog path settles.
    wr32(tx, 0x100, (rd32(tx, 0x100) & ~0xfu) | 2);
    wr32(tx, 0x104, (rd32(tx, 0x104) & ~3u) | 1);
    wr32(tx, 0x404, (rd32(tx, 0x404) & ~(3u << 5 | 3u << 1)) | 2u << 5);
    wr32(tx, 0x400, (rd32(tx, 0x400) & ~0x3fu) | 4 | 0x10);
    wr32(tx, 0x400, rd32(tx, 0x400) | 0x20);
    capStage(5);
    // The DSP's capture graphs.
    uint8_t b[GPR_MAX_PACKET];
    const ArFormat f = {kRate, 16, 1};
    if (!command(ar_open_mic_device(b, sizeof b, kPort, ++gAudio.token), b, AR_OP_GRAPH_OPEN)) {capStage(-6); return false;}
    if (!command(ar_config_mic_device(b, sizeof b, kPort, ++gAudio.token, &f, 1), b, AR_OP_SET_CFG)) {capStage(-7); return false;}
    if (!command(ar_open_capture_stream(b, sizeof b, kPort, ++gAudio.token), b, AR_OP_GRAPH_OPEN)) {capStage(-8); return false;}
    if (!command(ar_config_capture_stream(b, sizeof b, kPort, ++gAudio.token, &f), b, AR_OP_SET_CFG)) {capStage(-9); return false;}
    for (uint32_t sg : kMicUp)
        if (!command(ar_graph_command(b, sizeof b, kPort, ++gAudio.token, AR_OP_GRAPH_PREPARE, sg), b, AR_OP_GRAPH_PREPARE)) {capStage(-10); return false;}
    for (uint32_t sg : kMicUp)
        if (!command(ar_graph_command(b, sizeof b, kPort, ++gAudio.token, AR_OP_GRAPH_START, sg), b, AR_OP_GRAPH_START)) {capStage(-11); return false;}
    capStage(6);
    IOSleep(300);
    wr32(tx, 0x400, rd32(tx, 0x400) & ~0x10u);   // unmute after the analog path's settling time
    // Read 200 periods (2 s) through four buffers in the second half of the DSP buffer.
    uint64_t sum = 0, samples = 0;
    int32_t peak = 0, nonzero = 0;
    uint32_t asked = 0, back = 0;
    auto ask = [&](uint32_t n) {
        const uint32_t slot = n % kCapSlots;
        if (send(b, ar_read(b, sizeof b, kPort, n, gAudio.dspAddr + kCapOffset + slot * kCapBytes, gAudio.handle, kCapBytes))) {++asked; native_mic_capture[2] = (int32_t)asked;}
    };
    for (uint32_t n = 0; n < 4; ++n) ask(n);
    while (back < 200) {
        ArAnswer a;
        if (!nextAnswer(a, 1000)) {capStage(-12); break;}
        if (a.opcode == AR_OP_READ_DONE) {
            native_mic_capture[1] = (int32_t)a.status;
            const uint32_t slot = (uint32_t)((a.address - (gAudio.dspAddr + kCapOffset)) / kCapBytes) % kCapSlots;
            const int16_t *p = reinterpret_cast<const int16_t *>(gAudio.bufferVa + kCapOffset + slot * kCapBytes);
            const uint32_t count = (a.data_bytes ? a.data_bytes : kCapBytes) / 2;
            for (uint32_t i = 0; i < count && i < kPeriodFrames; ++i) {
                const int32_t v = p[i] < 0 ? -p[i] : p[i];
                sum += (uint32_t)v; ++samples;
                if (v > peak) peak = v;
                if (v) ++nonzero;
            }
            native_mic_capture[3] = (int32_t)++back;
            native_mic_capture[4] = native_mic_capture[4] + (int32_t)a.data_bytes;
            native_mic_capture[5] = peak;
            native_mic_capture[6] = samples ? (int32_t)(sum / samples) : 0;
            native_mic_capture[7] = nonzero;
            if (asked < 200) ask(asked);
        } else if (a.opcode == GPR_OP_BASIC_RESULT && a.status) {
            native_mic_capture[1] = (int32_t)a.status;
        }
    }
    for (uint32_t sg : kMicDown) command(ar_graph_command(b, sizeof b, kPort, ++gAudio.token, AR_OP_GRAPH_STOP, sg), b, AR_OP_GRAPH_STOP);
    if (native_mic_capture[0] > 0) capStage(7);
    gAudio.micReady = native_mic_capture[0] == 7;
    return gAudio.micReady;
}

bool micBringUp() {
    const uint64_t t0 = nowMs();
    micStage(1);
    if (!micRail()) {micFail(1); return false;}
    // The codec out of reset (active low).
    Region reset;
    if (!mapRegion(kTlmm + tb_tlmm_ctl(kWcdResetPin), 0x1000, reset)) {micFail(2); return false;}
    wr32(reset.va, 4, 0);
    wr32(reset.va, 0, 1u << 9 | 7u << 6);   // GPIO, output, 16 mA
    IOSleep(20);
    wr32(reset.va, 4, 1u << 1);
    IOSleep(20);
    micStage(3);
    if (!micPrm()) {micFail(3); return false;}
    micStage(4);
    // TX SoundWire pins: clock gpio0, data gpio1/2/14 (function 1, 2 mA, data with bus hold), slew rate 1.
    Region lpi, slew;
    if (!mapRegion(kLpassTlmm, 0xf000, lpi) || !mapRegion(kLpassSlew & ~0xfffULL, 0x1000, slew)) {micFail(4); return false;}
    static const struct {unsigned pin, slew; uint32_t pull;} pins[] = {{0, 0, 0}, {1, 2, 2}, {2, 4, 2}, {14, 6, 2}};
    uint32_t sv = rd32(slew.va, (uint32_t)(kLpassSlew & 0xfff));
    for (auto &p : pins) {
        wr32(lpi.va, p.pin * 0x1000, 1u << 2 | p.pull);
        sv = (sv & ~(3u << p.slew)) | 1u << p.slew;
    }
    wr32(slew.va, (uint32_t)(kLpassSlew & 0xfff), sv);
    micStage(5);
    // VA macro frame sync generator (the TX macro's fsgen), then the TX macro MCLK and its SoundWire clock with a reset pulse.
    Region va, tx;
    if (!mapRegion(kVaMacro, 0x1000, va) || !mapRegion(kTxMacro, 0x1000, tx)) {micFail(5); return false;}
    wr32(va.va, 0x0, rd32(va.va, 0x0) | 1);
    wr32(va.va, 0x4, rd32(va.va, 0x4) | 3);
    wr32(va.va, 0x4, (rd32(va.va, 0x4) & ~2u) | 1);
    wr32(va.va, 0x80, rd32(va.va, 0x80) | 2);
    // On SM8550 the VA macro also gates the SoundWire master clock (its SWR control, reset pulse around the enable) and sets the mic
    // clock dividers to 1; i508 started the master with only the TX macro's gate and the master took no writes.
    for (uint32_t r = 0xd0; r <= 0xd8; r += 4) wr32(va.va, r, (rd32(va.va, r) & ~0xeeu) | 0xccu);
    wr32(va.va, 0x8, rd32(va.va, 0x8) | 2);
    wr32(va.va, 0x8, rd32(va.va, 0x8) | 1);
    wr32(va.va, 0x8, rd32(va.va, 0x8) & ~2u);
    wr32(tx.va, 0x90, rd32(tx.va, 0x90) | 1);
    wr32(tx.va, 0x0, rd32(tx.va, 0x0) | 1);
    wr32(tx.va, 0x4, rd32(tx.va, 0x4) | 1);
    wr32(tx.va, 0x8, rd32(tx.va, 0x8) | 2);
    wr32(tx.va, 0x8, rd32(tx.va, 0x8) | 1);
    wr32(tx.va, 0x8, rd32(tx.va, 0x8) & ~2u);
    native_mic_stats[10] = (int32_t)rd32(tx.va, 0x0);
    native_mic_stats[11] = (int32_t)rd32(va.va, 0x0);
    micStage(6);
    // The TX SoundWire master as the bus driver starts it: 50 rows x 16 columns, auto enumeration, no-ping limit, CPU execution
    // environment, clock start, 7 command retries, enable, pulse interrupts.
    if (!mapRegion(kSwrTx, 0x10000, gSwr.r)) {micFail(6); return false;}
    const uintptr_t m = gSwr.r.va;
    native_mic_stats[3] = (int32_t)rd32(m, 0x00);
    if ((rd32(m, 0x00) >> 24) != 2) {micFail(7); return false;}
    wr32(m, 0x008, 1);          // soft reset, as the bus driver does before it starts the master again
    IOSleep(1);
    wr32(m, 0x101c, 1u << 3 | 7u);
    wr32(m, 0x500, 1);
    wr32(m, 0x1048, (rd32(m, 0x1048) & ~(0x1fu << 17)) | 0x1fu << 17);
    wr32(m, 0x018, 1);
    wr32(m, 0x5060, 1);
    wr32(m, 0x314, 7u | 1u << 31);
    wr32(m, 0x004, 1);
    wr32(m, 0x004, 2);
    wr32(m, 0x5008, 0xffffffffu);
    wr32(m, 0x5004, 0x1ffff);
    wr32(m, 0x004, 3);
    for (unsigned i = 0; i < 500 && !(rd32(m, 0x5064) & 1); ++i) IOSleep(1);
    {
        const uint32_t txr[4] = {0x0, 0x4, 0x8, 0x90}, var[3] = {0x0, 0x8, 0x80}, mr[7] = {0x4, 0x18, 0x1044, 0x104c, 0x5060, 0x5064, 0x5000};
        unsigned k = 0;
        for (uint32_t r : txr) native_mic_regs[k++] = rd32(tx.va, r);
        for (uint32_t r : var) native_mic_regs[k++] = rd32(va.va, r);
        for (uint32_t r : mr) native_mic_regs[k++] = rd32(m, r);
        native_mic_regs[k++] = rd32(lpi.va, 0);
        native_mic_regs[k++] = rd32(slew.va, (uint32_t)(kLpassSlew & 0xfff));
    }
    native_mic_stats[4] = (int32_t)rd32(m, 0x5064);
    native_mic_stats[13] = (int32_t)rd32(m, 0x100);
    micStage(7);
    // The codec attaches and is enumerated (device number 1).
    uint32_t slaves = 0;
    for (unsigned i = 0; i < 200 && !((slaves = rd32(m, 0x1090)) & 0x3fffcu); ++i) IOSleep(5);
    native_mic_stats[5] = (int32_t)slaves;
    native_mic_stats[12] = (int32_t)rd32(m, 0x5000);
    native_mic_stats[6] = (int32_t)rd32(m, 0x530 + 8);
    native_mic_stats[7] = (int32_t)rd32(m, 0x534 + 8);
    if (!(slaves & 0x3fffcu)) {micFail(8); return false;}
    unsigned dev = 1;
    while (dev < 11 && ((slaves >> (2 * dev)) & 3) == 0) ++dev;
    micStage(8);
    uint8_t efuse = 0, id0 = 0, id1 = 0;
    if (swrRead((uint8_t)dev, 0x34b0, &efuse)) native_mic_stats[8] = efuse;
    if (swrRead((uint8_t)dev, 0x50, &id0) && swrRead((uint8_t)dev, 0x51, &id1)) native_mic_stats[9] = id0 | id1 << 8;   // SCP_DevId_0/1
    native_mic_stats[15] = (int32_t)(nowMs() - t0);
    micStage(9);
    micStream((uint8_t)dev, tx.va, m);
    return true;
}

bool publishService() {
    NativeIOA2Config cfg;
    native_ioa2_config_init_defaults(&cfg);
    native_ioa2_config_set_slew_19_2mhz(&cfg);
    cfg.initial_route = NATIVE_IOA2_ROUTE_SPEAKER;
    cfg.endpoint_mask = NATIVE_IOA2_EP_ALL;
    cfg.speaker_channels = 2u;
    cfg.receiver_channels = 1u;
    cfg.mic_channels = 1u;
    cfg.service_counters = native_audio_service;
    return native_ioa2_audio_publish_into(&cfg, &gIoa2) == 0;
}

void audioThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "sheng-audio");
    const uint64_t start = nowMs();
    stage(10);
    if (!setupBuffer() || !setupShared()) {fail(10); return;}
    if (!setupSmmu()) {fail(11); return;}
    stage(20);
    if (!setupPins()) {fail(20); return;}
    stage(30);
    if (!setupClocks()) {fail(30); return;}
    if (!setupBus(0) || !setupBus(1)) {fail(31); return;}
    stage(40);
    if (!setupAmps()) {fail(40); return;}
    stage(50);
    static const ShengAdspClient client = {dspState, dspReceive};
    gAudio.channel = sheng_adsp_channel("adsp_apps", kIntentSize, kIntentCount, 0, &client, nullptr);
    if (!gAudio.channel) {fail(50); return;}
    if (!waitUp(60000)) {fail(51); return;}
    stage(51);
    if (!dspReady()) return;
    stage(52);
    if (!openGraphs()) return;
    stage(56);
    if (gAudio.toneMs) playTone();
    if (gAudio.mode & 4) micBringUp();
    if (!publishService()) {fail(58); return;}
    __atomic_store_n(&gAudio.ctl->state, gAudio.ctl->state | ShengAudioOutputReady, __ATOMIC_RELEASE);
    __atomic_store_n(&gAudio.serving, 1u, __ATOMIC_RELEASE);
    native_audio_stats[15] = (int32_t)(nowMs() - start);
    stage(60);
    if (gAudio.mode & 8) {
        thread_t thread;
        if (kernel_thread_start(lockSoundThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    }
    serve(0);
}
}  // namespace

// The plug-in's record of unanswered properties (ShengAudioDiag in the control page), for the log.
extern "C" const ShengAudioDiag *sheng_audio_diag(void) {
    return gAudio.ctl ? reinterpret_cast<const ShengAudioDiag *>(reinterpret_cast<const uint8_t *>(gAudio.ctl) + SHENG_AUDIO_DIAG_OFFSET) : nullptr;
}

extern "C" IOBufferMemoryDescriptor *sheng_audio_memory(uint32_t type) {
    if (!__atomic_load_n(&gAudio.serving, __ATOMIC_ACQUIRE)) return nullptr;
    IOBufferMemoryDescriptor *m = type == ShengAudioMemoryControl ? gAudio.control.get() : type == ShengAudioMemoryOutput ? gAudio.outRing.get() :
                                  type == ShengAudioMemoryInput ? gAudio.inRing.get() : nullptr;
    if (m) m->retain();
    return m;
}

// [audio-requests]: the plug-in's last 16 requests, each ms since boot << 4 | selector, oldest first from [16] (the next slot).
extern "C" {volatile uint64_t native_audio_requests[17];}
extern "C" int sheng_audio_request(uint32_t selector) {
    if (!__atomic_load_n(&gAudio.serving, __ATOMIC_ACQUIRE)) return -1;
    const uint64_t slot = __atomic_fetch_add(&native_audio_requests[16], 1, __ATOMIC_RELAXED) % 16;
    native_audio_requests[slot] = nowMs() << 4 | (selector & 15);
    switch (selector) {
    case ShengAudioStartOutput: __atomic_or_fetch(&gAudio.want, ShengAudioOutputRunning, __ATOMIC_ACQ_REL); break;
    case ShengAudioStopOutput: __atomic_and_fetch(&gAudio.want, ~ShengAudioOutputRunning, __ATOMIC_ACQ_REL); break;
    case ShengAudioStartInput: __atomic_or_fetch(&gAudio.want, ShengAudioInputRunning, __ATOMIC_ACQ_REL); break;
    case ShengAudioStopInput: __atomic_and_fetch(&gAudio.want, ~ShengAudioInputRunning, __ATOMIC_ACQ_REL); break;
    default: return -1;
    }
    IOLockWakeup(gAudio.lock, &gAudio.ringCount, false);
    return 0;
}

extern "C" void sheng_audio_probe(void) {
    unsigned mode = 0;
    if (!PE_parse_boot_argn("sheng-audio", &mode, sizeof mode) || !mode || mode > 15 || native_audio_stats[0]) return;
    gAudio.mode = mode;
    gAudio.toneMs = (mode & 2) ? 1500 : 0;
    gAudio.atten = 30;
    PE_parse_boot_argn("sheng-audio-tone-ms", &gAudio.toneMs, sizeof gAudio.toneMs);
    PE_parse_boot_argn("sheng-audio-atten", &gAudio.atten, sizeof gAudio.atten);
    native_audio_stats[0] = 1;
    if (!sheng_adsp_channel || !sheng_adsp_send) {fail(1); return;}
    gAudio.lock = IOLockAlloc();
    gAudio.ringLock = IOSimpleLockAlloc();
    if (!gAudio.lock || !gAudio.ringLock) {fail(2); return;}
    thread_t thread;
    if (kernel_thread_start(audioThread, nullptr, &thread) != KERN_SUCCESS) {fail(3); return;}
    thread_deallocate(thread);
}
