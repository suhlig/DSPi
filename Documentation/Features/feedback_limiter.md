# DSPi Feedback Limiter / Frequency Shifter — Implementation Plan

## 1. Assumptions & Constraints

| Item | Decision |
|------|----------|
| **Target MCU** | RP2350 only (Cortex-M33 + hardware FPU) |
| **Application** | Speech reinforcement only (PA / lecture / courtroom) |
| **Signal chain** | Mic → Rodecaster Duo → PCM1808 ADC → DSPi (I2S input) → DSP → I2S/SPDIF → PA (single speaker) |
| **Feedback suppression method** | Single-sideband frequency shifter (+4 Hz) |
| **Not using** | Auto-notch (Goertzel), because speech+single-speaker makes frequency shifting simpler and more robust |
| **Output** | Single mono channel (stereo matrix mixer unnecessary) |
| **Sample rate** | 48 kHz (standard for USB audio; also natural for I2S with PCM1808) |

## 2. Why a Frequency Shifter for Speech PA

Feedback is a phase-coherent loop: a tone returns to the mic with the same frequency and reinforces itself. A frequency shifter breaks this by shifting the entire spectrum by a few Hz before it reaches the speaker. A 1 kHz tone returns to the mic at 1 kHz, exits at 1.004 kHz, returns at 1.004 kHz, exits at 1.008 kHz, and so on. The tone walks out of its own reinforcement bandwidth and dies.

For **speech** (unpitched, broadband), a 3–5 Hz shift is imperceptible. For music it would cause chorusing / detuning, which is why we explicitly exclude musical use.

Key advantage over notch-based suppressors:
- No spectral holes (no missing frequencies)
- Works on arbitrary numbers of simultaneous feedback modes
- No false positives from sustained vowels
- No "chopping" artifacts

## 3. Architectural Changes to DSPi

DSPi today is a **USB Audio Class playback device**: USB Host → DSP → I2S/SPDIF Output.

We must add an **I2S input path** so the PCM1808 can feed the DSP pipeline. The Rodecaster Duo provides analog audio; the PCM1808 converts it to digital I2S.

### 3.1 New I2S Input Subsystem

| Component | Current State | Required Change |
|-----------|--------------|-----------------|
| **PIO program** | `audio_i2s_dataout.pio` (TX only) | New `audio_i2s_datain.pio` — samples a GPIO on BCK edges |
| **Clocking** | DSPi generates BCK/LRCK as master | PCM1808 runs in **slave mode**, receiving BCK/LRCK from DSPi |
| **DMA** | TX DMA: memory → PIO FIFO | RX DMA: PIO FIFO → memory buffer pool |
| **Buffer pool** | Producer pool for SPDIF/I2S outputs | New consumer pool (or reuse framework) for I2S RX buffers |
| **Pipeline entry** | `usb_audio_drain_ring()` reads USB packets | New `i2s_input_drain()` reads I2S RX buffers and calls DSP |

### 3.2 Simplified Signal Chain

Because this is mono speech with one speaker, we can strip most of DSPi's features:

```
I2S Input (PCM1808, 24-bit, 48 kHz)
    │
    ▼
[Mono extraction: L channel, or (L+R)/2]
    │
    ▼
[Frequency Shifter: +4 Hz SSB]
    │
    ▼
[Optional: 1–2 biquad EQ bands for room tone / high-pass]
    │
    ▼
[Peak Limiter: fast attack, prevents hard clipping into PA]
    │
    ▼
[Master gain / mute]
    │
    ▼
I2S/SPDIF Output → PA
```

**Bypassed entirely:**
- Matrix mixer (hard-wire 1:1)
- Crossfeed
- Loudness compensation
- Volume leveller (replaced by simpler peak limiter)
- Per-output EQ (only master EQ needed, if any)
- Delay lines

This leaves the RP2350 almost idle — excellent for reliability and future expansion.

## 4. Frequency Shifter Algorithm

### 4.1 Theory

Single-sideband modulation using a Hilbert transformer:

1. **Analytic signal**: `z[n] = x[n] + j·x̂[n]`
   where `x̂[n]` is the Hilbert transform of `x[n]`.

2. **Complex multiplication**: `z_shifted[n] = z[n] · e^{j·2π·f_s·n/Fs}`

3. **Real output**: `y[n] = Re{ z_shifted[n] } = x[n]·cos(ωn) − x̂[n]·sin(ωn)`

### 4.2 Implementation on RP2350

| Block | Implementation | Cost |
|-------|---------------|------|
| **Hilbert transformer** | 101-tap FIR, Blackman-windowed | ~50 non-zero MACs/sample. Trivial on M33 FPU. |
| **Quadrature oscillator** | Recursive complex rotator: `osc *= (cos ω + j·sin ω)` | 4 mults + 2 adds/sample. Negligible. |
| **Mixer** | `y = x·cos − x̂·sin` | 2 mults + 1 sub/sample. |

Total: ~60 MACs/sample × 48 kHz = ~2.9 MMAC/s. The RP2350 at 150 MHz handles this in <5% CPU.

### 4.3 Key Parameters

| Parameter | Value | Rationale |
|-----------|-------|-----------|
| `shift_hz` | 4.0 Hz | Sweet spot for speech: fast enough to kill feedback in ~50–100 ms, slow enough to be transparent. |
| `HILBERT_TAPS` | 101 | Gives ~90° phase accuracy ±0.5° down to ~200 Hz. Sufficient for speech band. |
| `Fs` | 48000 Hz | Matches PCM1808 I2S rate. |

### 4.4 Oscillator Drift Mitigation

The recursive quadrature oscillator accumulates phase error over time. Two fixes:
1. **Periodic renormalization**: every 1024 samples, normalize `osc = osc / |osc|`.
2. **Double-precision state**: store `osc_real`/`osc_imag` in `double` (the M33 FPU does single-precision, but the state update can be done in `float` with occasional normalization — sufficient for hours of runtime).

For this project, simple `float` with normalization every 1024 samples is adequate.

## 5. Files to Create / Modify

### New files

| File | Purpose |
|------|---------|
| `firmware/DSPi/audio_i2s_input.pio` | PIO program for I2S data input (slave-style, `wait gpio` on BCK) |
| `firmware/DSPi/i2s_input.c` | DMA setup, buffer pool, IRQ handler for I2S RX |
| `firmware/DSPi/i2s_input.h` | Public API: `i2s_input_init()`, `i2s_input_take_buffer()`, `i2s_input_buffer_ready()` |
| `firmware/DSPi/freq_shift.c` | Hilbert FIR init, oscillator init, `freq_shift_process_block()` |
| `firmware/DSPi/freq_shift.h` | State struct, API |
| `firmware/DSPi/peak_limiter.c` | Simple peak limiter (fast attack, ~10 ms release) |
| `firmware/DSPi/peak_limiter.h` | Limiter state and API |

### Modified files

| File | Changes |
|------|---------|
| `firmware/DSPi/CMakeLists.txt` | Add new `.c` sources; add `audio_i2s_input.pio` to PIO programs |
| `firmware/DSPi/config.h` | Add `I2S_INPUT_ENABLED`, `I2S_IN_DATA_PIN`, `I2S_IN_BCK_PIN`, `I2S_IN_LRCK_PIN` |
| `firmware/DSPi/usb_audio.c` | Extract or duplicate `process_audio_packet()` logic into a block-processing function that can be called from either USB or I2S input path |
| `firmware/DSPi/main.c` | Replace `usb_audio_drain_ring()` loop with `i2s_input_drain()` when `I2S_INPUT_ENABLED`; initialize I2S input hardware |

## 6. Hardware Wiring (PCM1808 → RP2350)

DSPi remains the **I2S master**. The PCM1808 runs in slave mode.

| Signal | PCM1808 pin | RP2350 GPIO | Notes |
|--------|------------|-------------|-------|
| BCK (Bit Clock) | BCK (input) | GPIOx (output from DSPi) | Shared with existing I2S output BCK if same clock domain |
| LRCK (Word Select) | LRCK (input) | GPIOx+1 (output from DSPi) | Shared with existing I2S output LRCK |
| DATA (Serial Data) | DOUT (output) | GPIOy (input to DSPi) | Dedicated RX pin |
| SCKI (System Clock) | SCKI | External oscillator or GPIO MCK | PCM1808 needs master clock (256×Fs or 384×Fs) |

**Important:** The PCM1808 requires a master clock (`SCKI`). Options:
1. Use DSPi's existing MCK PIO output (if already configured for I2S DAC)
2. Add a dedicated oscillator (e.g., 12.288 MHz for 48 kHz × 256)
3. Use a GPIO toggled by PIO at the correct rate

Check the PCM1808 datasheet: it supports `SCKI` = 256×Fs, 384×Fs, or 512×Fs. At 48 kHz, that's 12.288 MHz, 18.432 MHz, or 24.576 MHz.

## 7. Step-by-Step Implementation Order

1. **PIO program**: Write `audio_i2s_datain.pio`. Use `wait 1 gpio` / `wait 0 gpio` on the BCK pin to sample the data pin. Configure `autopush` at 32 bits, join FIFOs for RX.

2. **I2S input bring-up**: Write `i2s_input.c`. Set up RX DMA into a small circular buffer. Verify with a logic analyzer or by loopback-testing (send known pattern from a generator, verify in memory).

3. **Mono pipeline scaffold**: Create a new `process_audio_block()` function that takes a `float *mono` buffer. Hard-wire it to a single I2S output instance. Get audio flowing end-to-end with **no DSP** (just pass-through) to confirm the path works.

4. **Frequency shifter**: Implement `freq_shift.c`. Start with a synthetic sine wave (e.g., 1 kHz) injected in software. Verify on a scope or FFT that the output is at 1.004 kHz.

5. **Real audio integration**: Connect the PCM1808 and Rodecaster. Listen to speech. Verify no gross artifacts.

6. **Limiter + gain staging**: Add the peak limiter and a master gain control. Tune so the PA can run at maximum practical level without clipping.

7. **Optional EQ**: If the room has a nasty resonance, add one parametric EQ band (using DSPi's existing biquad engine) to tame it. This is purely cosmetic; the shifter handles feedback.

8. **Polish**: Add a vendor USB command (or GPIO button) to enable/disable the shifter for A/B testing. Store `shift_hz` and limiter threshold in flash presets.

## 8. Risks & Mitigations

| Risk | Mitigation |
|------|-----------|
| **I2S input + output clock sync** | Use the same PIO block / same BCK/LRCK pins for both input and output. The `datain` SM runs as a slave to the externally generated clock, but since DSPi generates that clock, phase is deterministic. |
| **PCM1808 MCK unavailable** | Verify MCK source before PCB layout. Add a dedicated oscillator footprint as fallback. |
| **Oscillator phase drift** | Renormalize the quadrature oscillator every 1024 samples. Acceptable for speech. |
| **Hilbert FIR latency** | 101 taps = 50 samples delay = ~1 ms at 48 kHz. Negligible for PA speech. |
| **USB audio still needed?** | If DSPi must remain a USB audio device **and** accept I2S input, the architecture gets messy (two clock domains). Decision: for this project, **USB audio can be deprioritized or disabled** in I2S-input mode. |

## 9. Performance Budget (RP2350 @ 48 kHz)

| Task | Estimated CPU |
|------|--------------|
| I2S input PIO/DMA | ~0% (hardware) |
| I2S output PIO/DMA | ~0% (hardware) |
| Float → mono conversion | ~1% |
| Hilbert FIR (101 tap) | ~3% |
| Quadrature oscillator + mixer | ~1% |
| Peak limiter | ~1% |
| Optional 1× biquad EQ | ~1% |
| **Total** | **<10%** |

Plenty of headroom for future features (e.g., automatic gain control, noise gate).

## 10. A/B Comparison: Frequency Shifter vs. Auto-Notch

| Criterion | Frequency Shifter | Auto-Notch (Goertzel) |
|-----------|-------------------|----------------------|
| Speech quality | Excellent (imperceptible 4 Hz shift) | Good, but spectral holes color vowels |
| Multiple feedback modes | Handles unlimited | Limited by EQ band count (4–8 notches) |
| Musical content | Unusable (detuned) | Works well |
| False positives | None | Can notch sustained organ/violin notes |
| CPU cost (RP2350) | ~5% | ~3% detection + existing EQ bands |
| Implementation complexity | Medium (Hilbert + oscillator) | Medium (Goertzel + dynamic EQ) |

**For speech PA: frequency shifter wins decisively.**

## Next Step

Begin with the **I2S input PIO program** and DMA plumbing. Once audio flows into an RP2350 buffer, the rest is straightforward DSP.
