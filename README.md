# BGS Pitch Shifter (Bela Gem Stereo + MOD Dwarf)

A sub-3 ms, polyphonic guitar pitch shifter (Drop + Ricochet hybrid) running on a **Bela Gem Stereo**, controlled over single-cable USB-MIDI by a custom, zero-audio LV2 plugin (**BGS Midi Ctr**) on a **MOD Dwarf**.

---

## 1. System Architecture

The system splits **audio DSP** and **hardware control** across two devices so the pitch shifter gets ultra-low-latency bare-metal performance while the MOD Dwarf provides footswitches, knobs, snapshots, and a web UI without spending any of its own DSP budget.

### Signal & Control Flow

```text
[Guitar]
   │  (High-Z)
   ▼
[TC Electronic Spark Mini]  ── 1 MΩ input buffer to prevent pickup loading
   │  (Low-Z, Line Level)
   ▼
[Bela Gem Stereo]           ◄── USB-MIDI (Channel 1 CCs) ── [MOD Dwarf]
   │  Left In (ch 0) → PitchShift.cpp → Left Out (ch 0)      (BGS Midi Ctr LV2)
   ▼
[Amp / Dimehead NAM Player]
```

* **Audio Path:** Strictly mono (Left In → Left Out). The Bela Gem Stereo runs at a 16-sample block size (~1 ms round-trip hardware latency), which pairs with the pitch shifter's 2 ms onset re-sync for ~3 ms total attack latency.
* **Control Path:** Single USB cable from the MOD Dwarf's **USB Host** port to the Bela Gem Stereo's **USB-C device** port (class-compliant USB-MIDI).
* **Preset Sync:** MOD Dwarf **Snapshots** automatically save and recall all parameters of the `BGS Midi Ctr` plugin. Switching snapshots immediately fires the updated CCs to the Bela Gem, eliminating the need for a preset system on the Bela.

---

## 2. Core DSP Engine (`PitchShift.h` & `PitchShift.cpp`)

The engine is a standalone, zero-JUCE C++ port of an Eventide H949-inspired **correlation-spliced delay line**, modified specifically for mono embedded hardware and Ricochet-style momentary pitch glides.

### Key Architectural Changes from the Original JUCE Code

1. **Zero JUCE Dependencies:**
   * Replaced `juce::dsp::LinkwitzRileyFilter` with a custom 4th-order Linkwitz-Riley (`LR4Filter`) built from two cascaded 2nd-order Butterworth biquads (plus a 2nd-order Butterworth all-pass for dry phase alignment).
   * Replaced `juce::LinearSmoothedValue` with a lightweight `LinearSmoother` ramp struct.
   * Replaced `juce::AudioBuffer` with a direct `float* samples, int numSamples` mono interface.

2. **Mono-Only Memory & CPU Optimization:**
   * Merged the stereo audio rings (`rings[2]`) and the mono correlation ring (`control`) into a single unified **`MirroredRing`**. Because the audio and control signals are identical in mono, this cuts the main delay RAM in half (from $4\times$ to $2\times$ buffer size) and removes a redundant buffer write per sample.
   * Collapsed `dryRings[2]` and `LR4Filter` states to single mono instances and flattened all channel loops in `process()`.

3. **STEP vs. Glide (Ricochet) Modes:**
   * **STEP Mode (`stepMode == true`):** `Pitch` acts as a static, rounded integer transpose ($\pm 24\text{ st}$).
   * **Glide Mode (`stepMode == false`):** The shifter rests at $0\text{ st}$. Holding **Glide Up** (Switch B) sweeps from $0$ to $+|\text{Pitch}|$ over `Rise` ms; holding **Glide Down** (Switch C) sweeps from $0$ to $-|\text{Pitch}|$ over `Rise` ms. Releasing either switch sweeps back to $0\text{ st}$ over `Fall` ms.
   * **On-Device Ramping:** The MOD Dwarf only sends single trigger CCs (`127` on press, `0` on release). All pitch ramping happens internally on the Bela Gem once per 16-sample block (~0.36 ms), avoiding MIDI jitter and zipper noise.

4. **Auto-Bypass:**
   * Removes the need for a dedicated Enable/Bypass footswitch.
   * **STEP Mode:** Automatically engages when $\text{Pitch} \neq 0\text{ st}$, and smoothly crossfades to zero-latency dry bypass at $0\text{ st}$.
   * **Glide Mode:** Automatically engages when Switch B or C is pressed, stays engaged while `Fall` sweeps back to $0\text{ st}$, and crossfades to dry bypass only after landing cleanly on $0\text{ st}$.

5. **Glide Onset Gating:**
   * Normally, `detectOnset()` (a 600 Hz HPF + 2 ms energy smoother) snaps the read tap to the 2 ms floor on new pick attacks so notes feel immediate.
   * While the pitch is actively sweeping (`gliding == true`), the onset detector **continues running** to keep its energy history fresh, but its re-sync jump is **suppressed**. This prevents pick scrapes or strums mid-sweep from glitching the glide. The moment the pitch settles at $0$ or the target interval, onset re-sync resumes.

6. **Extended Buffer Window Enum:**
   * When pitching **up**, the read head chases the write head and reserves half the buffer (`kUpshiftLandShare = 0.5`) for crossfade and lookahead safety. Clean tracking requires at least one full waveform period ($T$) of the lowest note to fit in the remaining landing zone—meaning an upshift window needs roughly $2 \times T$:
     * **E2** ($82.4\text{ Hz}$, $T = 12.1\text{ ms}$) $\rightarrow$ **24–28 ms**
     * **D2** ($73.4\text{ Hz}$, $T = 13.6\text{ ms}$) $\rightarrow$ **28 ms**
     * **C2** ($65.4\text{ Hz}$, $T = 15.3\text{ ms}$) $\rightarrow$ **32 ms**
     * **B1** ($61.7\text{ Hz}$, $T = 16.2\text{ ms}$) $\rightarrow$ **36 ms**
   * Extended `PitchShift::Window` to 4 ms increments across the guitar sweet spot: `20, 24, 28 (default), 32, 36, 40, 60 ms`. Ring buffers are pre-allocated for `60 ms` in `prepare()`, so switching windows is allocation-free.

7. **Real-Time Safety & ARM NEON:**
   * Zero heap allocations in `process()`.
   * Drift-splice correlation searches are amortized over `kSearchLeadMs = 4.0` ms.
   * `nccAt()` uses 8 independent float accumulators (`xy[8]`, `yy[8]`) over contiguous `MirroredRing` memory so GCC/Clang auto-vectorizes the dot product into ARM NEON SIMD instructions under `-O3`.

---

## 3. MIDI Mapping & Controls (`render.cpp` & `bgs-midi-ctr.mk`)

All communication runs on **MIDI Channel 1** (`0xB0`).

| Dwarf Label | Widget | Range / Default | MIDI CC | Bela Mapping |
| :--- | :--- | :--- | :--- | :--- |
| **Pitch** | Integer Knob | `-24` to `+24 st` (def `0`) | **CC 10** | Exact integer `0..48` $\rightarrow$ `val - 24` (`24` = $0\text{ st}$) |
| **STEP** | Toggle | `Off` / `On` (def `On`) | **CC 11** | `0` = Glide Mode, `127` = STEP Mode |
| **Rise** | Continuous Knob | `0–1000 ms` (def `150 ms`) | **CC 12** | Linear `0..127` $\rightarrow$ `0..1000 ms` |
| **Fall** | Continuous Knob | `0–1000 ms` (def `150 ms`) | **CC 13** | Linear `0..127` $\rightarrow$ `0..1000 ms` |
| **Buffer** | Stepped Enum | `20, 24, 28, 32, 36, 40, 60 ms` (def `28`) | **CC 14** | Direct index `0..6` |
| **Tone** | Integer Knob | `0–127` (def `127`) | **CC 15** | `127` = Off; `0..126` = log $1\text{ kHz}$–$20\text{ kHz}$ LR4 crossover |
| **Mix** | Continuous Knob | `0–100 %` (def `100 %`) | **CC 16** | Linear `0..127` $\rightarrow$ `0.0..1.0` |
| **Glide Up** | Momentary Switch | `Off` / `On` (def `Off`) | **CC 20** | Switch B (`127` = Held, `0` = Released) |
| **Glide Down** | Momentary Switch | `Off` / `On` (def `Off`) | **CC 21** | Switch C (`127` = Held, `0` = Released) |

---

## 4. Project Files & Deployment

### Repository / Project Files
* `PitchShift.h` — Mono DSP header, `Window` enum, `GlideTrigger` enum, and `Params` struct.
* `PitchShift.cpp` — Complete mono DSP implementation with auto-bypass and glide onset gating.
* `render.cpp` — Bela Gem Stereo audio callback (Left In/Out, `ch 0`) and USB-MIDI parser (`hw:1,0,0`).
* `bgs-midi-ctr.mk` — Self-contained Buildroot recipe for the MOD Online Builder (embeds DPF C++ source, header, Makefile, and hand-written LV2 `.ttl` files).

### Deploying to the Bela Gem Stereo
1. Create a new C++ project in the Bela IDE.
2. Upload `PitchShift.h`, `PitchShift.cpp`, and `render.cpp` into the project directory.
3. Set the Bela IDE block size to **16 samples** (44.1 kHz or 48 kHz) and verify `-O3` optimization is enabled (default).
4. Set the Spark Mini near unity gain and adjust Bela's PGA input gain so hard palm mutes peak around `-6 dBFS`.

### Deploying to the MOD Dwarf
1. Upload `bgs-midi-ctr.mk` to [`https://builder.mod.audio/buildroot`](https://builder.mod.audio/buildroot) with the MOD Dwarf connected over USB.
2. Once installed, add **guky667 & Gemini → BGS Midi Ctr** (Utility category) to your pedalboard.
3. Wire its **MIDI Out** port to the Bela Gem Stereo's USB-MIDI output port.
4. Assign **Glide Up** to Footswitch B and **Glide Down** to Footswitch C in **Momentary** mode.
