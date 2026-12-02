#pragma once
#include <algorithm>
#include <array>
#include <memory>

class PitchShift {
public:
  static constexpr int kSemitoneRange = 24;
  static constexpr float kTonalityMinHz = 1000.0f;
  static constexpr float kTonalityOffHz = 20000.0f;

  // 4 ms increments across the guitar/extended-range sweet spot, plus 60 ms for bass.
  enum class Window { ms20, ms24, ms28, ms32, ms36, ms40, ms60 };
  static constexpr std::array<int, 7> kWindowMs{20, 24, 28, 32, 36, 40, 60};
  static constexpr Window kDefaultWindow = Window::ms28;
  static constexpr double kMinDelayMs = 2.0;

  // Used when stepMode == false (glide/sweep mode)
  enum class GlideTrigger { None = 0, Up = 1, Down = -1 };

  static int windowMs(Window w) { return kWindowMs[static_cast<size_t>(w)]; }
  static Window windowFromIndex(int index) {
    return static_cast<Window>(std::clamp(index, 0, static_cast<int>(kWindowMs.size()) - 1));
  }

  struct Params {
    // Target pitch interval in semitones (±24).
    // - stepMode == true:  static transpose (rounded to whole semitones).
    // - stepMode == false: glide target magnitude (+|semitones| for Up, -|semitones| for Down).
    float semitones = 0.0f;
    bool stepMode = true;

    // Glide/sweep controls (only active when stepMode == false)
    GlideTrigger glideTrigger = GlideTrigger::None;
    float riseMs = 150.0f;     // Time to sweep from 0 to target pitch
    float releaseMs = 150.0f;  // Time to return from target pitch to 0

    // Frequency above which dry bypasses the shifter. 0 = off.
    float tonalityHz = 0.0f;
    Window window = kDefaultWindow;
    float mix = 1.0f;
  };

  PitchShift();
  ~PitchShift();

  void prepare(double sampleRate, int maxBlockSamples);
  void setEnabled(bool on);
  bool isRunning() const;
  void setParams(const Params& p);

  // Processes a mono buffer in place.
  void process(float* samples, int numSamples);

  int latencySamples() const;
  static int latencySamples(Window w, double sampleRate) {
    return (minDelaySamples(sampleRate) + windowSamples(w, sampleRate)) / 2;
  }
  // Mean latency in ms: 11 / 13 / 15 / 17 / 19 / 21 / 31
  static double latencyMs(Window w) { return (kMinDelayMs + windowMs(w)) * 0.5; }
  static int minDelaySamples(double sampleRate) { return static_cast<int>(sampleRate * kMinDelayMs * 0.001); }
  static int windowSamples(Window w, double sampleRate) {
    return static_cast<int>(sampleRate * windowMs(w) * 0.001);
  }

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
