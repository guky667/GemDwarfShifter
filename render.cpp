#include <Bela.h>
#include <libraries/Midi/Midi.h>
#include <algorithm>
#include <cmath>
#include "PitchShift.h"

PitchShift shifter;
PitchShift::Params params;
Midi midi;

bool swUp = false, swDown = false;
float bufL[128];

void midiCallback(MidiChannelMessage msg, void*) {
  if (msg.getType() != kmmControlChange) return;
  const int cc = msg.getDataByte(0);
  const int val = msg.getDataByte(1);

  switch (cc) {
    case 10:  // Pitch: exact integer mapping 0..48 -> -24..+24 st (24 = 0 st)
      params.semitones = static_cast<float>(std::clamp(val, 0, 48) - 24);
      break;
    case 11:  // STEP (0..63 = Glide, 64..127 = STEP)
      params.stepMode = (val >= 64);
      break;
    case 12:  // Rise (0..1000 ms)
      params.riseMs = (val / 127.0f) * 1000.0f;
      break;
    case 13:  // Fall (0..1000 ms)
      params.releaseMs = (val / 127.0f) * 1000.0f;
      break;
    case 14:  // Buffer (0..6 -> 20, 24, 28, 32, 36, 40, 60 ms)
      params.window = PitchShift::windowFromIndex(val);
      break;
    case 15:  // Tone (127 = off; 0..126 = log 1 kHz..20 kHz)
      if (val >= 127) {
        params.tonalityHz = 0.0f;
      } else {
        const float norm = val / 126.0f;
        params.tonalityHz = PitchShift::kTonalityMinHz *
            std::pow(PitchShift::kTonalityOffHz / PitchShift::kTonalityMinHz, norm);
      }
      break;
    case 16:  // Mix (0..1)
      params.mix = val / 127.0f;
      break;
    case 20:  // Glide Up (Switch B, momentary)
      swUp = (val >= 64);
      break;
    case 21:  // Glide Down (Switch C, momentary)
      swDown = (val >= 64);
      break;
    default:
      break;
  }

  if (swUp && !swDown) params.glideTrigger = PitchShift::GlideTrigger::Up;
  else if (swDown && !swUp) params.glideTrigger = PitchShift::GlideTrigger::Down;
  else params.glideTrigger = PitchShift::GlideTrigger::None;
}

bool setup(BelaContext* context, void*) {
  shifter.prepare(context->audioSampleRate, context->audioFrames);
  midi.readFrom("hw:1,0,0");
  midi.setParserCallback(midiCallback);
  return true;
}

void render(BelaContext* context, void*) {
  shifter.setParams(params);

  for (unsigned int n = 0; n < context->audioFrames; ++n) {
    bufL[n] = audioRead(context, n, 0);
  }

  shifter.process(bufL, context->audioFrames);

  for (unsigned int n = 0; n < context->audioFrames; ++n) {
    audioWrite(context, n, 0, bufL[n]);
  }
}

void cleanup(BelaContext*, void*) {}
