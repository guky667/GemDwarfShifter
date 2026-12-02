# Copyright (c) 2026 guky667 & Gemini
# SPDX-License-Identifier: MIT
#
# BGS Midi Ctr — zero-audio MIDI controller LV2 plugin for MOD Dwarf.
# Sends MIDI CCs on Channel 1 to drive PitchShift.cpp on a Bela Gem Stereo.

BGS_MIDI_CTR_VERSION = 61d38eb638449647fb8395a35c5b8dab7e981ba7
BGS_MIDI_CTR_SITE = https://github.com/DISTRHO/DPF.git
BGS_MIDI_CTR_SITE_METHOD = git
BGS_MIDI_CTR_BUNDLES = bgs-midi-ctr.lv2

define BGS_MIDI_CTR_PLUGIN_CPP
#include "DistrhoPlugin.hpp"
#include <cmath>

START_NAMESPACE_DISTRHO

class BgsMidiCtrPlugin : public Plugin
{
public:
    BgsMidiCtrPlugin()
        : Plugin(kParameterCount, 0, 0)
    {
        fParams[kPitch]     = 0.0f;
        fParams[kStepMode]  = 1.0f;
        fParams[kRiseMs]    = 150.0f;
        fParams[kFallMs]    = 150.0f;
        fParams[kBuffer]    = 2.0f;    // 28 ms default
        fParams[kTone]      = 127.0f;  // Off
        fParams[kMix]       = 100.0f;
        fParams[kGlideUp]   = 0.0f;
        fParams[kGlideDown] = 0.0f;

        for (uint32_t i = 0; i < kParameterCount; ++i)
            fLastCC[i] = -1;
    }

protected:
    const char* getLabel()       const override { return "BGS Midi Ctr"; }
    const char* getDescription() const override { return "MIDI controller for Bela Gem PitchShift."; }
    const char* getMaker()       const override { return "guky667 & Gemini"; }
    const char* getHomePage()    const override { return "https://mod.audio"; }
    const char* getLicense()     const override { return "MIT"; }
    uint32_t    getVersion()     const override { return d_version(1, 0, 0); }
    int64_t     getUniqueId()    const override { return d_cconst('B', 'g', 's', '1'); }

    void initParameter(uint32_t index, Parameter& parameter) override
    {
        parameter.hints = kParameterIsAutomatable;

        switch (index) {
        case kPitch:
            parameter.hints     |= kParameterIsInteger;
            parameter.name       = "Pitch";
            parameter.symbol     = "pitch";
            parameter.unit       = "st";
            parameter.ranges.def = 0.0f;
            parameter.ranges.min = -24.0f;
            parameter.ranges.max = 24.0f;
            break;
        case kStepMode:
            parameter.hints     |= kParameterIsBoolean;
            parameter.name       = "STEP";
            parameter.symbol     = "step";
            parameter.ranges.def = 1.0f;
            parameter.ranges.min = 0.0f;
            parameter.ranges.max = 1.0f;
            break;
        case kRiseMs:
            parameter.name       = "Rise";
            parameter.symbol     = "rise";
            parameter.unit       = "ms";
            parameter.ranges.def = 150.0f;
            parameter.ranges.min = 0.0f;
            parameter.ranges.max = 1000.0f;
            break;
        case kFallMs:
            parameter.name       = "Fall";
            parameter.symbol     = "fall";
            parameter.unit       = "ms";
            parameter.ranges.def = 150.0f;
            parameter.ranges.min = 0.0f;
            parameter.ranges.max = 1000.0f;
            break;
        case kBuffer:
            parameter.hints     |= kParameterIsInteger;
            parameter.name       = "Buffer";
            parameter.symbol     = "buffer";
            parameter.ranges.def = 2.0f;
            parameter.ranges.min = 0.0f;
            parameter.ranges.max = 6.0f;
            break;
        case kTone:
            parameter.hints     |= kParameterIsInteger;
            parameter.name       = "Tone";
            parameter.symbol     = "tone";
            parameter.ranges.def = 127.0f;
            parameter.ranges.min = 0.0f;
            parameter.ranges.max = 127.0f;
            break;
        case kMix:
            parameter.name       = "Mix";
            parameter.symbol     = "mix";
            parameter.unit       = "%";
            parameter.ranges.def = 100.0f;
            parameter.ranges.min = 0.0f;
            parameter.ranges.max = 100.0f;
            break;
        case kGlideUp:
            parameter.hints     |= kParameterIsBoolean;
            parameter.name       = "Glide Up";
            parameter.symbol     = "glide_up";
            parameter.ranges.def = 0.0f;
            parameter.ranges.min = 0.0f;
            parameter.ranges.max = 1.0f;
            break;
        case kGlideDown:
            parameter.hints     |= kParameterIsBoolean;
            parameter.name       = "Glide Down";
            parameter.symbol     = "glide_down";
            parameter.ranges.def = 0.0f;
            parameter.ranges.min = 0.0f;
            parameter.ranges.max = 1.0f;
            break;
        }
    }

    float getParameterValue(uint32_t index) const override
    {
        return (index < kParameterCount) ? fParams[index] : 0.0f;
    }

    void setParameterValue(uint32_t index, float value) override
    {
        if (index < kParameterCount)
            fParams[index] = value;
    }

    void activate() override
    {
        for (uint32_t i = 0; i < kParameterCount; ++i)
            fLastCC[i] = -1;
    }

    void run(const float**, float**, uint32_t) override
    {
        static const uint8_t kCCMap[kParameterCount] = {
            10, 11, 12, 13, 14, 15, 16, 20, 21
        };

        for (uint32_t i = 0; i < kParameterCount; ++i) {
            const int ccVal = computeCC(i, fParams[i]);
            if (ccVal != fLastCC[i]) {
                fLastCC[i] = ccVal;
                MidiEvent ev;
                ev.frame   = 0;
                ev.size    = 3;
                ev.data[0] = 0xB0;  // CC on MIDI Channel 1
                ev.data[1] = kCCMap[i];
                ev.data[2] = static_cast<uint8_t>(ccVal);
                ev.dataExt = nullptr;
                writeMidiEvent(ev);
            }
        }
    }

private:
    static int clampInt(int v, int lo, int hi)
    {
        return (v < lo) ? lo : (v > hi) ? hi : v;
    }

    static int computeCC(uint32_t index, float v)
    {
        switch (index) {
        case kPitch:     return clampInt(static_cast<int>(std::lround(v)) + 24, 0, 48);
        case kStepMode:  return (v >= 0.5f) ? 127 : 0;
        case kRiseMs:    return clampInt(static_cast<int>(std::lround((v / 1000.0f) * 127.0f)), 0, 127);
        case kFallMs:    return clampInt(static_cast<int>(std::lround((v / 1000.0f) * 127.0f)), 0, 127);
        case kBuffer:    return clampInt(static_cast<int>(std::lround(v)), 0, 6);
        case kTone:      return clampInt(static_cast<int>(std::lround(v)), 0, 127);
        case kMix:       return clampInt(static_cast<int>(std::lround((v / 100.0f) * 127.0f)), 0, 127);
        case kGlideUp:   return (v >= 0.5f) ? 127 : 0;
        case kGlideDown: return (v >= 0.5f) ? 127 : 0;
        default:         return 0;
        }
    }

    float fParams[kParameterCount];
    int   fLastCC[kParameterCount];

    DISTRHO_DECLARE_NON_COPYABLE_WITH_LEAK_DETECTOR(BgsMidiCtrPlugin)
};

Plugin* createPlugin() { return new BgsMidiCtrPlugin(); }

END_NAMESPACE_DISTRHO
endef

define BGS_MIDI_CTR_PLUGIN_INFO_H
#ifndef DISTRHO_PLUGIN_INFO_H_INCLUDED
#define DISTRHO_PLUGIN_INFO_H_INCLUDED

#define DISTRHO_PLUGIN_BRAND            "guky667 & Gemini"
#define DISTRHO_PLUGIN_NAME             "BGS Midi Ctr"
#define DISTRHO_PLUGIN_URI              "urn:guky667-gemini:bgs-midi-ctr"

#define DISTRHO_PLUGIN_HAS_UI           0
#define DISTRHO_PLUGIN_IS_RT_SAFE       1
#define DISTRHO_PLUGIN_NUM_INPUTS       0
#define DISTRHO_PLUGIN_NUM_OUTPUTS      0
#define DISTRHO_PLUGIN_WANT_MIDI_OUTPUT 1

enum Parameters {
    kPitch = 0,
    kStepMode,
    kRiseMs,
    kFallMs,
    kBuffer,
    kTone,
    kMix,
    kGlideUp,
    kGlideDown,
    kParameterCount
};

#endif
endef

define BGS_MIDI_CTR_PLUGIN_MAKEFILE
#!/usr/bin/make -f
NAME = bgs-midi-ctr
FILES_DSP = BgsMidiCtrPlugin.cpp
include ../../Makefile.plugins.mk
TARGETS = lv2_dsp
all: $$(TARGETS)
endef

define BGS_MIDI_CTR_MANIFEST_TTL
@prefix lv2:  <http://lv2plug.in/ns/lv2core#> .
@prefix rdfs: <http://www.w3.org/2000/01/rdf-schema#> .

<urn:guky667-gemini:bgs-midi-ctr>
    a lv2:Plugin , lv2:UtilityPlugin ;
    lv2:binary <bgs-midi-ctr_dsp.so> ;
    rdfs:seeAlso <bgs-midi-ctr.ttl> .
endef

define BGS_MIDI_CTR_PLUGIN_TTL
@prefix atom:  <http://lv2plug.in/ns/ext/atom#> .
@prefix doap:  <http://usefulinc.com/ns/doap#> .
@prefix foaf:  <http://xmlns.com/foaf/0.1/> .
@prefix lv2:   <http://lv2plug.in/ns/lv2core#> .
@prefix midi:  <http://lv2plug.in/ns/ext/midi#> .
@prefix rdf:   <http://www.w3.org/1999/02/22-rdf-syntax-ns#> .
@prefix rdfs:  <http://www.w3.org/2000/01/rdf-schema#> .
@prefix units: <http://lv2plug.in/ns/extensions/units#> .
@prefix urid:  <http://lv2plug.in/ns/ext/urid#> .

<urn:guky667-gemini:bgs-midi-ctr>
    a lv2:Plugin , lv2:UtilityPlugin ;
    doap:name "BGS Midi Ctr" ;
    doap:license <http://opensource.org/licenses/MIT> ;
    doap:maintainer [
        foaf:name "guky667 & Gemini" ;
        foaf:homepage <https://mod.audio>
    ] ;
    rdfs:comment "MIDI controller for Bela Gem PitchShift." ;
    lv2:requiredFeature urid:map ;
    lv2:port [
        a lv2:OutputPort , atom:AtomPort ;
        atom:bufferType atom:Sequence ;
        atom:supports midi:MidiEvent ;
        lv2:index 0 ;
        lv2:symbol "lv2_events_out" ;
        lv2:name "MIDI Out"
    ] , [
        a lv2:InputPort , lv2:ControlPort ;
        lv2:index 1 ;
        lv2:symbol "pitch" ;
        lv2:name "Pitch" ;
        lv2:portProperty lv2:integer ;
        lv2:default 0 ;
        lv2:minimum -24 ;
        lv2:maximum 24 ;
        units:unit units:semitone12TET
    ] , [
        a lv2:InputPort , lv2:ControlPort ;
        lv2:index 2 ;
        lv2:symbol "step" ;
        lv2:name "STEP" ;
        lv2:portProperty lv2:toggled ;
        lv2:default 1 ;
        lv2:minimum 0 ;
        lv2:maximum 1
    ] , [
        a lv2:InputPort , lv2:ControlPort ;
        lv2:index 3 ;
        lv2:symbol "rise" ;
        lv2:name "Rise" ;
        lv2:default 150.0 ;
        lv2:minimum 0.0 ;
        lv2:maximum 1000.0 ;
        units:unit units:ms
    ] , [
        a lv2:InputPort , lv2:ControlPort ;
        lv2:index 4 ;
        lv2:symbol "fall" ;
        lv2:name "Fall" ;
        lv2:default 150.0 ;
        lv2:minimum 0.0 ;
        lv2:maximum 1000.0 ;
        units:unit units:ms
    ] , [
        a lv2:InputPort , lv2:ControlPort ;
        lv2:index 5 ;
        lv2:symbol "buffer" ;
        lv2:name "Buffer" ;
        lv2:portProperty lv2:integer , lv2:enumeration ;
        lv2:default 2 ;
        lv2:minimum 0 ;
        lv2:maximum 6 ;
        lv2:scalePoint [ rdfs:label "20 ms" ; rdf:value 0 ] ;
        lv2:scalePoint [ rdfs:label "24 ms" ; rdf:value 1 ] ;
        lv2:scalePoint [ rdfs:label "28 ms" ; rdf:value 2 ] ;
        lv2:scalePoint [ rdfs:label "32 ms" ; rdf:value 3 ] ;
        lv2:scalePoint [ rdfs:label "36 ms" ; rdf:value 4 ] ;
        lv2:scalePoint [ rdfs:label "40 ms" ; rdf:value 5 ] ;
        lv2:scalePoint [ rdfs:label "60 ms" ; rdf:value 6 ]
    ] , [
        a lv2:InputPort , lv2:ControlPort ;
        lv2:index 6 ;
        lv2:symbol "tone" ;
        lv2:name "Tone" ;
        lv2:portProperty lv2:integer ;
        lv2:default 127 ;
        lv2:minimum 0 ;
        lv2:maximum 127
    ] , [
        a lv2:InputPort , lv2:ControlPort ;
        lv2:index 7 ;
        lv2:symbol "mix" ;
        lv2:name "Mix" ;
        lv2:default 100.0 ;
        lv2:minimum 0.0 ;
        lv2:maximum 100.0 ;
        units:unit units:pc
    ] , [
        a lv2:InputPort , lv2:ControlPort ;
        lv2:index 8 ;
        lv2:symbol "glide_up" ;
        lv2:name "Glide Up" ;
        lv2:portProperty lv2:toggled ;
        lv2:default 0 ;
        lv2:minimum 0 ;
        lv2:maximum 1
    ] , [
        a lv2:InputPort , lv2:ControlPort ;
        lv2:index 9 ;
        lv2:symbol "glide_down" ;
        lv2:name "Glide Down" ;
        lv2:portProperty lv2:toggled ;
        lv2:default 0 ;
        lv2:minimum 0 ;
        lv2:maximum 1
    ] .
endef

export BGS_MIDI_CTR_PLUGIN_CPP
export BGS_MIDI_CTR_PLUGIN_INFO_H
export BGS_MIDI_CTR_PLUGIN_MAKEFILE
export BGS_MIDI_CTR_MANIFEST_TTL
export BGS_MIDI_CTR_PLUGIN_TTL

define BGS_MIDI_CTR_CONFIGURE_CMDS
	mkdir -p $(@D)/examples/bgs-midi-ctr
	printf '%s' "$$BGS_MIDI_CTR_PLUGIN_CPP"      > $(@D)/examples/bgs-midi-ctr/BgsMidiCtrPlugin.cpp
	printf '%s' "$$BGS_MIDI_CTR_PLUGIN_INFO_H"   > $(@D)/examples/bgs-midi-ctr/DistrhoPluginInfo.h
	printf '%s' "$$BGS_MIDI_CTR_PLUGIN_MAKEFILE" > $(@D)/examples/bgs-midi-ctr/Makefile
endef

define BGS_MIDI_CTR_BUILD_CMDS
	$(TARGET_MAKE_ENV) $(TARGET_CONFIGURE_OPTS) $(MAKE) NOOPT=true -C $(@D)/examples/bgs-midi-ctr lv2_dsp
endef

define BGS_MIDI_CTR_INSTALL_TARGET_CMDS
	mkdir -p $($(PKG)_PKGDIR)/bgs-midi-ctr.lv2
	cp $(@D)/bin/bgs-midi-ctr.lv2/bgs-midi-ctr_dsp.so $($(PKG)_PKGDIR)/bgs-midi-ctr.lv2/
	printf '%s' "$$BGS_MIDI_CTR_MANIFEST_TTL" > $($(PKG)_PKGDIR)/bgs-midi-ctr.lv2/manifest.ttl
	printf '%s' "$$BGS_MIDI_CTR_PLUGIN_TTL"   > $($(PKG)_PKGDIR)/bgs-midi-ctr.lv2/bgs-midi-ctr.ttl
endef

$(eval $(generic-package))