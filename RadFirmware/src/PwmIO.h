// RC pulse (PWM) input capture + passthrough output. Arduino/ESP32 core 3.x only.
#pragma once
#ifdef ARDUINO

#include "PulseTrain.h"
#include "Settings.h"

#include <Arduino.h>

namespace rad {

class PwmIO {
  public:
    void begin(int inPin, int outPin, const RadSettings& s) {
        fSettings = s;
        fOutPin = outPin;
        if (s.pwmIn && inPin >= 0) {
            fInPin = inPin;
            pinMode(inPin, INPUT);
            attachInterruptArg(digitalPinToInterrupt(inPin), isr, this, CHANGE);
        }
        if (s.pwmOut && outPin >= 0) {
            // Core 3.x LEDC: 50 Hz servo-style output, 14-bit resolution.
            ledcAttach(outPin, 50, 14);
            writePulseUs(s.pwmNeutralUs);
        }
    }

    // Believed pulse width; 0 if none seen for staleWindowMs or the pulse
    // stream has not established a genuine-transmitter train. The train/width
    // policy (streak, isolated-outlier absorption, median output) lives in
    // PulseTrain — the ISR only captures raw widths into a ring drained here,
    // so the decision logic stays pure C++ and host-tested.
    uint16_t pulseUs(uint32_t now, uint32_t staleWindowMs = 100) {
        drain();
        return fTrain.widthUs(now, staleWindowMs);
    }

    // Pulse mapped to -100..100 around neutral, deadband-gated, scaled by
    // #DPINPUTSPEED. 0 when neutral, inside the deadband, stale, or the
    // calibration is misordered (min >= max would wrap the deadband math).
    int8_t manualPercent(uint32_t now) {
        uint16_t us = pulseUs(now);
        if (us == 0)
            return 0;
        if (fSettings.pwmMinUs >= fSettings.pwmMaxUs)
            return 0; // misordered calibration: fail neutral, not wrapped
        uint16_t band = static_cast<uint16_t>(
            (uint32_t)(fSettings.pwmMaxUs - fSettings.pwmMinUs) * fSettings.pwmDeadbandPct / 100);
        int32_t delta = static_cast<int32_t>(us) - fSettings.pwmNeutralUs;
        if (delta > -band && delta < band)
            return 0;
        int32_t halfSpan = delta > 0 ? fSettings.pwmMaxUs - fSettings.pwmNeutralUs
                                     : fSettings.pwmNeutralUs - fSettings.pwmMinUs;
        if (halfSpan <= 0)
            return 0;
        int32_t pct = delta * 100 / halfSpan;
        pct = pct > 100 ? 100 : (pct < -100 ? -100 : pct);
        return static_cast<int8_t>(pct * fSettings.inputSpeed / 100);
    }

    void writePulseUs(uint16_t us) {
        if (!fSettings.pwmOut || fOutPin < 0)
            return;
        // duty = us / 20000us * 2^14
        ledcWrite(fOutPin, (static_cast<uint32_t>(us) << 14) / 20000);
    }

    // Emit a motor command as a servo pulse (used when #DPPWMOUT is enabled).
    void drivePercent(int8_t pct) {
        int32_t halfSpan = pct >= 0 ? fSettings.pwmMaxUs - fSettings.pwmNeutralUs
                                    : fSettings.pwmNeutralUs - fSettings.pwmMinUs;
        if (halfSpan <= 0) { // misordered calibration: neutral, never reversed
            writePulseUs(fSettings.pwmNeutralUs);
            return;
        }
        writePulseUs(static_cast<uint16_t>(fSettings.pwmNeutralUs + halfSpan * pct / 100));
    }

  private:
    // Defined out-of-line in PwmIO.cpp: IRAM_ATTR functions must not be inline in
    // headers (Xtensa "l32r literal placed after use" link error).
    static void isr(void* arg);

    // ISR -> loop capture ring (single producer / single consumer). 32 entries
    // is ~640 ms of genuine 50 Hz frames — a loop stall (NVS commit, bulk dump)
    // never overflows it. When it does fill (a noise storm can), the ISR drops
    // the NEW sample: the resulting timestamp gap reads as a cadence break in
    // PulseTrain and conservatively restarts the train.
    static constexpr uint8_t kRingSize = 32; // power of two
    struct Capture {
        uint16_t widthUs;
        uint32_t ms;
    };

    void drain() {
        while (fRingTail != fRingHead) {
            Capture c = fRing[fRingTail];
            fRingTail = static_cast<uint8_t>((fRingTail + 1) % kRingSize);
            fTrain.feed(c.widthUs, c.ms);
        }
    }

    RadSettings fSettings;
    PulseTrain fTrain;
    int fInPin = -1;
    int fOutPin = -1;
    volatile uint32_t fRiseUs = 0;
    Capture fRing[kRingSize] = {};
    volatile uint8_t fRingHead = 0; // ISR-owned
    volatile uint8_t fRingTail = 0; // loop-owned
};

} // namespace rad

#endif // ARDUINO
