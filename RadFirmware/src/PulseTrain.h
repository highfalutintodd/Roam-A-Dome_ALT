// RC pulse-train filter: decides when a stream of captured pulse widths is a
// genuine transmitter and what width to believe. Pure C++ (host-tested);
// PwmIO's edge-capture ISR feeds it from loop() context.
//
// Threat model (bench logs 2026-08-20): the PWM input line couples motor noise.
// With the transmitter OFF the pin floats and noise fakes whole pulses; with
// the transmitter ON the receiver's genuine 50 Hz frames keep a naive streak
// permanently established, and a SINGLE noise-shifted width is then believed
// instantly — a ~20 ms phantom "stick" that cancelled a sequence (log
// 2026-08-20 2:32pm, [MAN] -14% during a wire=-100 move), while a single far
// outlier reset the streak and cut the motor for ~250 ms mid-drive (the
// pre-monitor "stutter"). Both die here:
//  - the believed width is the MEDIAN of the last kMedianWindow accepted
//    widths, so no single (or double) lying pulse can surface at the output;
//  - an isolated off-train width is absorbed (not believed, streak kept), so
//    one glitch can no longer drop an established train; two consecutive
//    agreeing off-train widths are a genuine step (stick slam) and continue
//    the train at the new width; frequent strikes are chaos and restart it.
#pragma once

#include <stdint.h>

namespace rad {

class PulseTrain {
  public:
    // A real RC receiver repeats frames at ~50 Hz with near-identical widths.
    // Establishing a train requires this many consecutive cadenced,
    // width-consistent pulses — noise on a floating pin cannot fake it.
    static constexpr uint8_t kMinStreak = 8;
    static constexpr uint32_t kMaxFrameGapMs = 40; // 50 Hz frames + margin
    // Max width change between consecutive train frames. A stick sweep moves
    // ~10-60 us/frame; an instant slam is handled by the confirmed-step path.
    static constexpr uint16_t kMaxWidthStepUs = 150;
    // Median window for the believed width: a single or double outlier among
    // the last 5 accepted widths never moves the output.
    static constexpr uint8_t kMedianWindow = 5;
    // Absorbed outliers must be RARE. A second strike within this many pulses
    // of the last is periodic interference or a noise storm, not a glitch —
    // restart the train instead of absorbing it (defeats alternating-width
    // coherent noise that pairwise checks would ride forever).
    static constexpr uint8_t kMinStrikeSpacingPulses = 4;

    void feed(uint16_t widthUs, uint32_t nowMs) {
        bool cadence = fLastPulseMs != 0 && nowMs - fLastPulseMs <= kMaxFrameGapMs;
        fLastPulseMs = nowMs;
        if (!cadence) {
            restart(widthUs);
            return;
        }
        uint16_t stepFromTrain = absDiff(widthUs, fTrainUs);
        if (stepFromTrain <= kMaxWidthStepUs) {
            // Continues the train (includes ordinary stick sweeps).
            fTrainUs = widthUs;
            accept(widthUs);
            if (fStreak < 255)
                ++fStreak;
            fPendingOutlierUs = 0;
            if (fPulsesSinceStrike < 255)
                ++fPulsesSinceStrike;
        } else if (fPendingOutlierUs != 0 &&
                   absDiff(widthUs, fPendingOutlierUs) <= kMaxWidthStepUs) {
            // Two consecutive agreeing off-train widths: a genuine step (stick
            // slam). The train continues at the new width — no re-arm delay.
            fTrainUs = widthUs;
            accept(fPendingOutlierUs);
            accept(widthUs);
            if (fStreak < 255)
                ++fStreak;
            fPendingOutlierUs = 0;
        } else if (fPulsesSinceStrike < kMinStrikeSpacingPulses) {
            // Strikes this frequent are not isolated glitches: restart.
            restart(widthUs);
        } else {
            // Isolated off-train width: absorb. Not believed (kept out of the
            // median), and the established train is NOT dropped — a lone motor
            // glitch must not cut manual drive for a re-arm period.
            fPendingOutlierUs = widthUs;
            fPulsesSinceStrike = 0;
        }
    }

    // Believed width: 0 until a train is established or once the input has
    // gone stale; the median of the last kMedianWindow accepted widths after
    // that.
    uint16_t widthUs(uint32_t nowMs, uint32_t staleWindowMs) const {
        if (fLastPulseMs == 0 || nowMs - fLastPulseMs > staleWindowMs)
            return 0;
        if (fStreak < kMinStreak)
            return 0;
        return median();
    }

    uint8_t streak() const { return fStreak; }

  private:
    static uint16_t absDiff(uint16_t a, uint16_t b) {
        return a > b ? static_cast<uint16_t>(a - b) : static_cast<uint16_t>(b - a);
    }

    void restart(uint16_t widthUs) {
        fTrainUs = widthUs;
        fStreak = 1;
        fPendingOutlierUs = 0;
        fPulsesSinceStrike = 255;
        fMedCount = 0;
        fMedNext = 0;
        accept(widthUs);
    }

    void accept(uint16_t widthUs) {
        fMedBuf[fMedNext] = widthUs;
        fMedNext = static_cast<uint8_t>((fMedNext + 1) % kMedianWindow);
        if (fMedCount < kMedianWindow)
            ++fMedCount;
    }

    uint16_t median() const {
        // fStreak >= kMinStreak implies the window is full, but stay safe.
        uint16_t sorted[kMedianWindow];
        uint8_t n = fMedCount;
        if (n == 0)
            return 0;
        for (uint8_t i = 0; i < n; ++i) {
            uint16_t v = fMedBuf[i];
            uint8_t j = i;
            while (j > 0 && sorted[j - 1] > v) {
                sorted[j] = sorted[j - 1];
                --j;
            }
            sorted[j] = v;
        }
        return sorted[n / 2];
    }

    uint16_t fMedBuf[kMedianWindow] = {};
    uint16_t fTrainUs = 0;          // reference width the train is riding
    uint16_t fPendingOutlierUs = 0; // 0 = none (real widths are >= 500)
    uint32_t fLastPulseMs = 0;
    uint8_t fMedCount = 0;
    uint8_t fMedNext = 0;
    uint8_t fStreak = 0;
    uint8_t fPulsesSinceStrike = 255;
};

} // namespace rad
