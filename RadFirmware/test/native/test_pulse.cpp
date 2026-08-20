// PulseTrain regression tests — the PWM manual-input filter.
// Field failures these lock in (bench log 2026-08-20 2:32pm):
//  - a single noise-shifted width riding an established neutral train was
//    believed instantly (phantom [MAN] -14% cancelled a sequence);
//  - a single far outlier reset the streak and cut manual drive for a re-arm
//    period (the pre-monitor "stutter" while driving by remote).
#include "../../src/PulseTrain.h"
#include "rad_test.h"

using rad::PulseTrain;

namespace {

constexpr uint32_t kFrameMs = 20; // 50 Hz receiver cadence
constexpr uint32_t kStaleMs = 100;

// Feed n cadenced frames of the given width starting at t; returns time of
// the NEXT frame slot.
uint32_t feedFrames(PulseTrain& pt, uint32_t t, uint16_t widthUs, int n) {
    for (int i = 0; i < n; ++i) {
        pt.feed(widthUs, t);
        t += kFrameMs;
    }
    return t;
}

} // namespace

TEST(pulse_train_establishes_after_min_streak) {
    PulseTrain pt;
    uint32_t t = 1000;
    for (int i = 0; i < PulseTrain::kMinStreak - 1; ++i) {
        pt.feed(1500, t);
        CHECK_EQ(pt.widthUs(t, kStaleMs), 0); // not yet a believed train
        t += kFrameMs;
    }
    pt.feed(1500, t);
    CHECK_EQ(pt.widthUs(t, kStaleMs), 1500);
}

TEST(pulse_lone_blips_never_believed) {
    // Floating pin: plausible widths at random spacing (each gap > cadence).
    PulseTrain pt;
    uint32_t t = 1000;
    for (int i = 0; i < 50; ++i) {
        pt.feed(static_cast<uint16_t>(900 + (i * 137) % 1200), t);
        CHECK_EQ(pt.widthUs(t, kStaleMs), 0);
        t += 90 + (i * 53) % 400; // always beyond kMaxFrameGapMs
    }
}

TEST(pulse_single_shifted_width_cannot_fake_manual) {
    // The -14% phantom: established neutral train, ONE pulse shifted -70 us
    // (inside the step tolerance). The believed width must stay at neutral —
    // the shifted sample is outvoted by the median.
    PulseTrain pt;
    uint32_t t = feedFrames(pt, 1000, 1500, 20);
    pt.feed(1430, t); // the lying pulse
    CHECK_EQ(pt.widthUs(t, kStaleMs), 1500);
    t += kFrameMs;
    pt.feed(1500, t); // receiver resumes neutral
    CHECK_EQ(pt.widthUs(t, kStaleMs), 1500);
    // ... and two consecutive lies in an otherwise-clean window still lose
    // the median vote.
    t += kFrameMs;
    t = feedFrames(pt, t, 1500, 5); // flush the earlier lie out of the window
    pt.feed(1430, t);
    t += kFrameMs;
    pt.feed(1430, t);
    CHECK_EQ(pt.widthUs(t, kStaleMs), 1500);
}

TEST(pulse_single_far_outlier_does_not_drop_established_train) {
    // The stutter: holding -41% (1295 us), one glitch width far off the train.
    // The train must survive — believed width stays put, no re-arm dropout.
    PulseTrain pt;
    uint32_t t = feedFrames(pt, 1000, 1295, 20);
    pt.feed(900, t); // isolated glitch, > kMaxWidthStepUs from the train
    CHECK_EQ(pt.widthUs(t, kStaleMs), 1295);
    t += kFrameMs;
    // Every following genuine frame keeps the drive alive continuously.
    for (int i = 0; i < 10; ++i) {
        pt.feed(1295, t);
        CHECK_EQ(pt.widthUs(t, kStaleMs), 1295);
        t += kFrameMs;
    }
}

TEST(pulse_genuine_slam_transitions_without_rearm_dropout) {
    // Neutral train, then an instant full-deflection slam (step >> 150 us).
    // Two agreeing frames confirm the step; the believed width must move to
    // the new value within the median window with NO zero-output gap.
    PulseTrain pt;
    uint32_t t = feedFrames(pt, 1000, 1500, 20);
    int transitionFrame = -1;
    for (int i = 0; i < 6; ++i) {
        pt.feed(1900, t);
        uint16_t w = pt.widthUs(t, kStaleMs);
        CHECK(w == 1500 || w == 1900); // never a dead 0 mid-transition
        if (w == 1900 && transitionFrame < 0)
            transitionFrame = i;
        t += kFrameMs;
    }
    CHECK(transitionFrame >= 0);
    CHECK(transitionFrame <= 4); // believed within ~100 ms of the slam
}

TEST(pulse_alternating_coherent_noise_never_establishes) {
    // Periodic interference: cadenced pulses alternating between two widths
    // that disagree by more than the step tolerance. Pairwise absorption must
    // not ride this forever — the strike-frequency rule keeps it unbelieved.
    PulseTrain pt;
    uint32_t t = 1000;
    for (int i = 0; i < 60; ++i) {
        pt.feed(i % 2 ? 1900 : 1200, t);
        CHECK_EQ(pt.widthUs(t, kStaleMs), 0);
        t += kFrameMs;
    }
}

TEST(pulse_goes_stale_when_frames_stop) {
    PulseTrain pt;
    uint32_t t = feedFrames(pt, 1000, 1500, 20);
    CHECK_EQ(pt.widthUs(t, kStaleMs), 1500);
    CHECK_EQ(pt.widthUs(t + kStaleMs + 1, kStaleMs), 0); // fail neutral
}

TEST(pulse_cadence_gap_requires_reestablishment) {
    PulseTrain pt;
    uint32_t t = feedFrames(pt, 1000, 1500, 20);
    t += 500; // receiver power blip: long gap
    for (int i = 0; i < PulseTrain::kMinStreak - 1; ++i) {
        pt.feed(1500, t);
        CHECK_EQ(pt.widthUs(t, kStaleMs), 0); // must earn the streak again
        t += kFrameMs;
    }
    pt.feed(1500, t);
    CHECK_EQ(pt.widthUs(t, kStaleMs), 1500);
}

TEST(pulse_sweep_follows_stick_continuously) {
    // Ordinary stick sweep: ~40 us/frame steps stay on-train and the believed
    // width tracks with only median lag.
    PulseTrain pt;
    uint32_t t = feedFrames(pt, 1000, 1500, 20);
    uint16_t w = 1500;
    for (int i = 0; i < 10; ++i) {
        w = static_cast<uint16_t>(w - 40);
        pt.feed(w, t);
        uint16_t believed = pt.widthUs(t, kStaleMs);
        CHECK(believed >= static_cast<uint16_t>(w) && believed <= 1500);
        t += kFrameMs;
    }
    // Settles on the final width once the window fills with it.
    t = feedFrames(pt, t, w, 5);
    CHECK_EQ(pt.widthUs(t - kFrameMs, kStaleMs), w);
}
