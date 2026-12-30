// MeshStrayWatch: when a stranded dome looks for the mesh on other channels.
// A search deafens the radio for ~2 s (a ?STOP is missed), so it must never
// run while anyone is heard or while the dome is moving.
#include "../../src/MeshStray.h"
#include "rad_test.h"

using rad::MeshStrayWatch;

TEST(stray_never_searches_while_hearing_anyone) {
    MeshStrayWatch w;
    for (uint32_t t = 0; t < 4000000; t += 1000)
        CHECK(!w.tick(t, true, true));
}

TEST(stray_first_search_after_two_minutes_of_silence) {
    MeshStrayWatch w;
    CHECK(!w.tick(1000, false, true)); // first tick only starts the clock
    CHECK(!w.tick(1000 + 119999, false, true));
    CHECK(w.tick(1000 + 120000, false, true));
    CHECK(!w.tick(1000 + 120001, false, true)); // once, not every loop
}

TEST(stray_waits_for_motors_idle) {
    MeshStrayWatch w;
    w.tick(0, false, true);
    CHECK(!w.tick(200000, false, false)); // due, but the dome is moving
    CHECK(w.tick(200001, false, true));   // runs as soon as it stops
}

TEST(stray_backs_off_then_repeats_every_30_min) {
    MeshStrayWatch w;
    uint32_t t = 0;
    w.tick(t, false, true);
    const uint32_t gaps[] = {120000, 300000, 900000, 1800000, 1800000, 1800000};
    for (uint32_t g : gaps) {
        CHECK(!w.tick(t + g - 1, false, true));
        t += g;
        CHECK(w.tick(t, false, true));
    }
}

TEST(stray_hearing_someone_resets_the_schedule) {
    MeshStrayWatch w;
    w.tick(0, false, true);
    CHECK(w.tick(120000, false, true));
    CHECK(!w.tick(130000, true, true)); // the mesh is back
    CHECK(!w.tick(130000 + 119999, false, true));
    CHECK(w.tick(130000 + 120000, false, true)); // two minutes again, not five
}

TEST(stray_rollover_safe) {
    MeshStrayWatch w;
    uint32_t t = 0xFFFFFFFFu - 50000;
    w.tick(t, false, true);
    CHECK(!w.tick(t + 119999, false, true));
    CHECK(w.tick(t + 120000, false, true));
}
