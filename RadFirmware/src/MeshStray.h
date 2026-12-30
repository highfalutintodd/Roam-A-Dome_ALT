// When to look for the WCB mesh on the other WiFi channels. Pure C++ (host-tested).
//
// WCB 7.1+ can move the whole mesh to another channel (channel sync, WCB_Client
// 1.19+). The dome follows a move but never leads one (rank 255, the same choice
// as the Uppity periscope: docs in its repo, BENCH-WCB-CLIENT-1-20.md). A rank-255
// device never searches by itself, so a dome that was off when the mesh moved
// would sit on the old channel forever. This watch asks for one search
// (WCB_Client::chanSyncSearchNow) only when the dome has heard NOBODY for two
// minutes and nothing is moving: a search takes the radio away for ~2 s, and a
// ?STOP sent meanwhile is not heard. Then again after 5, 15 and 30 minutes, and
// every 30 minutes after that. Hearing anyone resets the schedule.
#pragma once

#include <cstdint>

namespace rad {

class MeshStrayWatch {
  public:
    static constexpr uint32_t kGapsMs[4] = {120000, 300000, 900000, 1800000};

    // Returns true when a search should start now. Rollover-safe.
    bool tick(uint32_t now, bool hearsAnyone, bool motorsIdle) {
        if (!fStarted || hearsAnyone) {
            fStarted = true;
            fSince = now;
            fCount = 0;
            return false;
        }
        if (now - fSince < kGapsMs[fCount < 4 ? fCount : 3] || !motorsIdle)
            return false;
        fSince = now;
        if (fCount < 4)
            ++fCount;
        return true;
    }

  private:
    bool fStarted = false;
    uint32_t fSince = 0;
    uint8_t fCount = 0;
};

} // namespace rad
