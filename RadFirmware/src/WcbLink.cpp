#ifdef ARDUINO

#include "WcbLink.h"

#include "RadVersion.h"

#include <WCB_Client.h>

namespace rad {

WcbLink gWcb;

namespace {
WCB_Client* sClient = nullptr;
constexpr uint8_t kSabeId = 20; // Sabé lives at the special out-of-band slot
} // namespace

bool WcbLink::begin(const RadSettings& s, const char* fwVersion) {
    if (!s.wcbEnabled) {
        Serial.println(F("[WCB] disabled (#DPWCBEN1 to enable)"));
        return false;
    }
    if (s.wcbPassword[0] == '\0') {
        Serial.println(F("[WCB] no mesh password set — #DPWCBPW<password>, then #DPRESTART"));
        return false;
    }
    fQueue = xQueueCreate(16, sizeof(RxLine));
    if (fQueue == nullptr)
        return false;

    sClient = new WCB_Client(s.wcbOct2, s.wcbOct3, s.wcbPassword, s.wcbQuantity, s.wcbDeviceId,
                             &WcbLink::onCommand, &WcbLink::onStatus);
    sClient->setMeshChannel(s.wcbChannel);
    sClient->setChecksum(s.wcbChecksum);
    sClient->setIdentity("Roam-A-Dome", fwVersion, nullptr, "dome,seq,pos");
    // Before begin(): auto-join would register WCBs above the quantity and write
    // them to flash from update() at any moment, motor running or not.
    sClient->setAutoJoin(false);
    // Channel sync: follow the mesh when it moves, never lead it, never wander
    // off to search while anyone is in earshot (BEHAVIOR.md D19). Rank 255 is
    // exactly that; the stranded-dome search is MeshStrayWatch, from update().
    sClient->setChanSyncRank(255);
    sClient->onChannelMove(&WcbLink::onChannelMove);
    sClient->onTxStall(&WcbLink::onTxStall);
    sClient->setTxWatchdog(true); // notices when the WCBs stop hearing the dome; restarts ESP-NOW
    if (!sClient->begin()) {
        Serial.println(F("[WCB] begin() failed — mesh disabled this boot"));
        return false;
    }
    sClient->enableSpecialPeer(kSabeId); // so unicasts can reach Sabé at 20
    fActive = true;
    Serial.printf("[WCB] joined mesh as device %u (octets %02X:%02X, ch %u)\n", s.wcbDeviceId,
                  s.wcbOct2, s.wcbOct3, s.wcbChannel);
    return true;
}

// ESP-NOW RX task (core 0): flag or copy, nothing else — no NVS/flash/motor.
void WcbLink::onCommand(uint8_t senderId, const char* command) {
    gWcb.fStats.rx = gWcb.fStats.rx + 1; // volatile: no deprecated ++ on volatile
    if (strncmp(command, "?STOP", 5) == 0 || strncmp(command, "&SABE,ESTOP", 11) == 0) {
        gWcb.fEstop = true; // polled by the motor output stage every loop
        gWcb.fStats.estops = gWcb.fStats.estops + 1;
        return;
    }
    if (command[0] != ':' && command[0] != '#')
        return; // heartbeats, WDP chatter, other boards' traffic: ignore silently
    RxLine line;
    line.senderId = senderId;
    strlcpy(line.text, command, sizeof(line.text));
    if (gWcb.fQueue == nullptr || xQueueSend(gWcb.fQueue, &line, 0) != pdTRUE)
        gWcb.fStats.dropped = gWcb.fStats.dropped + 1;
}

void WcbLink::onStatus(uint8_t wcbId, bool online) {
    // RX task: one bit per id, read by the stray watch on the main loop.
    if (wcbId >= 32)
        return;
    uint32_t bit = 1u << wcbId;
    gWcb.fOnline = online ? (gWcb.fOnline | bit) : (gWcb.fOnline & ~bit);
}

// Loop task (inside update()). The dome has no SoftAP and no STA, so returning
// false lets the library switch the radio live: no restart, position kept.
// The NVS write is deferred to the main loop until the dome is still.
bool WcbLink::onChannelMove(uint8_t channel) {
    Serial.printf("[WCB] the mesh is moving to channel %u: following (no restart)\n", channel);
    gWcb.fMovedTo = channel;
    return false;
}

void WcbLink::onTxStall(uint8_t level, uint32_t stalledMs) {
    unsigned long s = static_cast<unsigned long>(stalledMs / 1000);
    if (level == 0)
        Serial.printf("[WCB] the WCBs hear the dome again (after %lu s)\n", s);
    else if (level == 1)
        Serial.printf("[WCB] the WCBs have not answered for %lu s: radio link restarted\n", s);
    else
        Serial.printf("[WCB] the WCBs have not answered for %lu s: restarting the link did not "
                      "help; #DPRESTART may\n", s);
}

void WcbLink::update(uint32_t now, bool motorsIdle) {
    if (!fActive)
        return;
    sClient->update();
    if (fStray.tick(now, fOnline != 0, motorsIdle)) {
        Serial.println(F("[WCB] no WCB heard for a while: looking for the mesh on the other "
                         "channels (about 2 s)"));
        sClient->chanSyncSearchNow();
    }
}

bool WcbLink::takeMovedChannel(uint8_t& channel) {
    if (fMovedTo == 0)
        return false;
    channel = fMovedTo;
    fMovedTo = 0;
    return true;
}

uint8_t WcbLink::channel() const {
    return fActive ? sClient->currentChannel() : 0;
}

bool WcbLink::receive(RxLine& out) {
    if (fQueue == nullptr)
        return false;
    return xQueueReceive(fQueue, &out, 0) == pdTRUE;
}

bool WcbLink::sabeOnline() const {
    return fActive && sClient->isSpecialPeerOnline();
}

void WcbLink::sendPosition(int16_t deg, char mode, uint32_t now) {
    if (!fActive || deg == fLastSentPos || now - fLastPosMs < 1000)
        return;
    fLastSentPos = deg;
    fLastPosMs = now;
    char buf[32];
    snprintf(buf, sizeof(buf), "&RAD,POS,%d,%c", deg, mode);
    sClient->sendToSpecialPeer(buf, /*ensured=*/false);
}

void WcbLink::sendHeartbeat(uint32_t now, const char* state) {
    if (!fActive || now - fLastHbMs < 10000)
        return;
    fLastHbMs = now;
    char buf[64];
    snprintf(buf, sizeof(buf), "&RAD,HB,%s,%lu,%s", RAD_FW_VERSION,
             static_cast<unsigned long>(now / 1000), state);
    sClient->broadcast(buf, /*ensured=*/false);
}

void WcbLink::sendFault(const char* code) {
    if (!fActive)
        return;
    char buf[48];
    snprintf(buf, sizeof(buf), "&RAD,FAULT,%s", code);
    if (!sClient->sendToSpecialPeer(buf, /*ensured=*/true))
        sClient->broadcast(buf, /*ensured=*/false); // pending slots full: best effort
}

} // namespace rad

#endif // ARDUINO
