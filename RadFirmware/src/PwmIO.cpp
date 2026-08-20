#ifdef ARDUINO

#include "PwmIO.h"

namespace rad {

void IRAM_ATTR PwmIO::isr(void* arg) {
    auto* self = static_cast<PwmIO*>(arg);
    uint32_t nowUs = micros();
    if (digitalRead(self->fInPin) == HIGH) {
        self->fRiseUs = nowUs;
    } else {
        uint32_t width = nowUs - self->fRiseUs;
        if (width >= 500 && width <= 2500) { // plausible RC pulse only
            // Capture only — width/train policy runs in loop() (PulseTrain),
            // keeping this ISR tiny and IRAM-resident. Ring full: drop the new
            // sample; the timestamp gap restarts the train conservatively.
            uint8_t head = self->fRingHead;
            uint8_t next = static_cast<uint8_t>((head + 1) % kRingSize);
            if (next != self->fRingTail) {
                self->fRing[head].widthUs = static_cast<uint16_t>(width);
                self->fRing[head].ms = millis();
                self->fRingHead = next;
            }
        }
    }
}

} // namespace rad

#endif // ARDUINO
