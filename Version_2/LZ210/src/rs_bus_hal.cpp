// ═══════════════════════════════════════════════════════════════
//  rs_bus_hal.cpp  —  RS-Bus feedback HAL
//
//  Wraps the RSbusMaster PIO library to provide RS-Bus feedback
//  module data to the rest of the system via the EventBus.
//
//  The RS-Bus is a half-duplex bus connecting up to 128 feedback
//  encoder modules (e.g. Lenz LR101). Each module has 8 inputs
//  divided into two 4-bit nibbles.
//
//  Operation:
//  - loop() is called every 10ms (throttled)
//  - getRsFeedbacks() is called ONCE per tick (not in a loop — we
//    already poll every 10ms anyway, and the RS-Bus's own physical
//    cycle time (~33ms per 130-pulse round) is slower regardless);
//    it returns at most 7 messages
//  - Every received message is passed on, unfiltered (Aiko/Rob,
//    9 Dec 2026), bundled into one FEEDBACK_BULK event so LenzLAN can
//    send them efficiently as 0x42/0x44/.../0x46 packets
//    (header = 0x40 + 2×number of pairs in that packet)
//  - Current-state queries (isSeen/getNibble) read directly from
//    rsBus.fbState[] in the library itself — no own copy of that
//
//  Module addressing — NOTE, two different numbering schemes:
//    RS-Bus hardware (RSbusMaster, internal to this file): 1-128
//    XpressNet/LAN protocol (§2.15, outward-facing):        0-127
//    RS-Bus module 1 = protocol address 0, module 128 = protocol address 127.
//    All code that communicates outward (LenzLAN/USB dump, XpressNet
//    0x42 response) must therefore apply -1/+1 when converting
//    between these two addressing schemes.
//
//  RS-Bus wire format (RsEntry.data, from the RSbusMaster library):
//    bit 4    = nibble selector (0=low, 1=high)
//    bits 6-5 = decoder type TT (XpressNet §2.15, see rs_bus_hal.h)
//    bits 3-0 = nibble value
//    (RSbusMaster.h's own header comment says [6]=nibble — that is a
//    documentation error in the library; the ISR in RSbusMaster.cpp
//    itself uses bit4, and that is the source of truth for what we
//    actually receive)
//
//  FEEDBACK_BULK event format — this is NOT a copy of the internal
//  RSbusMaster format above, but follows §2.15 "Schaltinformation"
//  as prescribed by §2.4.5 ("ADR_x und DAT_x haben das Format wie
//  unter 2.15 beschrieben"):
//    fbBulkAddr[]: protocol address (0-127, i.e. RS-Bus address -1),
//                  NO nibble bit (bit7 always 0)
//    fbBulkData[]: ITNZ — I=0 (not applicable for Rückmeldebaustein),
//                  TT=as received from the decoder, N=nibble
//                  selector (bit4), ZZZZ=nibble value (bits 3-0)
// ═══════════════════════════════════════════════════════════════

#include "rs_bus_hal.h"
#include "trace_log.h"
#include "event_bus.h"
#include "led_status.h"
#include "eeprom_store.h"
#include <cstring>

// Global instance used by all modules
RsBusHal gRsBusHal;

// ─────────────────────────────────────────────────────────────
//  begin() — initialise the RS-Bus master PIO state machine
//
//  Clears the nibble cache (all modules to zero) and initialises the
//  RS-Bus master, but calls stop() because the command station
//  starts up in the power-off state. start() is only called once a
//  POWER_ON event arrives.
// ─────────────────────────────────────────────────────────────
void RsBusHal::begin() {
    memset(_type, 0, sizeof(_type));

    rsBus.init(RS_BUS_TX_PIN, RS_BUS_RX_PIN, RS_BUS_PIO);
    rsBus.stop();   // the station starts in power-off: RS-Bus not yet active

    // EventBus: without this registration, onEvent() is never called,
    // so rsBus.start() would then never run after this initial stop().
    EventBus::instance().registerHandler(ModuleId::RS_BUS_HAL,
        [](const Event& ev){ gRsBusHal.onEvent(ev); });

    traceLog().logf(TraceLevel::INFO, TraceSource::RS_BUS,
                     "RS-Bus geinitialiseerd (gestopt, wacht op power-on)");
    traceLog().logf(TraceLevel::INFO, TraceSource::RS_BUS,
                     "TX=GP%d RX=GP%d PIO=%s",
                     RS_BUS_TX_PIN, RS_BUS_RX_PIN,
                     (RS_BUS_PIO == pio0) ? "pio0" :
                     (RS_BUS_PIO == pio1) ? "pio1" : "pio2");
}

// ─────────────────────────────────────────────────────────────
//  onEvent() — react to track power (DCC) on/off
//
//  POWER_ON/POWER_OFF are published by DccHal whenever the track
//  power / DCC signal is switched (Ev::power(), dcc_hal.cpp) — NOT
//  when the command station itself is switched on. While track power
//  is off the RS-Bus is not polled. (At start-up of the command
//  station the feedback table is empty anyway: it is RAM only.)
//
//  POWER_ON:  starts the RS-Bus master (after the stop gap, see
//             RSBUS_RESTART_GAP_MS in rs_bus_hal.h).
//  POWER_OFF: stops the RS-Bus master gracefully (waits for the end
//             of the current cycle). If "rsbus.clear_on_power" is
//             enabled, also wipes the feedback table (clearAll()).
//             Its only practical effect: a decoder that no longer
//             reports after track power is back on (removed or
//             defective) does not keep showing its last state.
//
//  rsBus.fbState[] is NOT reset at POWER_ON. RS-Bus decoders are
//  never powered from the RS-Bus itself (it works by current sensing;
//  extra load would disturb that): they are powered either from the
//  DCC track signal or from their own supply (Aiko). Either way, as
//  soon as a decoder detects the RS-Bus polling signal after the
//  restart, it sends BOTH nibbles with its current state — a decoder
//  powered from DCC first measures occupancy after its reset, so it
//  never reports a temporarily wrong value. Those reports are passed
//  on like any other, so every client gets the current state again.
// ─────────────────────────────────────────────────────────────
void RsBusHal::onEvent(const Event& ev) {
    if (ev.type == EvType::POWER_ON) {
        traceLog().logf(TraceLevel::INFO, TraceSource::RS_BUS, "track power on -> RS-Bus start");
        _requestStart(millis());   // may wait for a stop() still in progress
    } else if (ev.type == EvType::POWER_OFF) {
        traceLog().logf(TraceLevel::INFO, TraceSource::RS_BUS, "track power off -> RS-Bus stop");
        _requestStop(millis());    // also cancels a pending start
        if (eepromStore().getBool("rsbus.clear_on_power", CFG_RSBUS_CLEAR_ON_POWER)) {
            traceLog().logf(TraceLevel::INFO, TraceSource::RS_BUS,
                             "rsbus.clear_on_power -> clearing feedback table (track power off)");
            clearAll();
        }
    }
}

// ─────────────────────────────────────────────────────────────
//  loop() — poll RS-Bus and publish every received message
//
//  Throttled to 10ms intervals to limit CPU load. The PIO buffers
//  RS-Bus data internally so no messages are missed.
//
//  Each call:
//  1. Starts the RS-Bus if a start() was deferred (stop gap).
//  2. Reads up to 7 messages via getRsFeedbacks().
//  3. Passes every message on, unfiltered — also a message with the
//     same value as before (Aiko/Rob, 9 Dec 2026) — as one
//     FEEDBACK_BULK event.
// ─────────────────────────────────────────────────────────────
void RsBusHal::loop() {
    uint32_t now = millis();
    if (now - _lastPollMs < 10) return;  // throttle to 10ms
    _lastPollMs = now;

    // Deferred start() — see RSBUS_RESTART_GAP_MS in rs_bus_hal.h.
    if (_startPending && now - _stopMs >= RSBUS_RESTART_GAP_MS) {
        _startPending = false;
        rsBus.start();
        traceLog().logf(TraceLevel::INFO, TraceSource::RS_BUS, "RS-Bus started (after stop gap)");
    }

    uint8_t message[14];
    uint8_t length = 0;
    if (!rsBus.getRsFeedbacks(message, length) || length == 0) return;

    uint8_t addrs[7];
    uint8_t datas[7];
    uint8_t count = 0;

    for (uint8_t i = 0; i < length && count < 7; i++) {
        uint8_t address = message[i * 2];      // RsEntry.address: pure address, 1-128
        uint8_t data    = message[i * 2 + 1];  // RsEntry.data

        // Decoded per RSbusMaster.cpp's ISR (fifoIsrHandler):
        //   `nb = (data >> 4) & 0x01` — this is the REAL source, not
        //   the header comment in RSbusMaster.h which says [6]=nibble.
        //   bit 4    = nibble selector (0=low, 1=high)
        //   bits 6-5 = TT, XpressNet §2.15 (see rs_bus_hal.h)
        //   bits 3-0 = nibble value
        uint8_t nibble  = (data >> 4) & 0x01;
        uint8_t type    = (data >> 5) & 0x03;
        uint8_t nibData = data & 0x0F;

        if (address < 1 || address > 128) continue;
        _type[address] = type;  // kept for getType()

        traceLog().logf(TraceLevel::DEBUG, TraceSource::RS_BUS,
                         "RX addr=%u nibble=%u type=%u dat=0x%X",
                         address, nibble, type, nibData);

        // §2.15 "Schaltinformation": ADR = protocol address 0-127
        // (RS-Bus hardware counts 1-128). ITNZ: I=0, TT as received,
        // N=nibble, ZZZZ=value.
        addrs[count] = (address - 1) & 0x7F;
        datas[count] = (type << 5) | (nibble ? 0x10 : 0x00) | nibData;
        count++;
    }

    if (count == 0) return;
    gLeds.onRsBusTraffic();
    EventBus::instance().publish(
        Ev::feedbackBulk(ModuleId::RS_BUS_HAL, addrs, datas, count));
}

// ─────────────────────────────────────────────────────────────
//  getSensorState() — read the cached state of one sensor input
//
//  Returns the last known state of a single input on a feedback module.
//  module: 1-128 (RS-Bus module address)
//  input:  0-7   (0-3 = nibble 0, 4-7 = nibble 1)
//  Returns true if the input is active (high), false if inactive or
//  if module or input is out of range.
// ─────────────────────────────────────────────────────────────
bool RsBusHal::getSensorState(uint8_t module, uint8_t input) const {
    if (module < 1 || module > 128 || input >= 8) return false;
    uint8_t nibble = input / 4;  // inputs 0-3 → nibble 0, inputs 4-7 → nibble 1
    uint8_t bit    = input % 4;  // bit position within the nibble
    return (rsBus.fbState[module].nibble[nibble] >> bit) & 1;
}

// ─────────────────────────────────────────────────────────────
//  clearAll() — reset our own bookkeeping and the library's cache
//
//  Clears _type (last-seen decoder type per address) and zeroes the
//  library's own rsBus.fbState[] table, so a factory
//  reset does not leave any stale library-side data (current values,
//  message counts, error counters) behind for modules that were
//  previously seen.
// ─────────────────────────────────────────────────────────────
void RsBusHal::clearAll() {
    memset(_type, 0, sizeof(_type));
    memset((void*)rsBus.fbState, 0, sizeof(rsBus.fbState));  // also the library's own table
}

// ─────────────────────────────────────────────────────────────
//  _requestStop() / _requestStart() — see RSBUS_RESTART_GAP_MS
// ─────────────────────────────────────────────────────────────
void RsBusHal::_requestStop(uint32_t now) {
    rsBus.stop();
    _stopMs       = now;
    _stopDone     = true;
    _startPending = false;
}

void RsBusHal::_requestStart(uint32_t now) {
    if (_stopDone && now - _stopMs < RSBUS_RESTART_GAP_MS) {
        _startPending = true;   // loop() starts it once the gap has passed
        return;
    }
    _startPending = false;
    rsBus.start();
}
