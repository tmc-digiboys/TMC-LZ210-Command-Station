// ═══════════════════════════════════════════════════════════════
//  rs_bus_hal.h  —  RS-Bus feedback HAL
//
//  Manages the RS-Bus master via PIO using the RSbusMaster library.
//  Every feedback message received from the RS-Bus is passed on to
//  the clients as a FEEDBACK_BULK event, unfiltered (decided with
//  Aiko, 9 Dec 2026: no delta filter, no "free" delay, no watchdog).
//
//  The current state per nibble is kept by the RSbusMaster library in
//  rsBus.fbState[] (also receive counter and parity/sampling errors);
//  every query reads it from there (getNibble() etc.).
//
//  TT bits (bits 6-5 of RsEntry.data, passed on as the TT of the ITNZ
//  byte), XpressNet §2.15 — confirmed against the RSbus decoder
//  library (format_nibble(): Feedback → 10, Switch → 01):
//    00 = Schaltempfänger ohne Rückmeldung
//    01 = Schaltempfänger mit Rückmeldung (bits = turnout positions)
//    10 = Rückmeldebaustein (occupancy detector)
//    11 = reserved
//  RS-Bus address 128 carries programming-on-main read results (a GBM
//  answers a DCC PoM verify there).
//
//  RS-Bus addressing — NOTE, two different numbering schemes:
//    RS-Bus hardware (RSbusMaster, this file):       1-128
//    XpressNet/LAN protocol (outward-facing):        0-127 (§2.15)
//    RS-Bus module 1 = protocol address 0, module 128 = protocol address 127.
//    Each module has 8 inputs = 2 nibbles of 4 bits
//
//  EventBus format (FEEDBACK_BULK), per §2.15 "Schaltinformation"
//  (which §2.4.5 "BC Rückmeldung" refers to for the ADR/DAT format):
//    fbBulkAddr[]: protocol address (0-127, i.e. RS-Bus hw address -1)
//    fbBulkData[]: ITNZ byte — I(0) TT(10=Rückmeldebaustein) N(nibble) ZZZZ(value)
//
//  XpressNet 0x42 query format (handleSwitchQuery, xpressnet_handler.cpp):
//    Variant B (feedback module query) fixed on 25 June — previously
//    used the turnout-address formula (module-1)/4, which is only
//    correct for turnouts. Now: protocol address (+1 → RS-Bus hw
//    address) plus the correct ITNZ response (§2.15). Confirmed
//    against real LH100 traffic.
// ═══════════════════════════════════════════════════════════════
#pragma once
#include "module_arch.h"
#include "event_bus.h"
#include <RSbusMaster.h>

// rsBus is the library-global RSbusMaster instance, defined in
// RSbusMaster.cpp. This extern declaration must be HERE (not only in
// rs_bus_hal.cpp) because the inline member functions in THIS class
// (isSeen/getNibble/getMessageCount/...) use it directly — otherwise
// rsBus would not yet be known at the point the compiler processes
// those inline functions, which is exactly the error we just saw.
extern RsMaster rsBus;

// Pin and PIO configuration (adjust to match hardware)
#include "hardware_config.h"

#define RS_BUS_TX_PIN   HW_RSBUS_TX_PIN
#define RS_BUS_RX_PIN   HW_RSBUS_RX_PIN
#define RS_BUS_PIO      pio1  // PIO block (pio0/pio1/pio2)

class RsBusHal : public HardwareModule {
public:
    RsBusHal() : HardwareModule("RsBusHal", ModuleId::RS_BUS_HAL,
                                 ModuleCore::CORE0) {}

    // Initialises the PIO RS-Bus master, configures TX/RX pins
    void begin() override;

    // Polls RS-Bus feedback every 10ms and publishes every received
    // message as a FEEDBACK_BULK event
    void loop()  override;

    // Reacts to track power (DCC) on/off: POWER_ON starts the RS-Bus,
    // POWER_OFF stops it gracefully.
    void onEvent(const Event& ev) override;

    // ── Sensor state queries ──────────────────────────────────
    // Read directly from rsBus.fbState[] (the RSbusMaster library) —
    // no own copy of the current state is kept anymore.

    // Returns the cached (last known) state of a single sensor input.
    // module: 1-128, input: 0-7 (4 inputs per nibble)
    bool    getSensorState(uint8_t module, uint8_t input) const;

    // Resets _type and the library's rsBus.fbState[] (see the .cpp),
    // so a factory reset does not leave stale data behind.
    void    clearAll();

    // Returns true if the module at address addr (1-128) has ever
    // sent feedback — derived from the library's own receive counter.
    bool    isSeen(uint8_t addr) const {
        if (addr < 1 || addr > 128) return false;
        return rsBus.fbState[addr].count > 0;
    }

    // Returns one nibble (0 or 1) as a 4-bit value — read directly
    // from the library's fbState. Used by every protocol for queries
    // and state dumps, and by the web Feedback page.
    uint8_t getNibble(uint8_t addr, uint8_t nibble) const {
        if (addr < 1 || addr > 128 || nibble > 1) return 0;
        return rsBus.fbState[addr].nibble[nibble];
    }

    // Returns the 2-bit decoder type (TT, see the top of this file)
    // from the last RS-Bus message received from this address (bits
    // 6-5 of RsEntry.data). Not part of the library's fbState, so we
    // keep track of this ourselves. Passed on unchanged as the TT of
    // the ITNZ byte.
    uint8_t getType(uint8_t addr) const {
        if (addr < 1 || addr > 128) return 0;
        return _type[addr];
    }

    // Diagnostics: number of received messages and parity/sampling
    // errors respectively for this address, read directly from the
    // library's fbState.
    uint32_t getMessageCount(uint8_t addr) const {
        if (addr < 1 || addr > 128) return 0;
        return rsBus.fbState[addr].count;
    }
    uint16_t getParityErrors(uint8_t addr) const {
        if (addr < 1 || addr > 128) return 0;
        return rsBus.fbState[addr].errorsParity;
    }
    uint16_t getSamplingErrors(uint8_t addr) const {
        if (addr < 1 || addr > 128) return 0;
        return rsBus.fbState[addr].errorsSampling;
    }

private:
    uint8_t  _type[129] = {};      // Last received decoder type (TT) per address — not in fbState[], so kept ourselves

    // Throttle timer for 10ms poll interval
    uint32_t _lastPollMs = 0;

    // Restart handling (Dec 2026). RSbusMaster::stop() only ASKS the
    // end-of-cycle ISR to stop; the bus really stops ~45 ms later (up
    // to ~0.7 s during its start-up phase), and until then start() is
    // ignored (isRunning still true). The library has no getter for
    // that state, so after a stop() a start() is only done once
    // RSBUS_RESTART_GAP_MS have passed — otherwise a quick track power
    // off/on would leave the RS-Bus off until the next power-on.
    static constexpr uint32_t RSBUS_RESTART_GAP_MS = 1000;
    uint32_t _stopMs        = 0;
    bool     _stopDone      = false;   // a stop() was requested at _stopMs
    bool     _startPending  = false;   // start() waits for the gap above
    void _requestStop (uint32_t now);
    void _requestStart(uint32_t now);
};

extern RsBusHal gRsBusHal;
