// ═══════════════════════════════════════════════════════════════
//  dcc_hal.h  —  DCC Hardware Abstraction Layer
//
//  Manages the DCCPacketScheduler library and translates CommandBus
//  commands into DCC packets on the track (core0).
//
//  Pin assignments (configurable via constructor):
//    GPIO33 (pinPh)       — PH: the DCC signal (H-bridges in PH/EN mode)
//    GPIO32 (pinEn)       — EN: bridge on/off, RailCom gap, inrush pulses
//                           (the library needs EN = PH - 1)
//    (GPIO34 was a third, PIO-driven RailSync output for LocoNet
//     boosters; gone since Nov 2026 — the LocoNet boosters now take their
//     DCC from the booster bridge, the C/D output shared with CDE.)
//    GP5  (pinCde)  — CDE booster E-signal input (short-circuit
//                     detection). Normally a square wave synchronised
//                     with the DCC signal; on a short circuit the
//                     booster pulls the line low. A continuous low
//                     phase longer than sys.cde_short_us (EEPROM,
//                     configurable via the web interface, default
//                     CDE_SHORT_US) triggers an emergency power-off.
//                     The measured normal low phase is ~70µs (one DCC
//                     bit half-period); the default of 500µs gives a
//                     margin of roughly 7x against false triggers.
//    GP27 (pinAck)  — legacy v1 ACK/short-circuit pin, superseded on
//                     v2 hardware by the three dedicated nFAULT/SENSE
//                     pin pairs below (NFaultSource+HBridgeGuard/DccCurrentMonitor)
//
//  Turnout addressing (configured via web interface, stored in EEPROM):
//    dcc.swschema: 0=ROCO (offset 3, linear), 1=IB (offset 7, linear),
//    2=LENZ (offset 3, non-linear — RCN-213 non-linear address
//    sequence, see DCCPacket::getBitstream() in the external
//    DCCPacketScheduler library for the wrap-around formula, corrected
//    and verified against concrete reference measurements).
//    dcc.swformat: 0=linear, 1=non-linear (RCN-213, can also be
//    combined with ROCO/IB independently of schema=LENZ, for old Lenz
//    LS100/LS150-style decoders).
//    Address conversion is handled in DCCPacket::getBitstream().
//
//  v2 hardware: three onboard H-bridges (DCC main, SM/programming
//  track, CDE), each with its own nFAULT pin (short-circuit/
//  overcurrent, see hbridge_guard.h) and SENSE pin (decoder ACK
//  detection, see dcc_current_monitor.h). Superseded the old,
//  single-pin GP27 approach (see the pinAck note above), which
//  targeted a DRV8871 H-bridge unsuitable for current sensing.
// ═══════════════════════════════════════════════════════════════
#pragma once
#include "../configurationdefaults.h"   // CFG_... default values
#include "hardware_config.h"
#include "module_arch.h"
#include "command_bus.h"
#include "event_bus.h"
#include "loco_repository.h"
#include "nfault_source.h"
#include "hbridge_guard.h"
#include "dcc_current_monitor.h"
#include <DCCPacketScheduler_new.h>
#include <DCCHardware.h>  // dccPacketEngine — startInrushMode()/isInrushModeEnabled(), see HBridgeGuard

// ADC-based CDE short-circuit detection. Superseded the earlier
// digital (digitalRead()) approach entirely: the E-signal's voltage
// during a genuine short circuit turned out to sit at ~1.8-1.9V —
// squarely inside the RP2350's undefined digital input region (below
// a typical VIH of ~2.0V, above a typical VIL of ~0.8V), so
// digitalRead() could not reliably distinguish it from the ~2.0-3.1V
// seen during normal operation, no matter how the timing/debounce
// logic around it was tuned (confirmed, Rob: an LSA — with its own,
// more permissive threshold — showed a clean, correctly-timed low
// signal that the RP2350 itself still didn't reliably register).
//
// Default/fallback voltage threshold (millivolts): a reading below
// this is considered a short circuit. Configurable via "sys.
// cde_short_mv" (web interface, Systeem section). Sits roughly midway
// between Rob's measured normal (~2050mV) and fault (~1820-1940mV)
// voltages — Rob should tune this against his own board's actual
// measured values.
constexpr uint16_t CDE_SHORT_MV = CFG_SYS_CDE_SHORT_MV;   // default: configurationdefaults.h

// Default/fallback threshold for CDE short-circuit detection: a
// continuous low-voltage phase on the E-signal longer than this is
// considered a short circuit. Configurable via the EEPROM parameter
// "sys.cde_short_us" (web interface, Systeem section) — this constant
// is only the fallback default. A normal DCC square wave produces low
// phases of ~70µs. 500µs gives a margin of roughly 7x while still
// reacting quickly to a genuine short circuit.
constexpr uint32_t CDE_SHORT_US = CFG_SYS_CDE_SHORT_US;   // default: configurationdefaults.h

// Default/fallback debounce for confirming the E-signal has GENUINELY
// recovered (voltage back above CDE_SHORT_MV to stay), rather than one
// of the brief spikes seen DURING an actual, ongoing short circuit.
// Configurable via "sys.cde_clear_us" (web interface, Systeem
// section).
//
// Discovered empirically (Rob, LSA): once a genuine short is present,
// the line isn't continuously, perfectly low — brief upward spikes
// recur roughly every ~100µs, each only ~1µs wide. The ORIGINAL design
// only accounted for filtering NORMAL DCC's own ~70µs low phases (see
// CDE_SHORT_US's comment above) — it had no separate concept of "the
// line briefly went high, but that doesn't mean the fault actually
// cleared". This debounce requires the voltage to stay above threshold
// for this long before accepting a recovery, so a fault's cumulative
// low-time survives brief spikes instead of being reset by each one.
//
// This default (30µs) is a reasoned starting point — comfortably
// longer than the observed ~1µs spike width, short enough to still
// react quickly to an actual recovery — but Rob should verify/tune
// this against his board's actual measured spike width via LSA, the
// same way CDE_SHORT_US itself was tuned.
constexpr uint32_t CDE_CLEAR_US = CFG_SYS_CDE_CLEAR_US;   // default: configurationdefaults.h

// Default/fallback startup grace period: for this long after track
// power is switched ON, _checkCdeShort() does not evaluate the
// E-signal at all. Needed because the CDE booster only becomes active
// once it sees a DCC signal, and takes a moment after that to actually
// lock onto it — during that window the E-signal reads continuously
// low, indistinguishable from a genuine dead short by voltage/duration
// alone (confirmed, Rob: this was tripping a false short-circuit on
// every power-on). Configurable via "sys.cde_grace_ms" (web
// interface, Systeem section).
//
// This default (300ms) is a reasoned starting point, not a measured
// value — Rob should confirm via TraceLog/LSA how long his booster
// actually takes to lock onto DCC after power-on and tune this
// accordingly (with some margin, the same way CDE_SHORT_US and
// CDE_CLEAR_US were tuned). Deliberately a SEPARATE setting from
// CDE_SHORT_US rather than just raising CDE_SHORT_US itself to cover
// this: CDE_SHORT_US also governs genuine short-circuit reaction time
// during normal operation, and raising it to hundreds of ms to paper
// over the power-on transient would slow down real short-circuit
// protection everywhere, not just at startup.
constexpr uint32_t CDE_STARTUP_GRACE_MS = CFG_SYS_CDE_GRACE_MS;   // default: configurationdefaults.h

// Number of ADC samples averaged per check (after the settle reads
// below). The RP2350's ADC is datasheet-specified at 9-9.2 ENOB
// (~5.6-6.4mV per effective step over the 3.3V range) — comfortably
// resolving the ~100-200mV gap between this circuit's normal and fault
// voltages even from a single sample, but averaging a few further
// reduces noise and the chance of landing on a documented DNL
// discontinuity at a particular ADC code.
constexpr uint8_t CDE_ADC_SAMPLES = 4;

// Number of throwaway ADC reads taken (and discarded) immediately
// before the real, averaged samples above — needed for two, separate
// reasons: (1) the RP2350's ADC is a single core multiplexed across
// every channel, so the very first read after switching to a
// different pin can carry residual charge from whatever channel was
// last sampled (see DccCurrentMonitor::loop()'s own comment for the
// same, previously-confirmed issue elsewhere in this project); (2)
// this specific node has a notably high source impedance (~34K
// Thevenin, via R704/R705), and the ADC's sample-and-hold capacitor
// needs more than one acquisition cycle to fully charge against a
// source this high-impedance — a single throwaway read was confirmed,
// via TraceLog (Rob), to leave the "real" reading substantially UNDER
// the true voltage (~995-1078mV logged against an expected
// ~1850-2050mV range: an undercharged sample-and-hold reads low, not
// noisy, which is exactly this pattern). This default (8) is a
// reasoned starting point — Rob should verify via TraceLog that the
// logged mv values now land in the expected range, and increase this
// further if they are still low.
constexpr uint8_t CDE_ADC_SETTLE_READS = 8;

// Default/fallback timeout for a genuine service-mode CV read/write
// session (dedicated programming track) — if no definite result
// (success via notifyCVVerify(), or failure via notifyCVNack()) has
// arrived within this many milliseconds of cvRead()/cvWrite() being
// called, loop() forces the session closed and reports a failure, so
// a session that never gets a result (no decoder present, no ACK
// detected, etc.) cannot leave HW_DCC_ACTIVE/HW_CDE_ACTIVE disabled —
// and the rest of the layout dark — indefinitely. Configurable via
// EEPROM key "dcc.svc_timeout_ms" (web interface); this constant is
// only the fallback default.
constexpr uint32_t SERVICE_MODE_TIMEOUT_MS = CFG_DCC_SVC_TIMEOUT_MS;   // default: configurationdefaults.h

class DccHal : public HardwareModule {
public:
    DccHal(uint8_t pinPh  = HW_DCC_PH_PIN,
           uint8_t pinEn = HW_DCC_EN_PIN,
           uint8_t pinCde  = HW_CDE_PIN)
        : HardwareModule("DccHal", ModuleId::DCC_HAL, ModuleCore::CORE0)
        , _pinPh(pinPh), _pinEn(pinEn)
        , _pinCde(pinCde) {}

    // ── HardwareModule interface ───────────────────────────
    // Initialises GPIO pins, loads turnout schema from EEPROM,
    // registers the CommandBus handler
    void begin() override;

    // Updates DCC packet scheduler, processes dirty locos,
    // checks CDE short circuit detection
    void loop()  override;

    void usedPins(const uint8_t*& pins, uint8_t& count) const override {
        static uint8_t p[12];
        p[0]=_pinPh; p[1]=_pinEn; p[2]=_pinCde;
        p[3]=HW_DCC_ACTIVE; p[4]=HW_CDE_ACTIVE; p[5]=HW_SM_ACTIVE;
        p[6]=HW_DCC_FAULT; p[7]=HW_SM_FAULT; p[8]=HW_CDE_FAULT;
        p[9]=HW_DCC_SENSE; p[10]=HW_SM_SENSE; p[11]=HW_CDE_SENSE;
        pins = p; count = 12;
    }

    // Emergency reset — turns off track power immediately
    void hardwareReset() override { setPower(false); }

    // Returns false if DCC hardware initialisation failed
    bool hardwareOk()    const override { return _initOk; }

    // ── Track power and loco control ──────────────────────

    // Turns track power on or off. Publishes POWER_ON/OFF event.
    void setPower(bool on);

    // Sends an emergency stop to all locos on the track
    void emergencyStop();

    // Sets loco speed (addr=DCC address, speed=0-127, fwd=direction,
    // mode=0/2/4 for 14/28/128 steps)
    void setSpeed(uint16_t addr, uint8_t speed, bool fwd, uint8_t mode);

    // Sets a loco function on or off (fn=0-68)
    void setFunction(uint16_t addr, uint8_t fn, bool state);

    // Activates a turnout output (addr=1-2048, output=0/1, active=coil on)
    void setAccessory(uint16_t addr, uint8_t output, bool active);

    // Reads a CV from the programming track (service mode)
    void cvRead(uint16_t cv);

    // Writes a CV to the programming track (service mode)
    void cvWrite(uint16_t cv, uint8_t value);

    // Writes a CV via POM (programming on main — no readback)
    void pomWrite(uint16_t addr, uint16_t cv, uint8_t value);

    // Reads a CV via POM (bitwise, requires BiDi/RailCom)
    void pomRead(uint16_t addr, uint16_t cv);

    // Returns current track power state
    bool getPower() const { return _power; }

    // v2 hardware: read-only access to the three H-bridges' nFAULT
    // sources and guards (state machine), for the web interface status
    // display (see webserver.cpp's _panelDccHal()).
    const NFaultSource&  srcDcc()   const { return _srcDcc; }
    const NFaultSource&  srcSm()    const { return _srcSm;  }
    const NFaultSource&  srcCde()   const { return _srcCde; }
    // One guard for all three bridges: they share the PH/EN pins, so an
    // inrush always affects all of them (see hbridge_guard.h).
    const HBridgeGuard&  guard()    const { return _guard; }

    // Automatic restart bookkeeping, for the same status display.
    uint8_t restartCount(uint8_t b)   const { return _rs[b < 3 ? b : 0].count; }
    bool    restartPending(uint8_t b) const { return _rs[b < 3 ? b : 0].pending; }
    // DCC (0) / CDE (2) bridge switched on (not off by a short or the
    // web interface), and whether its ACTIVE pin is actually high now.
    bool    bridgeOn(uint8_t b)       const { return _bridgeOn[b < 3 ? b : 0]; }
    bool    bridgeActive(uint8_t b)   const;

    // Resets all three bridges' nFAULT counters and guard statistics.
    // Web interface's "Reset nFAULT counters" button (H-bridge status
    // table) is the only caller. In-RAM only, by design.
    void resetHBridgeFaultCounts() {
        _srcDcc.resetCounts(); _srcSm.resetCounts(); _srcCde.resetCounts();
        _guard.resetStats();
    }
    const DccCurrentMonitor& senseDcc() const { return _senseDcc; }
    const DccCurrentMonitor& senseSm()  const { return _senseSm;  }
    const DccCurrentMonitor& senseCde() const { return _senseCde; }

    // Returns true if the DCC scheduler is currently repeating
    // service mode packets (programming track active)
    bool isInServiceMode() const;

    // Reports a valid ACK received from a decoder to the scheduler.
    // Called by whichever DccCurrentMonitor instance detects a valid
    // ACK pulse (see dcc_current_monitor.h).
    void notifyAck();

private:
    DCCPacketScheduler _dcc;
    uint8_t _pinPh, _pinEn, _pinCde;
    bool    _power  = false;
    bool    _initOk = false;

    // v2 hardware: explicit, deliberate service-mode session tracking
    // — replaces an earlier design that polled isInServiceMode() every
    // loop() cycle, which turned out to fluctuate rapidly WITHIN a
    // single genuine programming session (the library appears to
    // internally drop in and out of its own "service mode" flag
    // between individual verify sub-steps), causing the H-bridge
    // enable outputs to oscillate on/off every ~50-150ms throughout
    // the whole session instead of switching cleanly once at the
    // start and once at the end — very likely disruptive to the
    // verify sequence itself. Now set explicitly by cvRead()/
    // cvWrite() (session start) and cleared explicitly by
    // notifyCVVerify()/notifyCVNack() (session end, definite result)
    // or by the timeout below (session end, no result at all).
    bool     _serviceModeRequested = false;
    uint32_t _serviceModeStartMs   = 0;

    // ADC-based CDE short-circuit detection — polled, not interrupt-
    // driven (see CDE_SHORT_MV's comment in this header for why the
    // earlier digital/interrupt approach was replaced entirely). All
    // state here is only ever touched from _checkCdeShort(), called
    // every loop() iteration on core0 — no ISR involved, so plain
    // (non-volatile) members are fine.
    //   _cdeFaultSinceUs : micros() timestamp of the first sample that
    //                read below threshold in the current fault window
    //                — 0 when not currently in one. Only set on a
    //                fresh transition into "below threshold" (not
    //                already faulted), so cumulative low-time survives
    //                the brief above-threshold spikes described at
    //                CDE_CLEAR_US's comment, instead of being reset by
    //                each one.
    //   _cdeRecoverSinceUs : micros() timestamp of the most recent
    //                sample that read above threshold WHILE already in
    //                a fault window — used to confirm the voltage has
    //                stayed above threshold for at least CDE_CLEAR_US
    //                (a genuine recovery) before clearing
    //                _cdeFaultSinceUs, rather than clearing it
    //                immediately on the very first above-threshold
    //                sample.
    uint32_t _cdeFaultSinceUs    = 0;
    uint32_t _cdeRecoverSinceUs  = 0;

    // millis() timestamp of the most recent power-on (setPower(true)),
    // used by _checkCdeShort()'s startup grace period — see
    // CDE_STARTUP_GRACE_MS's comment for why this exists.
    uint32_t _powerOnMs          = 0;

    // Set true by emergencyStop() (CmdType::EMERGENCY_STOP), cleared
    // by the next setSpeed() call — see setSpeed()'s own comment for
    // why it's specifically gated on this flag rather than clearing
    // the LED on every speed command unconditionally.
    bool     _inEmergencyStop    = false;

    // Static CommandBus handler — called on core0 for each incoming command
    static void _onCommand(const Command& cmd);

    // Which module last drove each loco (speed/function/estop), so a
    // lost controller's locos can be stopped selectively. Small table,
    // oldest entry reused when full. core0 only.
    struct LocoOwner { uint16_t addr; uint8_t src; };
    static constexpr uint8_t LOCO_OWNERS = 64;
    LocoOwner _owners[LOCO_OWNERS] = {};
    uint8_t   _ownerNext = 0;
    void _noteOwner(uint16_t addr, uint8_t src);
    void _stopLocosOf(uint8_t src);

    // Checks the CDE short-circuit flag and triggers power-off if set
    void _checkCdeShort();

    // The ONE place the three nSLEEP/ACTIVE pins are driven (Rob & Aiko,
    // Oct 2026). A bridge that is not in use sleeps — a sleeping DRV887x
    // gives no nFAULT, so supply dips no longer show up on SM/CDE:
    //   DCC_ACTIVE = power && !programming && DCC bridge on
    //   CDE_ACTIVE = power && !programming && booster bridge in use
    //                (sys.boost_enable or sys.cde_enable) && booster bridge on
    //   SM_ACTIVE  = power && programming
    // "Bridge on" (_bridgeOn) is switched off by a short (when only that
    // bridge goes off) or by the web interface, and back on by a power-on.
    void _applyOutputs();
    // Bridges taking part in the nFAULT guard: exactly the active ones.
    uint8_t _guardMask() const;

    // ISR trampolines for the three nFAULT pins — see nfault_source.h
    // for why edge capture is interrupt-driven. Static member
    // functions (not plain member functions) so they're usable as the
    // plain function pointer attachInterrupt() requires, while still
    // having private access to _srcDcc/_srcSm/_srcCde via _instance
    // (the same static pointer notifyRailpower() already uses for the
    // same reason). Each just forwards to that bridge's own
    // isrEdge(); kept minimal for ISR safety.
    static void _onDccFaultChange();
    static void _onSmFaultChange();
    static void _onCdeFaultChange();

    // v2 hardware: ends the current service-mode session (called from
    // notifyCVVerify()/notifyCVNack() on a definite result, or from
    // loop() on timeout with no result at all). Restores
    // HW_DCC_ACTIVE/HW_CDE_ACTIVE (only if track power is
    // still on — no-op otherwise), clears _serviceModeRequested, and
    // updates gCentrale's programming-mode bookkeeping so
    // XpressNetHandler::handleProgResult() can report the outcome to
    // the client instead of "not ready" forever. ok=false with cv=0
    // reports a plain failure/timeout (no CV value available).
    void _exitServiceMode(bool ok, uint16_t cv, uint8_t value);

    // DCCPacketScheduler library callbacks
    friend void notifyRailpower(uint8_t state);
    friend void notifyLokAll(uint16_t, uint8_t, uint8_t,
                              uint8_t, uint8_t, uint8_t, uint8_t);
    friend void notifyCVVerify(uint16_t, uint8_t);
    friend void notifyCVPOMRead(uint16_t, uint8_t);
    friend void notifyCVNack(uint16_t);
    // notifyCurrentSense() deliberately NOT implemented: this is a
    // weak-linked library callback that, if defined, would enable the
    // library's OWN internal ACK-detection state machine (a single,
    // fixed-threshold, single-pin mechanism unaware of this board's
    // three separate H-bridges) — leaving it undefined cleanly skips
    // that whole block, so ACK detection runs entirely through our
    // own three per-bridge DccCurrentMonitor instances instead (see
    // dcc_current_monitor.h). Confirmed with Rob: the library's
    // internal detection does not work reliably on this hardware
    // anyway.

    // Iterates the loco repository and sends updated speed/function
    // packets for all locos marked as dirty
    void _processDirtyLocos();

    // Loads turnout address schema from EEPROM and applies it to
    // the DCC scheduler (ROCO/IB/LENZ offset, linear/non-linear)
    void _applySwitchMode();

    // Rescales a canonical speed (0-127, regardless of step mode) to
    // the range expected by the library's setSpeed14()/setSpeed28().
    // mode: 0=14-step (single stop/estop reservation), 2=28-step
    // (double reservation per RCN-212 — see the definition in
    // dcc_hal.cpp for a full explanation).
    static uint8_t _scaleSpeed(uint8_t speed, uint8_t mode);

    // v2 hardware: the three onboard H-bridges' low-active nFAULT
    // pins (DCC/main, SM/programming track, CDE/local booster output).
    // NFaultSource captures the edges (interrupt, microsecond
    // timestamps); HBridgeGuard is the state machine that decides what
    // they mean — see nfault_source.h and hbridge_guard.h. There is
    // exactly one place a bridge fault can power the station off:
    // _onGuardShort().
    NFaultSource _srcDcc{HW_DCC_FAULT, "DCC"};
    NFaultSource _srcSm {HW_SM_FAULT,  "SM"};
    NFaultSource _srcCde{HW_CDE_FAULT, "CDE"};
    HBridgeGuard _guard;

    // Guard parameters, rebuilt from EEPROM a few times per second
    // (not on every loop() pass); power estimate per bridge.
    HBridgeGuard::Params      _gp{10, 3, 5000, 1000, 0x03};
    HBridgeGuard::PowerParams _gpp[HBridgeGuard::NB]{};
    uint32_t             _gpRefreshMs = 0;
    bool                 _cdeEnabled  = true;   // booster bridge in use (sys.boost_enable || sys.cde_enable), refreshed with the params
    void _refreshGuardParams();
    void _updateGuards();

    // Hooks the guard calls (static: the guard header does not know
    // DccHal). _guardStartInrush runs inside the nFAULT interrupt.
    static void _guardStartInrush(void* ctx, uint16_t ms);
    static bool _guardInrushRunning(void* ctx);
    static void _guardShort(void* ctx, uint8_t bridge, const char* why);
    void _onGuardShort(uint8_t bridge, const char* why);

    // DCC (0) and CDE (2) bridge on/off, independent of track power.
    // SM (1) is not switched this way (it follows programming).
    bool     _bridgeOn[3]     = { true, true, true };
    // Automatic restart after a guard SHORT (the designer's "wait 1s,
    // then restart"), PER BRIDGE (Rob): its own count, limited to
    // nf.restart_max; a manual power-on resets the counts, as does 10s
    // of uninterrupted running after a restart. fullOff: the short
    // switched the whole station off (restart = power on), otherwise
    // only that bridge (restart = that bridge on again).
    struct BridgeRestart {
        bool     pending = false;
        bool     fullOff = false;
        uint32_t atMs    = 0;
        uint8_t  count   = 0;
        uint32_t lastMs  = 0;
    };
    BridgeRestart _rs[3];
    bool     _autoRestarting  = false;   // true only inside _autoRestart()
    bool     _guardResume     = false;   // a bridge-only short: guard back to NORMAL after update()
    void _scheduleRestart(uint8_t bridge, bool fullOff);
    void _autoRestart(uint8_t bridge);
    void _bridgeRestart(uint8_t bridge);
    void _setBridge(uint8_t bridge, bool on);

    // v2 hardware: the three onboard H-bridges' analogue SENSE lines
    // — decoder ACK detection. See dcc_current_monitor.h for the full
    // reasoning, including the mV-based, per-bridge configurable
    // threshold (67mV default for the DCC/DRV8874 bridge, 149mV
    // default for the SM/CDE DRV8876 bridges).
    // 149→160mV: a deliberately modest increase, not aggressive — the
    // smallest genuine ACK rise observed in practice so far (~206 ADC
    // counts ≈ 166mV) leaves only a thin margin above any threshold
    // raise; going much higher risks rejecting genuine, smaller ACKs
    // rather than just filtering noise. Amplitude alone also didn't
    // cleanly separate genuine ACKs from the spurious ~2ms events Rob
    // observed (some of those had rises comparable to or larger than
    // some genuine ACKs) — duration (DCC_ACK_MIN_MS/MAX in
    // dcc_current_monitor.h) is likely the more effective lever for
    // those specifically, not this threshold.
    DccCurrentMonitor _senseDcc{HW_DCC_SENSE, "dcc", CFG_DCC_ACK_MV};
    DccCurrentMonitor _senseSm {HW_SM_SENSE,  "sm",  CFG_SM_ACK_MV, /*servesServiceMode=*/true};
    DccCurrentMonitor _senseCde{HW_CDE_SENSE, "cde", CFG_CDE_ACK_MV};

};

extern DccHal gDccHal;
