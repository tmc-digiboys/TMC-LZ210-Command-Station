// ═══════════════════════════════════════════════════════════════
// This is the implementation of the LZ210. 
//
// Building the LZ210 Software  
//   For the LZ210 software, the following libraries are needed:
//
// - The standard Ethernet Library
//   The standard Etnernet library is available in the installed library package, so it doesn't have to be installed seperately.
// - The EthernetBonjour Library 
//   The LZ210 supports mDNS functionality which is implemented via the EthernetBonjour library, therefore this library needs to 
//   be installed. The library can be found in the library configurator of the arduino IDE.
// - The RS-Bus Master library
//   This library is provided in the repositories of the github of Aiko Pras: https://github.com/aikopras/RSbusMaster.git.
//   It handles the communication with the RS-Bus feedback decoders.
// - The DCCInterfaceMaster-TMC library
//   This library implements the DCC interface of the LZ210. It can be foundein the following git hb repositroy https://github.com/tmc-digiboys/DCCInterfaceMaster-TMC.git.
//   This library should be configured to use de RP 2040 in the variants- Z21PG. 
//
//
//   Also the following items for building with the arduino IDE should be set:
//   -  The LZ210 Version-2 Hardware is build around the olimex Pico2 XL development board, therefore this board should be selected in as 
//      the board for the LZ210 in the tools menu from the arduino IDE. Use is made of the board package that has to be selected is 
//      the olimex PICO2 XL by Earl Philhower, III.
//   -  The LZ210 also uses a file system for the flash storage of configuration parameters, therefore this should be configured in the arduino-ide as well.  
//      In the Arduino IDE select Tools - Flash Size and select minimal 2MB(Sketch: 1920KB, FS: 128KB). 
//   -  In order to operate normally, the Tools - CPU Speed: should be set 150 MHz, no overclocking is used nor required. 
//      Setting the clock speed to a different value will cause erratic behavior.
//
// First Time Use
//   The LZ210 Version-2 Hardware is build around the olimex Pico2 XL development board, therefore this board should be selected in as the board for 
//   the LZ210 in the tools menu from the arduino IDE. Use is made of the board package that has to be selected is the olimex Pico2 XL by Earl Philhower, III.
// 
//   During the first LZ210 starts-up it will store default configuration values in the flash filesystem. These configuration parameters can later be modified 
//   in the webpages. One important Configuration parameter is the fixed ip address. This is set to 192.168.0.200, however initialy the LZ210 will request a DHCP    
//   address, if connected to a gateway. 
//
//   When the power is connected to the LZ210, the builtin LED and the red status LED will start flashing indicating the LZ210 is starting-up. After Start-up, 
//   the LZ210 enters the power-off mode. In order to bring the LZ210 to the operation state, a power-on command should be given via either a ROCO multimouse 
//   or a Lenz LH100 handheld. In Fact it should be possible to use any Handheld connected via Xpressnet RS-485, but only these two are tested. Another way to 
//   set the LZ210 in the operational mode is connecting a PC via the available ethernet connector, and use a program like RocRail to send a Power-On command
//   with  Xpressnet over TCP, Xpressnet over USB or Z21 connection. In case the LZ210 is in a operatioonal mode the red status LED and the builtin LED will burn steady. 
//   In this case the LZ210 is sending its DCC SIgnals over the DCC main Port and the booster ports. The state, Power-on or power-off,  in which the LZ210 starts-up, is configurable via the website. 
// 
//   The LZ210 board provides several LEDS. The red late is the general status led. Other leds provide information if communication protocols are used, i.e if DCC traffic is present, Xpressnet traffic is ongoing, etc.
//   See the board Layout for the meeaning of the LEDs. ( due to a miscalculation in the hardware version 2 and 2.1 , the DCC  function is handled by the xpressnet LED as well and the red LED is STATUS,
//   this will be solved in the next revision of the Harware)
//
//   The LZ210 has a serial debug port. Connecting a serial to USB converter to this port, with baudrate 115200, data bits 8, no parity, some logging is performed on a local terminal like putty or the provided QT tracelog program.
//   The LZ210 provides for a TRACE/LOG facility. this kan be accessed via the ethernet connector with a TCP connection. One can use for example use putty in RAW mode on prot 23456 or use the
//   Provide QT6 TraceLog program. This program is written for linux but can be simply adapted for windows or MacOS by changing the Cmakelist.txt file.
//   On the webpage of the LZ210 sevreal configuration parameters kan be set for this trace/log function.
//
// ═══════════════════════════════════════════════════════════════
//  LZ210 v1.0 — Modular architecture, top-level sketch
//
//  This is the Arduino entry-point file. It does not contain any
//  protocol logic itself — that all lives in the individual modules
//  under src/ (DccHal, LenzLan, Z21Lan, XpressNetRs485, LocoNet,
//  RsBusHal, Webserver, ...). This file is only responsible for:
//    1. Bringing up the shared infrastructure (CommandBus, EventBus,
//       LocoRepository, EepromStore) in the right order.
//    2. Registering every module with the ModuleRegistry, which then
//       drives each module's begin()/loop() on the correct RP2350 core.
//    3. Bringing up Ethernet (with DHCP/static-IP fallback) and mDNS
//       on core1, after core0 has already finished its own setup.
//    4. The two top-level loop() functions (one per core) that keep
//       the CommandBus/EventBus flowing and feed the watchdog.
//
//  RP2350 dual-core split:
//    Core 0: DccHal, RsBusHal, OledDisplay, PowerMonitor
//            (all latency-sensitive DCC/RS-Bus hardware work)
//    Core 1: LenzLan, LenzUsb, Z21Lan, XpressNetRs485, LocoNet,
//            LnTcp, Webserver, TraceLog
//            (all client-facing network/USB/RS-485/LocoNet protocol work)
//    Both:   EepromStore
//
//  (Corrected: LocoNet actually registers itself with ModuleCore::CORE1
//  in its own constructor — see loconet_module.h — not core0 as this
//  comment previously claimed. Confirmed against every module's actual
//  ModuleCore argument, not just this summary.)
//
//  setup()/loop() run on core0 (the Arduino-Pico core's default);
//  setup1()/loop1() run on core1 and are started automatically by
//  the core once setup() on core0 returns.
// ═══════════════════════════════════════════════════════════════
//
//  !! FACTORY RESET: uncomment the line below, flash, reboot !!
//  !! Then immediately comment it out again and reflash       !!
//  All settings go back to the values in configurationdefaults.h
//  (network address, DHCP, ...). The debug port shows the result.
//#define FACTORY_RESET

#include "configurationdefaults.h"   // default value of every setting — the one place to change them

// ── Flash file system check ──────────────────────────────────
// The settings live in the LittleFS file system. Built with a Flash
// Size option without FS (Tools -> Flash Size -> "... (no FS)"),
// nothing can be stored: the board then runs on the defaults only,
// a factory reset does nothing, and the settings already in flash
// are neither read nor changed (Nov 2026: laptop with a different
// IDE setting than at home). The core passes FS_START/FS_END; they
// are equal when there is no file system.
#if defined(FS_START) && defined(FS_END) && (FS_START == FS_END)
#error "No flash file system: choose Tools -> Flash Size with FS (the same option on every computer), otherwise no settings are stored"
#endif
#include "src/module_arch.h"
#include "src/version.h"
#include "src/hardware_config.h"
#include "src/module_registry.h"
#include "src/loconet_module.h"
#include "src/ln_tcp.h"
#include "src/command_bus.h"
#include "src/event_bus.h"
#include "src/loco_repository.h"
#include "src/eeprom_store.h"
#include "src/dcc_hal.h"
#include "src/power_monitor.h"
#include "src/led_status.h"
#include "src/rs_bus_hal.h"
#include "src/xpressnet_rs485.h"
#include "src/lenz_lan.h"
#include "src/lenz_usb.h"
#include "src/serial_config.h"
#include "src/z21_lan.h"
#include "src/trace_log.h"
#include "src/webserver.h"
#include "src/oled_display.h"
#include <Ethernet.h>
#include <EthernetBonjour.h>
#include <pico/unique_id.h>     // pico_get_unique_board_id() — per-board MAC, see lz210ChipMac()
#include "hardware/watchdog.h"
#include "src/crash_diag.h"
#include "src/net_guard.h"

// Fallback IP, used only if the EEPROM-stored "net.ip" is missing or
// invalid — see setup1() below. (The MAC has no fixed fallback any
// more: it is derived per board, see lz210ChipMac().)
static IPAddress staticIp(192, 168, 0, 200);

// W5500 watchdog (core1) — see src/net_guard.h.
NetGuard gNetGuard;

// gMdnsRunning — true while the mDNS responder has its multicast socket
// open, i.e. the last EthernetBonjour.begin() returned 1 (setup1() and
// _netReopen()). Shown on the web Status page. core1 only.
bool gMdnsRunning = false;

// After a W5500 hardware reset: reopen the UDP users. The TCP servers
// re-listen by themselves (Ethernet library, on their next accept()).
static void _netReopen(const char* hostname) {
    if (hostname && hostname[0]) {
        // begin() keeps the service records; returns 0 if the name can
        // not be stored or no socket is free for the multicast port.
        gMdnsRunning = EthernetBonjour.begin(hostname) != 0;
        if (gMdnsRunning)
            traceLog().logf(TraceLevel::INFO, TraceSource::SYSTEM,
                            "mDNS: restarted after network chip reset");
        else
            traceLog().notef("[%lu] mDNS: FAILED to restart after network chip reset (no free socket?)",
                             (unsigned long)millis());
    }
    if (eepromStore().getBool("z21.enable", CFG_Z21_ENABLE)) gZ21Lan.reopenUdp();
}

// gCore0Ready — set true at the very end of setup() (core0), after
// every module has been registered and had begin() called on it, and
// after gCentrale's initial power state has been set. setup1() (core1)
// busy-waits on this flag before doing anything at all, so core1 never
// races ahead of core0's own initialisation (e.g. never tries to use
// EepromStore/LocoRepository/CommandBus before core0 has brought them up).
volatile bool gCore0Ready      = false;

// gCore1LastAliveMs — updated with millis() at the top of every loop1()
// (core1) iteration; read by loop() (core0) before deciding whether to
// feed the hardware watchdog. The watchdog_update()/watchdog_enable()
// mechanism itself only guards against core0 hanging — it is fed
// exclusively from loop() — so a core1-only hang (confirmed possible:
// Rob, tmc-baan, TraceLog showed every core1 module — XN-LAN, LocoNet,
// RS-Bus — going silent for minutes with no automatic recovery, core0
// apparently still running since no reset occurred) previously went
// completely undetected. Rob: "er mag niet een core hangen en de rest
// loopt door" — a hang in EITHER core must trigger a reset, not just a
// core0 hang. See loop()'s own comment for how this value is used.
volatile uint32_t gCore1LastAliveMs = 0;

// gCore1Running — set by loop1() after its first complete iteration.
// Until then core1 is still in setup1() (Ethernet/DHCP can take
// seconds), which must not count as a stall.
volatile bool gCore1Running = false;

// gEthernetUsesDhcp — set true in setup1() only if Ethernet.begin()
// with DHCP actually succeeded. Read by ModuleRegistry::loopCore1()
// to decide whether to periodically call Ethernet.maintain() at all
// (a static-IP configuration never needs to renew a DHCP lease, and
// calling maintain() anyway would just waste time blocking on the
// DHCP client for no reason).
bool          gEthernetUsesDhcp = false;

// gResetRequested — set true by XpressNetHandler::handleReset() when a
// client explicitly requests a command-station reset. loop() (core0)
// checks this flag on every iteration: once set, it stops feeding the
// watchdog and spins forever, so the watchdog timer (armed for 8s in
// setup()) fires and performs an actual hardware reset shortly after.
volatile bool gResetRequested   = false;

// gSerial2Ready — set true as the very first thing setup() (core0)
// does, immediately after Serial2.begin(). setup1() (core1) busy-waits
// on this before printing anything to Serial2 itself, since the two
// cores start executing concurrently and core1 must not touch the
// UART before core0 has initialised it.
volatile bool gSerial2Ready = false;

// _bootDelay() — like delay(ms), but keeps pumping gLeds.loop() while
// waiting, so the boot-time status LED blink (see setup()) actually
// keeps blinking through these deliberate pauses instead of freezing
// on whatever level it happened to be at when the pause started. Only
// used during setup() on core0, before loop() has started (and
// therefore before anything else is calling gLeds.loop() yet), so
// there's no risk of this racing with core0's own loop().
static void _bootDelay(uint32_t ms) {
    uint32_t start = millis();
    while (millis() - start < ms) {
        gLeds.loop();
        delay(5);
    }
}

// ─────────────────────────────────────────────────────────────
//  setup() — core0
//
//  Runs once, before core1's setup1() is allowed to start any real
//  work (see gCore0Ready above). Performs, in strict order:
//
//  1. Bring up Serial2 (the debug/log UART) and print a boot banner.
//  2. Initialise the LED status controller.
//  3. Initialise the three core cross-cutting subsystems: CommandBus,
//     EventBus and LocoRepository — these must exist before any
//     module's begin() runs, since several modules register handlers
//     with them or immediately look up/create loco entries.
//  4. Register every EEPROM-backed parameter's key, type and default
//     value via _registerDefaultParams() (this does NOT yet load any
//     previously persisted values — it only declares what parameters
//     exist), then call EepromStore::begin(), which mounts the flash
//     filesystem and loads any previously saved values on top of
//     those defaults.
//  5. If FACTORY_RESET was uncommented for this build, wipe the
//     stored configuration file and reset every parameter back to its
//     just-registered default (including the fixed IP address above),
//     so the very next boot after this one starts from a known state.
//  6. Load the previously persisted turnout (accessory) states from
//     flash via EepromStore::loadAccessories().
//  7. Bring up the OLED display FIRST (before registering any other
//     module), so the splash screen and then a live "module: ok/fail"
//     status line can be shown for every module as it is registered —
//     this gives visible, on-device feedback if a specific module
//     fails to register (e.g. due to a GPIO/PIO conflict) without
//     needing a serial terminal attached.
//  8. Register every module with the ModuleRegistry via registry().add(),
//     showing an OLED status line after each one (or each small group).
//     Ethernet-dependent modules (LenzLan, LenzUsb, Z21Lan) are
//     conditionally compiled out entirely when NO_ETHERNET is defined
//     (useful for bench-testing DCC/LocoNet/RS-Bus without a W5500
//     board attached). add() returns false on a resource conflict or
//     a full registry table; every returned bool is logged to Serial2
//     in one summary line for diagnostics.
//  9. Call registry().beginCore0(), which calls begin() on every
//     registered module whose declared core affinity is CORE0 or BOTH
//     — including gOled again, which is safe because OledDisplay::begin()
//     is idempotent (guarded by its own _initialized flag).
//  10. Clear the OLED and show the initial (power-off) power screen.
//  11. Set the initial gCentrale flags: track power starts OFF and no
//      emergency stop is active, matching the physical reality that the
//      DCC output has not been enabled yet at this point.
//  12. Set gCore0Ready = true (with an explicit __dmb() data memory
//      barrier both before and after, to guarantee this write and the
//      gCentrale writes just before it are actually visible to core1
//      before core1's busy-wait loop in setup1() can observe the flag).
//  13. Arm the hardware watchdog with an 8-second timeout. From this
//      point on, loop() must call watchdog_update() regularly (see
//      below) or the RP2350 will hard-reset itself.
// ─────────────────────────────────────────────────────────────
static void _migrateConfig();   // defined below _registerDefaultParams()

void setup() {
    Serial2.begin(115200);
    gSerial2Ready = true;
    traceSerial.printf("LZ210 v%s boot (hw rev %d)\r\n",
                        LZ210_FW_VERSION_STR, LZ210_HW_REVISION);
// GPIO pins  available on extended connector used for debux
pinMode(HW_EXT_GPIO_4, OUTPUT);
pinMode(HW_EXT_GPIO_5, OUTPUT);
pinMode(HW_EXT_GPIO_6, OUTPUT);
pinMode(HW_EXT_GPIO_7, OUTPUT);

// H-Bridge / rail-power enable lines (HW_DCC_ACTIVE, HW_SM_ACTIVE,
// HW_CDE_ACTIVE) are no longer statically initialised here —
// DccHal::begin() now sets all three to their safe LOW/disabled
// startup state, and DccHal::setPower() drives them dynamically from
// then on (together with the service-mode routing in DccHal::loop()).
// See dcc_hal.cpp for the full lifecycle.
    gLeds.begin();  // initialise the status LEDs
    // Boot-time visual feedback: blink the status LED while core0
    // works through module registration below, so there's something
    // visible happening on the board instead of everything staying
    // dark for the first few seconds. Ends when the final power state
    // is set further down (onPowerOn()/onPowerOff() there replaces
    // this blink with the normal solid-on/off indication).
    gLeds.status.setBlinkMs(150);
    gLeds.status.setMode(LedMode::LED_BLINK);

    // Bring up core infrastructure
    CommandBus::instance().begin();
    EventBus::instance().begin();
    LocoRepository::instance().begin();

    _registerDefaultParams();
    EepromStore::instance().begin();   // mounts LittleFS and loads the settings
    _migrateConfig();                  // after the load — see _migrateConfig()

    // "dbg.baud"/"dbg.databits"/"dbg.parity"/"dbg.stopbits" (web
    // interface, USB/Serial panel) for the debug/trace UART (Serial2).
    // Applied here rather than at the original Serial2.begin(115200)
    // call above: that call happens BEFORE EepromStore has loaded
    // anything from flash, so it always starts at this fixed,
    // known-safe rate/framing first — every boot message up to this
    // point is never lost to a not-yet-readable or misconfigured
    // EEPROM value. Only re-opens the port if the configured baud
    // actually differs from the boot default, to avoid an unnecessary
    // reset on the (default, common) 115200/8N1 case — note this means
    // a non-default framing (data bits/parity/stop bits) combined with
    // the default 115200 baud would not trigger a re-open; framing
    // changes in practice are expected alongside a baud change. A
    // terminal watching from power-on needs to reconnect at the new
    // settings once this fires — an inherent limitation of changing a
    // serial port's own settings while it's the thing you're watching
    // the boot log through.
    uint32_t dbgBaud = eepromStore().getUint32("dbg.baud", CFG_DBG_BAUD);
    if (dbgBaud != 115200) {
        Serial2.end();
        Serial2.begin(dbgBaud, serialConfigFromEeprom("dbg"));
    }

    // ── Factory reset check ──────────────────────────────────
    // Uncomment #define FACTORY_RESET at the top of this file,
    // flash, reboot. Then immediately comment it out again.
    // Same as the web interface's Factory Reset: every setting back to
    // its default from configurationdefaults.h, and written to flash
    // right away (overwrites the stored file). Previously the file was
    // deleted with clearStorage(), which also unmounted the file system,
    // so nothing could be stored for the rest of that session.
    #ifdef FACTORY_RESET
    EepromStore::instance().resetToDefaults();
    if (EepromStore::instance().commit()) {
        traceSerial.print("*** FACTORY RESET conducted - DHCP ");
        traceSerial.print(CFG_NET_DHCP ? "on, fallback IP " : "off, IP ");
        traceSerial.print(CFG_NET_IP);
        traceSerial.println(" ***\r\n");
    } else {
        traceSerial.println("*** FACTORY RESET FAILED - settings could not be written to flash ***\r\n");
    }
    #endif

    // Turnout state (gAccessories[]) is in-memory only now — no
    // longer loaded from flash. See xpressnet_handler.cpp's own
    // comment on removing saveAccessories() for the full rationale
    // (a flash write there, on the RP2350's shared multicore lockout,
    // appears to have been able to wedge both cores simultaneously —
    // confirmed on the tmc-baan via TraceLog). Every entry starts as
    // "unknown" after a reboot, same as locoRepo() and RsBusHal's own
    // feedback state already do.

    // ── OLED first — show the splash screen before module registration ──
    gOled.begin();
    gOled.showSplash("v2.0");
    _bootDelay(2000);

    // ── Register modules, with status shown on the display ───────────────
    bool r0 = registry().add(&gOled);
    bool r1 = registry().add(&EepromStore::instance());
    gOled.showStatus("EepromStore", r1);

    bool r2  = registry().add(&gDccHal);
    bool r2b = registry().add(&gRsBusHal);
    bool r2c = registry().add(&gPowerMonitor);
    gOled.showStatus("DccHal",   r2);
    gOled.showStatus("RsBusHal", r2b);
    gOled.showStatus("PowerMonitor", r2c);

#ifndef NO_ETHERNET
    bool r3 = registry().add(&gLenzLan);
    bool r4 = registry().add(&gLenzUsb);
    bool r5 = registry().add(&gZ21Lan);
    // Protocols switched off on the web interface: never begun, never
    // looped, no EventBus handler — and therefore no W5500 socket.
    // Read once at boot; a change needs a restart.
    if (!eepromStore().getBool("lenz.enable", CFG_LENZ_ENABLE)) {
        gLenzLan.setEnabled(false);
        traceSerial.println("LenzLan: disabled (lenz.enable = off), no socket opened");
    }
    if (!eepromStore().getBool("z21.enable", CFG_Z21_ENABLE)) {
        gZ21Lan.setEnabled(false);
        traceSerial.println("Z21Lan: disabled (z21.enable = off), no socket opened");
    }
    bool r5b = registry().add(&gTraceLog);
    gOled.showStatus("LenzLan", r3);
    gOled.showStatus("LenzUsb", r4);
    gOled.showStatus("Z21Lan",  r5);
    gOled.showStatus("TraceLog", r5b);
#endif

    bool r6 = registry().add(&gXpressNetRs485);
    bool r7 = registry().add(&gWebserver);
    bool r8 = registry().add(&gLocoNet);
    bool r9 = registry().add(&gLnTcp);
    gOled.showStatus("XpressNet", r6);
    gOled.showStatus("Webserver", r7);
    gOled.showStatus("LocoNet",   r8);
    gOled.showStatus("LnTcp",     r9);

    traceSerial.printf("add: oled=%d eep=%d dcc=%d rsbus=%d xn=%d web=%d ln=%d\r\n",
                   r0, r1, r2, r2b, r6, r7,r8);

    _bootDelay(1500);  // leave the status screen readable for a moment

    // ── Start core0 ──────────────────────────────────────────
    // gOled's begin() is called again here but is idempotent
    // thanks to its own _initialized guard
    registry().beginCore0();

    // Show the power status screen
    gOled.clear();
    gOled.showPower(false);

    traceSerial.println("Core0 ready\r\n");

    // Why did we (re)start, and — after a watchdog reset — where was
    // each core? Must run before anything writes a breadcrumb (the
    // core0 loop, and core1, which is still waiting on gCore0Ready)
    // and before watchdog_enable(). Placed after registration so the
    // module indices in the breadcrumbs resolve to names. See
    // crash_diag.h.
    static NotePrint sResetOut;   // also into the web event log
    CrashDiag::reportAndReset(sResetOut, [](uint8_t i) -> const char* {
        ModuleBase* m = registry().at(i);
        return m ? m->name() : nullptr;
    });
    __dmb();

    // Startup power state — configurable via the web interface's DCC
    // panel ("dcc.startup_power": 0 = power off, the long-standing
    // default; 1 = power on), requested so the station can optionally
    // come up already powered without a manual power-on afterwards.
    //
    // The "power on" branch deliberately goes through the exact same
    // path as a normal user-triggered power-on — dispatching a
    // CmdType::POWER_ON command onto the CommandBus, here called
    // directly (synchronous on core0 — see CommandBus::dispatch()) —
    // rather than just setting gCentrale.trackPowerOff = false
    // directly, so DccHal::setPower(true) actually runs: enabling the
    // H-bridges, updating the status LED (gLeds.onPowerOn()) and
    // publishing the normal POWER_ON event, exactly as if the user had
    // just pressed "power on". This relies on DccHal already being
    // registered and begin()-called by this point (registry().add(&gDccHal)
    // and registry().beginCore0() above), so its CommandBus handler is
    // already listening.
    uint8_t startupPower = eepromStore().getUint8("dcc.startup_power", CFG_DCC_STARTUP_POWER);
    if (startupPower == 1) {
        // Same flag updates handlePowerOn() (xpressnet_handler.cpp)
        // does before dispatching, so this boot-time power-on is
        // indistinguishable from a normal user-triggered one.
        gCentrale.emergencyStop = false;
        gCentrale.trackPowerOff = false;
        gCentrale.shortCircuit  = false;
        // Calling gDccHal.setPower() directly rather than going
        // through CommandBus::dispatch() — CommandBus's loop
        // prevention (_deliverToHandlers()) skips whichever handler's
        // moduleId matches cmd.sourceId, and DccHal is both the only
        // handler for POWER_ON and the module actually performing
        // this boot-time power-on, so a dispatched command would have
        // had no real "other" sourceId to use without being silently
        // swallowed (confirmed: this is what happened before this
        // fix — the LED stayed on its boot blink and track power
        // never actually came on). setPower(true) already does
        // everything DccHal's own CmdType::POWER_ON handler does
        // (enable H-bridges, update the OLED, call gLeds.onPowerOn(),
        // publish the POWER_ON event via the DCC library's own
        // notifyRailpower() callback) — so nothing is lost by calling
        // it directly here.
        gDccHal.setPower(true);
    } else {
        gCentrale.trackPowerOff = true;   // start with track power off
        gCentrale.emergencyStop = false;
        gLeds.onPowerOff();  // replace the boot-time blink with the normal "off" state
    }
    // Station firmware version, reported via XpressNet's Extended
    // Software Version response (0x21/0x23 -> handleExtraVersion()'s
    // "ZBldH"/"ZBldL" bytes). Previously always 0 — gCentrale.buildNr
    // existed as a field but was never actually populated anywhere.
    // Packed as (MAJOR<<8)|MINOR so the two transmitted bytes read
    // directly as major/minor (e.g. v1.0 -> ZBldH=0x01, ZBldL=0x00).
    gCentrale.buildNr = ((uint16_t)LZ210_FW_VERSION_MAJOR << 8) | LZ210_FW_VERSION_MINOR;
    // Interface device address (XpressNet SV1) — see the
    // "xn.li_address" registration further down (in setup1()) for the
    // full explanation. get() works standalone with its own fallback
    // default regardless of registration order, so it's safe to read
    // here even though that register() call happens later, on core1.
    gCentrale.sv[0] = eepromStore().getUint8("xn.li_address", CFG_XN_LI_ADDRESS);
    gCore0Ready = true;
    __dmb();

    // Periodic watchdog — resets the command station if EITHER core
    // hangs (8 second timeout) — see loop()'s own comment on the
    // conditional watchdog_update() call for the full mechanism.
    // Initialised here (not left at its 0 default) because setup1()
    // busy-waits on gCore0Ready before running at all — core1 cannot
    // have updated gCore1LastAliveMs yet at this point, however long
    // setup() itself took to reach here, so this gives core1 the full,
    // genuine 4-second margin (see loop()) to complete its own setup1()
    // and reach its first loop1() iteration, rather than that delay
    // being counted against it from a stale 0.
    gCore1LastAliveMs = millis();
    watchdog_enable(8000, true);
}

// ─────────────────────────────────────────────────────────────
//  loop() — core0
//
//  Runs repeatedly for as long as the device is powered and not mid-
//  reset. Each iteration:
//
//  1. Checks gResetRequested first, before anything else: if a reset
//     has been requested (see XpressNetHandler::handleReset()), this
//     branch logs it, flushes the log so the message is not lost, and
//     then spins forever in a tight loop WITHOUT feeding the watchdog
//     — the watchdog (armed in setup() with an 8-second timeout) will
//     therefore fire and perform an actual hardware reset shortly
//     after this point, which is the intended mechanism for a clean,
//     full restart triggered from a client command.
//  2. Otherwise, feeds the watchdog (watchdog_update()) — but ONLY if
//     core1 has also shown genuine progress recently, so a hang in
//     EITHER core (not just core0) leads to a reset — see the call
//     site's own comment for the full mechanism.
//  3. Advances the LED status controller's own time-based blink/pulse
//     state machine.
//  4. Drains the CommandBus ring buffer, delivering any commands that
//     protocol modules on core1 have dispatched since the last call to
//     their registered core0 handlers (this happens here, additionally
//     to the poll() ModuleRegistry::loopCore0() itself performs, giving
//     commands a chance to be processed slightly earlier in the cycle;
//     ModuleRegistry::loopCore0()'s own poll() call afterwards will
//     then simply find the ring buffer already empty on most passes).
//  5. Calls registry().loopCore0(), which itself polls CommandBus again
//     and then calls loop() on every registered CORE0/BOTH module.
// ─────────────────────────────────────────────────────────────
// ─────────────────────────────────────────────────────────────
//  _checkCore1Stall() — core0: cut track power when core1 stops
//
//  All networking runs on core1 (LenzLAN/Rocrail, Z21, LocoNet-over-
//  TCP, web, trace log). If core1 hangs, core0 keeps refreshing DCC
//  with the last known speeds: every loco keeps running and nothing
//  can stop it, until the watchdog resets the board 4 + 8 = ~12s
//  later. That happened (Rob, Oct 2026): locos stopped responding to
//  Rocrail, one ran onto the wrong track into another loco, then the
//  board restarted.
//
//  So as soon as core1 has shown no sign of life for longer than
//  "sys.core1_stall_ms" (default 2000, 0 = off), core0 switches track
//  power off itself, logs where core1 is (breadcrumb) and marks it
//  for the post-reset report. The watchdog behaviour is unchanged.
//  Power stays off if core1 recovers: switching it back on is the
//  user's / Rocrail's decision (core1 broadcasts the power-off to
//  the clients as soon as it runs again).
//
//  The heartbeat is updated after EVERY core1 module call
//  (ModuleRegistry::loopCore1()), so the limit is about a single
//  module call, not a whole loop1() pass. Known legitimate long
//  calls on core1: a web request (up to ~1-2s for a slow client) and
//  a DHCP renewal in Ethernet.maintain() (rare). If the log shows a
//  false trip in one of those, raise the setting.
// ─────────────────────────────────────────────────────────────
static void _checkCore1Stall() {
    static uint32_t sLimitMs     = 2000;
    static uint32_t sLimitReadMs = 0;
    static bool     sTripped     = false;
    static uint32_t sTripAge     = 0;

    uint32_t now = millis();
    if (now - sLimitReadMs >= 2000) {       // EEPROM read is a table lookup; not every pass
        sLimitReadMs = now;
        sLimitMs = eepromStore().getUint16("sys.core1_stall_ms", CFG_SYS_CORE1_STALL_MS);
    }
    if (!gCore1Running || sLimitMs == 0) return;

    // Read the heartbeat ONCE, then compare signed: core1 writes
    // gCore1LastAliveMs = millis() concurrently, so it is regularly
    // 1 ms NEWER than `now` read above. Unsigned, now - last then
    // wrapped to 4294967295 and tripped this check falsely (Rob, Oct
    // 2026: "stalled 4294967295 ms" in random modules — the module
    // name was simply wherever core1 happened to be).
    uint32_t last = gCore1LastAliveMs;
    int32_t  diff = (int32_t)(now - last);
    uint32_t age  = diff > 0 ? (uint32_t)diff : 0;
    if (age > sLimitMs) {
        if (!sTripped) {
            sTripped = true;
            sTripAge = age;
            bool wasOn = gDccHal.getPower();
            // Power first, logging after: if core1 hung while holding
            // something the log path needs, track power is off anyway.
            if (wasOn) {
                gCentrale.trackPowerOff = true;
                gCentrale.emergencyStop = false;
                gDccHal.setPower(false);
            }
            CrashDiag::setFlag(CrashDiag::F_CORE1_STALL);
            char where[64];
            CrashDiag::describeCrumb(CrashDiag::core1Crumb(), where, sizeof(where),
                [](uint8_t i) -> const char* {
                    ModuleBase* m = registry().at(i);
                    return m ? m->name() : nullptr;
                });
            traceSerial.printf("[%lu] CORE1 STALL: no sign of life for %lu ms, at: %s — %s\r\n",
                               (unsigned long)now, (unsigned long)age, where,
                               wasOn ? "TRACK POWER OFF" : "track power was already off");
            traceLog().notef("[%lu] CORE1 STALL: %lu ms, at: %s", (unsigned long)now,
                             (unsigned long)age, where);
        }
    } else if (sTripped) {
        sTripped = false;
        traceSerial.printf("[%lu] CORE1 STALL over: core1 running again (stalled > %lu ms); track power stays off\r\n",
                           (unsigned long)now, (unsigned long)sTripAge);
        traceLog().notef("[%lu] CORE1 STALL over", (unsigned long)now);
    }
}

void loop() {
    if (gResetRequested) {
        // Stop feeding the watchdog — it will trigger a reset after 8 seconds
        // (or sooner if watchdog_enable was called elsewhere with a shorter timeout)
        CrashDiag::setFlag(CrashDiag::F_RESET_REQUESTED);
        traceSerial.println("RESET: executed...\r\n");
        Serial2.flush();
        while(true) tight_loop_contents();
    }
    // Feed the hardware watchdog only if core1 has ALSO shown genuine
    // progress recently — a hang in either core must lead to a reset,
    // not just a core0 hang (Rob: "er mag niet een core hangen en de
    // rest loopt door"). 4000ms is comfortably inside the 8-second
    // watchdog_enable() timeout, giving core1 several of its own
    // typical loop1() iterations of margin before this would ever
    // withhold feeding under genuinely normal operation. Relies on
    // gCore1LastAliveMs already being seeded with millis() in setup()
    // (not left at its 0 default) right before watchdog_enable() was
    // called — see that assignment's own comment for why that matters
    // here.
    CrashDiag::crumb(0, CrashDiag::ST_LOOP_TOP);
    CrashDiag::setUptime(millis());
    // Signed difference: core1 may have written a timestamp 1 ms newer
    // than this core's millis() read (see _checkCore1Stall()). Unsigned,
    // that wrapped to ~4e9 and skipped one feed — harmless with an 8s
    // timeout, but wrong.
    if ((int32_t)(millis() - gCore1LastAliveMs) < 4000) {
        watchdog_update();  // prevent a watchdog reset
    }
    _checkCore1Stall();
    CrashDiag::crumb(0, CrashDiag::ST_LEDS);
    gLeds.loop();
    // NOTE: CommandBus::instance().poll() is called inside
    // registry().loopCore0() — do NOT also call it here. Calling poll()
    // twice per iteration was previously harmless in the common case
    // (the second call simply finds the ring buffer empty), but is an
    // unnecessary redundancy that widens the window for any cross-core
    // memory-visibility timing edge case to cause the same queued
    // command to be seen/delivered more than once — worth eliminating
    // regardless of whether it is the actual root cause of the v2
    // hardware "broadcast flood" symptom under investigation.
    registry().loopCore0();
}

// ─────────────────────────────────────────────────────────────
//  setup1() — core1
//
//  Started automatically by the Arduino-Pico core once core0's setup()
//  has returned. Performs, in order:
//
//  1. Busy-waits on gSerial2Ready (core0 must have already initialised
//     Serial2 before core1 is allowed to print anything to it), then
//     busy-waits (with a short delay(10) between checks, rather than a
//     tight spin) on gCore0Ready, ensuring core0 has fully finished its
//     own setup() — including registering and initialising every
//     CORE0/BOTH module and setting the initial gCentrale power state —
//     before core1 does anything that might depend on that state.
//
//  2. Initialises the W5500 Ethernet controller on its chip-select pin.
//
//  3. Loads the MAC address via _loadNetworkConfig() (the stored one,
//     or the one derived from the chip ID for "auto" / an empty or
//     malformed value), and reads the DHCP-enabled
//     flag plus the static IP/gateway/subnet values from EepromStore.
//
//  4. Brings up Ethernet:
//     - If DHCP is enabled: attempts Ethernet.begin() with an 8-second
//       overall timeout and a 4-second per-attempt responseTimeout. If
//       that fails (returns 0), the W5500 is explicitly re-initialised
//       (Ethernet.init()) before falling back to a static-IP
//       Ethernet.begin() call — re-initialising here works around the
//       W5500 sometimes being left in an inconsistent state after a
//       failed DHCP negotiation. On success, sets gEthernetUsesDhcp=true
//       so loopCore1() knows to periodically call Ethernet.maintain().
//     - If DHCP is disabled: goes straight to a static-IP
//       Ethernet.begin() call using the loaded IP/gateway/subnet
//       (gateway is deliberately passed as both the gateway AND DNS
//       server argument, since this project has no separate DNS
//       server configuration of its own).
//
//  5. If Ethernet ended up with a non-zero IP address, starts the
//     EthernetBonjour mDNS responder under the configured hostname
//     (falling back to "tmc-centrale" if none is set or it is empty),
//     and registers a "_z21._udp" style service record advertising
//     port 21105 (the Z21 LAN protocol's UDP port) so mDNS-aware
//     clients can discover this station automatically. If there is no
//     valid IP at all (Ethernet completely failed), mDNS is skipped
//     entirely rather than attempting to start it with a meaningless
//     address.
//
//  6. Waits an additional fixed 500ms — empirically needed to let the
//     W5500's SPI bus settle/be fully released before the PIO2-based
//     XpressNet RS-485 state machines are initialised in the modules
//     that follow, avoiding SPI/PIO resource contention at boot.
//
//  7. Calls registry().beginCore1(), which calls begin() on every
//     registered CORE1 module (LenzLan, LenzUsb, Z21Lan, XpressNetRs485,
//     Webserver, ...) — deliberately done only now, AFTER Ethernet is
//     already up, since the DHCP timeout above is now short enough
//     that starting the handheld-facing protocol modules any earlier
//     would not meaningfully speed up overall boot time, while doing
//     it in this order keeps the two phases (network bring-up, then
//     protocol module bring-up) cleanly separated for diagnostics.
// ─────────────────────────────────────────────────────────────
void setup1() {
    while (!gSerial2Ready) tight_loop_contents();
    traceSerial.println("setup1 Started\r\n");
    while (!gCore0Ready) delay(10);

    // Clean start for the W5500 (its RESET pin, GP20, was unused before).
    NetGuard::hardwareReset();
    Ethernet.init(HW_ETH_CS_PIN);
    byte storedMac[6];
    _loadNetworkConfig(storedMac);

    bool useDhcp = eepromStore().getBool("net.dhcp", CFG_NET_DHCP);
    IPAddress ip, gateway, subnet;
    ip.fromString     (eepromStore().getString("net.ip", CFG_NET_IP));
    gateway.fromString(eepromStore().getString("net.gateway", CFG_NET_GATEWAY));
    subnet.fromString (eepromStore().getString("net.subnet", CFG_NET_SUBNET));

    traceSerial.print("Initialize Ethernet... \r\n");
    if (useDhcp) {
        traceSerial.print("DHCP... ");
        if (Ethernet.begin(storedMac, 8000, 4000) == 0) {
            // DHCP failed — re-initialise the W5500 for a static IP
            traceSerial.print("DHCP failed, static IP: ");
            Ethernet.init(HW_ETH_CS_PIN);
            delay(100);
            Ethernet.begin(storedMac, ip, gateway, gateway, subnet);
        } else {
            gEthernetUsesDhcp = true;  // DHCP succeeded
        }
    } else {
        traceSerial.print("Static IP: ");
        Ethernet.begin(storedMac, ip, gateway, gateway, subnet);
    }
    traceSerial.println(Ethernet.localIP());

    // ADDRESS ON THE OLED (power screen), so it can be read on the layout
    {
        IPAddress a = Ethernet.localIP();
        char txt[20];
        if (a == IPAddress(0, 0, 0, 0)) snprintf(txt, sizeof(txt), "geen IP");
        else snprintf(txt, sizeof(txt), "%u.%u.%u.%u", a[0], a[1], a[2], a[3]);
        gOled.setNetwork(txt, gEthernetUsesDhcp);
    }

    // W5500 TCP retransmission: give up on a peer that does not ACK
    // after ~1.4s instead of the chip default ~100s (200ms doubling,
    // 8 retries). With the default, a PC that went to sleep kept core1
    // waiting inside a send for far longer than the core1-stall limit
    // (Oct 2026: board reset by the watchdog). 200ms x (1+2+4) = 1.4s;
    // a peer on the LAN that is alive ACKs in well under a millisecond.
    // The W5500 then closes the socket and the protocol module tears
    // the client down. Ethernet library API, not a library patch.
    Ethernet.setRetransmissionTimeout(200);
    Ethernet.setRetransmissionCount(2);

    const char* hostname = eepromStore().getString("net.hostname", CFG_NET_HOSTNAME);
    if (hostname == nullptr || strlen(hostname) == 0) hostname = "tmc-centrale";
    gNetGuard.begin(storedMac, Ethernet.localIP() != IPAddress(0,0,0,0) ? hostname : "");

    if (Ethernet.localIP() != IPAddress(0,0,0,0)) {
        // begin() returns 1 on success, 0 if the name can not be stored
        // or no socket is free for the multicast port (EthernetBonjour.cpp).
        gMdnsRunning = EthernetBonjour.begin(hostname) != 0;
        if (gMdnsRunning) {
            traceSerial.print("mDNS: "); traceSerial.print(hostname); traceSerial.println(".local started\r\n");
            // Advertise the Z21 service only when Z21 is actually running.
            // addServiceRecord() returns 0 if the record can not be stored
            // OR its first announcement could not be sent (the record is
            // then kept and announced on later queries).
            if (eepromStore().getBool("z21.enable", CFG_Z21_ENABLE) &&
                !EthernetBonjour.addServiceRecord("TMC Centrale._z21",
                                                  eepromStore().getUint16("z21.port", CFG_Z21_PORT),
                                                  MDNSServiceUDP)) {
                traceSerial.println("mDNS: Z21 service record FAILED (not stored or not announced)\r\n");
                traceLog().notef("[%lu] mDNS: Z21 service record FAILED", (unsigned long)millis());
            }
        } else {
            traceSerial.print("mDNS: "); traceSerial.print(hostname); traceSerial.println(".local FAILED to start (no free socket?)\r\n");
            traceLog().notef("[%lu] mDNS: FAILED to start (no free socket?)", (unsigned long)millis());
        }
    } else {
        traceSerial.println("mDNS: no valid IP, skipped\r\n");
    }

    // Wait until the W5500 SPI bus is fully released before initialising PIO2
    delay(500);
    // Start handhelds and XpressNet AFTER ethernet — the DHCP timeout is now short enough
    registry().beginCore1();
    traceSerial.println("setup1: Core1 ready\r\n");
}

// ─────────────────────────────────────────────────────────────
//  loop1() — core1
//
//  Runs repeatedly on core1. Each iteration:
//  1. Drains the EventBus ring buffer, delivering any events published
//     by core0 modules (power state, loco state, RS-Bus feedback, ...)
//     to every registered core1 handler — done here BEFORE the module
//     loops run (registry().loopCore1() itself also polls EventBus, but
//     afterwards; see module_registry.cpp for the full ordering
//     rationale), so freshly arrived events are available as early as
//     possible in this cycle for any module logic that might check
//     state derived from them.
//  2. Services the mDNS responder (EthernetBonjour.run()), which needs
//     to be called regularly to answer mDNS queries and keep the
//     service record alive.
//  3. Calls registry().loopCore1(), which calls loop() on every
//     registered CORE1 module, polls EventBus again to catch anything
//     published during those module loops, and periodically calls
//     Ethernet.maintain() when DHCP is in use.
// ─────────────────────────────────────────────────────────────
void loop1() {
    CrashDiag::crumb(1, CrashDiag::ST_EVENTBUS);
    EventBus::instance().poll();  // process core0 → core1 events
    CrashDiag::crumb(1, CrashDiag::ST_BONJOUR);
    EthernetBonjour.run();
    registry().loopCore1();
    CrashDiag::crumb(1, CrashDiag::ST_NETGUARD);
    gNetGuard.loop(eepromStore().getBool("net.wd_enable", CFG_NET_WD_ENABLE), _netReopen);
    CrashDiag::crumb(1, CrashDiag::ST_LOOP_END);
    gCore1Running = true;   // arms core0's stall check (_checkCore1Stall)

    // Updated only once the whole iteration above has genuinely
    // completed — not at the top of loop1() — so a hang inside any of
    // these calls is also detected (the timestamp then simply stops
    // advancing), not just a hang in loop1() being called at all. See
    // gCore1LastAliveMs's own declaration for the full rationale.
    gCore1LastAliveMs = millis();
    __dmb();
}

// ─────────────────────────────────────────────────────────────
//  Parameter registration
//
//  _registerDefaultParams() — declares every EEPROM-backed
//  configuration parameter this firmware supports: its key, type,
//  default value, and which module "owns" it (used by the web
//  interface to group parameters by module). This function ONLY
//  registers the parameter definitions and their compiled-in
//  defaults — it does not yet apply any previously persisted values;
//  that happens in the final store.load() call at the end, which
//  reads the flash-stored config file (if any) and overwrites each
//  matching parameter's in-memory value with what was actually saved
//  last time, while leaving any parameter with no stored entry (e.g.
//  one newly added in this firmware version) at its just-registered
//  default.
//
//  Network parameters (net.mac, net.hostname, net.ip, net.gateway,
//  net.subnet, net.dhcp) are registered with moduleId 0, since they
//  are used directly by this sketch's own setup1() rather than by a
//  specific protocol module.
//
//  Several parameters use registerEnum() with a small, module-local
//  array of option label strings (kCdeModeOpts, kSwitchSchemaOpts,
//  kSwitchFormatOpts, kXnVersionOpts, kXnKennungOpts), letting the web
//  interface render them as a dropdown instead of a free-form numeric
//  field — see EepromStore::registerEnum()/Webserver::_printField().
//  Each array is declared `static` so it remains valid for the
//  lifetime of the program even though registerEnum() only stores a
//  pointer to it, not a copy.
// ─────────────────────────────────────────────────────────────
void _registerDefaultParams() {
    auto& store = eepromStore();
    store.registerString("net.mac",      CFG_NET_MAC, 18, 0);
    // 20 = 19 characters + terminating 0. registerString() clamps every
    // STRING to 20 anyway (ParamDef::value.bytes[20]); this used to say
    // 32, which suggested room that was never there.
    static_assert(sizeof(CFG_NET_HOSTNAME) <= 20,
                  "CFG_NET_HOSTNAME: max 19 characters (+ terminating 0)");
    store.registerString("net.hostname", CFG_NET_HOSTNAME,       20, 0);
    store.registerString("net.ip",       CFG_NET_IP,      16, 0);
    store.registerString("net.gateway",  CFG_NET_GATEWAY,        16, 0);

    // System — CDE booster short-circuit response
    static const char* const kCdeModeOpts[] = {
        "Everything off (power-off + LocoNet GPOFF)",          // 0 = default
        "Only the boosters (command station stays on)",       // 1 = booster local
        nullptr
    };
    store.registerEnum("sys.cde_mode", 0, CFG_SYS_CDE_MODE, kCdeModeOpts);
    // Whether a CDE booster is actually connected — see
    // _checkCdeShort()'s own comment in dcc_hal.cpp for why this
    // exists: with no booster wired up, the E-signal floats/reads
    // permanently low, which would otherwise trip a false, never-
    // clearing short-circuit detection continuously.
    store.registerBool("sys.cde_enable", CFG_SYS_CDE_ENABLE, ModuleId::DCC_HAL);
    // LocoNet boosters connected. Since Nov 2026 the LocoNet boosters get
    // their DCC from the same H-bridge (C/D output) as the CDE booster —
    // the separate RailSync driver (GPIO34) is gone. The booster bridge
    // runs when this OR sys.cde_enable is on; sys.cde_enable itself only
    // adds the E-signal short detection of a CDE booster.
    store.registerBool("sys.boost_enable", CFG_SYS_BOOST_ENABLE, ModuleId::DCC_HAL);
    // Turnout output-bit inversion — wiring-dependent, per RCN-213/Z21
    // spec (neither dictates a straight/thrown meaning for the R-bit).
    // Default true matches the historically-tuned behaviour for Rob's
    // home layout; the separately-tested TMC layout needs this off.
    // See DccHal::setAccessory()'s own comment in dcc_hal.cpp.
    store.registerBool("sys.turnout_invert", CFG_SYS_TURNOUT_INVERT, ModuleId::DCC_HAL);
    // Core0 cuts track power when core1 (all networking) shows no sign
    // of life for this long — see _checkCore1Stall(). 0 = off.
    store.registerUint16("sys.core1_stall_ms", CFG_SYS_CORE1_STALL_MS, ModuleId::DCC_HAL);
    // Voltage threshold (mV) — an analogRead()-derived reading below
    // this is considered a short circuit. Replaced an earlier, purely
    // digital (digitalRead()) threshold entirely: the fault voltage
    // turned out to sit inside the RP2350's undefined digital input
    // region (~1.8-1.9V measured, Rob), which digitalRead() couldn't
    // reliably distinguish from normal operation. See CDE_SHORT_MV's
    // comment in dcc_hal.h.
    store.registerUint16("sys.cde_short_mv", CFG_SYS_CDE_SHORT_MV, ModuleId::DCC_HAL);
    store.registerUint16("sys.cde_short_us", CFG_SYS_CDE_SHORT_US, ModuleId::DCC_HAL); // short-circuit duration threshold on the E-line, was a fixed 500µs
    // Recovery-confirm debounce (µs) — how long the E-line's voltage
    // must read above sys.cde_short_mv before a fault is considered
    // genuinely cleared, rather than one of the brief spikes seen
    // during an ongoing short (Rob, LSA). See CDE_CLEAR_US's comment
    // in dcc_hal.h.
    store.registerUint16("sys.cde_clear_us", CFG_SYS_CDE_CLEAR_US, ModuleId::DCC_HAL);
    // Startup grace period (ms) — see CDE_STARTUP_GRACE_MS's comment
    // in dcc_hal.h for why this exists: the booster only becomes
    // active once it sees DCC, and takes a moment to lock onto it,
    // during which the E-line reads continuously low (was tripping a
    // false short-circuit on every power-on).
    store.registerUint16("sys.cde_grace_ms", CFG_SYS_CDE_GRACE_MS, ModuleId::DCC_HAL);
    store.registerString("net.subnet",   CFG_NET_SUBNET,      16, 0);
    store.registerBool("net.dhcp",     CFG_NET_DHCP,                     0);
    // Protocol on/off — applied at boot only (restart to change). A
    // disabled protocol opens no W5500 socket at all (the chip has
    // only 8). Web interface and mDNS are basic networking and always on.
    store.registerBool("lenz.enable",  CFG_LENZ_ENABLE,  ModuleId::LENZ_LAN);
    store.registerUint16("lenz.port",    CFG_LENZ_PORT,  ModuleId::LENZ_LAN);
    store.registerUint8("lenz.maxconn", CFG_LENZ_MAXCONN,     ModuleId::LENZ_LAN);
    // Client inactivity timeout (seconds) — see LENZ_LAN_TIMEOUT_DEFAULT_MS
    // in lenz_lan.h for why this became configurable (Rob: Rocrail
    // repeatedly disconnecting while idle, needing a longer margin
    // than the previous fixed 30s).
    store.registerUint16("xn.lan_timeout_s", CFG_XN_LAN_TIMEOUT_S, ModuleId::LENZ_LAN);
    // What to do when a LenzLAN client (Rocrail) disappears without
    // closing its connection — see LenzLan::_onClientLost().
    static const char* const kLanLostOpts[] = {
        "Do nothing",
        "Emergency stop of locos driven via LenzLAN (default)",
        "Track power off",
        nullptr
    };
    // W5500 watchdog (src/net_guard.h): check the network chip every
    // second, hardware-reset and re-initialise it when it stops answering
    // or has lost its configuration.
    store.registerBool("net.wd_enable", CFG_NET_WD_ENABLE, ModuleId::LENZ_LAN);
    store.registerEnum("xn.lan_lost_action", ModuleId::LENZ_LAN, CFG_XN_LAN_LOST_ACTION, kLanLostOpts);
    store.registerBool("z21.enable",   CFG_Z21_ENABLE,  ModuleId::Z21_LAN);   // boot only, see lenz.enable
    store.registerUint16("z21.port",     CFG_Z21_PORT, ModuleId::Z21_LAN);
    // Client inactivity timeout (seconds) — see Z21_CLIENT_TIMEOUT_DEFAULT_MS
    // in z21_lan.h for why 60s specifically (the official Z21 LAN
    // Protocol Specification's own required client keep-alive
    // interval).
    store.registerUint16("z21.client_timeout_s", CFG_Z21_CLIENT_TIMEOUT_S, ModuleId::Z21_LAN);
    store.registerUint8("dcc.steps",       CFG_DCC_STEPS,  ModuleId::DCC_HAL);
    store.registerBool("dcc.railcom",     CFG_DCC_RAILCOM,ModuleId::DCC_HAL);
    store.registerUint16("dcc.shortma",     CFG_DCC_SHORTMA, ModuleId::DCC_HAL);
    // Power state at boot — 0=off (long-standing default, matches the
    // physical reality that DCC output hasn't been enabled yet at
    // that point), 1=on. See setup()'s own comment for how this is
    // applied. Requested so the station can optionally come up
    // already powered without a manual power-on afterwards.
    static const char* const kStartupPowerOpts[] = {
        "Power off (default)", "Power on", nullptr
    };
    store.registerEnum("dcc.startup_power", ModuleId::DCC_HAL, CFG_DCC_STARTUP_POWER, kStartupPowerOpts);
    store.registerUint8("dcc.progreadmode",CFG_DCC_PROGREADMODE,    ModuleId::DCC_HAL); // 0=off,1=bit,2=byte,3=both
    store.registerUint8("dcc.progrepeat",  CFG_DCC_PROGREPEAT,   ModuleId::DCC_HAL); // 7-64
    store.registerUint8("dcc.rstsrepeat",  CFG_DCC_RSTSREPEAT,   ModuleId::DCC_HAL); // 25-255
    store.registerUint8("dcc.rstcrepeat",  CFG_DCC_RSTCREPEAT,    ModuleId::DCC_HAL); // 6-64
    // v2 hardware: max duration (ms) of a service-mode CV read/write
    // session before it is force-closed with no result — see
    // DccHal::loop()/_exitServiceMode() in dcc_hal.cpp.
    store.registerUint32("dcc.svc_timeout_ms", CFG_DCC_SVC_TIMEOUT_MS, ModuleId::DCC_HAL);
    // v2 hardware: per-bridge ACK-detection threshold in millivolts —
    // depends on which H-bridge chip variant is populated (DRV8874 vs
    // DRV8876), so configurable per board rather than a single fixed
    // constant. See dcc_current_monitor.h/dcc_hal.h.
    store.registerUint16("dcc.ack_mv", CFG_DCC_ACK_MV,  ModuleId::DCC_HAL);
    store.registerUint16("sm.ack_mv",  CFG_SM_ACK_MV, ModuleId::DCC_HAL);
    store.registerUint16("cde.ack_mv", CFG_CDE_ACK_MV, ModuleId::DCC_HAL);
    // v2 hardware: the RP2350's own ADC reference voltage, in
    // millivolts, as actually measured on this specific board's 3V3
    // rail (which feeds the ADC) — used by PowerRailMonitor to convert
    // a raw ADC reading into millivolts. Was a fixed 3300, but the
    // real 3V3 rail varies board-to-board within the regulator's own
    // tolerance (Rob measured 3230mV on his own board with a
    // multimeter), which scales every reconstructed rail voltage
    // proportionally — see power_monitor.h's own comment. Default
    // kept at the nominal 3300 so an unconfigured board still behaves
    // as before; set this to the actual measured 3V3 rail voltage per
    // board for accurate readings.
    store.registerUint16("pwr.vref_mv", CFG_PWR_VREF_MV, ModuleId::POWER_MONITOR);
    // Turnout addressing
    static const char* const kSwitchSchemaOpts[] = {
        "ROCO", "IB / Intellibox", "Lenz", nullptr
    };
    static const char* const kSwitchFormatOpts[] = {
        "Lineair", "Non-lineair", nullptr
    };
    store.registerEnum("dcc.swschema", ModuleId::DCC_HAL, CFG_DCC_SWSCHEMA, kSwitchSchemaOpts);
    store.registerEnum("dcc.swformat", ModuleId::DCC_HAL, CFG_DCC_SWFORMAT, kSwitchFormatOpts);
    store.registerBool("xn.sw_broadcast", CFG_XN_SW_BROADCAST, ModuleId::LENZ_LAN); // 0x42 broadcast after a turnout command
    // RS-485: answer a 0x52 turnout command with the same command
    // (Roco/Z21 behaviour, needed by the MultiMaus turnout icon).
    store.registerBool("xn.rs485_sw_echo", CFG_XN_RS485_SW_ECHO, ModuleId::XPRESSNET_RS485);
    // XpressNet command station identification
    static const char* const kXnVersionOpts[] = {
        "v3.2 (LZV100)", "v3.6 (LZV100)", "v4.0 (TMC)", nullptr
    };
    static const char* const kXnKennungOpts[] = {
        "0x00 (LZ100)", "0x10 (Roco MultiMaus)", nullptr
    };
    store.registerEnum("xn.version", ModuleId::LENZ_LAN, CFG_XN_VERSION, kXnVersionOpts); // default v3.6
    store.registerEnum("xn.kennung", ModuleId::LENZ_LAN, CFG_XN_KENNUNG, kXnKennungOpts); // default LZ100
    // Interface device address (XpressNet SV1) — read via 0xF2/0x01
    // ("determine interface device address", e.g. by Rocrail) and
    // writable via the XpressNet SV-write command (0x63). Previously
    // only lived in RAM (gCentrale.sv[0], reset to 0 on every boot,
    // corrected to 1 only by handleSVWrite()'s own range-check
    // fallback) — now persisted, and settable directly here too.
    // Valid range matches that same fallback check: 1-31.
    store.registerUint8("xn.li_address", CFG_XN_LI_ADDRESS, ModuleId::LENZ_LAN);
    store.registerBool("rs485.enable", CFG_RS485_ENABLE,  ModuleId::XPRESSNET_RS485);
    // See XN_PRESENCE_TIMEOUT_MS's comment in xpressnet_rs485.h for
    // the full rationale and the tradeoff this balances. Default
    // 10000ms — comfortably above the ~7-8s worst-case silence
    // observed (Rob, LSA: an LH100 recovering from its own internal
    // emergency-stop state), without being needlessly generous at
    // other present handhelds' expense.
    store.registerUint32("rs485.presence_to_ms", CFG_RS485_PRESENCE_TO_MS, ModuleId::XPRESSNET_RS485);
    store.registerBool("rsbus.enable", CFG_RSBUS_ENABLE,  ModuleId::RS_BUS_HAL);
    // Whether the feedback table is cleared when track power is
    // switched off — see RsBusHal::onEvent()'s own comment for the
    // full rationale. Default false: keep the last-known state,
    // matching this project's original (pre-configurable) behaviour.
    store.registerBool("rsbus.clear_on_power", CFG_RSBUS_CLEAR_ON_POWER, ModuleId::RS_BUS_HAL);
    // nFAULT guard — see hbridge_guard.h. Since library v1.2.1 (PH/EN,
    // IMODE quad-level 1) every nFAULT is an OCP and starts an inrush
    // straight from the nFAULT interrupt, for all three bridges (they
    // share PH/EN). All of these are for fine-tuning on the layout:
    //   inrush_dur_ms — pattern duration per attempt (1..50, library max 50)
    //   inrush_tries  — inrush attempts per episode before SHORT (1..10)
    //   verify_ms     — quiet time after an inrush; nFAULT in it = next attempt
    //   curve_us      — SENSE curve window during inrush (logged only)
    // New key names on purpose (was nf.inrush_ms 35 / nf.meas_us 2000):
    // the meaning changed, and a stored old value must not carry over.
    // The removed nf.ignore_us/watch_ms/verify_edges/skip_other/
    // inrush_itrip/itrip_max_ms/burst_n/pon_grace_ms/burst_ms/inrush_ms/
    // meas_us are simply ignored if still in the stored settings.
    store.registerUint32("nf.inrush_dur_ms", CFG_NF_INRUSH_DUR_MS,   ModuleId::DCC_HAL);
    store.registerUint8("nf.inrush_tries",  CFG_NF_INRUSH_TRIES,    ModuleId::DCC_HAL);
    store.registerUint32("nf.verify_ms",     CFG_NF_VERIFY_MS,    ModuleId::DCC_HAL);
    store.registerUint32("nf.curve_us",      CFG_NF_CURVE_US, ModuleId::DCC_HAL);
    // After a SHORT: wait, then switch the track on again, at most
    // restart_max times (0 = never automatically). A manual power-on
    // starts the count over.
    // Response to a short on the DCC / CDE H-bridge (Rob & Aiko, Oct
    // 2026). 1 = only that bridge off, and only while the other one keeps
    // running; otherwise (and always with 0) everything off as before.
    static const char* const kShortOpts[] = {
        "Everything off (track power off, clients are told)",
        "Only the DCC bridge off, if the booster bridge keeps running",
        nullptr
    };
    store.registerEnum("nf.dcc_short", ModuleId::DCC_HAL, CFG_NF_DCC_SHORT, kShortOpts);
    // (nf.cde_short is gone, Nov 2026: a short on the booster bridge now
    // follows sys.cde_mode, the same choice as an E-signal short.)
    store.registerUint32("nf.restart_ms",  CFG_NF_RESTART_MS, ModuleId::DCC_HAL);
    store.registerUint8("nf.restart_max", CFG_NF_RESTART_MAX,    ModuleId::DCC_HAL);
    // Current limit, DCC and SM only (Rob & Aiko, Oct 2026: in mA
    // instead of mW). Internally the time-averaged I^2 x RDS(on) of the
    // chip; the limit is the RMS current that may not be exceeded.
    //   sense_mv_a = SENSE millivolts per ampere = AIPROPI x R_IPROPI:
    //     DCC (DRV8874, 450uA/A)  with 2.49k || (1k + 1k) = 1.109k -> ~499
    //     SM  (DRV8876, 1000uA/A) with only the module's 2.49k     -> ~2490
    //   max_ma: 3500 (DCC) / 1900 (SM) = the former 2500 mW limit with
    //     RDS(on) 200 / 700 mOhm (now fixed per chip in DccHal).
    //   pwr_shift: averaging time constant, 2^n ms.
    // The old dcc/sm .rds_mohm and .pwr_mw keys are ignored if stored.
    store.registerUint32("dcc.sense_mv_a", CFG_DCC_SENSE_MV_A,  ModuleId::DCC_HAL);
    store.registerUint32("dcc.max_ma",     CFG_DCC_MAX_MA, ModuleId::DCC_HAL);
    store.registerUint8("dcc.pwr_shift",  CFG_DCC_PWR_SHIFT,    ModuleId::DCC_HAL);
    store.registerUint32("sm.sense_mv_a",  CFG_SM_SENSE_MV_A, ModuleId::DCC_HAL);
    store.registerUint32("sm.max_ma",      CFG_SM_MAX_MA, ModuleId::DCC_HAL);
    store.registerUint8("sm.pwr_shift",   CFG_SM_PWR_SHIFT,    ModuleId::DCC_HAL);
    // USB (LenzUsb, native USB CDC — XpressNet-over-USB, e.g. for
    // Rocrail) and debug/trace UART (Serial2) serial port settings —
    // see LenzUsb::begin(), setup()'s own comments, and
    // serial_config.h for how these are applied/defaults/rationale.
    store.registerUint32("usb.baud", CFG_USB_BAUD, ModuleId::LENZ_USB);
    store.registerUint32("dbg.baud", CFG_DBG_BAUD,        ModuleId::TRACE_LOG);
    static const char* const kDataBitsOpts[] = { "5", "6", "7", "8", nullptr };
    static const char* const kParityOpts[]   = { "None", "Even", "Odd", nullptr };
    static const char* const kStopBitsOpts[] = { "1", "2", nullptr };
    store.registerEnum("usb.databits", ModuleId::LENZ_USB, CFG_USB_DATABITS, kDataBitsOpts);
    store.registerEnum("usb.parity",   ModuleId::LENZ_USB, CFG_USB_PARITY, kParityOpts);
    store.registerEnum("usb.stopbits", ModuleId::LENZ_USB, CFG_USB_STOPBITS, kStopBitsOpts);
    store.registerEnum("dbg.databits", ModuleId::TRACE_LOG, CFG_DBG_DATABITS, kDataBitsOpts);
    store.registerEnum("dbg.parity",   ModuleId::TRACE_LOG, CFG_DBG_PARITY, kParityOpts);
    store.registerEnum("dbg.stopbits", ModuleId::TRACE_LOG, CFG_DBG_STOPBITS, kStopBitsOpts);
    store.registerBool("web.enable",   CFG_WEB_ENABLE,  ModuleId::WEBSERVER);
    store.registerUint16("web.port",     CFG_WEB_PORT,    ModuleId::WEBSERVER);
    // Auto-refresh interval (seconds) for the frequently-changing
    // table panels (Locomotives, Turnouts, Feedback, LocoNet Slots) —
    // see Webserver::_autoRefresh(). 0 = disabled.
    store.registerUint16("web.refresh_sec", CFG_WEB_REFRESH_SEC, ModuleId::WEBSERVER);
    // LnTcp (LocoNet-over-TCP / "LbServer") — off by default, matching
    // this project's convention for optional protocol endpoints (see
    // ln_tcp.h for the full design). Rob's own suggestion, requested
    // to be independently switchable from LocoNet's physical bus.
    // LocoNet: report F9-F28 changes made elsewhere (Rocrail, XpressNet,
    // Z21, a Fred via A3) to the LocoNet throttle holding the slot, as
    // Uhlenbrock "D4 20" messages (Piko handheld). Read live by
    // SlotServer::process100ms() — see SlotServer::_echoExtFunctions().
    store.registerBool("ln.fn_ext_echo", CFG_LN_FN_EXT_ECHO, ModuleId::LOCONET_HAL);
    // LocoNet: while sending fails (no echo, e.g. bus power jumper
    // missing), only try the physical bus once every this many seconds
    // — see SlotServer::transmit(). Read live.
    store.registerUint16("ln.tx_pause_s", CFG_LN_TX_PAUSE_S, ModuleId::LOCONET_HAL);
    store.registerBool("lntcp.enable", CFG_LNTCP_ENABLE, ModuleId::LN_TCP);
    store.registerUint16("lntcp.port",   CFG_LNTCP_PORT, ModuleId::LN_TCP);
    // TraceLog — off by default (a debug facility, not a normal
    // protocol server). See trace_log.h for the full design.
    store.registerBool("debug.tcp_log_enable", CFG_DEBUG_TCP_LOG_ENABLE, ModuleId::TRACE_LOG);
    store.registerUint16("debug.tcp_log_port", CFG_DEBUG_TCP_LOG_PORT, ModuleId::TRACE_LOG);
    // Where the trace goes: LAN (TCP viewer), the serial debug port
    // (Serial2, "dbg.baud"), or both. Serial only = no TCP socket.
    static const char* const kLogOutputOpts[] = {
        "LAN (TCP viewer)", "Serial debug port", "Both", nullptr
    };
    store.registerEnum("debug.log_output", ModuleId::TRACE_LOG, CFG_DEBUG_LOG_OUTPUT, kLogOutputOpts);
    // Minimum level to show — TraceLevel enum (trace_log.h): 0=DEBUG,
    // 1=INFO, 2=WARNING, 3=ERROR. Default INFO, so DEBUG-level detail
    // is opt-in.
    static const char* const kTraceLevelOpts[] = {
        "Debug (all detail)",
        "Info (default)",
        "Warning",
        "Error",
        nullptr
    };
    store.registerEnum("debug.tcp_log_level", ModuleId::TRACE_LOG,
                        CFG_DEBUG_TCP_LOG_LEVEL, kTraceLevelOpts);
    // One enable flag per TraceSource (Rob: wanted to filter "per
    // bron" independently of level) — registered via a loop over the
    // enum, rather than one hand-written registerBool() call per
    // source, so a new TraceSource added to trace_log.h only ever
    // needs its one switch-case entry added there; this loop picks it
    // up automatically. Default true (every source shows once logging
    // itself is enabled), matching this facility's behaviour before
    // per-source filtering existed at all.
    for (uint8_t i = 0; i < (uint8_t)TraceSource::_COUNT; i++) {
        store.registerBool(traceSourceEepromKey((TraceSource)i), CFG_DEBUG_SOURCE_ENABLE, ModuleId::TRACE_LOG);
    }
    // Version of the stored settings — see _migrateConfig(). Default 0,
    // so a file written by firmware without this key reads as version 0.
    // Not shown on any web page.
    store.registerUint16("sys.cfg_ver", 0, 0);
    store.load();   // no-op here: LittleFS is mounted (and the file
                    // really loaded) by EepromStore::begin() in setup()
}

// ─────────────────────────────────────────────────────────────
//  Config migration
//
//  Firmware before Dec 2026 wrote EVERY parameter to flash, including
//  untouched defaults, so a default changed later never reached a
//  board that had saved its settings once. EepromStore::commit() now
//  only writes values that differ from their default; this table fixes
//  the values that are already in flash.
//
//  Each entry: from settings version `ver` on, `key` has a new default.
//  If the stored settings are older than `ver` and the value still
//  equals the OLD default, it is set to the new (registered) default.
//  A value the user changed to something else is kept. (A user who
//  deliberately chose the old default gets the new one too: that can
//  not be told apart.)
//
//  To add an entry: raise CFG_SETTINGS_VERSION by 1 and add a line with
//  that version, the key and its old default (numeric: oldNum, string:
//  oldStr). New boards and boards after a factory reset start at
//  version 0, but their values are already the new defaults, so no
//  entry changes anything there.
// ─────────────────────────────────────────────────────────────
#define CFG_SETTINGS_VERSION 1

struct CfgMigration {
    uint16_t    ver;      // settings version that introduced the new default
    const char* key;
    uint32_t    oldNum;   // old default (numeric types), if oldStr == nullptr
    const char* oldStr;   // old default (STRING), or nullptr
};

static const CfgMigration kCfgMigrations[] = {
    // (Version 1 had rsbus.watchdog_s 15 -> 0; that parameter was
    //  removed on 9 Dec 2026, so the entry is gone. A stored value for
    //  a key that is no longer registered is ignored by load() and
    //  dropped at the next commit().)
    { 0, nullptr, 0, nullptr },   // placeholder: keeps the array non-empty
};

static void _migrateConfig() {
    auto& store = eepromStore();
    uint16_t ver = store.getUint16("sys.cfg_ver", 0);
    if (ver >= CFG_SETTINGS_VERSION) return;

    for (const CfgMigration& m : kCfgMigrations) {
        if (!m.key || m.ver <= ver) continue;
        bool isOld = m.oldStr ? store.stringIs(m.key, m.oldStr)
                              : store.valueIs (m.key, m.oldNum);
        if (isOld && store.resetToDefault(m.key)) {
            traceSerial.print("Settings: "); traceSerial.print(m.key);
            traceSerial.print(" was the old default, now the new default\r\n");
        }
    }
    store.setUint16("sys.cfg_ver", CFG_SETTINGS_VERSION);
    char buf[48];
    snprintf(buf, sizeof(buf), "Settings: version %u -> %u\r\n",
             (unsigned)ver, (unsigned)CFG_SETTINGS_VERSION);
    traceSerial.print(buf);
}

// ─────────────────────────────────────────────────────────────
//  Load network configuration
//
//  _loadNetworkConfig() — fills outMac with the MAC address to use
//  for the Ethernet controller. Starts from the chip-derived MAC
//  (lz210ChipMac()), then overwrites it with the value stored under
//  "net.mac" if that is a valid "XX:XX:XX:XX:XX:XX" string. Never
//  leaves outMac uninitialised.
//
//  Dec 2026: "auto" (the default), an empty or a malformed value give
//  the MAC derived from this board's RP2350 unique ID — lz210ChipMac().
//  The former default DE:AD:BE:EF:FE:ED (stored in flash on every
//  board that ever saved its settings) counts as "auto" too, and is
//  replaced by "auto" in flash, so every board gets a unique MAC at
//  its first start with this firmware. The derived MAC is the same on
//  every start of the same board. A MAC typed on the Internet page
//  is used as it is.
// ─────────────────────────────────────────────────────────────

// lz210ChipMac() — DE:AD:BE:xx:yy:zz, xx:yy:zz = 32-bit FNV-1a hash of
// the 8-byte RP2350 unique board ID (top byte dropped). 0xDE = locally
// administered (bit 1) unicast (bit 0 clear). Never returns the former
// shared default DE:AD:BE:EF:FE:ED. Also used by the web interface.
void lz210ChipMac(uint8_t out[6]) {
    pico_unique_board_id_t id;
    pico_get_unique_board_id(&id);
    uint32_t h = 2166136261u;
    for (int i = 0; i < PICO_UNIQUE_BOARD_ID_SIZE_BYTES; i++) {
        h ^= id.id[i];
        h *= 16777619u;
    }
    out[0] = 0xDE; out[1] = 0xAD; out[2] = 0xBE;
    out[3] = (uint8_t)(h >> 16); out[4] = (uint8_t)(h >> 8); out[5] = (uint8_t)h;
    if (out[3] == 0xEF && out[4] == 0xFE && out[5] == 0xED) out[5] ^= 0x01;
}

void _loadNetworkConfig(byte* outMac) {
    lz210ChipMac(outMac);
    const char* macStr = eepromStore().getString("net.mac", "");
    if (strcasecmp(macStr, "DE:AD:BE:EF:FE:ED") == 0) {
        // Former shared default: switch this board to "auto" for good.
        eepromStore().setString("net.mac", "auto");
        traceSerial.print("MAC: former default DE:AD:BE:EF:FE:ED replaced by auto\r\n");
        return;
    }
    if (strcasecmp(macStr, "auto") == 0 || strlen(macStr) < 17) return;
    unsigned int b[6];
    if (sscanf(macStr, "%x:%x:%x:%x:%x:%x",
               &b[0],&b[1],&b[2],&b[3],&b[4],&b[5]) == 6)
        for (int i = 0; i < 6; i++) outMac[i] = (byte)b[i];
}
