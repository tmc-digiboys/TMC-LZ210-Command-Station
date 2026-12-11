#pragma once
// ═══════════════════════════════════════════════════════════════
//  configurationdefaults.h — default value of every setting
// ═══════════════════════════════════════════════════════════════
//
//  This is the ONE place where the default values of all settings
//  live. _registerDefaultParams() (LZ210.ino) registers every setting
//  with the value from this file, and every eepromStore().getXxx()
//  call in the firmware uses the same name as its fallback.
//
//  When is a default used?
//    - on a board with an empty flash file system (first start), and
//    - after a factory reset (#define FACTORY_RESET in LZ210.ino, or
//      the Factory Reset button on the web interface).
//  In normal operation the values in flash win: whatever is changed
//  on the web interface is stored in flash and survives reflashing.
//  So changing a value here and reflashing does NOT change a board
//  that already has stored settings — do a factory reset for that.
//
//  Enum settings are stored as an index; the meaning of each index is
//  given in the comment (and in the option list in LZ210.ino).
// ═══════════════════════════════════════════════════════════════

// ── Network ─────────────────────────────────────────────────────
// With DHCP on, the fixed address below is only used when no DHCP
// server answers within 8 s. For a fixed address: DHCP false.
#define CFG_NET_DHCP              true
#define CFG_NET_IP                "192.168.0.200"
#define CFG_NET_GATEWAY           "192.168.0.1"
#define CFG_NET_SUBNET            "255.255.255.0"
#define CFG_NET_HOSTNAME          "tmc-centrale"      // mDNS: tmc-centrale.local (max 19 characters)
#define CFG_NET_MAC               "auto"              // "auto" = DE:AD:BE:xx:yy:zz derived from the RP2350 unique ID (see _loadNetworkConfig())
#define CFG_NET_WD_ENABLE         true                // W5500 watchdog (net_guard.h)

// ── Web interface ───────────────────────────────────────────────
#define CFG_WEB_ENABLE            true
#define CFG_WEB_PORT              80
#define CFG_WEB_REFRESH_SEC       4       // auto-refresh of the table panels, 0 = off

// ── LenzLAN (XpressNet over TCP, e.g. Rocrail) ──────────────────
#define CFG_LENZ_ENABLE           true    // boot only
#define CFG_LENZ_PORT             5550
#define CFG_LENZ_MAXCONN          8
#define CFG_XN_LAN_TIMEOUT_S      60      // client inactivity timeout
#define CFG_XN_LAN_LOST_ACTION    1       // 0 = nothing, 1 = e-stop locos of that client, 2 = track power off

// ── Z21 LAN ─────────────────────────────────────────────────────
#define CFG_Z21_ENABLE            false    // boot only
#define CFG_Z21_PORT              21105
#define CFG_Z21_CLIENT_TIMEOUT_S  60

// ── XpressNet ───────────────────────────────────────────────────
#define CFG_XN_VERSION            1       // 0 = v3.2 (LZV100), 1 = v3.6 (LZV100), 2 = v4.0 (TMC)
#define CFG_XN_KENNUNG            0       // 0 = 0x00 (LZ100), 1 = 0x10 (Roco MultiMaus)
#define CFG_XN_LI_ADDRESS         1       // interface device address (SV1), 1-31
#define CFG_XN_SW_BROADCAST       true    // 0x42 broadcast after a turnout command
#define CFG_XN_RS485_SW_ECHO      true    // echo a 0x52 turnout command (MultiMaus icon)
#define CFG_RS485_ENABLE          true
#define CFG_RS485_PRESENCE_TO_MS  10000   // handheld presence timeout

// ── LocoNet ─────────────────────────────────────────────────────
#define CFG_LN_FN_EXT_ECHO        true    // report F9-F28 changes as "D4 20" (Piko handheld)
#define CFG_LN_TX_PAUSE_S         5       // s between send attempts while LocoNet TX fails (0 = no pause)
#define CFG_LNTCP_ENABLE          false   // LocoNet over TCP (LbServer)
#define CFG_LNTCP_PORT            1234

// ── RS-Bus feedback ─────────────────────────────────────────────
#define CFG_RSBUS_ENABLE          true
#define CFG_RSBUS_CLEAR_ON_POWER  false

// ── DCC ─────────────────────────────────────────────────────────
#define CFG_DCC_STEPS             128
#define CFG_DCC_RAILCOM           false
#define CFG_DCC_SHORTMA           2000
#define CFG_DCC_STARTUP_POWER     0       // 0 = power off at boot, 1 = power on
#define CFG_DCC_SWSCHEMA          0       // turnout addressing: 0 = ROCO, 1 = IB / Intellibox, 2 = Lenz
#define CFG_DCC_SWFORMAT          0       // 0 = linear, 1 = non-linear
#define CFG_SYS_TURNOUT_INVERT    true    // true for Rob's home layout, the TMC layout needs false

// ── Programming track (service mode) ────────────────────────────
#define CFG_DCC_PROGREADMODE      3       // 0 = off, 1 = bit, 2 = byte, 3 = both
#define CFG_DCC_PROGREPEAT        18      // 7-64
#define CFG_DCC_RSTSREPEAT        25      // 25-255
#define CFG_DCC_RSTCREPEAT        6       // 6-64
#define CFG_DCC_SVC_TIMEOUT_MS    3000    // max duration of a CV read/write

// ── ACK detection and current measurement ───────────────────────
#define CFG_DCC_ACK_MV            67
#define CFG_SM_ACK_MV             160
#define CFG_CDE_ACK_MV            160
#define CFG_PWR_VREF_MV           3300    // measured 3V3 rail of this board
#define CFG_DCC_SENSE_MV_A        499     // DRV8874, 2.49k || (1k + 1k)
#define CFG_DCC_MAX_MA            3500
#define CFG_DCC_PWR_SHIFT         7       // averaging time constant 2^n ms
#define CFG_SM_SENSE_MV_A         2490    // DRV8876, 2.49k
#define CFG_SM_MAX_MA             1900
#define CFG_SM_PWR_SHIFT          7

// ── nFAULT guard and short circuit ──────────────────────────────
#define CFG_NF_INRUSH_DUR_MS      10
#define CFG_NF_INRUSH_TRIES       3
#define CFG_NF_VERIFY_MS          5
#define CFG_NF_CURVE_US           1000
#define CFG_NF_DCC_SHORT          0       // 0 = everything off, 1 = only this bridge off if the booster bridge keeps running
                                          // (a short on the booster bridge follows CFG_SYS_CDE_MODE)
#define CFG_NF_RESTART_MS         1000
#define CFG_NF_RESTART_MAX        3       // 0 = never restart automatically

// ── Boosters (CDE and LocoNet share ONE H-bridge, the C/D output) ─
// The booster bridge runs when LocoNet boosters are in use OR a CDE
// booster is connected. A short on that bridge switches both kinds of
// booster off.
#define CFG_SYS_BOOST_ENABLE      false   // LocoNet boosters connected (booster bridge in use)
#define CFG_SYS_CDE_ENABLE        false   // CDE booster connected: E-signal short detection (also runs the bridge)
#define CFG_SYS_CDE_MODE          0       // booster short (E-signal or booster bridge nFAULT):
                                          // 0 = everything off, 1 = only the boosters (command station stays on)
#define CFG_SYS_CDE_SHORT_MV      1950
#define CFG_SYS_CDE_SHORT_US      500
#define CFG_SYS_CDE_CLEAR_US      30
#define CFG_SYS_CDE_GRACE_MS      300

// ── System ──────────────────────────────────────────────────────
#define CFG_SYS_CORE1_STALL_MS    2000    // 0 = off

// ── USB (LenzUSB) and debug port (Serial2) ──────────────────────
#define CFG_USB_BAUD              57600
#define CFG_USB_DATABITS          3       // index: 0 = 5, 1 = 6, 2 = 7, 3 = 8 bits
#define CFG_USB_PARITY            0       // 0 = none, 1 = even, 2 = odd
#define CFG_USB_STOPBITS          0       // 0 = 1, 1 = 2
#define CFG_DBG_BAUD              115200
#define CFG_DBG_DATABITS          3
#define CFG_DBG_PARITY            0
#define CFG_DBG_STOPBITS          0

// ── TraceLog (debug) ────────────────────────────────────────────
#define CFG_DEBUG_TCP_LOG_ENABLE  false
#define CFG_DEBUG_TCP_LOG_PORT    23456
#define CFG_DEBUG_LOG_OUTPUT      0       // 0 = LAN (TCP viewer), 1 = serial debug port, 2 = both
#define CFG_DEBUG_TCP_LOG_LEVEL   0       // 0 = debug, 1 = info, 2 = warning, 3 = error
#define CFG_DEBUG_SOURCE_ENABLE   true    // every trace source on
