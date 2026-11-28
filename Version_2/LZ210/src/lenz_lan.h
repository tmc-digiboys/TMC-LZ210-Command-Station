// ═══════════════════════════════════════════════════════════════
//  lenz_lan.h  —  Lenz LAN TCP server (core1)
//
//  Implements the Lenz LI-USB-Ethernet protocol (LAN v3.6). Listens
//  on the TCP port configured via EEPROM key "lenz.port" (web
//  interface, default 5550). Supports up to LENZ_LAN_MAX_CLIENTS
//  simultaneous client connections.
//
//  Framing protocol:
//    PC → station:  FF FE [XN bytes] [XOR]   (command)
//    station → PC:  FF FE [XN bytes] [XOR]   (direct reply)
//    station → PC:  FF FD [XN bytes] [XOR]   (broadcast to all)
//
//  Special non-XpressNet messages:
//    F1 01 F0      = keep-alive request (sent by PC every ~30s)
//    F2 01 01 F2   = keep-alive response (sent by station)
//
//  On new connection, the station sends:
//    1. Welcome message: FF FD 61 01 60 (normal operation broadcast)
//    2. Initial RS-Bus dump: all non-zero feedback module states
//       as FF FD 46 packets (max 3 pairs per packet)
// ═══════════════════════════════════════════════════════════════
#pragma once
#include "../configurationdefaults.h"   // CFG_... default values
#include "module_arch.h"
#include "command_bus.h"
#include "event_bus.h"
#include "xpressnet_handler.h"
#include "xn_interface_layer.h"
#include "eeprom_store.h"
#include <Ethernet.h>

#define LENZ_LAN_MAX_CLIENTS   8        // Max simultaneous TCP connections
#define LENZ_LAN_RX_BUF       128      // Receive buffer per client (bytes)
#define LENZ_LAN_HDR1         0xFF     // First header byte (always)
#define LENZ_LAN_HDR_CMD      0xFE    // Second byte: direct reply
#define LENZ_LAN_HDR_BC       0xFD    // Second byte: broadcast to all clients
// Default/fallback inactivity timeout — was a fixed 30000 (30s).
// Configurable via "xn.lan_timeout_s" (web interface, XpressNet-LAN
// section) — see _checkTimeouts()'s own comment in lenz_lan.cpp.
// Rob observed Rocrail repeatedly disconnecting/reconnecting while the
// layout sits genuinely idle (track power on, no trains/turnouts
// active): Rocrail reconnects, sends one lifecheck (resetting this
// timer), but its own idle-state check-in interval turned out to be
// longer than 30s, so the connection dropped again before its next
// one arrived — the same class of issue as Z21_CLIENT_TIMEOUT being
// set below the Z21 spec's own required interval. This default is a
// more conservative starting point; Rob can tune it further by
// measuring Rocrail's actual idle interval directly via TraceLog's
// existing "XN-LAN RX" logging.
#define LENZ_LAN_TIMEOUT_DEFAULT_MS (CFG_XN_LAN_TIMEOUT_S * 1000UL)   // default: configurationdefaults.h
// A client whose TX buffer has had no room for this long is considered
// dead (peer frozen / asleep with a zero receive window) and closed.
#define LENZ_LAN_TX_STALL_MS  5000
#define LENZ_LAN_PROG_TIMEOUT 90000   // Timeout in programming mode (90s)
#define LENZ_LAN_FRAME_TIMEOUT_MS 250 // Max time allowed for an incomplete frame (spec: "01/01/00")

// ─────────────────────────────────────────────────────────────
//  LenzClient — state of a single TCP client connection
// ─────────────────────────────────────────────────────────────
struct LenzClient {
    EthernetClient tcp;                      // TCP socket
    IPAddress      ip;                       // Client IP — cached at accept time, since
                                              // EthernetClient::remoteIP()/remotePort() are
                                              // not const in this Ethernet library version
                                              // and so cannot be called through the const
                                              // LenzClient& the web interface's clientAt()
                                              // hands out (see webserver.cpp's Active
                                              // Clients table).
    uint16_t       port;                     // Client TCP port — cached, same reason as ip
    uint8_t        rxBuf[LENZ_LAN_RX_BUF];  // Receive buffer
    uint8_t        rxLen;                    // Bytes currently in rxBuf
    bool           progMode;                 // True if client is in programming mode
    uint32_t       lastActMs;               // Timestamp of last activity (millis)
    uint32_t       frameStartMs;            // Timestamp at which the current incomplete frame started (0 = none)
    bool           active;                   // True if this slot is in use
    uint32_t       txStuckSinceMs;          // 0 = sending fine; else when the TX buffer first had no room
    uint32_t       txDropped;               // frames dropped because the TX buffer was full

    LenzClient() : port(0), rxLen(0), progMode(false), lastActMs(0), frameStartMs(0), active(false) {}
};

// ─────────────────────────────────────────────────────────────
//  LenzLan — TCP server for the Lenz LAN protocol
// ─────────────────────────────────────────────────────────────
class LenzLan : public ProtocolModule {
public:
    LenzLan() : ProtocolModule("LenzLan", ModuleId::LENZ_LAN,
                                ModuleCore::CORE1) {}

    // Starts the TCP server on the configured port (EEPROM
    // "lenz.port", default 5550), registers EventBus handler
    void begin()  override;

    // Accepts new connections, processes incoming data, checks timeouts
    void loop()   override;

    // Converts hardware events to LAN broadcasts:
    // POWER_ON/OFF → 0x61 broadcast
    // LOCO_STATE   → 0xE4 broadcast
    // FEEDBACK_BULK → 0x46 RS-Bus packets
    void onEvent(const Event& ev) override;

    uint8_t connectionCount() const override { return _connCount; }
    uint8_t maxConnections()  const override { return LENZ_LAN_MAX_CLIENTS; }

    // Read-only access to a client slot, for the web interface's own
    // "Active Clients" table (see Z21Lan's clientAt(), which this
    // mirrors) — IP/port come from the slot's own tcp socket
    // (tcp.remoteIP()/remotePort()) since, unlike Z21Client, LenzClient
    // has no separate ip/port fields of its own.
    const LenzClient& clientAt(uint8_t i) const { return _clients[i]; }

// Feedback queue — buffers RS-Bus events that arrive during client processing
#define LENZ_LAN_FB_QUEUE_SIZE  56   // Maximum queued addr/data pairs (28 pairs × 2)

private:
    // Constructed in begin() once the configured port (EEPROM key
    // "lenz.port") is known — EthernetServer's port is fixed at
    // construction time with no way to change it afterwards, so a
    // plain value member here would permanently bake in whatever port
    // was current when the member was default-constructed, before
    // EEPROM has even loaded. A pointer, allocated once in begin(),
    // lets the actual configured port take effect. Previously this
    // was `EthernetServer _server{5550};`, silently ignoring the
    // "lenz.port" web-interface setting entirely.
    EthernetServer* _server = nullptr;
    LenzClient      _clients[LENZ_LAN_MAX_CLIENTS];
    uint8_t         _connCount = 0;

    // TX serialisation: prevents RS-Bus broadcasts from interleaving with
    // response packets while _processClient() is writing to the TCP buffer.
    bool    _txBusy = false;

    // Pending feedback queue (filled when _txBusy, drained by _flushPendingFeedback)
    uint8_t _fbQueueAddr[LENZ_LAN_FB_QUEUE_SIZE];
    uint8_t _fbQueueData[LENZ_LAN_FB_QUEUE_SIZE];
    uint8_t _fbQueueCount = 0;

    // Last nibble value actually SENT for each (module, nibble) pair —
    // one byte per module (0-127), low nibble = nibble 0, high nibble
    // = nibble 1. Treated as one continuous 1024-bit space (bit
    // position = byteIdx*8 + bitIdx) by _setFeedbackBitStepped() below,
    // which is what lets a single LocoNet sensor's XpressNet-specific
    // +1-shifted target land in a different module/nibble than the
    // raw LocoNet event itself, and also ensures every update actually
    // transmitted changes only one bit relative to the last value sent
    // for that module+nibble (confirmed necessary against Rob's own
    // tcpdump + Rocrail's server log: Rocrail's own XpressNet decoder
    // misidentifies which sensor changed whenever more than one bit
    // within a nibble changes between two consecutive packets for that
    // module+nibble).
    uint8_t _lastSentNibble[128] = {};

    // Sets one bit, at a GLOBAL bit position spanning the whole
    // _lastSentNibble[] cache (module byte = pos/8, bit = pos%8), to
    // the given state, and — only if this actually changes that bit —
    // sends the resulting, complete 4-bit nibble containing it as a
    // single XpressNet feedback packet. See this method's own comment
    // in lenz_lan.cpp, and onEvent()'s own comment on why the incoming
    // LocoNet sensor position is shifted by +1 before being passed in
    // here.
    void _setFeedbackBitStepped(uint16_t globalBitPos, bool state);

    // Queue RS-Bus feedback pairs for deferred sending
    void _queueFeedback(const uint8_t* addr, const uint8_t* data, uint8_t count);

    // Send all queued RS-Bus feedback packets (called after _txBusy cleared)
    void _flushPendingFeedback();

    // Sends RS-Bus feedback as 0x46 packets (max 3 pairs per packet)
    void _sendFeedbackBulk(const uint8_t* addr, const uint8_t* data, uint8_t count);

    // Accepts a new TCP connection and sends welcome message + RS-Bus dump
    void _acceptNew();

    // Reads available data from one client, assembles complete frames,
    // calls _processFrame for each complete frame
    void _processClient(LenzClient& c);

    // Parses one complete LAN frame and dispatches to XpressNet handler
    void _processFrame(LenzClient& c, const uint8_t* buf, uint8_t len);

    // Returns the length of the next complete frame in the buffer,
    // or 0 if no complete frame is available yet
    uint8_t _frameLen(const uint8_t* buf, uint8_t available);

    // Low-level primitive: writes raw bytes to one client and flushes
    // immediately (one write = one TCP segment). All other send paths
    // (_sendFrame, the _acceptNew welcome/RS-Bus dump, _sendFeedbackBulk)
    // go through this function, so the flush behaviour is defined in
    // exactly one place.
    void _sendRaw(LenzClient& c, const uint8_t* buf, uint8_t len);
    // Close a client slot without blocking (see _sendRaw()).
    void _dropClient(LenzClient& c, const char* why);
    // A client vanished without closing its connection (lifecheck
    // missed, peer not answering, TX stalled): apply "xn.lan_lost_action".
    void _onClientLost(const LenzClient& c, const char* why);
    uint32_t _lostCount = 0;
    uint32_t _lastLostMs = 0;
    char     _lastLostWhy[32] = "";
public:
    // For the web page: unexpected client losses since boot.
    uint32_t    lostCount()  const { return _lostCount; }
    uint32_t    lastLostMs() const { return _lastLostMs; }
    const char* lastLostWhy() const { return _lastLostWhy; }
private:

    // Sends an XpressNet frame to a single client with LAN header
    void _sendFrame(LenzClient& c, const XnFrame& f);

    // Interface-local layer (see xn_interface_layer.h): intercepts
    // 0xF0/0xF1.../0xF2/0x01 and buffers broadcasts so they are sent
    // in the correct order relative to the 01/04/05 acknowledgement.
    XnInterfaceLayer _ifLayer;

    // Returns the actual number of free W5100/W5500 hardware sockets
    // (spec "Verfügbare Freie Verbindungen") — see the .cpp file for
    // exactly which Ethernet-library symbol this uses; verify this
    // against the Ethernet library version that is actually installed.
    static uint8_t _freeConnections();

    // Sends an XpressNet frame to all active clients as a broadcast
    void _sendBroadcast(const XnFrame& f);

    // Disconnects clients that have exceeded the configured inactivity
    // timeout ("xn.lan_timeout_s", read live from EEPROM)
    void _checkTimeouts();
};

extern LenzLan gLenzLan;
