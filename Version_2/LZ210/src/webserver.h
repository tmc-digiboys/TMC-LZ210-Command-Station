#pragma once
#include "../configurationdefaults.h"   // CFG_... default values
// ═══════════════════════════════════════════════════════════════
//  webserver.h  —  HTTP configuration interface (core1)
//
//  Provides a simple web interface for configuring and monitoring
//  the command station over HTTP on port 80.
//
//  Features:
//    - Network settings (IP, MAC, hostname, DHCP)
//    - Module-specific parameters (DCC, RS-Bus, XpressNet, etc.)
//    - System diagnostics (connections, loco table, turnout table)
//    - RS-Bus feedback table
//    - Factory reset with confirmation checkbox
//
//  Design:
//    Pure server-side HTML — no JavaScript required.
//    Single-page navigation via the ?p=<panel> query parameter.
//    Form submission via POST with redirect-after-post pattern.
//    Maximum WEB_MAX_CLIENTS simultaneous connections.
//
//  URL structure:
//    GET  /?p=<panel>  → configuration/status page (no ?p= → Status panel)
//    POST /config      → save EepromStore parameter values
//    POST /reset       → reset all parameters to defaults
//    POST /fabriek     → factory reset (requires bevestig=1 checkbox)
//    POST /clear/locos     → clear loco table
//    POST /clear/turnouts  → clear turnout table
//    POST /clear/feedback  → clear RS-Bus feedback cache
//    GET  /style.css       → stylesheet
//    GET  /status          → JSON status for monitoring
// ═══════════════════════════════════════════════════════════════
#include "module_arch.h"
#include "eeprom_store.h"
#include "module_registry.h"
#include "loco_repository.h"
#include "dcc_current_monitor.h"   // AckState, for _ackStateName()
#include "command_bus.h"          // CommandBus, DispatchDropEntry, for _panelSysteem()
#include <Ethernet.h>

#define WEB_PORT          CFG_WEB_PORT    // HTTP listen port
#define WEB_MAX_REQ_SIZE  2048  // Maximum request body size (bytes)
#define WEB_MAX_CLIENTS   2     // Maximum simultaneous HTTP connections

class Webserver : public ProtocolModule {
public:
    Webserver() : ProtocolModule("Webserver", ModuleId::WEBSERVER,
                                  ModuleCore::CORE1) {}

    // Starts the HTTP server on the configured port (EEPROM
    // "web.port", default WEB_PORT)
    void begin()  override;

    // Accepts new connections and handles one pending request per call
    void loop()   override;

    // No event broadcasting — the web server is read-only for events
    void onEvent(const Event&) override {}

    uint8_t connectionCount() const override { return _activeClients; }
    uint8_t maxConnections()  const override { return WEB_MAX_CLIENTS; }

private:
    // Constructed in begin() once the configured port (EEPROM key
    // "web.port") is known — see LenzLan's identical pattern in
    // lenz_lan.h for the full reasoning. Previously
    // `EthernetServer _server{WEB_PORT};`, silently ignoring the
    // "web.port" web-interface setting entirely.
    EthernetServer* _server = nullptr;
    uint8_t        _activeClients = 0;
    uint16_t       _port = WEB_PORT;   // port actually used by begin()

    // ── W5500 socket diagnostics (temporary) ──────────────
    // The web interface was found unreachable after a while during a
    // 5-loco run (Rob, Oct 2026) while LenzLAN (same core1 loop) kept
    // working — pointing at socket exhaustion: the W5500 has only 8
    // hardware sockets and the web server may lose its listening
    // socket to another server. _logSockets() samples every socket's
    // status and local port once per second and writes one line to
    // the trace log whenever the picture changes (plus every 30s
    // regardless), and a WARNING while no socket is listening on the
    // web port. Diagnostic only: it changes no behaviour.
    void     _logSockets();
    uint32_t _sockSampleMs = 0;
    uint32_t _sockLogMs    = 0;
    bool     _webListenLost = false;
    char     _sockLast[112] = {};

    // Reads the HTTP request from the client and dispatches to handlers
    void _handleClient(EthernetClient& client);

    // ── HTTP request parsing ──────────────────────────────
    struct HttpRequest {
        char     method[8];
        char     path[64];
        char     body[WEB_MAX_REQ_SIZE];
        uint16_t bodyLen;
        bool     valid;
    };

    // Reads and parses one HTTP request. Returns false on timeout/error.
    bool _parseRequest(EthernetClient& client, HttpRequest& req);
    // Reads one CRLF- (or bare LF-) terminated line into buf (up to
    // maxLen-1 chars, null-terminated), waiting for more data to
    // arrive whenever client.available() is momentarily false rather
    // than treating that as end-of-input — client.available() only
    // reports what the Ethernet chip has buffered so far, not whether
    // more is coming, so a request split across multiple TCP segments
    // (headers and body arriving separately, or even one header line
    // split mid-line — both routine on a real network) was previously
    // misread as "no more headers" partway through, leaving
    // Content-Length never found and the body never read at all (see
    // _parseRequest()'s own history for how this was found: EVERY
    // settings save was silently doing nothing, not just one page).
    // Bounded by an overall deadlineMs (absolute millis() value, not a
    // duration) so a client that stops sending mid-request can't hang
    // this function forever. Returns the number of characters read
    // (0 for a blank line), or -1 if the deadline passed before a
    // complete line arrived.
    int16_t _readLine(EthernetClient& client, char* buf, uint8_t maxLen, uint32_t deadlineMs);

    // Parses a URL-encoded form body and updates EepromStore parameters
    void _parseFormBody(const char* body, uint16_t len);

    // ── Route handlers ────────────────────────────────────

    // Serves the main page with sidebar navigation and the active panel
    void _handleRoot(EthernetClient& c, const char* panel);

    // Serves the CSS stylesheet
    void _handleCss(EthernetClient& c);

    // Handles POST /config — saves parameter values from form body
    void _handleConfigPost(EthernetClient& c, const HttpRequest& req);

    // Serves a JSON status object with module and connection counts
    void _handleStatus(EthernetClient& c);

    // Serves a 404 Not Found response
    void _handle404(EthernetClient& c);

    // ── HTTP response helpers ─────────────────────────────

    // Sends an HTTP response header with status code and content type
    void _sendHeader(EthernetClient& c, uint16_t code, const char* ct);

    // Sends an HTTP 302 redirect to the given location
    void _sendRedirect(EthernetClient& c, const char* location);

    // ── Page shell helpers ────────────────────────────────

    // Opens the HTML page shell (DOCTYPE, head, nav, main open tag)
    void _shellOpen(EthernetClient& c, const char* active, const char* title);

    // Closes the HTML page shell (main close, body, html)
    void _shellClose(EthernetClient& c);

    // Renders the sidebar navigation with all panel links
    void _buildSidebar(EthernetClient& c, const char* active);

    // Renders one navigation link item, highlighted if id==active
    void _navItem(EthernetClient& c, const char* id,
                  const char* label, const char* active);

    // Renders one form field for an EepromStore parameter key
    void _printField(EthernetClient& c, const char* key, const char* label);
    // Prints s into c with '&', '\'', '<' and '>' escaped, safe to use
    // inside a single-quoted HTML attribute value. Used by
    // _printField()'s STRING case — an unescaped stored value
    // containing a quote could otherwise break out of the surrounding
    // value='...' attribute and corrupt the rest of the page.
    void _printEscaped(EthernetClient& c, const char* s);

    // Prints an inline <script> that reloads the page after `seconds`
    // seconds (reads EepromStore "web.refresh_sec" if seconds==0 is
    // NOT passed explicitly — call with the stored value, 0 disables).
    // Deliberately a plain setTimeout(()=>location.reload(), ...)
    // rather than <meta http-equiv='refresh'>, since that can less
    // gracefully interrupt an in-progress confirm() dialog or form
    // interaction — several of these panels have a "Clear table"
    // confirmation button. Call this AFTER _shellOpen() (or anywhere
    // in that panel's own render function); it just prints a <script>
    // tag inline wherever it's called from. This is a simple
    // full-page reload rather than partial/AJAX updates, matching
    // this project's existing lightweight request/response web server
    // (no persistent connections).
    void _autoRefresh(EthernetClient& c, uint16_t seconds = 4);

    // v2 hardware: short display string for an AckState value, used
    // in _panelDccHal()'s H-bridge status table (see dcc_current_monitor.h).
    static const __FlashStringHelper* _ackStateName(AckState s);

    // Short display string for a CmdType value, used in
    // _panelSysteem()'s CommandBus drop log (see command_bus.h).
    static const __FlashStringHelper* _cmdTypeName(CmdType t);

    // _panelStatus() helpers: readable W5500 socket state (nullptr for
    // an unknown Sn_SR value) and what a local port is used for.
    static const __FlashStringHelper* _sockStateName(uint8_t sr);
    const __FlashStringHelper* _portService(uint16_t port, bool udp);

    // ── Configuration panel handlers ──────────────────────
    // Each panel renders a section of the configuration page.

    void _panelStatus   (EthernetClient& c);  // Status (start page, read-only): version, Ethernet, clients, sockets
    void _panelSysteem  (EthernetClient& c);  // System: CDE short-circuit response etc.
    void _panelUsbSerial(EthernetClient& c);  // USB / Serial: usb.*/dbg.* port settings
    void _panelInternet (EthernetClient& c);  // Network: IP, MAC, hostname, DHCP
    void _panelLenzLan  (EthernetClient& c);  // LenzLAN: port, timeout
    void _panelLnTcp    (EthernetClient& c);  // LocoNet-over-TCP: enable, port
    void _panelZ21      (EthernetClient& c);  // Z21 LAN: settings
    void _panelWebIf    (EthernetClient& c);  // Web interface: port, auth
    void _panelTraceLog (EthernetClient& c);  // Debug log: TCP stream enable/port, live status
    void _panelDccHal   (EthernetClient& c);  // DCC: speed steps, RailCom, prog track
    void _panelPower    (EthernetClient& c);  // Power rail monitoring (v2 hardware)
    void _panelRs485    (EthernetClient& c);  // XpressNet RS-485: pins, timing
    void _panelRsBus    (EthernetClient& c);  // RS-Bus: pins, poll interval
    void _panelXpressNet(EthernetClient& c);  // XpressNet: broadcast flags
    void _panelLnBus    (EthernetClient& c);  // LocoNet: bus transmit pause, F9-F28 D4 reporting
    void _panelFabriek  (EthernetClient& c);  // Factory reset panel
    void _panelLocos    (EthernetClient& c);  // Loco table with clear button
    void _panelLoconet  (EthernetClient& c);  // LocoNet slot table (LocoNet-controlled locos only) + Dispatch; read-only apart from Dispatch
    void _panelTurnouts (EthernetClient& c);  // Turnout table with clear button
    void _panelFeedback (EthernetClient& c);  // RS-Bus feedback table with clear button

    // Renders the JSON status object into the response
    void _buildStatusJson(EthernetClient& c);

    // ── URL and form utility functions ────────────────────

    // Returns true if path exactly matches expected (case-sensitive)
    static bool _pathEquals(const char* path, const char* expected);

    // Decodes a URL-encoded string in-place (%xx → char, + → space)
    static void _urlDecode(char* str);

    // Finds the value of a named parameter in a URL-encoded form body.
    // Writes up to maxLen bytes to value. Returns pointer to value or nullptr.
    static const char* _findParam(const char* body, const char* key,
                                   char* value, uint8_t maxLen);
};

extern Webserver gWebserver;
