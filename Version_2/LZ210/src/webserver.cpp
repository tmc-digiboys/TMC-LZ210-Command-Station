#include "webserver.h"
#include "version.h"
#include "xpressnet_handler.h"   // gAccessories, MAX_ACCESSORIES, gCentrale
#include "dcc_hal.h"              // gDccHal
#include "power_monitor.h"        // gPowerMonitor
#include "rs_bus_hal.h"           // gRsBusHal
#include "lenz_lan.h"             // gLenzLan
#include "z21_lan.h"              // gZ21Lan
#include "ln_tcp.h"                // gLnTcp, LN_TCP_PORT_DEFAULT
#include "trace_log.h"             // traceLog()
#include "loco_repository.h"      // locoRepo()
#include "eeprom_store.h"         // eepromStore()
#include "net_guard.h"            // gNetGuard
#include <SPI.h>
#include <utility/w5100.h>          // W5100.readSnSR/readSnPORT/readSnMR (socket diagnostics)
#include <stdio.h>
#include <string.h>

Webserver gWebserver;

// begin() — starts listening for incoming HTTP connections on the
// configured port (EEPROM key "web.port", web interface, default
// WEB_PORT) and resets the active-client counter to 0.
void Webserver::begin() {
    uint16_t port = eepromStore().getUint16("web.port", CFG_WEB_PORT);
    _port = port;
    _server = new EthernetServer(port);
    _server->begin();
    _activeClients = 0;
}

// loop() — accepts at most one new client connection per call. If a
// client is waiting, increments the active-client counter, handles
// its entire request synchronously via _handleClient() (this server
// is fully blocking/single-request-at-a-time per call, relying on
// loop() being called frequently enough by the module registry), then
// closes the connection and decrements the counter again.
void Webserver::loop() {
    _logSockets();
    EthernetClient client = _server->accept();
    if (client) {
        _activeClients++;
        _handleClient(client);
        // flush() before stop() — without this, stop() can close the
        // connection before all buffered response bytes have actually
        // been transmitted by the W5500, silently truncating the HTTP
        // response once a page's total size gets large enough (grows
        // worse the bigger the page — confirmed, Rob: the Web
        // Interface and Debug Log pages, both grown substantially over
        // this project's history, were cutting off mid-page while
        // smaller pages were unaffected). flush() blocks until
        // everything previously written has actually gone out.
        client.flush();
        client.stop();
        _activeClients--;
    }
}

// ─────────────────────────────────────────────────────────────
//  _logSockets() — W5500 socket diagnostics (see webserver.h)
//
//  One entry per hardware socket, "<n>:<state><port>":
//    -  CLOSED (free)            L  LISTEN
//    E  ESTABLISHED              W  CLOSE_WAIT
//    U  UDP (port = local port)  T  TIME_WAIT / FIN_WAIT / CLOSING / LAST_ACK
//    I  INIT                     S  SYN_SENT / SYN_RECV
//    ?xx anything else (raw Sn_SR in hex)
//  e.g.  SOCK 7/8 used: 0:U21105 1:U5353 2:L5550 3:E5550 4:L1234 5:L23456 6:E23456 7:L80
//  Known ports: 80 web, 5550 LenzLAN, 1234 LocoNet-over-TCP,
//  23456 trace log, 21105 Z21, 5353 mDNS.
//
//  Reads the chip directly (like LenzLan::_freeConnections()), inside
//  an SPI transaction so it cannot inherit another SPI device's
//  settings. Everything runs on core1, the only core that touches the
//  W5500, so there is no concurrent access.
// ─────────────────────────────────────────────────────────────
void Webserver::_logSockets() {
    uint32_t now = millis();
    if (now - _sockSampleMs < 1000) return;
    _sockSampleMs = now;

    char line[sizeof(_sockLast)];
    int  n = 0;
    uint8_t used = 0;
    bool webListening = false;

    for (uint8_t s = 0; s < MAX_SOCK_NUM; s++) {
#ifdef SPI_ETHERNET_SETTINGS
        SPI.beginTransaction(SPI_ETHERNET_SETTINGS);
#endif
        uint8_t  sr   = W5100.readSnSR(s);
        uint16_t port = W5100.readSnPORT(s);
#ifdef SPI_ETHERNET_SETTINGS
        SPI.endTransaction();
#endif
        char code[4] = "?";
        switch (sr) {
            case 0x00: code[0] = '-'; break;                    // CLOSED
            case 0x13: code[0] = 'I'; break;                    // INIT
            case 0x14: code[0] = 'L'; break;                    // LISTEN
            case 0x15: case 0x16: code[0] = 'S'; break;         // SYN_SENT / SYN_RECV
            case 0x17: code[0] = 'E'; break;                    // ESTABLISHED
            case 0x1C: code[0] = 'W'; break;                    // CLOSE_WAIT
            case 0x18: case 0x1A: case 0x1B: case 0x1D:
                       code[0] = 'T'; break;                    // FIN_WAIT / CLOSING / TIME_WAIT / LAST_ACK
            case 0x22: code[0] = 'U'; break;                    // UDP
            default:   snprintf(code, sizeof(code), "?%02X", sr); break;
        }
        if (sr != 0x00) used++;
        if (sr == 0x14 && port == _port) webListening = true;

        int w;
        if (sr == 0x00) w = snprintf(line + n, sizeof(line) - (size_t)n, " %u:-", s);
        else            w = snprintf(line + n, sizeof(line) - (size_t)n, " %u:%s%u", s, code, port);
        if (w < 0) break;
        n += w;
        if ((size_t)n >= sizeof(line)) { n = sizeof(line) - 1; break; }
    }
    line[n] = '\0';

    // Log on change, and every 30s regardless (so a quiet log still
    // shows the current picture when the web interface goes away).
    bool changed = strcmp(line, _sockLast) != 0;
    if (changed || now - _sockLogMs >= 30000) {
        traceLog().logf(TraceLevel::INFO, TraceSource::WEB,
                        "SOCK %u/%u used:%s", used, (unsigned)MAX_SOCK_NUM, line);
        strncpy(_sockLast, line, sizeof(_sockLast) - 1);
        _sockLast[sizeof(_sockLast) - 1] = '\0';
        _sockLogMs = now;
    }

    // Losing / regaining the web listening socket: one line each way.
    // While a page is being served the listening socket briefly
    // becomes the client connection, so a single sample without one
    // is normal; only report it when it lasts 3 consecutive samples.
    static uint8_t missing = 0;
    if (webListening) {
        if (_webListenLost)
            traceLog().logf(TraceLevel::WARNING, TraceSource::WEB,
                            "web port %u listening again", _port);
        _webListenLost = false;
        missing = 0;
    } else if (!_webListenLost && ++missing >= 3) {
        _webListenLost = true;
        traceLog().logf(TraceLevel::WARNING, TraceSource::WEB,
                        "NO socket listening on web port %u (%u/%u sockets used)",
                        _port, used, (unsigned)MAX_SOCK_NUM);
    }
}

// ─────────────────────────────────────────────────────────────
//  Client handling
// ─────────────────────────────────────────────────────────────

// ─────────────────────────────────────────────────────────────
//  _handleClient() — parse one HTTP request and route it
//
//  Parses the request via _parseRequest(); if parsing failed or the
//  request was otherwise invalid, replies with a 404 and returns.
//
//  For GET requests: serves the stylesheet, the JSON status endpoint,
//  or the main page (extracting the `?p=` query parameter to select
//  which panel to render, defaulting to "status" — the read-only
//  start page — if none was given). Any other GET path is redirected to "/".
//
//  For POST requests: dispatches to the matching action based on
//  path —
//    /config          → save submitted form values via _handleConfigPost()
//    /reset           → reset every parameter to its registered default
//                        and commit to flash, then redirect back to "/"
//    /fabriek         → factory reset: reads the raw request body itself
//                        (rather than going through the already-parsed
//                        HttpRequest) looking for the confirmation
//                        checkbox ("bevestig=1"); if present, resets all
//                        parameters, clears every turnout's known/state,
//                        clears the loco repository, and clears the
//                        RS-Bus cache — then redirects back to the
//                        factory-reset panel regardless of whether the
//                        checkbox was actually present, so the user sees
//                        the same panel either way
//    /clear/turnouts  → clears all turnout known/state flags and
//                        persists the (now-empty) accessory table
//    /clear/locos     → clears the loco repository
//    /clear/feedback  → clears the RS-Bus feedback cache
//  Any other POST path, or any method other than GET/POST, falls
//  through to a 404 response.
// ─────────────────────────────────────────────────────────────
void Webserver::_handleClient(EthernetClient& client) {
    HttpRequest req;
    if (!_parseRequest(client, req) || !req.valid) {
        traceLog().logf(TraceLevel::WARNING, TraceSource::WEB, "malformed request, sending 404");
        _handle404(client);
        return;
    }
    traceLog().logf(TraceLevel::DEBUG, TraceSource::WEB, "%s %s", req.method, req.path);

    if (strcmp(req.method, "GET") == 0) {
        if (_pathEquals(req.path, "/style.css")) { _handleCss(client); return; }
        if (_pathEquals(req.path, "/status"))    { _handleStatus(client); return; }
        if (_pathEquals(req.path, "/")) {
            // Read the ?p= parameter to select the panel; without one
            // the site opens on the read-only Status panel.
            char panel[32] = "status";
            const char* pp = strstr(req.path, "p=");
            if (pp) {
                pp += 2;
                uint8_t pi = 0;
                while (*pp && *pp != '&' && *pp != ' ' && pi < 31)
                    panel[pi++] = *pp++;
                panel[pi] = 0;
            }
            _handleRoot(client, panel);
            return;
        }
        _sendRedirect(client, "/");
        return;
    }
    if (strcmp(req.method, "POST") == 0) {
        if (_pathEquals(req.path, "/config")) {
            _handleConfigPost(client, req); return;
        }
        if (_pathEquals(req.path, "/reset")) {
            eepromStore().resetToDefaults();
            eepromStore().commit();
            _sendRedirect(client, "/");
            return;
        }
        if (_pathEquals(req.path, "/reboot")) {
            // Plain hardware reboot — no settings/data are touched.
            // Reuses the exact same mechanism as
            // XpressNetHandler::handleReset() (the 0x21/0x24 XpressNet
            // reset command): sets gResetRequested, which makes core0
            // stop feeding the watchdog, so the watchdog itself
            // triggers the actual hardware reset shortly after (see
            // LZ210.ino's loop() and its comment on gResetRequested).
            // Doesn't call the XpressNet-specific broadcastPowerOff()
            // (a private XpressNetHandler member, not reachable from
            // here) — setting trackPowerOff below already reflects
            // the power-off in internal state and stops DCC output.
            gCentrale.emergencyStop  = false;
            gCentrale.trackPowerOff  = true;
            gCentrale.progModeActive = false;
            Serial2.println("REBOOT: web interface requested restart...");
            Serial2.flush();
            extern volatile bool gResetRequested;
            gResetRequested = true;
            _sendRedirect(client, "/?p=systeem");
            return;
        }
        if (_pathEquals(req.path, "/fabriek")) {
            // Look for the confirmation checkbox in the body
            char body[64] = {};
            uint8_t bi = 0;
            while (client.available() && bi < sizeof(body)-1)
                body[bi++] = client.read();
            if (strstr(body, "bevestig=1")) {
                eepromStore().resetToDefaults();
                eepromStore().commit();
                for (uint16_t i = 0; i < MAX_ACCESSORIES; i++) {
                    gAccessories[i].known = false;
                    gAccessories[i].state = 0;
                }
                locoRepo().clearAll();
                gRsBusHal.clearAll();
            }
            _sendRedirect(client, "/?p=fabriek");
            return;
        }
        if (_pathEquals(req.path, "/clear/turnouts")) {
            for (uint16_t i = 0; i < MAX_ACCESSORIES; i++) {
                gAccessories[i].known = false;
                gAccessories[i].state = 0;
            }
            // No longer persisted to flash — see xpressnet_handler.cpp's
            // own comment on removing saveAccessories() entirely.
            _sendRedirect(client, "/?p=turnouts");
            return;
        }
        if (_pathEquals(req.path, "/clear/locos")) {
            locoRepo().clearAll();
            _sendRedirect(client, "/?p=locos");
            return;
        }
        if (_pathEquals(req.path, "/clear/feedback")) {
            gRsBusHal.clearAll();
            _sendRedirect(client, "/?p=feedback");
            return;
        }
        if (_pathEquals(req.path, "/clear/hfaults")) {
            // Resets all three bridges' nFAULT counters and the guards'
            // statistics — purely in-RAM, so this is the only way to
            // zero them short of a reboot.
            gDccHal.resetHBridgeFaultCounts();
            _sendRedirect(client, "/?p=dcchal");
            return;
        }
        if (_pathEquals(req.path, "/bridge")) {
            // One H-bridge on/off by hand (DCC = 0, booster bridge CDE + LocoNet = 2). Goes to
            // DccHal (core0) through the CommandBus.
            const char* bp = strstr(req.body, "b=");
            const char* op = strstr(req.body, "on=");
            if (bp && op) {
                Command cmd{};
                cmd.type     = CmdType::BRIDGE_SET;
                cmd.sourceId = ModuleId::WEBSERVER;
                cmd.address  = (uint16_t)atoi(bp + 2);
                cmd.active   = atoi(op + 3) != 0;
                if (cmd.address == 0 || cmd.address == 2)
                    CommandBus::instance().dispatch(cmd);
            }
            _sendRedirect(client, "/?p=dcchal");
            return;
        }
        if (_pathEquals(req.path, "/loconet/dispatch")) {
            // Not an EepromStore parameter (a one-off action, not a
            // persisted setting), so parsed directly here rather than
            // via _parseFormBody() — same pattern as the "_p=" field
            // is already parsed out of req.body elsewhere in this file.
            uint16_t addr = 0;
            const char* ap = strstr(req.body, "addr=");
            if (ap) addr = (uint16_t)atoi(ap + 5);
            if (addr > 0) gLocoNet.slotServer().dispatchByAddress(addr);
            _sendRedirect(client, "/?p=loconet");
            return;
        }
    }
    _handle404(client);
}

// ─────────────────────────────────────────────────────────────
//  _parseRequest() — read and parse one HTTP request from the socket
//
//  Waits up to 1000ms for the first byte of data to arrive; returns
//  false (leaving req.valid false) if nothing arrives in that time.
//
//  Reads the request line (up to 127 characters, stripping the
//  trailing \r\n) and splits it on spaces into the method and path
//  (the HTTP version token after the second space is discarded).
//  Returns false if either space separator is missing (malformed
//  request line).
//
//  Reads and discards every subsequent header line until an empty
//  line is reached (marking the end of the headers), specifically
//  watching for a "Content-Length:" header to determine how large the
//  request body will be.
//
//  If a Content-Length was found and it fits within WEB_MAX_REQ_SIZE,
//  reads exactly that many bytes into req.body (waiting up to a
//  further 1000ms total for all of them to arrive), recording the
//  actual number of bytes read in req.bodyLen. A Content-Length of 0,
//  or one that would not fit in the fixed-size body buffer, simply
//  results in an empty body being used, without treating that as a
//  parse error.
//
//  Marks the request valid and returns true once the method and path
//  have been successfully parsed, regardless of whether a body was
//  present.
// ─────────────────────────────────────────────────────────────
// ─────────────────────────────────────────────────────────────
//  _readLine() — see webserver.h for why this exists (client.available()
//  going momentarily false mid-request must not be read as "no more
//  data coming"). Waits for more bytes whenever available() is false,
//  up to deadlineMs; gives up and returns -1 only once that absolute
//  deadline has passed with no complete line received.
// ─────────────────────────────────────────────────────────────
int16_t Webserver::_readLine(EthernetClient& client, char* buf, uint8_t maxLen, uint32_t deadlineMs) {
    uint8_t i = 0;
    while (true) {
        if (!client.available()) {
            if (millis() >= deadlineMs) return -1;
            delay(1);
            continue;
        }
        char c = client.read();
        if (c == '\n') break;
        if (c != '\r' && i < (uint8_t)(maxLen - 1)) buf[i++] = c;
    }
    buf[i] = 0;
    return (int16_t)i;
}

bool Webserver::_parseRequest(EthernetClient& client, HttpRequest& req) {
    memset(&req, 0, sizeof(req));
    req.valid = false;

    // Wait up to 1000ms for data
    uint32_t t0 = millis();
    while (!client.available() && millis() - t0 < 1000) delay(1);
    if (!client.available()) return false;

    uint32_t deadline = millis() + 1000;  // shared across the whole request-line + headers phase

    // Read the first line: METHOD PATH HTTP/1.x
    char line[128];
    if (_readLine(client, line, sizeof(line), deadline) < 0) return false;

    // Parse method and path
    char* sp1 = strchr(line, ' ');
    if (!sp1) return false;
    *sp1 = 0;
    strncpy(req.method, line, 7);

    char* sp2 = strchr(sp1 + 1, ' ');
    if (!sp2) return false;
    *sp2 = 0;
    strncpy(req.path, sp1 + 1, 63);

    // Skip headers, looking for Content-Length
    uint16_t contentLength = 0;
    while (true) {
        int16_t li = _readLine(client, line, sizeof(line), deadline);
        if (li <= 0) break;  // -1 (deadline) or 0 (blank line = end of headers)
        if (strncmp(line, "Content-Length:", 15) == 0)
            contentLength = (uint16_t)atoi(line + 16);
    }

    // Read the body
    if (contentLength > 0 && contentLength < WEB_MAX_REQ_SIZE) {
        uint16_t read = 0;
        t0 = millis();
        while (read < contentLength && millis() - t0 < 1000) {
            if (client.available())
                req.body[read++] = client.read();
        }
        req.bodyLen = read;
        // Explicit null terminator — the "contentLength < WEB_MAX_REQ_SIZE"
        // check above guarantees at least one byte of headroom for it.
        // Needed for strstr(req.body, ...) (used both here for "_p=" and
        // by the /loconet/dispatch route for "addr=") to never read past
        // the genuinely-received data into whatever stack garbage happens
        // to follow it.
        req.body[read] = 0;
    }

    req.valid = true;
    return true;
}

// ─────────────────────────────────────────────────────────────
//  Route handlers
// ─────────────────────────────────────────────────────────────

// ─────────────────────────────────────────────────────────────
//  _navItem() — sidebar navigation link helper
//
//  Renders one `<a>` link pointing at `/?p=<id>`, adding the "on"
//  CSS class if this item's id matches the currently active panel
//  (so the stylesheet can highlight it), with `label` as the link's
//  visible text.
// ─────────────────────────────────────────────────────────────
void Webserver::_navItem(EthernetClient& c, const char* id,
                          const char* label, const char* active) {
    c.print(F("<a class='s"));
    if (strcmp(id, active) == 0) c.print(F(" on"));
    c.print(F("' href='/?p="));
    c.print(id); c.print(F("'>"));
    c.print(label); c.print(F("</a>"));
}

// ─────────────────────────────────────────────────────────────
//  _printField() — print one configuration input field
//
//  Looks up the parameter definition for `key`; does nothing if it
//  is not registered. Prints the field's `<label>` (using the
//  caller-supplied, already human-readable text).
//
//  For ENUM parameters, renders a `<select>` populated from the
//  parameter's enumOpts array, marking whichever option matches the
//  parameter's current value as selected.
//
//  For BOOL parameters, renders a fixed two-option `<select>` (value
//  '1'/'0'), with the currently active option pre-selected.
//
//  For UINT8/UINT16/UINT32/STRING parameters, formats the current
//  value into a temporary buffer and renders it as a plain `<input
//  type='text'>`, with maxlength set to the parameter's registered
//  string size (for STRING) or a fixed 10 characters (for the numeric
//  types) to keep the field from accepting absurdly long input.
//  Unknown/unhandled parameter types are silently skipped (return
//  with nothing rendered beyond the label).
// ─────────────────────────────────────────────────────────────
// _printEscaped() — see webserver.h for why this exists (a STRING
// EEPROM value containing a quote/angle-bracket could otherwise break
// the surrounding HTML). Escapes one character at a time rather than
// building an escaped copy first, so there's no fixed-size buffer to
// overflow regardless of how long s is.
void Webserver::_printEscaped(EthernetClient& c, const char* s) {
    for (; *s; s++) {
        switch (*s) {
            case '&':  c.print(F("&amp;"));  break;
            case '\'': c.print(F("&#39;"));  break;
            case '<':  c.print(F("&lt;"));   break;
            case '>':  c.print(F("&gt;"));   break;
            default:   c.print(*s);          break;
        }
    }
}

void Webserver::_printField(EthernetClient& c, const char* key,
                             const char* label) {
    const ParamDef* p = eepromStore().findParam(key);
    if (!p) return;
    c.print(F("<label>")); c.print(label); c.print(F("</label>"));
    char val[64] = {};
    switch (p->type) {
        case ParamType::ENUM:
            c.print(F("<select name='")); c.print(key); c.print(F("'>"));
            for (uint8_t j = 0; p->enumOpts && p->enumOpts[j]; j++) {
                c.print(F("<option value='")); c.print(j); c.print(F("'"));
                if (p->value.u8 == j) c.print(F(" selected"));
                c.print(F(">")); c.print(p->enumOpts[j]);
                c.print(F("</option>"));
            }
            c.print(F("</select>")); return;
        case ParamType::BOOL:
            c.print(F("<select name='")); c.print(key); c.print(F("'>"));
            c.print(F("<option value='1'")); if (p->value.b) c.print(F(" selected"));
            c.print(F(">On</option><option value='0'"));
            if (!p->value.b) c.print(F(" selected"));
            c.print(F(">Off</option></select>")); return;
        case ParamType::UINT8:  snprintf(val,sizeof(val),"%u",p->value.u8);  break;
        case ParamType::UINT16: snprintf(val,sizeof(val),"%u",p->value.u16); break;
        case ParamType::UINT32: snprintf(val,sizeof(val),"%lu",p->value.u32);break;
        case ParamType::STRING:
            c.print(F("<input type='text' name='")); c.print(key);
            c.print(F("' value='"));
            _printEscaped(c, (const char*)p->value.bytes);
            c.print(F("' maxlength='")); c.print(p->size - 1); c.print(F("'>"));
            return;
        default: return;
    }
    c.print(F("<input type='text' name='")); c.print(key);
    c.print(F("' value='")); c.print(val);
    c.print(F("' maxlength='10'>"));
}

// ─────────────────────────────────────────────────────────────
//  _autoRefresh() — see webserver.h for the full reasoning behind
//  a plain setTimeout(reload) instead of <meta http-equiv='refresh'>.
//  seconds==0 disables (prints nothing).
// ─────────────────────────────────────────────────────────────
void Webserver::_autoRefresh(EthernetClient& c, uint16_t seconds) {
    if (seconds == 0) return;
    c.print(F("<script>setTimeout(()=>location.reload(),"));
    c.print((uint32_t)seconds * 1000UL);
    c.print(F(");</script>"));
}

// ─────────────────────────────────────────────────────────────
//  Root handler — one page with all panels and the sidebar
// ─────────────────────────────────────────────────────────────
// ─────────────────────────────────────────────────────────────
//  CSS endpoint — /style.css
//
//  Serves the entire stylesheet as a series of print() calls (kept as
//  plain CSS text — class/id names are identifiers, not user-facing
//  text, so they are unchanged from the original).
// ─────────────────────────────────────────────────────────────
void Webserver::_handleCss(EthernetClient& c) {
    _sendHeader(c, 200, "text/css");
    c.print(F("body{margin:0;font-family:'Courier New',monospace;background:#0d0f12;color:#c8cdd5}"));
    c.print(F("*{box-sizing:border-box}"));
    c.print(F("#hdr{background:#111418;border-bottom:2px solid #f5820a;padding:0 20px;"));
    c.print(F("height:48px;display:flex;align-items:center;justify-content:space-between}"));
    c.print(F("#hdr h1{font-size:1rem;font-weight:700;letter-spacing:.12em;color:#f5820a;"));
    c.print(F("text-transform:uppercase;margin:0}#hdr .v{font-size:.6rem;color:#445}"));
    c.print(F("#wr{display:flex;height:calc(100vh - 48px)}"));
    c.print(F("#sb{width:190px;background:#111418;border-right:1px solid #1e2229;"));
    c.print(F("padding:8px 0;flex-shrink:0;overflow-y:auto}"));
    c.print(F("a.s{display:block;padding:6px 12px 6px 22px;font-size:.74rem;"));
    c.print(F("color:#8892a0;text-decoration:none;border-left:3px solid transparent}"));
    c.print(F(".ns{padding:7px 12px 1px;font-size:.58rem;color:#f5820a;"));
    c.print(F("letter-spacing:.12em;text-transform:uppercase;font-weight:700}"));
    c.print(F("a.s:hover{color:#c8cdd5;background:#1a1e25}"));
    c.print(F("a.s.on{color:#f5820a;background:#1a1e25;border-left-color:#f5820a}"));
    c.print(F("#ct{flex:1;padding:20px 24px;overflow-y:auto}"));
    c.print(F("h2{font-size:.85rem;color:#f5820a;letter-spacing:.08em;text-transform:uppercase;"));
    c.print(F("margin:0 0 16px;border-bottom:1px solid #1e2229;padding-bottom:7px}"));
    c.print(F("label{display:block;font-size:.68rem;color:#7a8490;margin-bottom:2px}"));
    c.print(F("input,select{width:100%;background:#0d0f12;border:1px solid #2a2f38;"));
    c.print(F("color:#c8cdd5;padding:6px 8px;font-family:'Courier New',monospace;"));
    c.print(F("font-size:.74rem;border-radius:2px;margin-bottom:9px}"));
    c.print(F("input:focus,select:focus{outline:none;border-color:#f5820a}"));
    c.print(F(".btn{background:#f5820a;color:#0d0f12;border:none;padding:6px 14px;"));
    c.print(F("font-family:'Courier New',monospace;font-size:.74rem;font-weight:700;"));
    c.print(F("cursor:pointer;border-radius:2px;margin-right:5px}.btn:hover{background:#ffa040}"));
    c.print(F(".bs{background:transparent;color:#7a8490;border:1px solid #2a2f38}"));
    c.print(F(".bs:hover{border-color:#f5820a;color:#f5820a}"));
    c.print(F("table{width:100%;border-collapse:collapse;font-size:.72rem}"));
    c.print(F("th{background:#1a1e25;color:#f5820a;padding:6px 9px;text-align:left;"));
    c.print(F("font-weight:700;border-bottom:2px solid #f5820a33}"));
    c.print(F("td{padding:5px 9px;border-bottom:1px solid #1a1e25}"));
    c.print(F("tr:hover td{background:#111418}.on{color:#2ecc71}.nb{color:#556}"));
    c.print(F(".err{color:#e74c3c;font-weight:700}"));
    c.print(F("fieldset{border:1px solid #1e2229;border-radius:2px;padding:11px 13px;margin-bottom:11px}"));
    c.print(F("legend{font-size:.64rem;color:#f5820a;letter-spacing:.1em;"));
    c.print(F("text-transform:uppercase;padding:0 5px}.row{display:flex;gap:12px}.col{flex:1}"));
}

// ─────────────────────────────────────────────────────────────
//  Sidebar helper — writes the full navigation bar
//
//  Renders three grouped sections (Systeem/System, Configuratie/
//  Configuration, Tabellen/Tables), each with a small uppercase
//  section header followed by its _navItem() links. Panel id strings
//  ("fabriek", "systeem", "lenzlan", ...) are internal routing
//  identifiers used elsewhere for the ?p= query parameter and the
//  strcmp() dispatch in _handleRoot() — left unchanged; only the
//  human-readable link labels are translated.
// ─────────────────────────────────────────────────────────────
void Webserver::_buildSidebar(EthernetClient& c, const char* active) {
    c.print(F("<div class='ns'>Status</div>"));
    _navItem(c, "status",   "Status",       active);
    c.print(F("<div class='ns'>System</div>"));
    _navItem(c, "fabriek",  "Factory Reset",active);
    _navItem(c, "systeem",  "System",       active);
    _navItem(c, "usbserial","USB / Serial", active);
    _navItem(c, "internet", "Internet",     active);
    _navItem(c, "lenzlan",  "LenzLAN",      active);
    _navItem(c, "lntcp",    "LocoNet-over-TCP", active);
    _navItem(c, "z21",      "Z21",          active);
    _navItem(c, "webif",    "Web Interface",active);
    _navItem(c, "tracelog", "Debug Log",    active);
    c.print(F("<div class='ns'>Configuration</div>"));
    _navItem(c, "dcchal",   "DCC HAL",      active);
    _navItem(c, "power",    "Power rails",  active);
    _navItem(c, "rs485",    "RS485",        active);
    _navItem(c, "rsbus",    "RS-Bus HAL",   active);
    _navItem(c, "xpressnet","XpressNet",    active);
    _navItem(c, "lnbus",    "LocoNet",      active);
    c.print(F("<div class='ns'>Tables</div>"));
    _navItem(c, "locos",    "Locomotives",  active);
    _navItem(c, "loconet",  "LocoNet Slots",active);
    _navItem(c, "turnouts", "Turnouts",     active);
    _navItem(c, "feedback", "Feedback",     active);
}

// ─────────────────────────────────────────────────────────────
//  Shell open — header + sidebar (shared by all panels)
// ─────────────────────────────────────────────────────────────
void Webserver::_shellOpen(EthernetClient& c, const char* active,
                            const char* title) {
    _sendHeader(c, 200, "text/html");
    c.print(F("<!DOCTYPE html><html><head><meta charset='utf-8'>"
              "<title>TMC - "));
    c.print(title);
    c.print(F("</title>"
              "<link rel='stylesheet' href='/style.css'>"
              "</head><body>"
              "<div id='hdr'>"
              "<h1>&#9650; TMC Command Station</h1>"
              "<span class='v'>RP2350 DCC v2.0</span>"
              "</div>"
              "<div id='wr'>"
              "<nav id='sb'>"));
    _buildSidebar(c, active);
    c.print(F("</nav><div id='ct'>"));
}

// _shellClose() — closes the div/div/body/html tags opened by
// _shellOpen(), completing the page.
void Webserver::_shellClose(EthernetClient& c) {
    c.print(F("</div></div></body></html>"));
}

// ─────────────────────────────────────────────────────────────
//  Root — dispatches to the right panel based on ?p=
//
//  Compares `panel` against every known panel id and calls the
//  matching handler; falls back to _panelStatus() (the read-only
//  status overview, also the start page) if the id does not match
//  anything recognised, or if the query parameter was absent entirely.
// ─────────────────────────────────────────────────────────────
void Webserver::_handleRoot(EthernetClient& c, const char* panel) {
    if (strcmp(panel, "internet") == 0) { _panelInternet(c);  return; }
    if (strcmp(panel, "systeem")  == 0) { _panelSysteem(c);   return; }
    if (strcmp(panel, "usbserial") == 0) { _panelUsbSerial(c); return; }
    if (strcmp(panel, "lenzlan")  == 0) { _panelLenzLan(c);  return; }
    if (strcmp(panel, "lntcp")    == 0) { _panelLnTcp(c);    return; }
    if (strcmp(panel, "z21")      == 0) { _panelZ21(c);      return; }
    if (strcmp(panel, "webif")    == 0) { _panelWebIf(c);    return; }
    if (strcmp(panel, "tracelog") == 0) { _panelTraceLog(c); return; }
    if (strcmp(panel, "dcchal")   == 0) { _panelDccHal(c);   return; }
    if (strcmp(panel, "power")    == 0) { _panelPower(c);    return; }
    if (strcmp(panel, "rs485")    == 0) { _panelRs485(c);    return; }
    if (strcmp(panel, "rsbus")    == 0) { _panelRsBus(c);    return; }
    if (strcmp(panel, "xpressnet") == 0) { _panelXpressNet(c); return; }
    if (strcmp(panel, "lnbus")    == 0) { _panelLnBus(c);    return; }
    if (strcmp(panel, "fabriek")    == 0) { _panelFabriek(c);   return; }
    if (strcmp(panel, "locos")    == 0) { _panelLocos(c);    return; }
    if (strcmp(panel, "loconet")  == 0) { _panelLoconet(c);  return; }
    if (strcmp(panel, "turnouts") == 0) { _panelTurnouts(c); return; }
    if (strcmp(panel, "feedback") == 0) { _panelFeedback(c); return; }
    _panelStatus(c);  // default / start page
}

// ─────────────────────────────────────────────────────────────
//  Panel: Status — read-only overview, the start page
//
//  Display only: no form, nothing can be changed here. Shows
//    - the command station itself (software version, hardware
//      revision, uptime) — moved here from the System panel;
//    - the Ethernet interface as it ACTUALLY runs now (read back from
//      the W5500 via the Ethernet library, not the stored settings on
//      the Internet panel): link, MAC, IP, netmask, gateway, DNS, and
//      whether the address came from DHCP;
//    - the connected network clients per protocol (LenzLAN,
//      LocoNet-over-TCP, Z21);
//    - the W5500's 8 hardware sockets: state, local port, what the
//      port is used for, and the remote end of a TCP connection.
//
//  Everything here runs on core1, the only core that touches the
//  W5500 — same reasoning as _logSockets().
// ─────────────────────────────────────────────────────────────
extern bool gEthernetUsesDhcp;   // LZ210.ino, set in setup1()
extern bool gMdnsRunning;        // LZ210.ino, set in setup1() / _netReopen()
void lz210ChipMac(uint8_t out[6]); // LZ210.ino — this board's derived MAC

// Prints a 6-byte MAC address as AA:BB:CC:DD:EE:FF.
static void _printMac(EthernetClient& c, const uint8_t m[6]) {
    char buf[18];
    snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X",
             m[0], m[1], m[2], m[3], m[4], m[5]);
    c.print(buf);
}

// LocoNet transmit state (SlotServer::transmit()), one line, for the
// Status and LocoNet pages.
static void _printLnTx(EthernetClient& c) {
    const SlotServer& ss = gLocoNet.slotServer();
    char buf[80];
    if (!ss.txFailing()) {
        c.print(F("<span class='on'>ok</span>"));
    } else {
        c.print(F("<span class='err'>no echo &mdash; LocoNet bus power/jumper?</span>"));
        snprintf(buf, sizeof(buf), " (failing for %lu s, %lu message(s) not sent)",
                 (unsigned long)((millis() - ss.txFailSinceMs()) / 1000),
                 (unsigned long)ss.txFailRun());
        c.print(buf);
    }
    if (ss.txFailTotal()) {
        snprintf(buf, sizeof(buf), "; %lu not sent since start-up",
                 (unsigned long)ss.txFailTotal());
        c.print(buf);
    }
}

// Readable text for a W5500 socket status register value (Sn_SR).
const __FlashStringHelper* Webserver::_sockStateName(uint8_t sr) {
    switch (sr) {
        case 0x00: return F("free");
        case 0x13: return F("init");
        case 0x14: return F("listening");
        case 0x15: return F("SYN sent");
        case 0x16: return F("SYN received");
        case 0x17: return F("connected");
        case 0x18: return F("FIN wait");
        case 0x1A: return F("closing");
        case 0x1B: return F("TIME wait");
        case 0x1C: return F("close wait");
        case 0x1D: return F("last ACK");
        case 0x22: return F("UDP");
        default:   return nullptr;   // unknown: caller shows the raw value
    }
}

// What a local port is used for, from the ports the modules were
// configured with (same EEPROM keys and defaults as their begin()).
const __FlashStringHelper* Webserver::_portService(uint16_t port, bool udp) {
    if (udp) {
        if (port == eepromStore().getUint16("z21.port", CFG_Z21_PORT)) return F("Z21");
        if (port == 5353) return F("mDNS");
        if (port == 68)   return F("DHCP client");
        return F("UDP (other)");
    }
    if (port == _port)                                         return F("Web interface");
    if (port == eepromStore().getUint16("lenz.port", CFG_LENZ_PORT))    return F("LenzLAN");
    if (port == eepromStore().getUint16("lntcp.port", CFG_LNTCP_PORT))
                                                               return F("LocoNet-over-TCP");
    if (port == eepromStore().getUint16("debug.tcp_log_port", CFG_DEBUG_TCP_LOG_PORT))
                                                               return F("Debug log (TCP)");
    return F("TCP (other)");
}

void Webserver::_panelStatus(EthernetClient& c) {
    _shellOpen(c, "status", "Status");
    c.print(F("<h2>Status</h2>"));

    // ── Command station ──────────────────────────────────────
    uint32_t up = millis() / 1000;
    c.print(F("<fieldset><legend>Command station</legend><table>"
              "<tr><td>Software version</td><td>LZ210 v"));
    c.print(LZ210_FW_VERSION_STR);
    c.print(F("</td></tr><tr><td>Hardware revision</td><td>v"));
    c.print(LZ210_HW_REVISION);
    c.print(F("</td></tr><tr><td>Uptime</td><td>"));
    {
        char buf[24];
        snprintf(buf, sizeof(buf), "%lud %02lu:%02lu:%02lu",
                 (unsigned long)(up / 86400), (unsigned long)((up / 3600) % 24),
                 (unsigned long)((up / 60) % 60), (unsigned long)(up % 60));
        c.print(buf);
    }
    c.print(F("</td></tr><tr><td>LocoNet transmit</td><td>"));
    _printLnTx(c);
    c.print(F("</td></tr></table></fieldset>"));

    // ── Ethernet interface (actual, not the stored settings) ─
    uint8_t mac[6];
    Ethernet.MACAddress(mac);
    EthernetLinkStatus link = Ethernet.linkStatus();
    c.print(F("<fieldset><legend>Ethernet interface</legend><table>"
              "<tr><td>Link</td><td>"));
    c.print(link == LinkON  ? F("<span class='on'>up</span>") :
            link == LinkOFF ? F("<span class='err'>down</span>") : F("unknown"));
    c.print(F("</td></tr><tr><td>MAC address</td><td>"));
    _printMac(c, mac);
    c.print(F("</td></tr><tr><td>IP address</td><td>"));
    c.print(Ethernet.localIP());
    c.print(F("</td></tr><tr><td>Netmask</td><td>"));
    c.print(Ethernet.subnetMask());
    c.print(F("</td></tr><tr><td>Gateway</td><td>"));
    c.print(Ethernet.gatewayIP());
    c.print(F("</td></tr><tr><td>DNS server</td><td>"));
    c.print(Ethernet.dnsServerIP());
    c.print(F("</td></tr><tr><td>Address obtained via</td><td>"));
    if (gEthernetUsesDhcp)                          c.print(F("DHCP"));
    else if (eepromStore().getBool("net.dhcp", CFG_NET_DHCP)) c.print(F("static (DHCP failed at startup)"));
    else                                            c.print(F("static (DHCP off)"));
    c.print(F("</td></tr><tr><td>mDNS name</td><td>"));
    {
        const char* hn = eepromStore().getString("net.hostname", CFG_NET_HOSTNAME);
        if (!hn || !hn[0]) hn = "tmc-centrale";
        _printEscaped(c, hn);
    }
    c.print(F(".local"));
    if (!gMdnsRunning) c.print(F(" <span class='err'>(not running)</span>"));
    c.print(F("</td></tr></table>"
              "<p class='hint'>Values as the network chip uses them right now. "
              "To change them, see the Internet page (takes effect after a "
              "restart).</p></fieldset>"));

    // ── Connected clients, per protocol ──────────────────────
    uint32_t now = millis();
    bool any = false;
    c.print(F("<fieldset><legend>Connected clients</legend><table>"
              "<tr><th>Service</th><th>IP</th><th>Port</th><th>Activity</th></tr>"));
    for (uint8_t i = 0; i < LENZ_LAN_MAX_CLIENTS; i++) {
        const LenzClient& cl = gLenzLan.clientAt(i);
        if (!cl.active) continue;
        any = true;
        c.print(F("<tr><td>LenzLAN</td><td>")); c.print(cl.ip);
        c.print(F("</td><td>")); c.print(cl.port);
        c.print(F("</td><td>last seen ")); c.print((now - cl.lastActMs) / 1000);
        c.print(F(" s ago"));
        if (cl.progMode) c.print(F(", prog mode"));
        c.print(F("</td></tr>"));
    }
    for (uint8_t i = 0; i < LN_TCP_MAX_CLIENTS; i++) {
        const LnTcpClient& cl = gLnTcp.clientAt(i);
        if (!cl.active) continue;
        any = true;
        c.print(F("<tr><td>LocoNet-over-TCP</td><td>")); c.print(cl.ip);
        c.print(F("</td><td>")); c.print(cl.port);
        c.print(F("</td><td>connected ")); c.print((now - cl.connectedMs) / 1000);
        c.print(F(" s, "));
        c.print(cl.protocol == LnTcpProtocol::RAW   ? F("RAW")   :
                cl.protocol == LnTcpProtocol::ASCII ? F("ASCII") : F("protocol unknown"));
        c.print(F("</td></tr>"));
    }
    for (uint8_t i = 0; i < Z21_MAX_CLIENTS; i++) {
        const Z21Client& cl = gZ21Lan.clientAt(i);
        if (!cl.active) continue;
        any = true;
        c.print(F("<tr><td>Z21 (UDP)</td><td>")); c.print(cl.ip);
        c.print(F("</td><td>")); c.print(cl.port);
        c.print(F("</td><td>last seen ")); c.print((now - cl.lastSeenMs) / 1000);
        c.print(F(" s ago</td></tr>"));
    }
    if (!any) c.print(F("<tr><td colspan='4'>None</td></tr>"));
    c.print(F("</table></fieldset>"));

    // ── W5500 hardware sockets ───────────────────────────────
    uint8_t used = 0;
    c.print(F("<fieldset><legend>Network sockets</legend><table>"
              "<tr><th>#</th><th>State</th><th>Local port</th>"
              "<th>Used for</th><th>Remote</th></tr>"));
    for (uint8_t s = 0; s < MAX_SOCK_NUM; s++) {
#ifdef SPI_ETHERNET_SETTINGS
        SPI.beginTransaction(SPI_ETHERNET_SETTINGS);
#endif
        uint8_t  sr    = W5100.readSnSR(s);
        uint16_t port  = W5100.readSnPORT(s);
        uint8_t  rip[4] = {0, 0, 0, 0};
        uint16_t rport = 0;
        bool tcpPeer = (sr >= 0x15 && sr <= 0x1D);   // SYN .. LAST_ACK: has a remote end
        if (tcpPeer) {
            W5100.readSnDIPR(s, rip);
            rport = W5100.readSnDPORT(s);
        }
#ifdef SPI_ETHERNET_SETTINGS
        SPI.endTransaction();
#endif
        if (sr != 0x00) used++;
        c.print(F("<tr><td>")); c.print(s);
        c.print(F("</td><td"));
        if (sr == 0x00) c.print(F(" class='nb'"));
        else if (sr == 0x17) c.print(F(" class='on'"));
        c.print(F(">"));
        const __FlashStringHelper* st = _sockStateName(sr);
        if (st) c.print(st);
        else { char hx[8]; snprintf(hx, sizeof(hx), "? %02X", sr); c.print(hx); }
        c.print(F("</td><td>"));
        if (sr != 0x00) c.print(port);
        c.print(F("</td><td>"));
        if (sr != 0x00) c.print(_portService(port, sr == 0x22));
        c.print(F("</td><td>"));
        if (tcpPeer) {
            c.print(IPAddress(rip[0], rip[1], rip[2], rip[3]));
            c.print(F(":")); c.print(rport);
        }
        c.print(F("</td></tr>"));
    }
    c.print(F("</table><p class='hint'>"));
    c.print(used); c.print(F(" of ")); c.print((unsigned)MAX_SOCK_NUM);
    c.print(F(" sockets in use, "));
    c.print((unsigned)MAX_SOCK_NUM - used);
    c.print(F(" free. The socket that serves this page shows as a "
              "connection on the web port; while it does, that port has no "
              "listening socket.</p></fieldset>"));

    _autoRefresh(c, eepromStore().getUint16("web.refresh_sec", CFG_WEB_REFRESH_SEC));
    _shellClose(c);
}

// ─────────────────────────────────────────────────────────────
//  Panel: System — general command-station settings
// ─────────────────────────────────────────────────────────────
// Short display string for a CmdType value, used in _panelSysteem()'s
// CommandBus drop log.
const __FlashStringHelper* Webserver::_cmdTypeName(CmdType t) {
    switch (t) {
        case CmdType::LOCO_SPEED:     return F("Loco speed");
        case CmdType::LOCO_FUNCTION:  return F("Loco function");
        case CmdType::LOCO_ESTOP:     return F("Loco e-stop");
        case CmdType::ACCESSORY_SET:  return F("Accessory");
        case CmdType::POWER_ON:       return F("Power on");
        case CmdType::POWER_OFF:      return F("Power off");
        case CmdType::EMERGENCY_STOP: return F("Emergency stop");
        case CmdType::CV_READ:        return F("CV read");
        case CmdType::CV_WRITE:       return F("CV write");
        case CmdType::POM_WRITE:      return F("POM write");
        case CmdType::POM_READ:       return F("POM read");
        case CmdType::LN_DISPATCH:    return F("LocoNet dispatch");
        default:                      return F("?");
    }
}

void Webserver::_panelSysteem(EthernetClient& c) {
    _shellOpen(c, "systeem", "System");
    c.print(F("<h2>System</h2>"));
    // Software version / hardware revision moved to the Status panel.
    c.print(F("<form method='POST' action='/config'>"
              "<input type='hidden' name='_p' value='systeem'>"));
    c.print(F("<fieldset><legend>Turnout wiring</legend>"
              "<p class='hint'>Whether a straight/thrown command results in a "
              "physical turnout going straight or diverging is entirely "
              "wiring-dependent per RCN-213/the Z21 spec — neither protocol "
              "dictates it. Different installations (different decoders, "
              "different wiring) may need opposite settings here.</p>"));
    _printField(c, "sys.turnout_invert", "Invert turnout output bit");
    c.print(F("</fieldset>"));
    c.print(F("<fieldset><legend>Startup</legend>"));
    _printField(c, "dcc.startup_power", "Power state at startup");
    c.print(F("</fieldset>"));
    c.print(F("<fieldset><legend>Safety</legend>"
              "<p class='hint'>All network traffic (Rocrail/LenzLAN, Z21, "
              "web, trace log) runs on core1. If core1 hangs, DCC keeps "
              "running with the last speeds and no loco can be stopped. "
              "When core1 shows no sign of life for longer than this, track "
              "power is switched off (and stays off). 0 = off. The trace log "
              "names the module core1 was in.</p>"));
    _printField(c, "sys.core1_stall_ms", "Cut track power when core1 stalls longer than (ms)");
    c.print(F("<p class='hint'>Network chip watchdog: every second the W5500 "
              "is checked (version register, and whether it still has its IP "
              "address). If it stops answering or has lost its configuration "
              "— e.g. after an electrical disturbance from a short on the "
              "layout — it gets a hardware reset and is set up again; clients "
              "such as Rocrail reconnect, and LenzLAN clients that were "
              "connected count as lost (see 'When a client is lost' on the "
              "LenzLAN page).</p>"));
    _printField(c, "net.wd_enable", "Network chip watchdog enabled");
    c.print(F("<p class='hint'>Status: "));
    if (!gNetGuard.active()) {
        c.print(F("not active (no IP at boot)"));
    } else {
        c.print(F("link ")); c.print(gNetGuard.link() ? F("up") : F("DOWN"));
        c.print(F(", checks ")); c.print(gNetGuard.checks());
        c.print(F(", W5500 resets ")); c.print(gNetGuard.resets());
        if (gNetGuard.resets()) {
            c.print(F(" (last "));
            c.print((millis() - gNetGuard.lastResetMs()) / 1000);
            c.print(F(" s ago: "));
            _printEscaped(c, gNetGuard.lastWhy());
            c.print(F(")"));
        }
    }
    c.print(F("</p></fieldset>"));
    c.print(F("<fieldset><legend>Boosters (CDE and LocoNet)</legend>"
              "<p class='hint'>The CDE booster and the LocoNet boosters get their "
              "DCC from the same H-bridge, the C/D output (the booster bridge). "
              "Everything set here for that bridge applies to both kinds of "
              "booster: a short on the booster bridge, or switching it off, "
              "switches all boosters off together.<br>"
              "The booster bridge runs when LocoNet boosters are connected or a "
              "CDE booster is connected; with neither it sleeps (an unused bridge "
              "would only give spurious nFAULTs). 'CDE booster connected' also "
              "watches the CDE E-signal: held low longer than the threshold below "
              "= short circuit. Leave it off without a CDE booster, otherwise the "
              "floating E-signal reads as a short that never clears.<br>"
              "The response below applies to a short reported via the E-signal "
              "and to a short on the booster bridge itself (nFAULT). 'Only the "
              "boosters' switches only the booster bridge off; the command station "
              "and the DCC track stay on.</p>"));
    _printField(c, "sys.boost_enable", "LocoNet boosters connected (booster bridge in use)");
    _printField(c, "sys.cde_enable", "CDE booster connected (E-signal detection, also runs the booster bridge)");
    _printField(c, "sys.cde_mode", "Response to a booster short (E-signal or booster bridge)");
    _printField(c, "sys.cde_short_mv", "Short-circuit voltage threshold (mV)");
    _printField(c, "sys.cde_short_us", "Short-circuit duration threshold (&micro;s)");
    _printField(c, "sys.cde_clear_us", "Recovery-confirm debounce (&micro;s)");
    _printField(c, "sys.cde_grace_ms", "Startup grace period (ms)");
    c.print(F("</fieldset>"
              "<fieldset><legend>nFAULT guard (H-bridges)</legend>"
              "<p class='hint'>Every nFAULT (with IMODE quad-level 1 always an "
              "overcurrent, OCP) starts the inrush pattern at once, from the "
              "interrupt. DCC, SM and the booster bridge (CDE + LocoNet boosters) "
              "share the same PH/EN signals, so the inrush affects all three. "
              "Only the bridges in use react to their nFAULT: SM only while "
              "programming, DCC otherwise, the booster bridge only when boosters "
              "are connected (Boosters, above). After the pattern, normal DCC must "
              "run for the verify time without nFAULT; an nFAULT in that time "
              "starts the next attempt, and after the last attempt it cuts "
              "track power. The SENSE curve during the inrush is only "
              "measured and logged (trace log).</p>"));
    _printField(c, "nf.inrush_dur_ms", "Inrush duration per attempt (ms, 1-50)");
    _printField(c, "nf.inrush_tries",  "Inrush attempts before a short (1-10)");
    _printField(c, "nf.verify_ms",     "Verify time after an inrush (ms)");
    _printField(c, "nf.curve_us",      "Inrush curve: window (&micro;s)");
    _printField(c, "nf.dcc_short",     "On a short on the DCC bridge");
    // (a short on the booster bridge: see Boosters, sys.cde_mode)
    _printField(c, "nf.restart_ms",  "After a short: wait before restarting (ms)");
    _printField(c, "nf.restart_max", "Automatic restarts before staying off (0 = never)");
    c.print(F("</fieldset>"
              "<fieldset><legend>Current limit (DCC/SM)</legend>"
              "<p class='hint'>Estimates the current through the driver chip "
              "(RMS, averaged over time) from the highest SENSE value of each "
              "millisecond, only while the guard is in NORMAL. Track power is "
              "cut when it stays above the limit. Internally this is the heat "
              "in the chip, I&sup2; &times; RDS(on) (DRV8874 200 m&Omega;, "
              "DRV8876 700 m&Omega;). SENSE mV per ampere = AIPROPI &times; "
              "R_IPROPI: DCC (DRV8874, 450 &micro;A/A) with 2.49 k&Omega; "
              "parallel to 2 &times; 1 k&Omega; = 499, SM (DRV8876, "
              "1000 &micro;A/A) with 2.49 k&Omega; = 2490.</p>"));
    _printField(c, "dcc.sense_mv_a", "DCC: SENSE mV per ampere");
    _printField(c, "dcc.max_ma",     "DCC: current limit (mA)");
    _printField(c, "dcc.pwr_shift",  "DCC: time constant (2^n ms)");
    _printField(c, "sm.sense_mv_a",  "SM: SENSE mV per ampere");
    _printField(c, "sm.max_ma",      "SM: current limit (mA)");
    _printField(c, "sm.pwr_shift",   "SM: time constant (2^n ms)");
    c.print(F("</fieldset>"
              "<button class='btn'>Save</button></form>"));

    // Plain reboot — no settings/data touched, just a hardware
    // restart. Same JS-confirm + fetch() pattern as the existing
    // "Web Interface" panel's settings-reset button, since a reboot
    // is similarly non-destructive but still worth an explicit
    // confirmation to avoid an accidental click.
    c.print(F("<fieldset><legend>Restart</legend>"
              "<p class='hint'>Performs a plain hardware restart — no "
              "settings, locomotives, turnouts or feedback data are "
              "affected.</p>"
              "<button class='btn bs' type='button'"
              " onclick=\"if(confirm('Restart the LZ210?'))"
              "{fetch('/reboot',{method:'POST'}).then(()=>location.reload());}\">"
              "Restart</button></fieldset>"));

    // CommandBus drop log — see command_bus.h's public accessors'
    // comment. A dropped command means the ring buffer (32 slots) was
    // still full of unprocessed commands when a protocol module tried
    // to dispatch a new one — only expected under an extreme burst or
    // if core0 stalls, but worth surfacing here since most dropped
    // commands are otherwise silently lost with no other indication.
    CommandBus& bus = CommandBus::instance();
    c.print(F("<h3>CommandBus drop log</h3><p>Total lost commands "
              "till now from booting: "));
    c.print(bus.dropTotal());
    c.print(F("</p>"));
    uint8_t n = bus.dropLogCount();
    if (n == 0) {
        c.print(F("<p class='hint'>No command lost.</p>"));
    } else {
        c.print(F("<table><tr><th>Tijd (ms)</th><th>Bron</th><th>Commando</th></tr>"));
        for (uint8_t i = 0; i < n; i++) {
            const DispatchDropEntry& e = bus.dropLogEntry(i);
            c.print(F("<tr><td>")); c.print(e.ms);
            c.print(F("</td><td>")); c.print(e.sourceId);
            c.print(F("</td><td>")); c.print(_cmdTypeName(e.type));
            c.print(F("</td></tr>"));
        }
        c.print(F("</table>"));
    }
    _shellClose(c);
}

// ─────────────────────────────────────────────────────────────
//  Panel: USB / Serial ports
// ─────────────────────────────────────────────────────────────
void Webserver::_panelUsbSerial(EthernetClient& c) {
    _shellOpen(c, "usbserial", "USB / Serial");
    c.print(F("<h2>USB / Serial ports</h2>"
              "<form method='POST' action='/config'>"
              "<input type='hidden' name='_p' value='usbserial'>"));
    c.print(F("<fieldset><legend>USB (XpressNet-over-USB)</legend>"
              "<p class='hint'>Used by client software connecting over "
              "USB, e.g. Rocrail (whose own default of 57600 baud also "
              "happens to be this port's default here). This is native "
              "USB CDC (a virtual serial port over USB) — most CDC-ACM "
              "drivers only report/track data bits, parity and stop bits "
              "rather than actually applying them to real framing, unlike "
              "a genuine UART, so these three settings matter mainly for "
              "client software that insists on specific values regardless.</p>"));
    _printField(c, "usb.baud",     "Baud rate");
    _printField(c, "usb.databits", "Data bits");
    _printField(c, "usb.parity",   "Parity");
    _printField(c, "usb.stopbits", "Stop bits");
    c.print(F("</fieldset>"
              "<fieldset><legend>Debug/trace port (Serial2)</legend>"
              "<p class='hint'>A genuine UART, unlike the USB port above — "
              "these settings are applied for real. Reconnect your "
              "terminal at the new settings after they take effect.</p>"));
    _printField(c, "dbg.baud",     "Baud rate");
    _printField(c, "dbg.databits", "Data bits");
    _printField(c, "dbg.parity",   "Parity");
    _printField(c, "dbg.stopbits", "Stop bits");
    c.print(F("</fieldset>"
              "<p class='hint'>Both ports take effect after the next "
              "reboot (Systeem panel's own Restart button, or a power "
              "cycle) — not live while connected, so changing your own "
              "debug session's settings here wouldn't have anywhere to "
              "apply to yet.</p>"
              "<button class='btn'>Save</button></form>"));
    _shellClose(c);
}

// ─────────────────────────────────────────────────────────────
//  Panel: Internet
// ─────────────────────────────────────────────────────────────
void Webserver::_panelInternet(EthernetClient& c) {
    _shellOpen(c, "internet", "Internet");
    c.print(F("<h2>Internet</h2>"
              "<form method='POST' action='/config'>"
              "<input type='hidden' name='_p' value='internet'>"));
    c.print(F("<fieldset><legend>Network</legend>"));
    {
        uint8_t cm[6]; char buf[96];
        lz210ChipMac(cm);
        snprintf(buf, sizeof(buf),
                 "<p class='hint'>MAC address: <b>auto</b> = derived from this "
                 "board's chip: %02X:%02X:%02X:%02X:%02X:%02X. ",
                 cm[0], cm[1], cm[2], cm[3], cm[4], cm[5]);
        c.print(buf);
        c.print(F("Or enter your own as AA:BB:CC:DD:EE:FF. "
                  "Network settings take effect after a restart.</p>"));
    }
    _printField(c, "net.mac",      "MAC address");
    _printField(c, "net.ip",       "IP address");
    _printField(c, "net.gateway",  "Gateway");
    _printField(c, "net.dhcp",     "DHCP");
    c.print(F("</fieldset><fieldset><legend>mDNS</legend>"
              "<p class='hint'>Maximum 19 characters (stored as 19 + a "
              "terminating 0). Use only letters, digits and hyphens. "
              "Takes effect after a restart.</p>"));
    _printField(c, "net.hostname", "Hostname (.local)");
    c.print(F("</fieldset><button class='btn'>Save</button></form>"));
    _shellClose(c);
}

// ─────────────────────────────────────────────────────────────
//  Panel: LenzLAN
// ─────────────────────────────────────────────────────────────
void Webserver::_panelLenzLan(EthernetClient& c) {
    _shellOpen(c, "lenzlan", "LenzLAN");
    c.print(F("<h2>LenzLAN</h2>"
              "<form method='POST' action='/config'>"
              "<input type='hidden' name='_p' value='lenzlan'>"));
    c.print(F("<fieldset><legend>TCP Server</legend>"));
    _printField(c, "lenz.enable",  "XpressNet-over-LAN enabled (takes effect after a restart)");
    _printField(c, "lenz.port",    "TCP port");
    _printField(c, "lenz.maxconn", "Max connections");
    c.print(F("</fieldset><fieldset><legend>Client Tracking</legend>"
              "<p class='hint'>How long a client may stay idle before "
              "the connection is dropped. Increase this if a client "
              "(e.g. Rocrail) disconnects/reconnects repeatedly while "
              "the layout is genuinely idle (track power on, nothing "
              "moving) — its own lifecheck interval may be longer than "
              "the current setting.</p>"));
    _printField(c, "xn.lan_timeout_s", "Client inactivity timeout (seconds)");
    c.print(F("<p class='hint'>When a client (e.g. Rocrail) disappears without "
              "closing its connection — lifecheck missed, PC asleep or gone, "
              "client no longer reading — the station can stop the trains it "
              "was driving. A client that closes its connection itself does "
              "not trigger this. 'Locos driven via LenzLAN' stops only locos "
              "whose last command came over LenzLAN; locos driven from an "
              "RS-485 or LocoNet handheld carry on. Only while track power "
              "is on.</p>"));
    _printField(c, "xn.lan_lost_action", "When a client is lost unexpectedly");
    c.print(F("</fieldset><fieldset><legend>XpressNet Identification</legend>"));
    _printField(c, "xn.version", "Version number");
    _printField(c, "xn.kennung", "Kennung");
    _printField(c, "xn.li_address", "Interface device address (SV1, 1-31)");
    c.print(F("</fieldset><button class='btn'>Save</button></form>"));

    // Status: which clients are currently connected — same rationale
    // as Z21's own "Active Clients" table (see _panelZ21()).
    c.print(F("<fieldset><legend>Active Clients</legend><table>"
              "<tr><th>IP</th><th>Port</th><th>Last seen</th><th>Prog mode</th></tr>"));
    uint32_t now = millis();
    bool any = false;
    for (uint8_t i = 0; i < LENZ_LAN_MAX_CLIENTS; i++) {
        const LenzClient& cl = gLenzLan.clientAt(i);
        if (!cl.active) continue;
        any = true;
        c.print(F("<tr><td>"));
        c.print(cl.ip);
        c.print(F("</td><td>"));
        c.print(cl.port);
        c.print(F("</td><td>"));
        c.print((now - cl.lastActMs) / 1000);
        c.print(F("s ago</td><td>"));
        c.print(cl.progMode ? F("yes") : F("no"));
        c.print(F("</td></tr>"));
    }
    if (!any) c.print(F("<tr><td colspan='4'>None</td></tr>"));
    c.print(F("</table><p class='hint'>A client is dropped when nothing has "
              "been received from it for "));
    c.print(eepromStore().getUint16("xn.lan_timeout_s", CFG_XN_LAN_TIMEOUT_S));
    c.print(F(" s (lifecheck). Clients lost unexpectedly since start: "));
    c.print(gLenzLan.lostCount());
    if (gLenzLan.lostCount()) {
        c.print(F(" (last "));
        c.print((now - gLenzLan.lastLostMs()) / 1000);
        c.print(F(" s ago: "));
        _printEscaped(c, gLenzLan.lastLostWhy());
        c.print(F(")"));
    }
    c.print(F(". Details on the Debug Log page, under Recent events.</p></fieldset>"));
    _shellClose(c);
}

// ─────────────────────────────────────────────────────────────
//  Panel: LocoNet-over-TCP (LnTcp, "LbServer")
//
//  Off by default — an optional, independently-switchable protocol
//  endpoint alongside the physical LocoNet bus (Rob's own request:
//  "moet een module zijn die uit te schakelen is").
// ─────────────────────────────────────────────────────────────
void Webserver::_panelLnTcp(EthernetClient& c) {
    _shellOpen(c, "lntcp", "LocoNet-over-TCP");
    c.print(F("<h2>LocoNet-over-TCP</h2>"
              "<p class='hint'>Supports both known LocoNet-over-TCP "
              "conventions, auto-detected per connection: raw-binary "
              "(confirmed via tcpdump: Rocrail's own LnTCP client) and "
              "the human-readable ASCII \"LbServer\" protocol "
              "(loconetovertcp.sourceforge.net; confirmed via tcpdump: "
              "JMRI's own LnTCP client). Every message on the physical "
              "LocoNet bus is relayed to every connected client "
              "(formatted for that client's own detected protocol), "
              "and a client's own message is genuinely transmitted "
              "onto the physical bus (so real LocoNet devices see it "
              "too), exactly as if it had arrived from the bus "
              "itself.</p>"
              "<form method='POST' action='/config'>"
              "<input type='hidden' name='_p' value='lntcp'>"));
    c.print(F("<fieldset><legend>TCP Server</legend>"));
    _printField(c, "lntcp.enable", "Enabled");
    _printField(c, "lntcp.port",   "TCP port");
    c.print(F("</fieldset><button class='btn'>Save</button></form>"));

    // Status: which clients are currently connected. No idle-timeout
    // exists for this protocol (see ln_tcp.h's own comment on
    // connectedMs), so this shows connection duration and detected
    // protocol variant rather than a "last seen" idle time.
    c.print(F("<fieldset><legend>Active Clients</legend><table>"
              "<tr><th>IP</th><th>Port</th><th>Protocol</th><th>Connected</th></tr>"));
    uint32_t now = millis();
    bool any = false;
    for (uint8_t i = 0; i < LN_TCP_MAX_CLIENTS; i++) {
        const LnTcpClient& cl = gLnTcp.clientAt(i);
        if (!cl.active) continue;
        any = true;
        c.print(F("<tr><td>"));
        c.print(cl.ip);
        c.print(F("</td><td>"));
        c.print(cl.port);
        c.print(F("</td><td>"));
        c.print(cl.protocol == LnTcpProtocol::RAW   ? F("RAW")   :
                 cl.protocol == LnTcpProtocol::ASCII ? F("ASCII") : F("unknown"));
        c.print(F("</td><td>"));
        c.print((now - cl.connectedMs) / 1000);
        c.print(F("s</td></tr>"));
    }
    if (!any) c.print(F("<tr><td colspan='4'>None</td></tr>"));
    c.print(F("</table></fieldset>"));
    _shellClose(c);
}

// ─────────────────────────────────────────────────────────────
//  Panel: Z21
// ─────────────────────────────────────────────────────────────
void Webserver::_panelZ21(EthernetClient& c) {
    _shellOpen(c, "z21", "Z21");
    c.print(F("<h2>Z21</h2>"
              "<form method='POST' action='/config'>"
              "<input type='hidden' name='_p' value='z21'>"));
    c.print(F("<fieldset><legend>UDP Server</legend>"));
    _printField(c, "z21.enable", "Z21 enabled (takes effect after a restart)");
    _printField(c, "z21.port", "UDP port");
    c.print(F("</fieldset><fieldset><legend>Client Tracking</legend>"
              "<p class='hint'>Per the official Z21 LAN Protocol "
              "Specification, clients are expected to communicate at "
              "least once per minute or be dropped. Default here "
              "matches that (60s).</p>"));
    _printField(c, "z21.client_timeout_s", "Client inactivity timeout (seconds)");
    c.print(F("</fieldset><button class='btn'>Save</button></form>"));

    // Status: which clients are currently registered as active — Rob
    // wanted to identify a stale/unexpected registration (e.g. an
    // earlier test session's client that hasn't yet timed out) rather
    // than guessing from memory which device a given broadcast is
    // actually reaching.
    c.print(F("<fieldset><legend>Active Clients</legend><table>"
              "<tr><th>IP</th><th>Port</th><th>Last seen</th></tr>"));
    uint32_t now = millis();
    bool any = false;
    for (uint8_t i = 0; i < Z21_MAX_CLIENTS; i++) {
        const Z21Client& cl = gZ21Lan.clientAt(i);
        if (!cl.active) continue;
        any = true;
        c.print(F("<tr><td>"));
        c.print(cl.ip);
        c.print(F("</td><td>"));
        c.print(cl.port);
        c.print(F("</td><td>"));
        c.print((now - cl.lastSeenMs) / 1000);
        c.print(F("s ago</td></tr>"));
    }
    if (!any) c.print(F("<tr><td colspan='3'>None</td></tr>"));
    c.print(F("</table></fieldset>"));
    _shellClose(c);
}

// ─────────────────────────────────────────────────────────────
//  Panel: Web interface
// ─────────────────────────────────────────────────────────────
void Webserver::_panelWebIf(EthernetClient& c) {
    _shellOpen(c, "webif", "Web Interface");
    c.print(F("<h2>Web Interface</h2>"
              "<form method='POST' action='/config'>"
              "<input type='hidden' name='_p' value='webif'>"));
    c.print(F("<fieldset><legend>HTTP Server</legend>"));
    _printField(c, "web.enable", "Enabled");
    _printField(c, "web.port",   "HTTP port");
    c.print(F("</fieldset>"
              "<fieldset><legend>Auto-refresh</legend>"
              "<p class='hint'>Applies to the Status, Locomotives, Turnouts, "
              "Feedback and LocoNet Slots panels — each reloads itself "
              "automatically at this interval so the tables stay live. "
              "Set to 0 to disable.</p>"));
    _printField(c, "web.refresh_sec", "Interval (seconds, 0=off)");
    c.print(F("</fieldset>"
              "<button class='btn'>Save</button>"
              "<button class='btn bs' type='button'"
              " onclick=\"if(confirm('Reset to defaults?'))"
              "{fetch('/reset',{method:'POST'}).then(()=>location.reload());}\">Reset</button>"
              "</form>"));
    _shellClose(c);
}

// ─────────────────────────────────────────────────────────────
//  Panel: Debug Log (TraceLog)
//
//  Configures and shows the live status of the TraceLog TCP debug
//  stream (see trace_log.h) — a generic facility any module can send
//  arbitrary trace lines to, viewable by connecting a plain TCP
//  client (e.g. netcat, PuTTY in raw mode) to the configured port
//  while enabled.
// ─────────────────────────────────────────────────────────────
void Webserver::_panelTraceLog(EthernetClient& c) {
    _shellOpen(c, "tracelog", "Debug Log");
    c.print(F("<h2>Debug Log</h2>"
              "<p class='hint'>Streams trace/debug lines from any "
              "module over a plain TCP connection — connect with e.g. "
              "netcat or PuTTY (raw mode) to the configured port while "
              "enabled. Off by default: no socket is opened at all "
              "unless enabled below. Only one viewer at a time; "
              "connecting again replaces the previous one.</p>"
              "<form method='POST' action='/config'>"
              "<input type='hidden' name='_p' value='tracelog'>"));
    c.print(F("<fieldset><legend>Trace output</legend>"
              "<p class='hint'>Output: LAN = TCP viewer on the port below; "
              "Serial debug port = the debug UART (baud rate on the USB / "
              "Serial page), no TCP socket is opened; Both = the two at the "
              "same time, at the pace of the slower one. At 115200 baud the "
              "serial port carries about 11 KB/s — with DEBUG level and a "
              "busy layout lines may be dropped; raise the baud rate or "
              "the minimum level.</p>"));
    _printField(c, "debug.tcp_log_enable", "Enabled");
    _printField(c, "debug.log_output",     "Output");
    _printField(c, "debug.tcp_log_port",   "TCP port");
    c.print(F("</fieldset><fieldset><legend>Filtering</legend>"
              "<p class='hint'>Controls which lines are kept at all — "
              "filtered-out lines are never even written into the log "
              "buffer, so they don't compete for space with what you "
              "actually want to see.</p>"));
    _printField(c, "debug.tcp_log_level", "Minimum level");
    for (uint8_t i = 0; i < (uint8_t)TraceSource::_COUNT; i++) {
        TraceSource src = (TraceSource)i;
        _printField(c, traceSourceEepromKey(src), traceSourceLabel(src));
    }
    c.print(F("</fieldset><button class='btn'>Save</button></form>"));

    c.print(F("<fieldset><legend>Status</legend><table>"
              "<tr><td>Listening</td><td>"));
    c.print(eepromStore().getBool("debug.tcp_log_enable", CFG_DEBUG_TCP_LOG_ENABLE) &&
            eepromStore().getUint8("debug.log_output", CFG_DEBUG_LOG_OUTPUT) != 1 ? F("Yes") : F("No"));
    c.print(F("</td></tr><tr><td>Client connected</td><td>"));
    c.print(traceLog().active() ? F("Yes") : F("No"));
    c.print(F("</td></tr></table></fieldset>"));

    // Event log — readable without a trace viewer (see trace_log.h)
    c.print(F("<fieldset><legend>Recent events</legend>"
              "<p class='hint'>Warnings and errors (also when filtered out of the "
              "trace above), client connections, track power on/off, core1 "
              "stalls and the reason for the last restart. Newest first; kept "
              "in memory, so they survive a lost trace viewer but not a "
              "restart (the restart reason itself is listed after one). The "
              "number in [ ] is the board time in ms.</p>"
              "<table><tr><th>Ago</th><th>Event</th></tr>"));
    {
        uint32_t now = millis();
        const char* txt; uint32_t ms;
        uint8_t shown = 0;
        for (uint8_t n = 0; n < 2 * TraceLog::EVENTS_PER_CORE; n++) {
            if (!traceLog().eventAt(n, txt, ms)) break;
            uint32_t ago = (now - ms) / 1000;
            c.print(F("<tr><td>"));
            if (ago >= 3600) { c.print(ago / 3600); c.print(F("h ")); c.print((ago % 3600) / 60); c.print(F("m")); }
            else if (ago >= 60) { c.print(ago / 60); c.print(F("m ")); c.print(ago % 60); c.print(F("s")); }
            else { c.print(ago); c.print(F("s")); }
            c.print(F("</td><td>"));
            _printEscaped(c, txt);
            c.print(F("</td></tr>"));
            shown++;
        }
        if (!shown) c.print(F("<tr><td colspan='2'>None</td></tr>"));
    }
    c.print(F("</table></fieldset>"));
    _shellClose(c);
}

// ─────────────────────────────────────────────────────────────
//  Panel: DCC HAL
// ─────────────────────────────────────────────────────────────
// v2 hardware: short display string for an AckState value, used in
// _panelDccHal()'s H-bridge status table.
const __FlashStringHelper* Webserver::_ackStateName(AckState s) {
    switch (s) {
        case AckState::IDLE:      return F("idle");
        case AckState::SETTLING:  return F("settelen");
        case AckState::WAIT:      return F("wachten");
        case AckState::DETECTING: return F("detecteren");
        case AckState::SUCCESS:   return F("ACK ontvangen");
        case AckState::FAIL:      return F("geen/foutieve ACK");
        default:                  return F("?");
    }
}

void Webserver::_panelDccHal(EthernetClient& c) {
    _shellOpen(c, "dcchal", "DCC HAL");
    c.print(F("<h2>DCC HAL</h2>"
              "<form method='POST' action='/config'>"
              "<input type='hidden' name='_p' value='dcchal'>"));
    c.print(F("<fieldset><legend>DCC</legend>"
              "<p class='hint'>Speed steps a loco starts with when the station "
              "has not seen it yet: 14, 28 or 128 (any other value = 128). "
              "Throttles such as the MultiMaus read this back when they "
              "select a new loco. Driving a loco in another mode from a "
              "throttle changes it for that loco only. Locos already in "
              "the Locomotives table keep their mode (clear the table to "
              "start over).</p>"));
    _printField(c, "dcc.steps",   "Default speed steps (14 / 28 / 128)");
    _printField(c, "dcc.railcom", "RailCom");
    _printField(c, "dcc.shortma", "Short-circuit threshold (mA)");
    c.print(F("</fieldset><fieldset><legend>Turnout addressing</legend>"));
    _printField(c, "dcc.swschema", "Schema");
    _printField(c, "dcc.swformat", "Format");
    c.print(F("</fieldset><fieldset><legend>Programming track</legend>"));
    _printField(c, "dcc.progreadmode", "CV readout mode");
    _printField(c, "dcc.progrepeat",   "Programming repeats (7-64)");
    _printField(c, "dcc.rstsrepeat",   "Reset start repeats (25-255)");
    _printField(c, "dcc.rstcrepeat",   "Reset continue repeats (6-64)");
    _printField(c, "dcc.svc_timeout_ms", "Service mode timeout (ms)");
    c.print(F("</fieldset>"
              "<fieldset><legend>H-bridges — ACK threshold (v2 hardware)</legend>"
              "<p class='hint'>Depends on which H-bridge chip variant is "
              "populated on this board (DRV8874 vs DRV8876) — adjust if "
              "ACK detection is unreliable.</p>"));
    _printField(c, "dcc.ack_mv", "DCC bridge (mV)");
    _printField(c, "sm.ack_mv",  "SM/programming track bridge (mV)");
    _printField(c, "cde.ack_mv", "Booster bridge, CDE + LocoNet (mV)");
    c.print(F("</fieldset><button class='btn'>Save</button></form>"));

    c.print(F("<h3>H-bridge status</h3>"
              "<table><tr><th>Bridge</th><th>nFAULT</th>"
              "<th>ACK state</th><th>SENSE (mV)</th><th>SENSE (raw ADC)</th>"
              "<th>nFAULT edges</th><th>nFAULT duty</th></tr>"));
    struct BridgeRow { const NFaultSource* src; const DccCurrentMonitor* sense; };
    BridgeRow rows[] = {
        { &gDccHal.srcDcc(), &gDccHal.senseDcc() },
        { &gDccHal.srcSm(),  &gDccHal.senseSm()  },
        { &gDccHal.srcCde(), &gDccHal.senseCde() },
    };
    for (auto& row : rows) {
        c.print(F("<tr><td>")); c.print(row.src->name());
        c.print(F("</td><td>"));
        c.print(row.src->isLow() ? F("FAULT") : F("ok"));
        c.print(F("</td><td>")); c.print(_ackStateName(row.sense->ackState()));
        c.print(F("</td><td>")); c.print(row.sense->lastMv());
        c.print(F("</td><td>")); c.print(row.sense->lastAdcValue());
        c.print(F("</td><td>")); c.print(row.src->rawCount());
        c.print(F("</td><td>")); c.print(row.src->dutyPermille() / 10);
        c.print(F("."));         c.print(row.src->dutyPermille() % 10);
        c.print(F("%</td></tr>"));
    }
    c.print(F("</table>"
              "<p class='hint'>Edges: every high-to-low nFAULT edge since the "
              "last boot/reset. Duty: smoothed share of time nFAULT is low — a "
              "diagnostic only (about 0.3% on a healthy loco, about 48% on the "
              "one that would not run). Not persisted across a power cycle by "
              "design.</p>"
              "<form method='POST' action='/clear/hfaults'>"
              "<button class='btn' type='submit' "
              "onclick=\"return confirm('Reset all nFAULT counters?')\">"
              "Reset nFAULT counters</button></form>"));

    const HBridgeGuard& g = gDccHal.guard();
    c.print(F("<h3>nFAULT guard</h3><table><tr><th>State</th><th>Episodes</th>"
              "<th>Inrush runs</th><th>Ok after inrush 1 / 2 / 3 / more</th>"
              "<th>Shorts</th><th>Last short</th></tr><tr><td>"));
    c.print(g.stateName());
    if (g.state() == HBridgeGuard::State::Inrush || g.state() == HBridgeGuard::State::Verify) {
        c.print(F(" (")); c.print((unsigned)g.attempt()); c.print(F("/"));
        c.print((unsigned)g.maxTries()); c.print(F(")"));
    }
    c.print(F("</td><td>")); c.print(g.episodes());
    c.print(F("</td><td>")); c.print(g.inrushRuns());
    c.print(F("</td><td>"));
    {
        uint32_t more = 0;
        for (uint8_t k = 4; k <= HBridgeGuard::MAX_TRIES; k++) more += g.okAfter(k);
        c.print(g.okAfter(1)); c.print(F(" / ")); c.print(g.okAfter(2));
        c.print(F(" / ")); c.print(g.okAfter(3)); c.print(F(" / ")); c.print(more);
    }
    c.print(F("</td><td>")); c.print(g.shortCount());
    c.print(F("</td><td>")); _printEscaped(c, g.shortCount() ? g.lastReason() : "");
    c.print(F("</td></tr></table><p class='hint'>Last episode: "));
    _printEscaped(c, g.lastEpisode()[0] ? g.lastEpisode() : "-");
    c.print(F("</p>"));

    c.print(F("<table><tr><th>Bridge</th><th>Episodes started</th>"
              "<th>nFAULT edges during inrush</th><th>nFAULT in verify</th>"
              "<th>Shorts</th><th>nFAULT pulse length min / avg / max</th>"
              "<th>Current mA (now / max / limit)</th></tr>"));
    static const char* const kLimitKeys[HBridgeGuard::NB] = { "dcc.max_ma", "sm.max_ma", nullptr };
    static const uint32_t    kLimitDef[HBridgeGuard::NB]  = { CFG_DCC_MAX_MA, CFG_SM_MAX_MA, 0 };
    for (uint8_t b = 0; b < HBridgeGuard::NB; b++) {
        HBridgeGuard::BridgeView v = g.bridge(b);
        c.print(F("<tr><td>")); c.print(v.name);
        c.print(F("</td><td>")); c.print(v.episodes);
        c.print(F("</td><td>")); c.print(v.inrushEdges);
        c.print(F("</td><td>")); c.print(v.verifyEdges);
        c.print(F("</td><td>")); c.print(v.shorts);
        c.print(F("</td><td>"));
        if (v.low.n) {
            c.print(v.low.minUs); c.print(F(" / ")); c.print(v.low.avgUs());
            c.print(F(" / ")); c.print(v.low.maxUs); c.print(F(" us ("));
            c.print(v.low.n); c.print(F(")"));
        } else {
            c.print(F("-"));
        }
        c.print(F("</td><td>"));
        if (kLimitKeys[b]) {
            c.print(v.currentMa); c.print(F(" / ")); c.print(v.currentMaxMa);
            c.print(F(" / ")); c.print(eepromStore().getUint32(kLimitKeys[b], kLimitDef[b]));
        } else {
            c.print(F("-"));
        }
        c.print(F("</td></tr>"));
    }
    c.print(F("</table>"
              "<p class='hint'>Episode: an nFAULT in NORMAL, which starts inrush 1; "
              "the bridge whose nFAULT came first is credited. Ok after inrush n: "
              "episodes that passed the verify time after the n-th inrush. Pulse "
              "length: how long the chip held nFAULT low; with quad-level 1 every "
              "nFAULT is an OCP, so about 2000 us is expected — anything much "
              "shorter is worth a look. Settings: System panel. Inrush curves: "
              "trace log.</p>"));

    // Episodes in time
    c.print(F("<h3>Episodes in time</h3>"
              "<table><tr><th>Bridge</th><th>Episodes</th>"
              "<th>Shortest gap between two</th>"
              "<th>Within 1 s of the previous</th>"
              "<th>Most within 1 s</th></tr>"));
    for (uint8_t b = 0; b < HBridgeGuard::NB; b++) {
        HBridgeGuard::BridgeView v = g.bridge(b);
        c.print(F("<tr><td>")); c.print(v.name);
        c.print(F("</td><td>")); c.print(v.episodes);
        c.print(F("</td><td>"));
        if (v.minGapMs == 0) c.print(F("-"));
        else if (v.minGapMs < 10000) { c.print(v.minGapMs); c.print(F(" ms")); }
        else { c.print(v.minGapMs / 1000); c.print(F(" s")); }
        c.print(F("</td><td>")); c.print(v.fast);
        c.print(F("</td><td>")); c.print((unsigned)v.burstMax);
        c.print(F("</td></tr>"));
    }
    c.print(F("</table>"
              "<p class='hint'>A regular gap of many seconds is typically one loco "
              "hitting the same spot every lap; bursts point at a bouncing wheel or "
              "a loose contact. The trace log shows the time since the previous "
              "episode on every \"nFAULT, episode\" line. Reset with the nFAULT "
              "counters.</p>"));

    // H-bridges on/off (nSLEEP) and automatic restarts, per bridge.
    c.print(F("<h3>H-bridges</h3><table><tr><th>Bridge</th><th>Active (nSLEEP)</th>"
              "<th>Switched</th><th>Automatic restart</th><th>Restarts used</th>"
              "<th></th></tr>"));
    static const char* const kBrNames[3] = { "DCC", "SM", "Booster (CDE + LocoNet)" };
    for (uint8_t b = 0; b < 3; b++) {
        c.print(F("<tr><td>")); c.print(kBrNames[b]);
        c.print(F("</td><td>")); c.print(gDccHal.bridgeActive(b) ? F("active") : F("sleep"));
        c.print(F("</td><td>"));
        if (b == 1)                     c.print(F("only while programming"));
        else if (b == 2 && !eepromStore().getBool("sys.boost_enable", CFG_SYS_BOOST_ENABLE)
                        && !eepromStore().getBool("sys.cde_enable", CFG_SYS_CDE_ENABLE))
                                        c.print(F("no boosters connected (System)"));
        else                            c.print(gDccHal.bridgeOn(b) ? F("on") : F("OFF"));
        c.print(F("</td><td>")); c.print(gDccHal.restartPending(b) ? F("pending") : F("-"));
        c.print(F("</td><td>")); c.print((unsigned)gDccHal.restartCount(b));
        c.print(F("</td><td>"));
        if (b != 1) {
            c.print(F("<form method='POST' action='/bridge' style='display:inline'>"
                      "<input type='hidden' name='b' value='"));
            c.print(b);
            c.print(F("'><input type='hidden' name='on' value='"));
            c.print(gDccHal.bridgeOn(b) ? 0 : 1);
            c.print(F("'><button class='btn' type='submit'>"));
            c.print(gDccHal.bridgeOn(b) ? F("Switch off") : F("Switch on"));
            c.print(F("</button></form>"));
        }
        c.print(F("</td></tr>"));
    }
    c.print(F("</table><p class='hint'>A bridge that is not in use sleeps and "
              "gives no nFAULT: SM only runs while programming (then DCC and the "
              "booster bridge sleep), the booster bridge only when boosters are "
              "connected. The booster bridge feeds both the CDE booster and the "
              "LocoNet boosters, so switching it off (or a short on it) switches "
              "all boosters off. A short switches everything off, or only that "
              "bridge (System panel: 'On a short on the DCC bridge' and, for the "
              "booster bridge, 'Response to a booster short'). Every power-on "
              "switches DCC and the booster bridge on again and starts the "
              "restart counts over.</p>"));
    _shellClose(c);
}

// ─────────────────────────────────────────────────────────────
//  Panel: Power rails
//
//  Shows live readings from the three onboard power-rail monitors
//  (VIN, 12V, 5V — v2 hardware only, see power_monitor.h): both the
//  voltage actually measured across the divider's lower resistor,
//  and the reconstructed full rail voltage derived from the exact
//  resistor values.
// ─────────────────────────────────────────────────────────────
void Webserver::_panelPower(EthernetClient& c) {
    _shellOpen(c, "power", "Power rails");
    c.print(F("<h2>Power rails</h2>"
              "<form method='POST' action='/config'>"
              "<input type='hidden' name='_p' value='power'>"));
    c.print(F("<fieldset><legend>ADC Calibration</legend>"
              "<p class='hint'>The RP2350's own ADC reference voltage "
              "(nominally 3300mV, i.e. its 3V3 rail), as actually "
              "measured on this board with a multimeter. This is what "
              "every rail reading below is scaled from, so getting it "
              "right here corrects all three readings at once.</p>"));
    _printField(c, "pwr.vref_mv", "ADC reference voltage (mV)");
    c.print(F("</fieldset><button class='btn'>Save</button></form>"));

    c.print(F("<table><tr><th>Rail</th><th>Gemeten (over weerstand)</th>"
              "<th>Gereconstrueerd (rail)</th><th>Nominaal</th></tr>"));

    const PowerRailMonitor* rails[] = {
        &gPowerMonitor.vin(), &gPowerMonitor.v12(), &gPowerMonitor.v5()
    };
    for (auto* r : rails) {
        c.print(F("<tr><td>")); c.print(r->name());
        c.print(F("</td><td>")); c.print(r->measuredMv() / 1000.0f, 3); c.print(F("V"));
        c.print(F("</td><td>")); c.print(r->railMv() / 1000.0f, 2); c.print(F("V"));
        c.print(F("</td><td>")); c.print(r->nominalMv() / 1000.0f, 2); c.print(F("V"));
        c.print(F("</td></tr>"));
    }
    c.print(F("</table>"));
    _shellClose(c);
}

// ─────────────────────────────────────────────────────────────
//  Panel: RS485 / RS-Bus
// ─────────────────────────────────────────────────────────────
void Webserver::_panelRs485(EthernetClient& c) {
    _shellOpen(c, "rs485", "RS485");
    c.print(F("<h2>XpressNet RS485</h2>"
              "<form method='POST' action='/config'>"
              "<input type='hidden' name='_p' value='rs485'>"));
    c.print(F("<fieldset><legend>RS485</legend>"));
    _printField(c, "rs485.enable", "Enabled");
    c.print(F("</fieldset>"
              "<fieldset><legend>Presence timeout</legend>"
              "<p class='hint'>How long a known-present handheld may stay "
              "completely silent (no reply to any poll) before being marked "
              "absent and falling back to the slower, throttled discovery "
              "scan. Needs to be generous enough to cover a device that "
              "legitimately doesn't answer for a while (e.g. an LH100 "
              "recovering from its own internal emergency-stop state can "
              "stay silent for several seconds) — but too generous wastes "
              "poll turns on a genuinely disconnected device, which slows "
              "down every OTHER present handheld's own polling interval in "
              "the meantime (round-robin polling shares turns evenly "
              "between all devices marked present, whether they're actually "
              "answering or not).</p>"));
    _printField(c, "rs485.presence_to_ms", "Timeout (ms)");
    c.print(F("</fieldset><button class='btn'>Save</button></form>"));
    _shellClose(c);
}

void Webserver::_panelRsBus(EthernetClient& c) {
    _shellOpen(c, "rsbus", "RS-Bus HAL");
    c.print(F("<h2>RS-Bus HAL</h2>"
              "<form method='POST' action='/config'>"
              "<input type='hidden' name='_p' value='rsbus'>"));
    c.print(F("<fieldset><legend>RS-Bus</legend>"));
    _printField(c, "rsbus.enable", "Enabled");
    c.print(F("</fieldset>"
              "<fieldset><legend>Track power (DCC) on/off behaviour</legend>"
              "<p class='hint'>This concerns switching the track power (DCC "
              "signal) on and off, not switching the command station itself "
              "on and off. While track power is off, the RS-Bus is not "
              "polled. When track power is switched on again, the RS-Bus is "
              "restarted and every decoder sends its current state as soon "
              "as it detects the polling signal, so the feedback table is "
              "refreshed automatically. By default the last known state "
              "remains visible while track power is off. Enable this option "
              "to clear the table when track power is switched off; the "
              "only practical difference is that a decoder that no longer "
              "reports (removed or defective) does not keep showing its "
              "last state.</p>"));
    _printField(c, "rsbus.clear_on_power", "Clear feedback table when track power is switched off");
    c.print(F("</fieldset><button class='btn'>Save</button></form>"));
    _shellClose(c);
}

// ─────────────────────────────────────────────────────────────
//  Panel: Locomotives
//
//  Renders a table of every active loco in the repository: address,
//  speed, direction arrow, whether F0 is on, a comma-separated list
//  of which functions are currently configured as momentary, and a
//  running/stopped status badge. Held under the repository read lock
//  for the whole table build.
// ─────────────────────────────────────────────────────────────
void Webserver::_panelLocos(EthernetClient& c) {
    _shellOpen(c, "locos", "Locomotives");
    _autoRefresh(c, eepromStore().getUint16("web.refresh_sec", CFG_WEB_REFRESH_SEC));
    c.print(F("<h2>Locomotives</h2>"
              "<table><tr>"
              "<th>Address</th><th>Speed</th><th>Direction</th>"
              "<th>F0</th><th>Momentary</th><th>Status</th></tr>"));
    if (locoRepo().lockRead(500)) {
        uint8_t count = locoRepo().count();
        for (uint8_t i = 0; i < count; i++) {
            const LocoBase* loco = locoRepo().at(i);
            if (!loco || !loco->active) continue;
            c.print(F("<tr><td>")); c.print(loco->address);
            c.print(F("</td><td>")); c.print(loco->speed);
            c.print(F("</td><td>"));
            c.print(loco->forward ? F("&#9654;") : F("&#9664;"));
            c.print(F("</td><td>"));
            c.print((loco->functions & 1) ? F("On") : F("-"));
            c.print(F("</td><td>"));
            bool anyMomentary = false;
            for (uint8_t fn = 0; fn <= 68; fn++) {
                bool mo;
                if (fn <= 31) {
                    mo = (loco->momentary >> fn) & 1;
                } else {
                    uint8_t idx = fn - 32;
                    mo = (loco->momentaryExt[idx / 8] >> (idx % 8)) & 1;
                }
                if (mo) {
                    if (anyMomentary) c.print(F(","));
                    c.print(F("F")); c.print(fn);
                    anyMomentary = true;
                }
            }
            if (!anyMomentary) c.print(F("-"));
            c.print(F("</td><td class='"));
            c.print(loco->speed > 0 ? F("on'>Running") : F("nb'>Stopped"));
            c.print(F("</td></tr>"));
        }
        locoRepo().unlock();
    }
    c.print(F("</table>"
              "<form method='POST' action='/clear/locos'>"
              "<button class='btn btn-danger' onclick='return confirm(&quot;Clear locomotive table?&quot;)'>"
              "Clear table</button></form>"));
    _shellClose(c);
}

// ─────────────────────────────────────────────────────────────
//  Panel: LocoNet Slots
//
//  Renders a table of only those locos that currently hold a real
//  LocoNet slot assignment (loco->ln.slot != LN_NO_SLOT) — i.e. locos
//  that have been touched by a LocoNet throttle such as a FREMO Fred,
//  as opposed to the "Locomotives" panel, which lists every active
//  loco in the repository regardless of which protocol last touched
//  it. Shows both the LocoNet-specific slot bookkeeping (slot number,
//  status, speed-step mode, throttle ID, time since last activity)
//  and the loco's general current state (address, speed, direction,
//  active functions) side by side, which is useful for diagnosing
//  LocoNet-specific issues (e.g. a throttle holding a stale slot
//  after a reflash — see project history) without needing a serial
//  log.
// ─────────────────────────────────────────────────────────────
void Webserver::_panelLoconet(EthernetClient& c) {
    _shellOpen(c, "loconet", "LocoNet Slots");
    _autoRefresh(c, eepromStore().getUint16("web.refresh_sec", CFG_WEB_REFRESH_SEC));
    c.print(F("<h2>LocoNet Slots</h2>"
              "<p class='hint'>Only locos currently holding a LocoNet slot "
              "are shown here (i.e. touched by a LocoNet throttle such as "
              "a Fred). See the Locomotives panel for every active loco "
              "regardless of protocol.</p>"
              "<table><tr>"
              "<th>Slot</th><th>Status</th><th>Steps</th><th>Throttle ID</th>"
              "<th>Last activity</th>"
              "<th>Address</th><th>Speed</th><th>Dir</th><th>Active F</th></tr>"));
    if (locoRepo().lockRead(500)) {
        uint32_t now = millis();
        uint8_t count = locoRepo().count();
        for (uint8_t i = 0; i < count; i++) {
            const LocoBase* loco = locoRepo().at(i);
            if (!loco || !loco->active || loco->ln.slot == LN_NO_SLOT) continue;

            static const char* const statLabel[] = { "FREE", "COMMON", "IDLE", "IN_USE" };
            static const char* const spdLabel[]  = { "14", "28T", "28", "128", "28A", "128A" };

            c.print(F("<tr><td>")); c.print(loco->ln.slot);
            c.print(F("</td><td"));
            if (loco->ln.stat == 3) c.print(F(" class='on'"));  // IN_USE highlighted
            c.print(F(">"));
            c.print(loco->ln.stat < 4 ? statLabel[loco->ln.stat] : "?");
            c.print(F("</td><td>"));
            c.print(loco->ln.spdMode < 6 ? spdLabel[loco->ln.spdMode] : "?");
            c.print(F("</td><td class='nb'>0x"));
            if (loco->ln.id1 < 0x10) c.print('0'); c.print(loco->ln.id1, HEX);
            if (loco->ln.id2 < 0x10) c.print('0'); c.print(loco->ln.id2, HEX);
            c.print(F("</td><td>"));
            c.print((now - loco->ln.lastActivityMs) / 1000);
            c.print(F("s ago</td><td>"));
            c.print(loco->address);
            c.print(F("</td><td>")); c.print(loco->speed);
            c.print(F("</td><td>"));
            c.print(loco->forward ? F("&#9654;") : F("&#9664;"));
            c.print(F("</td><td>"));
            bool anyOn = false;
            for (uint8_t fn = 0; fn <= 28; fn++) {
                if ((loco->functions >> fn) & 1) {
                    if (anyOn) c.print(F(","));
                    c.print(F("F")); c.print(fn);
                    anyOn = true;
                }
            }
            if (!anyOn) c.print(F("-"));
            c.print(F("</td></tr>"));
        }
        locoRepo().unlock();
    }
    c.print(F("</table>"));


    // Dispatch — puts a loco address into the same "released, ready
    // to be picked up" state a genuine LocoNet dispatch (from an
    // existing throttle's own release button) would, without needing
    // any throttle to already hold that slot. Added specifically for
    // a Fred with no numeric keypad at all (only Stop/Shift/F0-F8),
    // which cannot itself select an address to dispatch, but can
    // still pick up whatever is already pending via its own, simple
    // acquire-dispatched-slot mechanism — see
    // SlotServer::dispatchByAddress()'s own comment for the full
    // rationale.
    c.print(F("<fieldset><legend>Dispatch</legend>"
              "<p class='hint'>Puts a loco address into the dispatch-"
              "pending state, ready to be picked up by any LocoNet "
              "throttle's own acquire-dispatched-slot action — no "
              "throttle needs to already hold this address first.</p>"
              "<form method='POST' action='/loconet/dispatch'>"
              "<label>Loco address</label>"
              "<input type='text' name='addr' maxlength='5'>"
              "<button class='btn'>Dispatch</button>"
              "</form></fieldset>"));

    _shellClose(c);
}


// ─────────────────────────────────────────────────────────────
//  Panel: Turnouts
//
//  Renders a table of every turnout address with a known state
//  (gAccessories[i].known), showing its current position.
// ─────────────────────────────────────────────────────────────
void Webserver::_panelTurnouts(EthernetClient& c) {
    _shellOpen(c, "turnouts", "Turnouts");
    _autoRefresh(c, eepromStore().getUint16("web.refresh_sec", CFG_WEB_REFRESH_SEC));
    c.print(F("<h2>Turnouts</h2>"
              "<table><tr><th>Address</th><th>Position</th></tr>"));
    for (uint16_t i = 1; i < MAX_ACCESSORIES; i++) {
        if (!gAccessories[i].known) continue;
        c.print(F("<tr><td>")); c.print(i);
        c.print(F("</td><td class='"));
        c.print((gAccessories[i].state & 0x01)
                ? F("on'>&#9658; Thrown")
                : F("nb'>&#9654; Straight"));
        c.print(F("</td></tr>"));
    }
    c.print(F("</table>"
              "<form method='POST' action='/clear/turnouts'>"
              "<button class='btn btn-danger' onclick='return confirm(&quot;Clear turnout table?&quot;)'>"
              "Clear table</button></form>"));
    _shellClose(c);
}

// ─────────────────────────────────────────────────────────────
//  Panel: RS-Bus feedback
//
//  Renders a table of every RS-Bus module address that has ever been
//  seen, along with its raw type byte, both nibble values (as hex and
//  as individual on/off indicator squares), and diagnostic counters
//  (message count, parity errors, sampling errors — the latter two
//  highlighted with the 'err' CSS class whenever non-zero). See the
//  in-page hint text for the distinction between RS-Bus hardware
//  addressing (1-128) and the outward-facing protocol addressing
//  (0-127).
// ─────────────────────────────────────────────────────────────
void Webserver::_panelFeedback(EthernetClient& c) {
    _shellOpen(c, "feedback", "Feedback");
    _autoRefresh(c, eepromStore().getUint16("web.refresh_sec", CFG_WEB_REFRESH_SEC));
    c.print(F("<h2>RS-Bus Feedback</h2>"
              "<p class='hint'>Module = RS-Bus hardware address (1-128, as "
              "configured on the decoder). This is not the same as the "
              "protocol address (0-127) that XpressNet/LAN clients see — "
              "that is always 1 lower. Type = raw 2-bit decoder type from "
              "the last RS-Bus message (bits 6-5). Meaning not yet "
              "confirmed — kept for inspection during testing only. "
              "Messages/Parity/Sampling come directly from the "
              "RSbusMaster library and are useful for tracking down "
              "wiring/signal problems (many parity or sampling errors "
              "points to a fault on the RS-Bus, e.g. caused by "
              "interference).</p>"
              "<table><tr><th>Module</th><th>Type</th><th>N0</th><th>N1</th>"
              "<th>In 1-4</th><th>In 5-8</th>"
              "<th>Messages</th><th>Parity errors</th><th>Sampling errors</th></tr>"));
    for (uint16_t addr = 1; addr <= 128; addr++) {
        if (!gRsBusHal.isSeen(addr)) continue;  // module never seen — skip
        uint8_t  n0  = gRsBusHal.getNibble(addr, 0);
        uint8_t  n1  = gRsBusHal.getNibble(addr, 1);
        uint8_t  ty  = gRsBusHal.getType(addr);
        uint32_t cnt = gRsBusHal.getMessageCount(addr);
        uint16_t pErr = gRsBusHal.getParityErrors(addr);
        uint16_t sErr = gRsBusHal.getSamplingErrors(addr);
        c.print(F("<tr><td>")); c.print(addr);
        c.print(F("</td><td>")); c.print(ty);
        c.print(F("</td><td class='nb'>0x")); c.print(n0, HEX);
        c.print(F("</td><td class='nb'>0x")); c.print(n1, HEX);
        c.print(F("</td><td>"));
        for (int b=0;b<4;b++)
            c.print((n0>>b)&1 ? F("<span class='on'>&#9632;</span>")
                              : F("<span class='nb'>&#9633;</span>"));
        c.print(F("</td><td>"));
        for (int b=0;b<4;b++)
            c.print((n1>>b)&1 ? F("<span class='on'>&#9632;</span>")
                              : F("<span class='nb'>&#9633;</span>"));
        c.print(F("</td><td>")); c.print(cnt);
        c.print(F("</td><td"));
        if (pErr > 0) c.print(F(" class='err'"));
        c.print(F(">")); c.print(pErr);
        c.print(F("</td><td"));
        if (sErr > 0) c.print(F(" class='err'"));
        c.print(F(">")); c.print(sErr);
        c.print(F("</td></tr>"));
    }
    c.print(F("</table>"
              "<form method='POST' action='/clear/feedback'>"
              "<button class='btn btn-danger' onclick='return confirm(&quot;Clear feedback table?&quot;)'>"
              "Clear table</button></form>"));
    _shellClose(c);
}

// ─────────────────────────────────────────────────────────────
//  Panel: XpressNet configuration
// ─────────────────────────────────────────────────────────────
void Webserver::_panelXpressNet(EthernetClient& c) {
    _shellOpen(c, "xpressnet", "XpressNet");
    c.print(F("<form method='POST' action='/config'>"
              "<input type='hidden' name='_p' value='xpressnet'>"));
    c.print(F("<fieldset><legend>Turnout</legend>"
              "<p class='hint'>Applies only to addresses 1-512 (matching real "
              "Lenz LZ100 behaviour). Addresses above 512 never get a "
              "broadcast, regardless of this setting.</p>"));
    _printField(c, "xn.sw_broadcast", "Broadcast after switching command (0x42)");
    c.print(F("<p class='hint'>RS-485 only: answer a turnout command (0x52) "
              "with the same command, as the Roco Z21 does. The MultiMaus "
              "uses this to show the turnout position. Switch off if a Lenz "
              "handheld (LH100) has trouble with it.</p>"));
    _printField(c, "xn.rs485_sw_echo", "Echo turnout command to RS-485 handheld");
    c.print(F("</fieldset><button class='btn'>Save</button></form>"));
    _shellClose(c);
}

// ─────────────────────────────────────────────────────────────
//  Panel: LocoNet — settings of the physical LocoNet bus. The slot
//  table itself (and Dispatch) stays on the read-only "LocoNet Slots"
//  page under Tables; LocoNet-over-TCP keeps its own page.
// ─────────────────────────────────────────────────────────────
void Webserver::_panelLnBus(EthernetClient& c) {
    _shellOpen(c, "lnbus", "LocoNet");
    c.print(F("<form method='POST' action='/config'>"
              "<input type='hidden' name='_p' value='lnbus'>"));

    // LocoNet transmit — see SlotServer::transmit().
    c.print(F("<fieldset><legend>LocoNet transmit</legend>"
              "<p class='hint'>If a message can not be sent on the LocoNet "
              "bus (no echo, usually because the bus has no power: LocoNet "
              "power jumper not fitted), the LZ210 stops using the bus for "
              "this many seconds and then tries again with the next message. "
              "Messages in between are not sent on the bus. "
              "0 = no pause: every message is tried, which blocks the "
              "network for about 50-75 ms per message.</p>"));
    _printField(c, "ln.tx_pause_s", "Pause after a failed send (seconds, 0 = no pause)");
    c.print(F("<p>Status: "));
    _printLnTx(c);
    c.print(F("</p></fieldset>"));

    // F9-F28 reporting in Uhlenbrock D4 format — see
    // SlotServer::_echoExtFunctions().
    c.print(F("<fieldset><legend>Functions F9-F28</legend>"
              "<p class='hint'>Throttles such as the Piko handheld set F9-F28 "
              "with Uhlenbrock-style D4 messages; those are always accepted. "
              "With this on, the LZ210 also sends a D4 message to the slot "
              "when F9-F28 of that loco are changed elsewhere (Rocrail, "
              "MultiMaus, Z21, a Fred via F9-F12), so such a throttle shows "
              "the right state. Throttles that do not know D4 should ignore "
              "it (a Fred does); switch this off if one does not.</p>"));
    _printField(c, "ln.fn_ext_echo", "Report F9-F28 changes as D4");
    c.print(F("</fieldset><button class='btn'>Save</button></form>"));
    _shellClose(c);
}

// ─────────────────────────────────────────────────────────────
//  Panel: Factory reset
//
//  The underlying checkbox's `name='bevestig'` attribute and the
//  corresponding `bevestig=1` check in _handleClient() are left
//  unchanged (they are an internal form-field identifier, not
//  user-facing text) — only the visible label text is translated.
// ─────────────────────────────────────────────────────────────
void Webserver::_panelFabriek(EthernetClient& c) {
    _shellOpen(c, "fabriek", "Factory Reset");
    c.print(F("<form method='POST' action='/fabriek'>"));
    c.print(F("<fieldset><legend>Factory Reset</legend>"
              "<p>This clears all settings, locomotives, turnouts and "
              "feedback data and resets everything to factory defaults.</p>"
              "<label><input type='checkbox' name='bevestig' value='1'> "
              "I confirm that all settings will be erased</label>"
              "</fieldset>"
              "<button class='btn btn-danger'>Perform Factory Reset</button>"
              "</form>"));
    _shellClose(c);
}

// ═══════════════════════════════════════════════════════════════
//  Helper functions — HTTP and form processing
// ═══════════════════════════════════════════════════════════════

// _sendHeader() — writes a minimal HTTP response status line (200 OK
// or 404 Not Found, based on `code`) followed by a Content-Type
// header and "Connection: close" (this server does not support
// keep-alive), then the blank line separating headers from the body.
void Webserver::_sendHeader(EthernetClient& c, uint16_t code,
                             const char* contentType) {
    if (code == 200)
        c.print(F("HTTP/1.1 200 OK\r\n"));
    else
        c.print(F("HTTP/1.1 404 Not Found\r\n"));
    c.print(F("Content-Type: ")); c.print(contentType);
    c.print(F("\r\nConnection: close\r\n\r\n"));
}

// _sendRedirect() — writes a full HTTP 302 Found response pointing
// the client at `location`, used for the redirect-after-POST pattern
// this server relies on for form submissions.
void Webserver::_sendRedirect(EthernetClient& c, const char* location) {
    traceLog().logf(TraceLevel::DEBUG, TraceSource::WEB, "302 -> %s", location);
    c.print(F("HTTP/1.1 302 Found\r\nLocation: "));
    c.print(location);
    c.print(F("\r\nConnection: close\r\n\r\n"));
}

// _handle404() — writes a minimal plain-text 404 response.
void Webserver::_handle404(EthernetClient& c) {
    _sendHeader(c, 404, "text/plain");
    c.print(F("404 Not Found"));
}

// _pathEquals() — compares `path` against `expected`, considering
// only the portion of `path` before any '?' query string (so
// "/?p=foo" matches expected="/"). Case-sensitive, exact-length match.
bool Webserver::_pathEquals(const char* path, const char* expected) {
    const char* q = strchr(path, '?');
    size_t len = q ? (size_t)(q - path) : strlen(path);
    return strncmp(path, expected, len) == 0 && strlen(expected) == len;
}

// _urlDecode() — decodes a URL-encoded string in place: '+' becomes a
// space, and "%xx" hex escapes become their corresponding byte value.
// Any other character is copied through unchanged. Always
// null-terminates the result.
void Webserver::_urlDecode(char* str) {
    char* out = str;
    while (*str) {
        if (*str == '+') { *out++ = ' '; str++; }
        else if (*str == '%' && str[1] && str[2]) {
            char hex[3] = { str[1], str[2], 0 };
            *out++ = (char)strtol(hex, nullptr, 16);
            str += 3;
        } else {
            *out++ = *str++;
        }
    }
    *out = 0;
}

// _findParam() — scans a URL-encoded form/query body for a "key="
// occurrence, and if found, copies its (not yet URL-decoded) value
// into the caller-supplied buffer (truncated to maxLen-1 characters,
// stopping at the next '&' or end of string), returning a pointer
// just past the copied value. Returns nullptr (with value[0] set to
// 0) if the key was not found anywhere in the body.
const char* Webserver::_findParam(const char* body, const char* key,
                                    char* value, uint8_t maxLen) {
    const char* p = body;
    size_t klen = strlen(key);
    while (*p) {
        if (strncmp(p, key, klen) == 0 && p[klen] == '=') {
            p += klen + 1;
            uint8_t vi = 0;
            while (*p && *p != '&' && vi < maxLen - 1)
                value[vi++] = *p++;
            value[vi] = 0;
            return p;
        }
        while (*p && *p != '&') p++;
        if (*p == '&') p++;
    }
    value[0] = 0;
    return nullptr;
}

// ─────────────────────────────────────────────────────────────
//  _parseFormBody() — parse a POSTed application/x-www-form-urlencoded
//  body and apply each key=value pair to the matching EepromStore
//  parameter
//
//  Walks the body byte-by-byte, splitting on '=' and '&' to extract
//  each key/value pair in turn (key capped at EEPROM_KEY_MAX_LEN-1,
//  value at 31 characters), URL-decoding the value in place.
//
//  Skips empty keys and the special "_p" field (used elsewhere to
//  remember which panel the form was submitted from, for the
//  redirect-after-POST — not an actual EepromStore parameter).
//
//  Looks up each remaining key via eepromStore().findParam(); if it
//  is not a registered parameter, the pair is silently ignored
//  (unknown/stale form fields do not cause an error). Otherwise
//  parses and applies the value using the setter matching the
//  parameter's registered type (UINT8/16/32 via atoi/atol, BOOL as
//  "value starts with '1'", STRING copied as-is, ENUM via atoi like
//  the numeric types).
// ─────────────────────────────────────────────────────────────
void Webserver::_parseFormBody(const char* body, uint16_t len) {
    char key[EEPROM_KEY_MAX_LEN];
    char val[32];
    const char* p = body;
    while (p < body + len && *p) {
        uint8_t ki = 0;
        while (*p && *p != '=' && *p != '&' && ki < EEPROM_KEY_MAX_LEN-1)
            key[ki++] = *p++;
        key[ki] = 0;
        if (*p == '=') p++;
        uint8_t vi = 0;
        while (*p && *p != '&' && vi < 31)
            val[vi++] = *p++;
        val[vi] = 0;
        if (*p == '&') p++;
        _urlDecode(val);
        if (ki == 0 || strcmp(key, "_p") == 0) continue;
        const ParamDef* pd = eepromStore().findParam(key);
        if (!pd) continue;
        switch (pd->type) {
            case ParamType::UINT8:  eepromStore().setUint8 (key,(uint8_t)atoi(val));  break;
            case ParamType::UINT16: eepromStore().setUint16(key,(uint16_t)atoi(val)); break;
            case ParamType::UINT32: eepromStore().setUint32(key,(uint32_t)atol(val)); break;
            case ParamType::BOOL:   eepromStore().setBool  (key,val[0]=='1');          break;
            case ParamType::STRING: eepromStore().setString(key,val);                  break;
            case ParamType::ENUM:   eepromStore().setEnum  (key,(uint8_t)atoi(val));   break;
            default: break;
        }
    }
}

// ─────────────────────────────────────────────────────────────
//  _handleConfigPost() — POST /config handler
//
//  Applies every submitted field via _parseFormBody(), then commits
//  the resulting changes to flash immediately (rather than waiting
//  for EepromStore's own auto-commit delay), so settings changed via
//  the web interface are persisted right away.
//
//  Redirects back to the panel the form was submitted from: looks for
//  the hidden "_p" field in the raw request body (which every panel's
//  form includes precisely for this purpose) and builds a "/?p=<panel>"
//  redirect target from it; falls back to "/?p=internet" if that field
//  is missing or unreasonably long.
// ─────────────────────────────────────────────────────────────
void Webserver::_handleConfigPost(EthernetClient& c, const HttpRequest& req) {
    traceLog().logf(TraceLevel::INFO, TraceSource::WEB, "config POST, bodyLen=%u", req.bodyLen);
    _parseFormBody(req.body, req.bodyLen);
    uint32_t commitStartMs = millis();
    eepromStore().commit();
    traceLog().logf(TraceLevel::INFO, TraceSource::WEB, "commit() took %lu ms",
                     (unsigned long)(millis() - commitStartMs));
    // Redirect back to the panel via the _p hidden field
    char dest[48] = "/?p=internet";
    const char* pp = strstr(req.body, "_p=");
    if (pp) {
        pp += 3;
        size_t len = 0;
        while (pp[len] && pp[len] != '&') len++;
        if (len > 0 && len < 32) {
            strcpy(dest, "/?p=");
            strncat(dest, pp, len);
        }
    }
    _sendRedirect(c, dest);
}

// _handleStatus() — serves a small JSON object with the current track
// power state, emergency-stop state, and the connection counts of the
// LenzLAN and Z21 protocol modules, for use by external monitoring
// tools.
void Webserver::_handleStatus(EthernetClient& c) {
    _sendHeader(c, 200, "application/json");
    c.print(F("{\"power\":"));
    c.print(gDccHal.getPower() ? F("true") : F("false"));
    c.print(F(",\"emergency\":"));
    c.print(gCentrale.emergencyStop ? F("true") : F("false"));
    c.print(F(",\"lenz\":"));    c.print(gLenzLan.connectionCount());
    c.print(F(",\"z21\":"));     c.print(gZ21Lan.connectionCount());
    c.print(F("}"));
}

// _buildStatusJson() — thin alias for _handleStatus(), kept as a
// separate name for callers that conceptually want "build the status
// JSON" rather than "handle an HTTP request".
void Webserver::_buildStatusJson(EthernetClient& c) { _handleStatus(c); }
