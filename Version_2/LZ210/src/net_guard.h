#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <Ethernet.h>
#include <utility/w5100.h>
#include "hardware_config.h"
#include "trace_log.h"

// ═══════════════════════════════════════════════════════════════
//  net_guard.h — W5500 watchdog (core1)
//
//  Why (Rob, 21 Oct 2026, run-1 09:41): during a short on the layout the
//  trace stream AND Rocrail's connection died at the same moment, while
//  the RP2350 itself did not reset (no watchdog reset, both cores alive).
//  The same disturbance made the SM nFAULT pin (nothing connected) pulse.
//  Most likely the W5500 was upset by the disturbance — a chip that
//  silently reset itself has lost its MAC/IP/sockets, one that latched
//  up does not answer SPI correctly. Either way the station kept running
//  blind: locos on their last speed, no client able to reach it.
//
//  What this does, once per second (net.wd_enable):
//    - read the W5500 version register (always 0x04 on a W5500) and the
//      IP address in the chip (0.0.0.0 = the chip reset itself and lost
//      its configuration);
//    - two bad checks in a row = the chip is not OK: pull its RESET pin
//      (GP20, was unused), wait for it, write MAC/IP/gateway/subnet and
//      the retransmission settings again, reopen mDNS and Z21 UDP.
//      The TCP servers (LenzLAN, LocoNet-TCP, web, trace) start
//      listening again by themselves on their next accept(): the
//      Ethernet library re-opens a listening socket when it finds none.
//      Their connected clients are gone, which each module handles as a
//      lost client — for LenzLAN that is xn.lan_lost_action (by default
//      an emergency stop of the locos driven via LenzLAN).
//    - still bad afterwards: try again every RETRY_MS.
//  Link down (cable) is only logged; that is not a chip fault.
//
//  Runs in loop1() between the module loops, so no other code is using
//  SPI/the W5500 at the same time. Static re-init only (no DHCP here: a
//  DHCP request can block for seconds); with DHCP the IP that DHCP gave
//  at boot is written back, and Ethernet.maintain() renews as before.
// ═══════════════════════════════════════════════════════════════
class NetGuard {
public:
    // Call once in setup1() BEFORE Ethernet.init(): gives the W5500 a
    // clean hardware reset at boot as well.
    static void hardwareReset() {
        pinMode(HW_ETH_RST_PIN, OUTPUT);
        digitalWrite(HW_ETH_RST_PIN, LOW);
        delayMicroseconds(1000);              // datasheet: >= 500us low
        digitalWrite(HW_ETH_RST_PIN, HIGH);
        delay(5);                             // PLL lock (datasheet ~1ms)
    }

    // Call once at the end of the network bring-up in setup1(), with the
    // configuration the chip should keep.
    void begin(const uint8_t mac[6], const char* hostname) {
        memcpy(_mac, mac, 6);
        _ip      = Ethernet.localIP();
        _gateway = Ethernet.gatewayIP();
        _subnet  = Ethernet.subnetMask();
        _dns     = Ethernet.dnsServerIP();
        snprintf(_hostname, sizeof(_hostname), "%s", hostname ? hostname : "");
        _lastCheckMs = millis();
        _link = Ethernet.linkStatus() == LinkON;
        _active = (_ip != IPAddress(0, 0, 0, 0));
    }

    // Every loop1() pass; does real work once per CHECK_MS.
    // `reopen` is called after a chip reset to reopen UDP users (mDNS, Z21).
    void loop(bool enabled, void (*reopen)(const char* hostname)) {
        if (!_active || !enabled) return;
        uint32_t now = millis();
        uint32_t period = (_bad >= FAIL_COUNT) ? RETRY_MS : CHECK_MS;
        if ((uint32_t)(now - _lastCheckMs) < period) return;
        _lastCheckMs = now;
        _checks++;

        uint8_t   ver = readVersion();
        IPAddress ip  = Ethernet.localIP();
        // A chip that reset itself reads IP 0.0.0.0. A different, valid IP
        // is a DHCP renewal (Ethernet.maintain()), not a fault: adopt it.
        bool ok = (ver == 0x04) && (ip != IPAddress(0, 0, 0, 0));

        if (ok) {
            if (ip != _ip) {
                traceLog().notef("[%lu] NET: IP changed to %u.%u.%u.%u (DHCP)", now, ip[0], ip[1], ip[2], ip[3]);
                _ip = ip; _gateway = Ethernet.gatewayIP(); _subnet = Ethernet.subnetMask();
            }
            if (_bad >= FAIL_COUNT)
                traceLog().notef("[%lu] NET: W5500 OK again", now);
            _bad = 0;
            bool link = Ethernet.linkStatus() == LinkON;
            if (link != _link) {
                _link = link;
                traceLog().notef("[%lu] NET: Ethernet link %s", now, link ? "up" : "DOWN (cable/switch?)");
            }
            return;
        }

        if (_bad < 255) _bad++;
        snprintf(_lastWhy, sizeof(_lastWhy), "version 0x%02X, IP %u.%u.%u.%u",
                 (unsigned)ver, ip[0], ip[1], ip[2], ip[3]);
        if (_bad < FAIL_COUNT) return;           // one bad read can be a glitch

        _resets++;
        _lastResetMs = now;
        traceLog().notef("[%lu] NET: W5500 not OK (%s) -> hardware reset %lu",
                         now, _lastWhy, (unsigned long)_resets);
        hardwareReset();
        // W5100Class::init() runs only once per boot (static flag), so
        // begin() just writes the addresses again — no 560ms delay.
        Ethernet.begin(_mac, _ip, _dns, _gateway, _subnet);
        Ethernet.setRetransmissionTimeout(200);
        Ethernet.setRetransmissionCount(2);
        if (reopen) reopen(_hostname);
        traceLog().notef("[%lu] NET: W5500 re-initialised (version 0x%02X, IP %u.%u.%u.%u)",
                         millis(), (unsigned)readVersion(),
                         Ethernet.localIP()[0], Ethernet.localIP()[1],
                         Ethernet.localIP()[2], Ethernet.localIP()[3]);
    }

    // ── web interface ─────────────────────────────────────────
    bool        active()      const { return _active; }
    uint32_t    checks()      const { return _checks; }
    uint32_t    resets()      const { return _resets; }
    uint32_t    lastResetMs() const { return _lastResetMs; }
    const char* lastWhy()     const { return _lastWhy; }
    bool        link()        const { return _link; }

private:
    static constexpr uint32_t CHECK_MS   = 1000;
    static constexpr uint32_t RETRY_MS   = 5000;
    static constexpr uint8_t  FAIL_COUNT = 2;

    static uint8_t readVersion() {
        SPI.beginTransaction(SPI_ETHERNET_SETTINGS);
        uint8_t v = W5100.readVERSIONR_W5500();
        SPI.endTransaction();
        return v;
    }

    uint8_t   _mac[6] = {0};
    IPAddress _ip, _gateway, _subnet, _dns;
    char      _hostname[40] = "";
    bool      _active = false;
    bool      _link = false;
    uint8_t   _bad = 0;
    uint32_t  _lastCheckMs = 0;
    uint32_t  _checks = 0, _resets = 0, _lastResetMs = 0;
    char      _lastWhy[48] = "";
};

extern NetGuard gNetGuard;
