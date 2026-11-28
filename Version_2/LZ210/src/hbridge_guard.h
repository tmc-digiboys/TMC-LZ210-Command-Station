#pragma once
#include <Arduino.h>
#include <math.h>
#include "nfault_source.h"
#include "power_estimator.h"
#include "trace_log.h"

// ═══════════════════════════════════════════════════════════════
//  hbridge_guard.h — the nFAULT/inrush state machine (library v1.2.1+)
//
//  Since DCCInterfaceMaster-TMC 1.2.1 (Aiko, Oct 2026) the H-bridges run
//  in PH/EN mode with IMODE "quad-level 1": the DRV8874 no longer chops
//  (no ITRIP), so EVERY nFAULT is an OCP — the chip switched its outputs
//  off and retries after ~2ms. And startInrushMode(ms) starts the inrush
//  pattern on EN IMMEDIATELY (2.5us on / 17.5us off), no longer after the
//  packet in flight.
//
//  So the old IGNORE/WATCH classification is gone. Agreed with Rob:
//    - EVERY nFAULT starts an inrush, straight from the nFAULT interrupt
//      (isrFault()), so the pattern is on the track within microseconds.
//    - It applies to all three bridges: DCC, SM and CDE share the same
//      PH/EN pins, so there is ONE state machine for all of them. The
//      bridge whose nFAULT started an episode is remembered for the log
//      and the statistics. the booster bridge (CDE + LocoNet boosters) only takes part while in use (sys.boost_enable or sys.cde_enable)
//      (otherwise its nFAULT pin floats). SM only while programming
//      (DccHal sets Params::mask): a short on the layout couples into
//      the nFAULT pin of a bridge with nothing connected.
//    - The number of inrush attempts per episode is configurable: a
//      short right after the first inrush is too optimistic.
//
//      NORMAL ──nFAULT (ISR starts inrush 1)──▶ INRUSH ──library done──▶ VERIFY
//         ▲                                        ▲                        │
//         │                                        └── nFAULT, attempt<max ─┤
//         └──────────── no nFAULT for verify time ──────────────────────────┤
//      SHORT ◀──────────────────── nFAULT, attempt == max ─────────────────┘
//      SHORT ◀── power estimate over limit (DCC/SM, from NORMAL)
//
//   NORMAL   DCC on, ISR armed. SENSE is peak-held for the power estimate.
//   INRUSH   the library sends the pattern for `inrushMs` (ending at a
//            packet boundary) and repeats the packet in flight. nFAULT
//            edges are only counted; the SENSE curve of the bridge that
//            started the episode is measured per `measUs` window and
//            logged when the run ends. Over when isInrushModeEnabled()
//            returns false (polled).
//   VERIFY   normal DCC again for `verifyUs`. The ISR is re-armed while
//            attempts are left, so a new nFAULT starts the next inrush
//            at once; on the last attempt any nFAULT = SHORT.
//   SHORT    the host cuts power (and schedules its automatic restart).
//
//  Threading: the nFAULT GPIO interrupt and loop() both run on core0.
//  The ISR does: record the edge (NFaultSource), then — if armed —
//  disarm, start the inrush, bump a sequence number. Everything else
//  (counting attempts, deciding SHORT, logging) happens here in loop().
//  An edge is pushed into the ring and the sequence bumped in the same
//  ISR, so loop() re-reads the sequence before it interprets each edge.
// ═══════════════════════════════════════════════════════════════
class HBridgeGuard {
public:
    // CamelCase on purpose: the DCC library headers #define SHORT, ON, OFF,
    // ESTOP and SERVICE.
    enum class State : uint8_t { Normal, Inrush, Verify, Shorted };

    static constexpr uint8_t NB = 3;            // bridges: 0 DCC, 1 SM, 2 CDE
    static constexpr uint8_t MAX_TRIES = 10;

    struct Params {
        uint16_t inrushMs;      // pattern duration per attempt (library caps at 50)
        uint8_t  maxTries;      // inrush attempts per episode, 1..MAX_TRIES
        uint32_t verifyUs;      // quiet time after an inrush
        uint32_t measUs;        // SENSE curve window during inrush
        uint8_t  mask;          // bridges that take part (bit b = bridge b)
    };
    // Current limit, per bridge (Rob & Aiko, Oct 2026: shown and set in
    // mA). Internally still the time-averaged I^2 x RDS(on) of the chip
    // (that is what heats it); the equivalent current is sqrt(P / RDS),
    // i.e. the RMS current. limitMa == 0 disables it (CDE).
    struct PowerParams {
        uint32_t scaleMvA, rdsMohm, limitMa;
        uint8_t  shift;
    };
    static uint32_t mwToMa(uint32_t mw, uint32_t rdsMohm) {
        if (!rdsMohm) return 0;
        return (uint32_t)(1000.0f * sqrtf((float)mw / (float)rdsMohm) + 0.5f);
    }
    struct Hooks {
        void (*startInrush)(void* ctx, uint16_t ms)                 = nullptr;  // ISR-safe!
        bool (*inrushRunning)(void* ctx)                            = nullptr;
        void (*shortCircuit)(void* ctx, uint8_t bridge, const char* why) = nullptr;
        void* ctx                                                   = nullptr;
    };

    void begin(const char* const names[NB], const Hooks& h) {
        for (uint8_t b = 0; b < NB; b++) _br[b].name = names[b];
        _h = h;
    }

    // ── ISR side ──────────────────────────────────────────────
    // Call from the nFAULT interrupt after NFaultSource::isrEdge()
    // reported a falling edge. Must stay minimal.
    void isrFault(uint8_t b) {
        if (!_armed) return;
        if (!(_isrMask & (1u << b))) return;
        _armed = false;
        _isrBridge = b;
        _isrUs = micros();
        if (_h.startInrush) _h.startInrush(_h.ctx, _isrMs);
        _isrSeq = _isrSeq + 1;
    }

    // ── loop side ─────────────────────────────────────────────
    // Fresh start (power-on). Statistics are kept.
    void reset(uint32_t nowUs) {
        _now = nowUs;
        _state = State::Normal;
        _seenSeq = _isrSeq;
        for (auto& br : _br) { br.pwr.reset(); br.pwrLastUs = nowUs; br.peakMv = 0; }
        _on = true;
        _onUs = nowUs;
        _armed = true;
    }
    // After a SHORT that switched off only one bridge (DccHal): back to
    // NORMAL and armed for the bridges still running. Unlike reset() the
    // power-on moment and power estimates of the others are kept.
    void resume(uint32_t nowUs) {
        _now = nowUs;
        _state = State::Normal;
        _seenSeq = _isrSeq;
        for (auto& br : _br) { br.pwrLastUs = nowUs; br.peakMv = 0; }
        _armed = true;
    }
    // Track power is off: nothing may start, nothing is pending.
    void idle() {
        if (_on) { _on = false; _offUs = micros(); }
        _armed = false;
        _seenSeq = _isrSeq;
        if (_state != State::Shorted) _state = State::Normal;
    }

    // Parameters that the ISR uses; call before update().
    void setIsrParams(const Params& p) {
        _isrMs   = clampMs(p.inrushMs);
        _isrMask = p.mask;
    }

    // While track power is off: still collect the completed nFAULT pulses
    // (statistics + short-pulse log), so glitches caused by switching
    // the bridges off are seen too. Falling edges are discarded by the
    // caller; nothing is decided here.
    void drainPulses(NFaultSource* const src[NB]) {
        _now = micros();
        for (uint8_t b = 0; b < NB; b++) takePulses(*src[b], b);
    }

    void feedSense(uint8_t b, uint16_t mv) {
        if (b < NB && mv > _br[b].peakMv) _br[b].peakMv = mv;
    }

    // Every loop() pass while track power is on.
    void update(NFaultSource* const src[NB], const Params& p,
                const PowerParams pp[NB], uint32_t nowUs) {
        _now = nowUs;
        _p   = p;
        if (_p.maxTries < 1) _p.maxTries = 1;
        if (_p.maxTries > MAX_TRIES) _p.maxTries = MAX_TRIES;
        if (_p.measUs < 100) _p.measUs = 100;
        setIsrParams(_p);

        for (uint8_t b = 0; b < NB; b++) takePulses(*src[b], b);

        checkSeq();

        // Inrush still running? Sampled once, with the time of sampling:
        // edges before tObs belong to the inrush, later ones to VERIFY.
        bool     ended = false;
        uint32_t tObs  = 0;
        if (_state == State::Inrush) {
            bool running = _h.inrushRunning ? _h.inrushRunning(_h.ctx) : false;
            tObs = micros();
            if (running && (uint32_t)(tObs - _inrushStart) > INRUSH_STUCK_US) {
                traceLog().logf(TraceLevel::WARNING, TraceSource::HBRIDGE,
                                "inrush still running after %lums -> treated as over",
                                (unsigned long)((tObs - _inrushStart) / 1000));
                running = false;
            }
            ended = !running;
        }

        for (uint8_t b = 0; b < NB; b++) {
            uint32_t t;
            while (src[b]->popFall(t)) {
                if (!(_p.mask & (1u << b))) continue;     // not taking part (CDE off)
                checkSeq();
                if (ended && _state == State::Inrush && reached(t, tObs)) finishInrush(tObs);
                onEdge(b, t);
                if (_state == State::Shorted) return;
            }
        }
        if (ended && _state == State::Inrush) finishInrush(tObs);

        if (_state == State::Verify && reached(_now, _verifyStart + _p.verifyUs)) verifyOk();

        if (_state == State::Normal) {
            for (uint8_t b = 0; b < NB; b++) {
                powerStage(b, pp[b]);
                if (_state == State::Shorted) return;
            }
        } else if (_state == State::Inrush) {
            curveStage();
        }
    }

    // ── read-only view for the web interface ──────────────────
    State       state()       const { return _state; }
    const char* stateName()   const { return nameOf(_state); }
    uint8_t     attempt()     const { return _attempt; }
    uint8_t     maxTries()    const { return _p.maxTries; }
    uint32_t    episodes()    const { return _episodes; }
    uint32_t    inrushRuns()  const { return _inrushRuns; }
    uint32_t    verifyOkTotal() const { uint32_t s = 0; for (auto v : _okAt) s += v; return s; }
    // Episodes that ended well after exactly k inrush runs (1..MAX_TRIES).
    uint32_t    okAfter(uint8_t k) const { return (k >= 1 && k <= MAX_TRIES) ? _okAt[k - 1] : 0; }
    uint32_t    shortCount()  const { return _shortCount; }
    const char* lastReason()  const { return _reason; }
    const char* lastEpisode() const { return _lastEpisode; }

    struct LowStats {
        uint32_t n = 0, minUs = 0, maxUs = 0;
        uint64_t sumUs = 0;
        uint32_t avgUs() const { return n ? (uint32_t)(sumUs / n) : 0; }
    };
    static constexpr uint32_t FAST_MS = 1000;
    struct BridgeView {
        const char* name;
        uint32_t episodes, inrushEdges, verifyEdges, shorts;
        uint32_t minGapMs, fast; uint8_t burstMax;
        uint32_t currentMa, currentMaxMa;   // RMS current estimate now / highest
        LowStats low;
    };
    BridgeView bridge(uint8_t b) const {
        const Br& br = _br[b < NB ? b : 0];
        return BridgeView{ br.name, br.episodes, br.inrushEdges, br.verifyEdges, br.shorts,
                           br.minGapMs, br.fast, br.burstMax,
                           mwToMa(br.pwr.equivalentMw(), br.rdsMohm),
                           mwToMa(br.pwrMaxMw, br.rdsMohm), br.low };
    }

    void resetStats() {
        _episodes = _inrushRuns = _shortCount = 0;
        for (auto& v : _okAt) v = 0;
        _reason[0] = '\0';
        _lastEpisode[0] = '\0';
        for (auto& br : _br) {
            br.episodes = br.inrushEdges = br.verifyEdges = br.shorts = 0;
            br.minGapMs = br.fast = 0; br.burstMax = 0;
            br.epN = br.epHead = 0;
            br.pwrMaxMw = 0;
            br.low = LowStats{};
        }
    }

    static const char* nameOf(State s) {
        switch (s) {
            case State::Normal:  return "NORMAL";
            case State::Inrush:  return "INRUSH";
            case State::Verify:  return "VERIFY";
            case State::Shorted: return "SHORT";
        }
        return "?";
    }

private:
    // The library ends the pattern at a packet boundary after at most
    // 50ms; well beyond that something is wrong — do not hang in INRUSH.
    static constexpr uint32_t INRUSH_STUCK_US = 100000;
    static constexpr uint8_t  MAX_WINDOWS = 50;
    static constexpr uint8_t  PULSE_MAX = 8;
    static constexpr uint8_t  EP_RING = 16;
    static constexpr uint32_t SHORT_PULSE_US = 500;
    static constexpr uint8_t  SHORT_LOG_MAX  = 5; 

    static bool reached(uint32_t t, uint32_t deadline) { return (int32_t)(t - deadline) >= 0; }
    static uint16_t clampMs(uint16_t ms) { return ms < 1 ? 1 : (ms > 50 ? 50 : ms); }

    // An inrush the ISR started since we last looked.
    void checkSeq() {
        uint32_t seq = _isrSeq;
        if (seq == _seenSeq) return;
        _seenSeq = seq;
        uint8_t  b = _isrBridge;
        uint32_t t = _isrUs;
        if (_state == State::Normal)      newEpisode(b, t);
        else if (_state == State::Verify) nextAttempt(b, t);
        // INRUSH/SHORT: the ISR is not armed then; nothing to do.
    }

    // An edge that the ISR did NOT turn into an inrush (it came between
    // the end of a run and re-arming, or the ISR was not armed): the loop
    // starts the inrush itself, or it is the end of the line.
    void startFromLoop() {
        noInterrupts();
        _armed = false;
        interrupts();
        if (_h.startInrush) _h.startInrush(_h.ctx, _isrMs);
    }

    void onEdge(uint8_t b, uint32_t t) {
        switch (_state) {
        case State::Normal:
            startFromLoop();
            newEpisode(b, t);
            break;
        case State::Inrush:
            _br[b].inrushEdges++;
            _runEdges[b]++;
            if (b == _epBridge && _winEdges < 255) _winEdges++;
            break;
        case State::Verify:
            if (!reached(t, _verifyStart)) {          // tail of the run just ended
                _br[b].inrushEdges++;
                _runEdges[b]++;
                break;
            }
            _br[b].verifyEdges++;
            if (_attempt < _p.maxTries) {
                startFromLoop();
                nextAttempt(b, t);
            } else {
                char why[64];
                snprintf(why, sizeof(why), "%s nFAULT %luus after inrush %u/%u",
                         _br[b].name, (unsigned long)(t - _verifyStart),
                         (unsigned)_attempt, (unsigned)_p.maxTries);
                goShort(b, why);
            }
            break;
        default:
            break;
        }
    }

    void newEpisode(uint8_t b, uint32_t t) {
        _episodes++;
        _epBridge  = b;
        // The flank's own timestamp (NFaultSource) is taken a few us
        // BEFORE t (the ISR starts the inrush in between), so without a
        // margin the pulse that started the episode fell outside it and
        // the log said "no completed pulse".
        _epStartUs = t - 100;
        _attempt   = 0;
        _pulseN = 0; _pulseMore = 0;
        Br& br = _br[b];
        br.episodes++;
        uint32_t ms = millis();
        noteEpisodeTiming(br, ms);
        if (br.lastEpMs && br.episodes > 1) {
            uint32_t gap = ms - br.lastEpMs;
            traceLog().logf(TraceLevel::INFO, TraceSource::HBRIDGE,
                            "%s nFAULT, episode %lu (+%lu.%lus) -> inrush",
                            br.name, (unsigned long)_episodes,
                            (unsigned long)(gap / 1000), (unsigned long)((gap % 1000) / 100));
        } else {
            traceLog().logf(TraceLevel::INFO, TraceSource::HBRIDGE,
                            "%s nFAULT, episode %lu -> inrush", br.name, (unsigned long)_episodes);
        }
        br.lastEpMs = ms;
        enterInrush(t);
    }

    void nextAttempt(uint8_t b, uint32_t t) {
        traceLog().logf(TraceLevel::INFO, TraceSource::HBRIDGE,
                        "%s nFAULT %luus into verify -> inrush %u/%u",
                        _br[b].name, (unsigned long)(t - _verifyStart),
                        (unsigned)(_attempt + 1), (unsigned)_p.maxTries);
        enterInrush(t);
    }

    void enterInrush(uint32_t t) {
        _attempt++;
        _inrushRuns++;
        _state       = State::Inrush;
        _inrushStart = t;
        for (auto& e : _runEdges) e = 0;
        _curveN   = 0;
        _winStart = _now;
        _winEdges = 0;
        _br[_epBridge].peakMv = 0;
    }

    void finishInrush(uint32_t tEnd) {
        closeWindow();
        logRun(tEnd);
        _state       = State::Verify;
        _verifyStart = tEnd;
        // Re-arm: while attempts are left the ISR starts the next inrush
        // itself; on the last attempt it stays disarmed (nFAULT = SHORT).
        // (The ISR is disarmed during INRUSH, so no trigger can be pending.)
        _armed = (_attempt < _p.maxTries);
    }

    void verifyOk() {
        // An nFAULT may have started the next inrush from the ISR after
        // this pass looked: then that wins. Checked with interrupts off,
        // so nothing can slip in between the check and re-arming.
        noInterrupts();
        bool pending = (_isrSeq != _seenSeq);
        if (!pending) _armed = true;
        interrupts();
        if (pending) { checkSeq(); return; }
        if (_attempt >= 1 && _attempt <= MAX_TRIES) _okAt[_attempt - 1]++;
        const char* pl = pulseText();
        snprintf(_lastEpisode, sizeof(_lastEpisode), "%s: ok after %u inrush%s",
                 _br[_epBridge].name, (unsigned)_attempt, pl);
        traceLog().logf(TraceLevel::INFO, TraceSource::HBRIDGE,
                        "%s verify ok after inrush %u/%u -> normal%s",
                        _br[_epBridge].name, (unsigned)_attempt, (unsigned)_p.maxTries, pl);
        _state = State::Normal;
        for (auto& br : _br) { br.pwrLastUs = _now; br.peakMv = 0; }
    }

    void goShort(uint8_t b, const char* why) {
        noInterrupts();
        _armed = false;
        interrupts();
        snprintf(_reason, sizeof(_reason), "%s", why);
        _state = State::Shorted;
        _shortCount++;
        _br[b].shorts++;
        if (_attempt) {
            snprintf(_lastEpisode, sizeof(_lastEpisode), "%s: SHORT after %u inrush%s",
                     _br[_epBridge].name, (unsigned)_attempt, pulseText());
        }
        traceLog().logf(TraceLevel::WARNING, TraceSource::HBRIDGE, "-> SHORT: %s", _reason);
        if (_h.shortCircuit) _h.shortCircuit(_h.ctx, b, _reason);
    }

    // ── power estimate (NORMAL only) ──────────────────────────
    void powerStage(uint8_t b, const PowerParams& pp) {
        Br& br = _br[b];
        br.rdsMohm = pp.rdsMohm;
        if (pp.limitMa == 0 || pp.rdsMohm == 0) { br.peakMv = 0; br.pwrLastUs = _now; return; }
        uint32_t limitMw = (uint32_t)(((uint64_t)pp.limitMa * pp.limitMa * pp.rdsMohm) / 1000000ULL);
        uint32_t el = _now - br.pwrLastUs;
        if (el < 1000) return;
        uint32_t ms    = el / 1000;
        uint8_t  steps = ms > 16 ? 16 : (uint8_t)ms;
        br.pwr.integrate(br.peakMv, pp.scaleMvA, pp.rdsMohm, pp.shift, steps);
        br.pwrLastUs += ms * 1000;
        br.peakMv     = 0;
        uint32_t mw = br.pwr.equivalentMw();
        if (mw > br.pwrMaxMw) br.pwrMaxMw = mw;
        if (mw >= limitMw) {
            char why[64];
            snprintf(why, sizeof(why), "%s sustained current %lu mA >= %lu mA",
                     br.name, (unsigned long)mwToMa(mw, pp.rdsMohm), (unsigned long)pp.limitMa);
            _attempt = 0;
            goShort(b, why);
        }
    }

    // ── inrush SENSE curve (measurement only) ─────────────────
    void curveStage() {
        if (reached(_now, _winStart + _p.measUs)) closeWindow();
    }
    void closeWindow() {
        if (_curveN < MAX_WINDOWS) {
            _curve[_curveN]      = _br[_epBridge].peakMv;
            _curveEdges[_curveN] = _winEdges;
            _curveN++;
        }
        _br[_epBridge].peakMv = 0;
        _winEdges = 0;
        _winStart = _now;
    }
    // SENSE saturates at the top of the ADC range (~3230mV); a value with
    // an edge count coincided with nFAULT. On the DCC bridge 499 mV/A, SM
    // 2490 mV/A (see dcc.sense_mv_a / sm.sense_mv_a).
    void logRun(uint32_t tEnd) {
        traceLog().logf(TraceLevel::INFO, TraceSource::HBRIDGE,
                        "inrush %u/%u over after %lu.%lums, nFAULT edges during: DCC %u SM %u CDE %u",
                        (unsigned)_attempt, (unsigned)_p.maxTries,
                        (unsigned long)((tEnd - _inrushStart) / 1000),
                        (unsigned long)(((tEnd - _inrushStart) % 1000) / 100),
                        (unsigned)_runEdges[0], (unsigned)_runEdges[1], (unsigned)_runEdges[2]);
        uint8_t i = 0;
        while (i < _curveN) {
            char buf[TRACE_LOG_MSG_MAX];
            int n = snprintf(buf, sizeof(buf), "%s curve, peak mV[/nFAULT edges] per %luus:",
                             _br[_epBridge].name, (unsigned long)_p.measUs);
            uint8_t cnt = 0;
            while (i < _curveN && cnt < 10 && n > 0 && n < (int)sizeof(buf) - 12) {
                if (_curveEdges[i])
                    n += snprintf(buf + n, sizeof(buf) - n, " %u/%u", (unsigned)_curve[i], (unsigned)_curveEdges[i]);
                else
                    n += snprintf(buf + n, sizeof(buf) - n, " %u", (unsigned)_curve[i]);
                i++; cnt++;
            }
            traceLog().logf(TraceLevel::INFO, TraceSource::HBRIDGE, "%s", buf);
        }
    }

    // ── nFAULT pulse lengths (statistics only) ────────────────
    // Every completed low pulse goes into its bridge's statistics; those
    // of the episode's own bridge since the episode started are also
    // listed (first 8) on the episode's closing log line. With quad-level
    // 1 every pulse should be an OCP: ~1900-2000us.
    void takePulses(NFaultSource& src, uint8_t b) {
        uint32_t f, low;
        while (src.peekPulse(f, low)) {
            if (!reached(_now, f + low)) return;
            src.dropPulse();
            LowStats& st = _br[b].low;
            if (st.n == 0 || low < st.minUs) st.minUs = low;
            if (low > st.maxUs) st.maxUs = low;
            st.sumUs += low; st.n++;
            if (low < SHORT_PULSE_US) logShortPulse(b, f, low);
            if (_state != State::Normal && b == _epBridge && reached(f, _epStartUs)) {
                if (_pulseN < PULSE_MAX) _pulses[_pulseN++] = low;
                else if (_pulseMore < 0xFFFF) _pulseMore++;
            }
        }
    }
    // ── short nFAULT pulses (diagnostics, Rob/Aiko Oct 2026) ──
    // With IMODE quad-level 1 every nFAULT should be an OCP, held low for
    // ~1.9ms. Pulses of a few to tens of us were seen anyway, outside the
    // episodes and on SM/CDE with nothing connected. Each one is logged
    // with what was going on at that moment, to find their cause. At most
    // SHORT_LOG_MAX lines per second; the rest are counted and reported.
    void logShortPulse(uint8_t b, uint32_t f, uint32_t low) {
        uint32_t ms = millis();
        if ((uint32_t)(ms - _shortLogWinMs) >= 1000) {
            if (_shortLogDropped)
                traceLog().logf(TraceLevel::INFO, TraceSource::HBRIDGE,
                                "short nFAULT pulses: %u more not logged", (unsigned)_shortLogDropped);
            _shortLogWinMs = ms; _shortLogN = 0; _shortLogDropped = 0;
        }
        if (_shortLogN >= SHORT_LOG_MAX) { if (_shortLogDropped < 0xFFFF) _shortLogDropped++; return; }
        _shortLogN++;
        char ctx[56];
        if (!_on) {
            snprintf(ctx, sizeof(ctx), "track power off, %ldus after switching off",
                     (long)(int32_t)(f - _offUs));
        } else if ((uint32_t)(f - _onUs) < 1000000UL) {
            snprintf(ctx, sizeof(ctx), "%luus after power on, %s",
                     (unsigned long)(f - _onUs), nameOf(_state));
        } else if (_state == State::Inrush || _state == State::Verify) {
            snprintf(ctx, sizeof(ctx), "%s %u/%u, episode bridge %s",
                     nameOf(_state), (unsigned)_attempt, (unsigned)_p.maxTries, _br[_epBridge].name);
        } else {
            snprintf(ctx, sizeof(ctx), "%s", nameOf(_state));
        }
        bool inUse = (_p.mask & (1u << b)) != 0;
        traceLog().logf(TraceLevel::INFO, TraceSource::HBRIDGE,
                        "%s short nFAULT pulse %luus (%s%s)", _br[b].name,
                        (unsigned long)low, ctx, inUse ? "" : ", bridge not in use");
    }

    const char* pulseText() {
        int n = 0;
        _pulseBuf[0] = '\0';
        if (!_pulseN) { snprintf(_pulseBuf, sizeof(_pulseBuf), ", no completed pulse"); return _pulseBuf; }
        n = snprintf(_pulseBuf, sizeof(_pulseBuf), ", low us:");
        for (uint8_t i = 0; i < _pulseN && n > 0 && n < (int)sizeof(_pulseBuf) - 8; i++)
            n += snprintf(_pulseBuf + n, sizeof(_pulseBuf) - n, " %lu", (unsigned long)_pulses[i]);
        if (_pulseMore && n > 0 && n < (int)sizeof(_pulseBuf) - 8)
            snprintf(_pulseBuf + n, sizeof(_pulseBuf) - n, " +%u", (unsigned)_pulseMore);
        return _pulseBuf;
    }

    // ── per bridge ────────────────────────────────────────────
    struct Br {
        const char*    name = "";
        uint32_t       episodes = 0, inrushEdges = 0, verifyEdges = 0, shorts = 0;
        LowStats       low;
        // episodes in time
        uint32_t       lastEpMs = 0;
        uint32_t       epTs[EP_RING] = {0};
        uint8_t        epHead = 0, epN = 0;
        uint32_t       minGapMs = 0, fast = 0;
        uint8_t        burstMax = 0;
        // power estimate + SENSE peak hold
        PowerEstimator pwr;
        uint32_t       pwrLastUs = 0, pwrMaxMw = 0;
        uint32_t       rdsMohm = 0;          // for the mA display
        uint16_t       peakMv = 0;
    };
    static void noteEpisodeTiming(Br& br, uint32_t ms) {
        if (br.epN) {
            uint8_t  prev = (uint8_t)((br.epHead + EP_RING - 1) % EP_RING);
            uint32_t gap  = ms - br.epTs[prev];
            if (br.minGapMs == 0 || gap < br.minGapMs) br.minGapMs = gap ? gap : 1;
            if (gap < FAST_MS) br.fast++;
        }
        br.epTs[br.epHead] = ms;
        br.epHead = (uint8_t)((br.epHead + 1) % EP_RING);
        if (br.epN < EP_RING) br.epN++;
        uint8_t inWin = 0;
        for (uint8_t i = 0; i < br.epN; i++)
            if ((uint32_t)(ms - br.epTs[i]) < FAST_MS) inWin++;
        if (inWin > br.burstMax) br.burstMax = inWin;
    }

    // ── state ─────────────────────────────────────────────────
    Hooks          _h{};
    Params         _p{10, 3, 5000, 1000, 0x03};
    State          _state = State::Normal;
    uint32_t       _now = 0;
    Br             _br[NB];

    // ISR shared
    volatile bool     _armed = false;
    volatile uint8_t  _isrMask = 0x03;
    volatile uint16_t _isrMs = 10;
    volatile uint8_t  _isrBridge = 0;
    volatile uint32_t _isrUs = 0;
    volatile uint32_t _isrSeq = 0;
    uint32_t          _seenSeq = 0;

    // track power on/off moments, short-pulse log rate limit
    bool           _on = false;
    uint32_t       _onUs = 0, _offUs = 0;
    uint32_t       _shortLogWinMs = 0;
    uint8_t        _shortLogN = 0;
    uint16_t       _shortLogDropped = 0;

    // episode
    uint8_t        _epBridge = 0;
    uint32_t       _epStartUs = 0;
    uint8_t        _attempt = 0;
    uint32_t       _inrushStart = 0;
    uint32_t       _verifyStart = 0;
    uint16_t       _runEdges[NB] = {0};

    // curve
    uint16_t       _curve[MAX_WINDOWS] = {0};
    uint8_t        _curveEdges[MAX_WINDOWS] = {0};
    uint8_t        _curveN = 0, _winEdges = 0;
    uint32_t       _winStart = 0;

    // pulses of the current episode
    uint32_t       _pulses[PULSE_MAX] = {0};
    uint8_t        _pulseN = 0;
    uint16_t       _pulseMore = 0;
    char           _pulseBuf[64] = "";

    // statistics
    uint32_t       _episodes = 0, _inrushRuns = 0, _shortCount = 0;
    uint32_t       _okAt[MAX_TRIES] = {0};
    char           _reason[64] = "";
    char           _lastEpisode[96] = "";
};
