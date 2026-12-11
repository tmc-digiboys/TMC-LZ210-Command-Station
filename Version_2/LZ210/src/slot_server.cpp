// ═══════════════════════════════════════════════════════════════
//  slot_server.cpp
//
//  Corrections relative to the first version:
//    - MODULE_ID_LOCONET → ModuleId::LOCONET_HAL
//    - EventType → EvType  (per module_arch.h)
//    - ev.active → ev.state  (per Event struct)
//    - extension field removed from LocoBase (does not exist)
//    - _savedIrq removed (lockRead uses spin_lock_blocking)
// ═══════════════════════════════════════════════════════════════

#include "slot_server.h"
#include "loconet_module.h"    // gLocoNet.slotServer() — see the registerHandler() call below
#include "xpressnet_handler.h"  // for gCentrale.shortCircuit
#include "trace_log.h"
#include "eeprom_store.h"       // eepromStore() — "ln.fn_ext_echo", "ln.tx_pause_s"
#include <Arduino.h>
#include <cstring>

// ── Constructor ──────────────────────────────────────────────

// SlotServer() — stores references to the shared LocoRepository,
// CommandBus and EventBus, and registers a lambda handler for every
// LocoNet opcode this class cares about with the given
// LocoNetDispatcher, each simply forwarding to the corresponding
// private _handle*() method. This wires up the full OPC dispatch
// table in one place at construction time, rather than requiring the
// dispatcher itself to know about SlotServer's internals.
SlotServer::SlotServer(LocoNetDispatcher& dispatcher,
                       LocoRepository&    repo,
                       CommandBus&        cmdBus,
                       EventBus&          evtBus)
    : _dispatcher(dispatcher), _repo(repo), _cmdBus(cmdBus), _evtBus(evtBus)
{
    dispatcher.onPacket(OPC_LOCO_ADR,     [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleLocoAdr    (dispatcher,p); });
    dispatcher.onPacket(OPC_MOVE_SLOTS,   [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleMoveSlots  (dispatcher,p); });
    dispatcher.onPacket(OPC_RQ_SL_DATA,   [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleRqSlotData (dispatcher,p); });
    dispatcher.onPacket(OPC_WR_SL_DATA,   [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleWrSlotData (dispatcher,p); });
    dispatcher.onPacket(OPC_SLOT_STAT1,   [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleSlotStat1  (dispatcher,p); });
    dispatcher.onPacket(OPC_LOCO_SPD,     [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleLocoSpd    (dispatcher,p); });
    dispatcher.onPacket(OPC_LOCO_DIRF,    [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleLocoDirf   (dispatcher,p); });
    dispatcher.onPacket(OPC_LOCO_SND,     [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleLocoSnd    (dispatcher,p); });
    dispatcher.onPacket(OPC_CONSIST_FUNC, [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleConsistFunc(dispatcher,p); });
    dispatcher.onPacket(OPC_LINK_SLOTS,   [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleLinkSlots  (dispatcher,p); });
    dispatcher.onPacket(OPC_UNLINK_SLOTS, [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleUnlinkSlots(dispatcher,p); });
    dispatcher.onPacket(OPC_SW_REQ,       [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleSwReq      (dispatcher,p); });
    dispatcher.onPacket(OPC_SW_STATE,     [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleSwState    (dispatcher,p); });
    dispatcher.onPacket(OPC_SW_ACK,       [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleSwAck      (dispatcher,p); });
    dispatcher.onPacket(OPC_GPON,         [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleGpOn       (dispatcher,p); });
    dispatcher.onPacket(OPC_INPUT_REP,    [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleInputRep   (dispatcher,p); });
    // OPC_A3: F9-F12 (Uhlenbrock/Intellibox extension, also used by FRED)
    // NOTE: unlike every other opcode registered above, 0xA3 is NOT part
    // of the Digitrax LocoNet(r) Personal Use Edition 1.0 specification
    // (Oct 1997) — it does not appear in that document's OPCODE SUMMARY.
    // It is a manufacturer-specific extension (Uhlenbrock Elektronik GmbH,
    // "Intellibox II"), which has since become a de-facto standard also
    // used by other devices such as the FREMO Fred. See _handleLocoF9F12()
    // below for the full note.
    dispatcher.onPacket(0xA3,             [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleLocoF9F12  (dispatcher,p); });
    // 0xD4 0x20: F5-F28 in groups (Uhlenbrock Intellibox II style, used
    // by e.g. the Piko handheld). Also not in the Digitrax PE spec —
    // see _handleUhliFun()'s block comment.
    dispatcher.onPacket(0xD4,             [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleUhliFun    (dispatcher,p); });
    // OPC_IMM_PACKET: raw DCC packet — Rocrail's way of sending F9-F28
    // (see _handleImmPacket()).
    dispatcher.onPacket(OPC_IMM_PACKET,   [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleImmPacket  (dispatcher,p); });
    dispatcher.onPacket(OPC_GPOFF,        [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleGpOff      (dispatcher,p); });
    dispatcher.onPacket(OPC_IDLE,         [this,&dispatcher](const LnMsg* p){ traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "RX", p->data, p->length()); _handleIdle       (dispatcher,p); });

    // EventBus: receives ACCESSORY_STATE events from other protocol
    // modules (XpressNet, Z21) so a turnout command originating there
    // is also genuinely transmitted onto the physical LocoNet bus as
    // an OPC_SW_REQ — see onEvent()'s own comment for the full
    // rationale (Rob: a genuine LocoNet feedback module's own address-
    // learning procedure requires seeing this opcode on the bus, which
    // previously never happened for a turnout driven from XpressNet/
    // Z21, since that command only ever reached the DCC track output).
    // The EventBus itself skips a handler whose registered moduleId
    // matches the event's own sourceId, so this cannot echo back an
    // ACCESSORY_STATE this same module just published from a genuine,
    // physical OPC_SW_REQ it received (see _publishAccessoryEvent()).
    //
    // Registration itself happens in LocoNetModule::begin(), NOT here
    // in the constructor — see that method's own comment for why
    // (confirmed necessary, not just a style choice: registering here
    // caused the handler to silently never fire at all, tracked down
    // to this constructor running during global static object
    // initialisation — for gLocoNet, a global object — before
    // EventBus::instance()'s own static data is guaranteed to be
    // ready, a classic "static initialisation order" hazard; every
    // other module's own registerHandler() call already avoided this
    // by living in begin(), called explicitly later, from setup()).
}

// ═══════════════════════════════════════════════════════════════
//  TX Queue — messages are sent outside of OPC callbacks so that
//  the CD backoff timer has a chance to elapse before transmission
// ═══════════════════════════════════════════════════════════════

// _queueMsg() — appends one message to the ring-style TX queue.
// Drops the message if the queue is already full (the next write
// index would collide with _txHead) rather than blocking or
// overwriting an existing entry, and returns false in that case.
bool SlotServer::_queueMsg(const LnMsg& msg)
{
    uint8_t next = (_txTail + 1) % LN_TX_QUEUE_SIZE;
    if (next == _txHead) return false;  // full
    _txQueue[_txTail] = msg;
    _txTail = next;
    return true;
}

// _flushQueue() — sends every currently queued message, in FIFO
// order, via transmit(). LocoNetPhy::send() itself waits out bus
// activity, CD/priority backoff and collisions (up to 25 attempts), so
// anything other than LN_IDLE is a final failure, not "busy, try
// later". Every message therefore leaves the queue, sent or not.
// Before 2026-12-06 a failed message stayed at the head of the queue
// and was retried on every loop for ever (no LocoNet bus power →
// no echo), blocking core1 and every later LocoNet message.
void SlotServer::_flushQueue(LocoNetDispatcher& dispatcher)
{
    (void)dispatcher;
    while (_txHead != _txTail) {
        LnMsg& msg = _txQueue[_txHead];
        if (transmit(msg) == LN_IDLE)
            traceLog().logBytes(TraceLevel::DEBUG, TraceSource::LNET, "TX", msg.data, msg.length());
        _txHead = (_txHead + 1) % LN_TX_QUEUE_SIZE;
    }
}

// transmit() — see slot_server.h's own comment.
LN_STATUS SlotServer::transmit(LnMsg& msg, bool fixChecksum)
{
    if (fixChecksum) writeChecksum(msg);
    LocoNetBus& bus = gLocoNet.bus();
    uint32_t now    = millis();
    uint16_t pauseS = eepromStore().getUint16("ln.tx_pause_s", CFG_LN_TX_PAUSE_S);

    // Paused: deliver to every consumer except the physical bus
    // (Bus::broadcast() skips the `sender`), without blocking core1.
    if (_txFailing && pauseS != 0 &&
        (now - _txLastTryMs) < (uint32_t)pauseS * 1000UL) {
        bus.broadcast(msg, gLocoNet.phyConsumer());
        _txFailRun++;
        _txFailTotal++;
        return LN_RETRY_ERROR;
    }

    _txLastTryMs = now;
    LN_STATUS s = bus.broadcast(msg);

    if (s == LN_IDLE) {
        if (_txFailing) {
            traceLog().logf(TraceLevel::INFO, TraceSource::LNET,
                "TX ok again after %lu s (%lu message(s) not sent on the bus)",
                (unsigned long)((now - _txFailSinceMs) / 1000),
                (unsigned long)_txFailRun);
            _txFailing = false;
            _txFailRun = 0;
        }
        return s;
    }

    _txFailRun++;
    _txFailTotal++;
    if (!_txFailing) {   // one warning per series, not per message
        _txFailing     = true;
        _txFailSinceMs = now;
        if (pauseS != 0)
            traceLog().logf(TraceLevel::WARNING, TraceSource::LNET,
                "TX failed (status %d, no echo?) - LocoNet bus power/jumper? "
                "Retrying the bus every %u s", (int)s, (unsigned)pauseS);
        else
            traceLog().logf(TraceLevel::WARNING, TraceSource::LNET,
                "TX failed (status %d, no echo?) - LocoNet bus power/jumper?", (int)s);
    }
    return s;
}

// ── process() ────────────────────────────────────────────────

// process() — called once per LocoNetModule::loop() iteration. First
// drains the TX queue (outside of any OPC callback). Then, under the repository write
// lock, repeatedly pops the next LocoNet-dirty loco (nextLnDirty())
// and — provided it currently has a real slot assignment and is not
// FREE — releases the lock temporarily to send its updated
// SL_RD_DATA (_sendSlotData(), which itself takes its own read lock),
// then re-acquires the write lock to continue the loop. This
// unlock/resend/relock pattern avoids holding the repository lock
// across the (comparatively slow) act of queuing a LocoNet
// transmission. Returns early (without unlocking a lock it does not
// hold) if either lock attempt times out.
void SlotServer::process(LocoNetDispatcher& dispatcher)
{
    // First drain the TX queue (outside the OPC callbacks)
    _flushQueue(dispatcher);

    if (!_repo.lockWrite(200)) return;
    LocoBase* loco;
    while ((loco = _repo.nextLnDirty()) != nullptr) {
        if (loco->ln.slot != LN_NO_SLOT && loco->ln.stat != LN_STAT_FREE) {
            _repo.unlock();
            _sendSlotData(dispatcher, loco);
            if (!_repo.lockWrite(200)) return;
        }
    }
    _repo.unlock();
}

// ── process100ms() ───────────────────────────────────────────

// process100ms() — called roughly every 100ms (see LocoNetModule::
// loop()). Under the repository write lock, scans every active loco
// that currently holds a real LocoNet slot in the IN_USE state, and —
// if more than LN_SLOT_TIMEOUT_MS has elapsed since that slot's last
// recorded throttle activity — demotes it to IDLE and marks it
// LocoNet-dirty (so the next process() call broadcasts the updated
// SL_RD_DATA, informing any throttle that the slot has gone idle).
// After releasing the lock, calls process() to actually send out any
// resulting dirty-slot broadcasts (and to drain the TX queue) in the
// same cycle, rather than waiting for the next natural process() call.
void SlotServer::process100ms(LocoNetDispatcher& dispatcher)
{
    uint32_t now = millis();
    // Read once per pass, outside the lock (see _echoExtFunctions()).
    bool extEcho = eepromStore().getBool("ln.fn_ext_echo", CFG_LN_FN_EXT_ECHO);
    if (!_repo.lockWrite(500)) return;
    for (uint8_t i = 0; i < _repo.count(); i++) {
        LocoBase* l = const_cast<LocoBase*>(_repo.at(i));
        if (!l || !l->active) continue;
        if (l->ln.slot == LN_NO_SLOT) continue;
        if (l->ln.stat != LN_STAT_IN_USE) continue;
        if ((now - l->ln.lastActivityMs) > LN_SLOT_TIMEOUT_MS) {
            l->ln.stat  = LN_STAT_IDLE;
            l->ln.dirty = true;
            continue;
        }
        // F9-F28 changed by someone else (Rocrail, MultiMaus, Z21,
        // a Fred via A3, ...): tell the LocoNet throttle in D4 format.
        if (extEcho) _echoExtFunctions(l);
    }
    _repo.unlock();
    process(dispatcher);
}

// ═══════════════════════════════════════════════════════════════
//  OPC_LOCO_ADR (0xBF) — a throttle requests a slot for a DCC address
// ═══════════════════════════════════════════════════════════════

// _handleLocoAdr() — decodes the 14-bit DCC address from the
// message's adr_hi/adr_lo fields, and either reuses an existing slot
// for that address or allocates a new one via _assignSlot(). If no
// slot could be assigned (repository full), replies with a LACK
// (ack=0, meaning failure) instead. On success, replies with the
// full SL_RD_DATA for the assigned slot, so the requesting throttle
// learns the slot number and can proceed to claim it.
void SlotServer::_handleLocoAdr(LocoNetDispatcher& dispatcher,
                                 const LnMsg* pkt)
{
    uint16_t addr = ((uint16_t)pkt->la.adr_hi << 7) | pkt->la.adr_lo;

    // Some throttles use OPC_LOCO_ADR with a specific address as THEIR
    // OWN way to ask "give me whatever loco is currently dispatched" —
    // a second, distinct convention from the standard
    // OPC_MOVE_SLOTS <0> <0> "dispatch get" already handled in
    // _handleMoveSlots(). Per Digitrax's own official UT1 throttle
    // manual: "Select address '99' to select a locomotive or consist
    // that has been DISPATCHED from another Digitrax throttle" — and
    // notably, that same manual documents the "BT2 Buddy Throttle" as
    // having "no address selection capability of their own" yet still
    // able to acquire a dispatched loco this way, matching Rob's own
    // Fred (Stop/Shift/F0-F8 only, no numeric address entry at all).
    //
    // Address 0 is handled the same way — confirmed via Rob's own
    // TraceLog that his Fred repeatedly sends OPC_LOCO_ADR(0) while
    // sitting in its own "waiting" state.
    //
    // More generally, ANY address above the genuine, practical DCC
    // range (addr_hi/adr_lo combined never legitimately exceed ~9999
    // for a real loco) is treated the same way — confirmed necessary
    // against Rob's own LocoNet monitor: his Fred was also seen
    // repeatedly requesting "address 32767", which decodes to
    // adr_hi=0xFF, adr_lo=0x7F — an all-bits-set sentinel value, not a
    // genuine address, sent the same way address 0 was. Rather than
    // enumerate every such sentinel value a throttle might use as we
    // happen to discover them one at a time, anything clearly outside
    // the real, valid loco-address space is redirected here — this can
    // only ever help (a genuine loco address is never this large),
    // never misroute an actually-valid request.
    if (addr == 0 || addr == 99 || addr > 9999) {
        _handleDispatchGet(dispatcher);
        return;
    }

    uint8_t slot = _assignSlot(addr, 0, 0);
    if (slot == LN_NO_SLOT) {
        _sendLack(dispatcher, OPC_LOCO_ADR & 0x7F, 0);
        return;
    }

    _sendSlotData(dispatcher, slot);
}

// ═══════════════════════════════════════════════════════════════
//  OPC_MOVE_SLOTS (0xBA) — slot claim/dispatch/move operations
// ═══════════════════════════════════════════════════════════════

// _handleMoveSlots() — implements the four distinct operations that
// share the OPC_MOVE_SLOTS opcode, distinguished by the src/dst slot
// numbers in the message:
//
//   NULL MOVE (src==dst, src!=0): the throttle is claiming a slot it
//   already knows about (typically right after receiving SL_RD_DATA
//   from OPC_LOCO_ADR). Marks that slot IN_USE, refreshes its last-
//   activity timestamp, marks it dirty, and replies with the updated
//   SL_RD_DATA — or a failure LACK if no loco currently holds that
//   slot.
//
//   DISPATCH PUT (dst==0, src!=0): the throttle releases a slot back
//   to the dispatch pool. Demotes the slot from IN_USE/whatever it
//   was to COMMON, clears its throttle ID bytes, marks it dirty, and
//   replies with the updated SL_RD_DATA (or a failure LACK if the
//   slot was not found).
//
//   DISPATCH GET (src==0, dst==0): the throttle asks "give me any
//   available COMMON slot" — scans the repository (under a read
//   lock) for the first active loco whose slot is in the COMMON
//   state and replies with its SL_RD_DATA, or a failure LACK if none
//   is currently available.
//
//   Normal MOVE (any other src/dst combination): copies the dynamic
//   state (speed, direction, functions, LocoNet status/throttle ID)
//   from the src slot's loco entry to the dst slot's loco entry,
//   marks the destination dirty, and frees up the source slot
//   (FREE/LN_NO_SLOT). Always replies with SL_RD_DATA for the
//   destination slot, even if the copy could not actually be
//   performed (e.g. either slot not found) — matching the observed
//   behaviour expected by real LocoNet throttles for this less
//   common operation.
// ═══════════════════════════════════════════════════════════════
void SlotServer::_handleMoveSlots(LocoNetDispatcher& dispatcher,
                                   const LnMsg* pkt)
{
    uint8_t src = pkt->sm.src;
    uint8_t dst = pkt->sm.dest;

    // NULL MOVE: src==dst, src!=0 → activate slot
    if (src == dst && src != 0) {
        if (!_repo.lockWrite(500)) return;
        LocoBase* loco = _repo.findBySlot(src);
        if (loco) {
            loco->ln.stat           = LN_STAT_IN_USE;
            loco->ln.lastActivityMs = millis();
            // Sent directly below, not via the periodic dirty-slot
            // maintenance — see _handleDispatchGet()'s own comment on
            // this exact class of bug (a genuine, confirmed cause of
            // Rob's own Fred seeing duplicate, back-to-back SL_RD_DATA
            // for a single transition) for the full rationale. Applies
            // equally to every other branch in this method and to
            // _handleSlotStat1() — all fixed the same way.
            loco->ln.dirty          = false;
        }
        _repo.unlock();
        if (loco) _sendSlotData(dispatcher, src);
        else      _sendLack(dispatcher, OPC_MOVE_SLOTS & 0x7F, 0);
        return;
    }

    // DISPATCH PUT: dst==0, src!=0 → release the slot
    if (dst == 0 && src != 0) {
        if (!_repo.lockWrite(500)) return;
        LocoBase* loco = _repo.findBySlot(src);
        if (loco) {
            loco->ln.stat  = LN_STAT_COMMON;
            loco->ln.id1   = 0;
            loco->ln.id2   = 0;
            loco->ln.dirty = false;  // see NULL MOVE branch's own comment above
        }
        _repo.unlock();
        // Record this as the slot a subsequent "dispatch get" should
        // hand back — see _lastDispatchedSlot's own comment in
        // slot_server.h for the full rationale.
        if (loco) _lastDispatchedSlot = src;
        if (loco) _sendSlotData(dispatcher, src);
        else      _sendLack(dispatcher, OPC_MOVE_SLOTS & 0x7F, 0);
        return;
    }

    // DISPATCH GET: src==0, dst==0 → see _handleDispatchGet()'s own
    // comment (shared with _handleLocoAdr()'s addr==0 case).
    if (src == 0 && dst == 0) {
        _handleDispatchGet(dispatcher);
        return;
    }

    // Normal MOVE: copy src → dst
    if (!_repo.lockWrite(500)) return;
    LocoBase* srcL = _repo.findBySlot(src);
    LocoBase* dstL = _repo.findBySlot(dst);
    if (srcL && dstL) {
        dstL->speed     = srcL->speed;
        dstL->forward   = srcL->forward;
        dstL->functions = srcL->functions;
        dstL->ln.stat   = srcL->ln.stat;
        dstL->ln.id1    = srcL->ln.id1;
        dstL->ln.id2    = srcL->ln.id2;
        dstL->ln.dirty  = false;  // see NULL MOVE branch's own comment above
        srcL->ln.stat   = LN_STAT_FREE;
        srcL->ln.slot   = LN_NO_SLOT;
        srcL->ln.dirty  = true;  // srcL itself is NOT sent below (only
                                  // dst is) — this one genuinely does
                                  // need the periodic maintenance to
                                  // announce srcL's own new FREE state
    }
    _repo.unlock();
    _sendSlotData(dispatcher, dst);
}

// _handleDispatchGet() — hands back specifically the loco most
// recently released via "dispatch put" (see _lastDispatchedSlot's own
// comment in slot_server.h) — falling back to the first COMMON slot
// found only if nothing is currently recorded as dispatched (e.g.
// after a reboot, or if it was already picked up once and this is a
// genuinely new request with nothing pending), matching prior
// behaviour for that case. Shared by _handleMoveSlots()'s own
// OPC_MOVE_SLOTS <0> <0> case and by _handleLocoAdr()'s addr==0 case
// — see the latter's own comment for why a second call site exists.
void SlotServer::_handleDispatchGet(LocoNetDispatcher& dispatcher)
{
    // Write lock (not read) — see the ln.dirty clear below, which
    // needs to mutate the found loco under the same lock that found
    // it.
    if (!_repo.lockWrite(500)) return;
    uint8_t found = LN_NO_SLOT;
    // Accepts IDLE as well as COMMON here — confirmed necessary via
    // Rob's own, successful reference: dispatchByAddress() now simply
    // creates the slot via _assignSlot() (which leaves it at
    // LN_STAT_IDLE, exactly like a genuine throttle's own fresh
    // OPC_LOCO_ADR request would), rather than also doing an explicit
    // claim/OPC_SLOT_STAT1/dispatch-put dance to force it to COMMON —
    // that fuller dance is what an earlier, DR5000+Rocrail capture
    // showed for a DIFFERENT scenario (Rocrail re-dispatching a loco
    // it already held its own slot for), but is not the only way to
    // reach a Fred-acquirable state, and a genuinely fresh IDLE slot
    // already worked when Rocrail's own native dispatch simply sent a
    // plain OPC_LOCO_ADR through this same codebase's ordinary
    // _handleLocoAdr() path.
    if (_lastDispatchedSlot != LN_NO_SLOT) {
        LocoBase* l = _repo.findBySlot(_lastDispatchedSlot);
        if (l && l->active &&
            (l->ln.stat == LN_STAT_COMMON || l->ln.stat == LN_STAT_IDLE)) {
            found = _lastDispatchedSlot;
        }
    }
    if (found == LN_NO_SLOT) {
        for (uint8_t i = 0; i < _repo.count(); i++) {
            LocoBase* l = const_cast<LocoBase*>(_repo.at(i));
            if (l && l->active &&
                (l->ln.stat == LN_STAT_COMMON || l->ln.stat == LN_STAT_IDLE)) {
                found = l->ln.slot; break;
            }
        }
    }
    // Clear ln.dirty on the slot we're about to answer directly here —
    // needed because dispatchByAddress() (the web dispatch action)
    // sets it, for the benefit of already-connected LocoNet devices
    // that should learn of a new dispatch via the normal periodic
    // "resend dirty slots" maintenance in SlotServer::process()
    // (LocoNetModule::loop()) without needing to ask. But if a
    // throttle's own explicit dispatch-get request (this method)
    // arrives before that periodic maintenance has run, the slot is
    // answered directly here AND is still dirty — so process()'s own
    // next pass sends the identical SL_RD_DATA a second time shortly
    // after. Confirmed via Rob's own TraceLog/LocoNet-monitor: exactly
    // this duplicate (BUSY+SL_RD_DATA sent twice, byte-for-byte
    // identical, milliseconds apart) for a single genuine dispatch-get
    // — a real Fred appears not to accept the second, seemingly
    // spontaneous "the slot changed again" notification, and never
    // goes on to claim it via a NULL MOVE.
    if (found != LN_NO_SLOT) {
        LocoBase* l = const_cast<LocoBase*>(_repo.findBySlot(found));
        if (l) {
            l->ln.dirty = false;
            // Confirmed via Rob's own, direct comparison: the ONE
            // genuinely successful Fred acquire showed the slot handed
            // back with status IDLE (0x23) — every attempt that instead
            // showed COMMON (0x13) at this exact point (e.g. after
            // Rocrail's own claim/OPC_SLOT_STAT1/dispatch-put dance
            // left it COMMON rather than a fresh _assignSlot() leaving
            // it IDLE) failed to get the Fred to follow up with its own
            // OPC_WR_SL_DATA claim, even after the separate, now-fixed
            // duplicate-SL_RD_DATA bug was ruled out. Forcing IDLE here
            // — regardless of whatever status the slot happened to
            // carry into this handoff — reproduces the one confirmed-
            // working case unconditionally, rather than depending on
            // which earlier path (a fresh _handleLocoAdr() vs. a full
            // Rocrail re-dispatch dance) happened to leave it at.
            l->ln.stat = LN_STAT_IDLE;
        }
    }
    _repo.unlock();
    // Once handed back (to anyone, successfully or not — a slot is
    // only ever dispatched once at a time in this codebase, no queue
    // of pending dispatches), it is no longer "the pending dispatch"
    // — the next dispatch get with nothing new put should not keep
    // re-handing out a stale one indefinitely.
    if (found == _lastDispatchedSlot) _lastDispatchedSlot = LN_NO_SLOT;
    traceLog().logf(TraceLevel::DEBUG, TraceSource::LNET,
                     "DISPATCH GET: handing back slot=%u", found);
    if (found != LN_NO_SLOT) _sendSlotData(dispatcher, found);
    else                      _sendLack(dispatcher, OPC_MOVE_SLOTS & 0x7F, 0);
}

// dispatchByAddress() — see this method's own comment in slot_server.h
// for the full rationale. Finds or creates a slot for addr via the
// same _assignSlot() helper OPC_LOCO_ADR itself uses, then — unlike
// _assignSlot()'s own default of LN_STAT_IDLE ("available to be
// claimed via a fresh NULL MOVE by whichever throttle asked for this
// address") — sets it to LN_STAT_COMMON and records it as the pending
// dispatch, exactly matching what a genuine "dispatch put" from a
// throttle already does in _handleMoveSlots() above, so the existing
// "dispatch get" handling there hands it back to whichever device
// picks it up next, with no further changes needed there.
// dispatchByAddress() — see this method's own comment in slot_server.h
// for the full rationale.
//
// Confirmed via Rob's own, side-by-side comparison: a genuinely
// successful Fred acquire happened when Rocrail's own native "Dispatch
// for locomotive control" action sent a plain OPC_LOCO_ADR(addr) via
// the LnTcp bridge — which this codebase's own, ordinary
// _handleLocoAdr() handles no differently than a real throttle asking
// for a fresh address: _assignSlot() creates the slot and leaves it at
// LN_STAT_IDLE. The Fred's own later, generic dispatch-get (BA 00 00)
// picked up exactly that IDLE slot and immediately claimed it itself
// (a genuine OPC_WR_SL_DATA, with its own throttle ID and direction) —
// no explicit claim/OPC_SLOT_STAT1/dispatch-put dance was involved at
// all for this success.
//
// This SUPERSEDES this method's own, earlier, much more elaborate
// version, which tried to replicate a DIFFERENT Rocrail+DR5000
// reference capture's own claim→COMMON→dispatch-put sequence — that
// capture's sequence is a genuine, valid way to reach the same result
// (Rocrail apparently does that dance when RE-dispatching a loco it
// already held its own slot for), but is NOT the only way, and was
// unnecessarily complex to replicate faithfully (needing several
// blocking delays and exact wire-level STAT1 byte encoding) compared
// to simply doing what a genuine OPC_LOCO_ADR request already does on
// its own. See _handleDispatchGet()'s own comment for the matching
// change needed there (its own fallback search must also recognise an
// IDLE slot as "available to hand out", not only COMMON).
bool SlotServer::dispatchByAddress(uint16_t addr)
{
    uint8_t slot = _assignSlot(addr, 0, 0);
    if (slot == LN_NO_SLOT) return false;

    _lastDispatchedSlot = slot;
    return true;
}

// ═══════════════════════════════════════════════════════════════
//  OPC_RQ_SL_DATA (0xBB) — request slot data
// ═══════════════════════════════════════════════════════════════

// _handleRqSlotData() — validates the requested slot number (must be
// 1-120; slot 0 and anything above 120 is silently ignored), and
// replies with that slot's current SL_RD_DATA via _sendSlotData().
void SlotServer::_handleRqSlotData(LocoNetDispatcher& dispatcher,
                                    const LnMsg* pkt)
{
    uint8_t slot = pkt->sr.slot;
    if (slot == 0 || slot > 120) return;
    _sendSlotData(dispatcher, slot);
}

// ═══════════════════════════════════════════════════════════════
//  OPC_WR_SL_DATA (0xEF) — write slot data (throttle sets step mode
//  and its own throttle ID when first claiming a slot)
// ═══════════════════════════════════════════════════════════════

// _handleWrSlotData() — validates the slot number (rejecting with a
// failure LACK if out of range). Otherwise, under the repository
// write lock, decodes the requested DCC speed-step mode from the
// STAT1 bits (per ln_opc.h's SPDEX/SPD28/SPD14 flags) and stores both
// the LocoNet-native spdMode (used when building future SL_RD_DATA
// replies) and this codebase's own canonical stepMode convention used
// by DccHal::setSpeed() (0=14-step, 2=28-step, 4=128-step — anything
// not explicitly 14 or 28 defaults to 128-step). Also stores the
// throttle's two ID bytes (id1/id2) and marks the slot LocoNet-dirty.
// Always replies with a success LACK (ack=0x7F) regardless of whether
// a matching loco was actually found for this slot.
void SlotServer::_handleWrSlotData(LocoNetDispatcher& dispatcher,
                                    const LnMsg* pkt)
{
    uint8_t slot = pkt->sd.slot;
    if (slot == 0 || slot > 120) {
        _sendLack(dispatcher, OPC_WR_SL_DATA & 0x7F, 0);
        return;
    }
    if (!_repo.lockWrite(500)) return;
    LocoBase* loco = _repo.findBySlot(slot);
    if (loco) {
        // Read the speed step mode from the STAT1 bits per ln_opc.h
        uint8_t spdbits = pkt->sd.stat & 0x07;
        if (spdbits & STAT1_SL_SPDEX) {
            loco->ln.spdMode = LN_SPD_128;  // 0x04 = 128 steps
            loco->stepMode   = 4;   // per DccHal::setSpeed() convention: 0=14,2=28,otherwise=128
        } else if (spdbits & STAT1_SL_SPD28) {
            loco->ln.spdMode = LN_SPD_28;
            loco->stepMode   = 2;
        } else if (spdbits & STAT1_SL_SPD14) {
            loco->ln.spdMode = LN_SPD_14;
            loco->stepMode   = 0;   // was 1 — used to fall into DccHal::setSpeed()'s default branch (128-step!)
        } else {
            loco->ln.spdMode = LN_SPD_128;  // no bits set = also 128-step
            loco->stepMode   = 4;
        }
        loco->ln.id1   = pkt->sd.id1;
        loco->ln.id2   = pkt->sd.id2;
        // A non-zero throttle ID here is a genuine claim (the standard
        // LocoNet convention for "I am now controlling this slot") —
        // confirmed as a real, missing step: this handler previously
        // stored the ID/speed-mode but never actually transitioned the
        // slot to LN_STAT_IN_USE, so _handleLocoSpd()/_handleLocoDirf()
        // (which both require exactly that status before applying
        // anything to DCC — see their own guard) silently ignored every
        // subsequent speed/function command from this throttle, even
        // though it was genuinely visible on the bus. Rob: this showed
        // up as a Fred's own speed commands doing nothing on the DCC
        // side after acquiring a web-dispatched loco, "fixed" only by
        // physically disconnecting/reconnecting the Fred — which
        // presumably issues its own fresh NULL MOVE, and
        // _handleMoveSlots()'s own null-move branch DOES correctly set
        // IN_USE, masking the real gap here.
        if (pkt->sd.id1 != 0 || pkt->sd.id2 != 0) {
            loco->ln.stat = LN_STAT_IN_USE;
        }
        loco->ln.dirty = true;
        _repo.markDirty(loco->address);
    }
    _repo.unlock();
    _sendLack(dispatcher, OPC_WR_SL_DATA & 0x7F, 0x7F);
}

// ═══════════════════════════════════════════════════════════════
//  OPC_SLOT_STAT1 (0xB5) — set slot status bits
// ═══════════════════════════════════════════════════════════════

// _handleSlotStat1() — under the repository write lock, looks up the
// loco assigned to the given slot and stores the requested status
// bits (masked to the two low bits, matching the FREE/COMMON/IDLE/
// IN_USE state values), marking the slot dirty. If the new status is
// FREE, also clears the slot assignment (LN_NO_SLOT), fully releasing
// it. If a matching loco was found, replies with the resulting
// SL_RD_DATA; otherwise sends no reply at all.
void SlotServer::_handleSlotStat1(LocoNetDispatcher& dispatcher,
                                   const LnMsg* pkt)
{
    uint8_t slot = pkt->ss.slot;
    uint8_t stat = pkt->ss.stat;
    if (!_repo.lockWrite(500)) return;
    LocoBase* loco = _repo.findBySlot(slot);
    if (loco) {
        // Slot status occupies bits 4-5 of the wire-level STAT1 byte
        // (0x00/0x10/0x20/0x30 = FREE/COMMON/IDLE/IN_USE — see
        // _fillSlotMsg()'s own switch-statement building these same
        // values), NOT bits 0-1. Confirmed as a genuine, pre-existing
        // bug here once dispatchByAddress() started sending a
        // correctly wire-encoded OPC_SLOT_STAT1 (0x13 for COMMON, per
        // Rob's own DR5000 reference) — the old "stat & 0x03" mask
        // would have read 0x13 as 0x03 (IN_USE), not COMMON. It had
        // gone unnoticed because nothing before this send a wire-
        // correct value: an earlier version of dispatchByAddress()
        // itself sent LN_STAT_COMMON's raw internal enum value (0x01)
        // directly as the wire byte, which this same "& 0x03" mask
        // happened to parse back as 0x01 (COMMON) purely by
        // coincidence.
        loco->ln.stat  = (stat >> 4) & 0x03;
        loco->ln.dirty = false;  // sent directly below, not via the
                                  // periodic dirty-slot maintenance —
                                  // see _handleMoveSlots()'s NULL MOVE
                                  // branch's own comment for the full
                                  // rationale (same bug class)
        if (loco->ln.stat == LN_STAT_FREE) loco->ln.slot = LN_NO_SLOT;
    }
    _repo.unlock();
    if (loco) _sendSlotData(dispatcher, slot);
}

// ═══════════════════════════════════════════════════════════════
//  OPC_LOCO_SPD (0xA0) — throttle sets a loco's speed
// ═══════════════════════════════════════════════════════════════

// _handleLocoSpd() — under the repository write lock, looks up the
// loco assigned to the given slot; if _slotForUpdate() accepts it
// (IN_USE, or IDLE after a timeout — then made IN_USE again; not
// COMMON/FREE), applies the new speed via _writeSpeed() and publishes a LOCO_STATE
// event so other protocol modules (XpressNet/LAN/Z21) can inform
// their own clients of the change.
//
// NO auto power-on happens here. A LocoNet speed command
// (OPC_LOCO_SPD) must never switch DCC track power on by itself — a
// Fred throttle is a "dumb" device and does not generate a genuine
// OPC_GPON. Track power on/off only ever happens via an explicit user
// action (web/XpressNet/USB) or a genuine OPC_GPON message on the
// bus — see _handleGpOn().
void SlotServer::_handleLocoSpd(LocoNetDispatcher& /*dispatcher*/,
                                  const LnMsg* pkt)
{
    uint8_t slot = pkt->lsp.slot;

    if (!_repo.lockWrite(500)) return;
    LocoBase* loco = _slotForUpdate(slot);
    if (loco) {
        _writeSpeed(loco, pkt->lsp.spd);
        _publishLocoEvent(loco);
    }
    _repo.unlock();
}

// ═══════════════════════════════════════════════════════════════
//  OPC_LOCO_DIRF (0xA1) — throttle sets direction and F0-F4
// ═══════════════════════════════════════════════════════════════

// _handleLocoDirf() — same guard pattern as _handleLocoSpd(): only
// acts if _slotForUpdate() accepts the slot (IN_USE, or IDLE which is
// then reactivated). Applies the new
// direction/F0-F4 state via _writeDirf() and publishes a LOCO_STATE
// event.
void SlotServer::_handleLocoDirf(LocoNetDispatcher& /*dispatcher*/,
                                   const LnMsg* pkt)
{
    uint8_t slot = pkt->ldf.slot;
    if (!_repo.lockWrite(500)) return;
    LocoBase* loco = _slotForUpdate(slot);
    if (loco) {
        _writeDirf(loco, pkt->ldf.dirf);
        _publishLocoEvent(loco);
    }
    _repo.unlock();
}

// ═══════════════════════════════════════════════════════════════
//  OPC_LOCO_SND (0xA2) — throttle sets F5-F8 (sound functions)
// ═══════════════════════════════════════════════════════════════

// _handleLocoSnd() — same guard pattern again: only acts if
// _slotForUpdate() accepts the slot. Applies the new F5-F8 state via
// _writeSnd() and publishes a LOCO_STATE event.
void SlotServer::_handleLocoSnd(LocoNetDispatcher& /*dispatcher*/,
                                  const LnMsg* pkt)
{
    uint8_t slot = pkt->ls.slot;
    if (!_repo.lockWrite(500)) return;
    LocoBase* loco = _slotForUpdate(slot);
    if (loco) {
        _writeSnd(loco, pkt->ls.snd);
        _publishLocoEvent(loco);
    }
    _repo.unlock();
}

// ═══════════════════════════════════════════════════════════════
//  OPC_CONSIST_FUNC (0xB6) — set F0-F4 for a consist member
// ═══════════════════════════════════════════════════════════════

// _handleConsistFunc() — looks up the loco assigned to the given slot
// (note: unlike the LOCO_SPD/DIRF/SND handlers above, this does NOT
// require the slot to be IN_USE). Rebuilds F0-F4 (bits 0-4 of
// functions) from the message's dirf-style byte using the same bit
// mapping as _writeDirf() (F0↔bit4, F1↔bit0, F2↔bit1, F3↔bit2,
// F4↔bit3), while leaving every other function bit untouched. Marks
// the loco dirty for both DCC and LocoNet resend, and publishes a
// LOCO_STATE event.
void SlotServer::_handleConsistFunc(LocoNetDispatcher& /*dispatcher*/,
                                     const LnMsg* pkt)
{
    uint8_t slot = pkt->data[1];
    uint8_t dirf = pkt->data[2];
    if (!_repo.lockWrite(500)) return;
    LocoBase* loco = _repo.findBySlot(slot);
    if (loco) {
        uint32_t fn = loco->functions & ~0x1F;
        if (dirf & 0x10) fn |= 0x01;
        if (dirf & 0x01) fn |= 0x02;
        if (dirf & 0x02) fn |= 0x04;
        if (dirf & 0x04) fn |= 0x08;
        if (dirf & 0x08) fn |= 0x10;
        loco->functions = fn;
        _markBothDirty(loco);
        _publishLocoEvent(loco);
    }
    _repo.unlock();
}

// ═══════════════════════════════════════════════════════════════
//  LINK/UNLINK SLOTS — stub
// ═══════════════════════════════════════════════════════════════

// _handleLinkSlots() / _handleUnlinkSlots() — minimal stub
// implementations: rather than actually linking/unlinking two slots
// into/out of a consist relationship, they simply reply with the
// current (unmodified) SL_RD_DATA for both the source and destination
// slots, acknowledging the request without performing the underlying
// consist bookkeeping.
void SlotServer::_handleLinkSlots(LocoNetDispatcher& dispatcher,
                                   const LnMsg* pkt)
{
    _sendSlotData(dispatcher, pkt->sm.src);
    _sendSlotData(dispatcher, pkt->sm.dest);
}

void SlotServer::_handleUnlinkSlots(LocoNetDispatcher& dispatcher,
                                     const LnMsg* pkt)
{
    _sendSlotData(dispatcher, pkt->sm.src);
    _sendSlotData(dispatcher, pkt->sm.dest);
}

// ═══════════════════════════════════════════════════════════════
//  Turnout commands
// ═══════════════════════════════════════════════════════════════

// ─────────────────────────────────────────────────────────────
//  _handleSwReq() — OPC_SW_REQ: LocoNet turnout/accessory command
//
//  Decodes the 11-bit turnout output address from sw1/the low nibble
//  of sw2, then converts it from the 0-based wire value to this
//  codebase's 1-based output address convention (addr++).
//
//  LocoNet OPC_SW_REQ SW2 byte: the OUT bit means coil on/off
//  (activate), and the DIR bit means direction (1=normal/straight/
//  closed, 0=thrown/diverging — the same convention as RCN-213's
//  R-bit). These two were previously swapped when passed through to
//  cmd.output/cmd.active — now corrected: cmd.output carries the
//  direction (matching the shared RCN-213 convention used throughout
//  the rest of the codebase: 0=thrown,1=straight), and cmd.active
//  carries the activate flag.
//
//  Dispatches an ACCESSORY_SET command onto the CommandBus, and
//  publishes a matching ACCESSORY_STATE event so other protocol
//  modules can inform their own clients of the change.
// ─────────────────────────────────────────────────────────────
void SlotServer::_handleSwReq(LocoNetDispatcher& /*dispatcher*/,
                               const LnMsg* pkt)
{
    // See _lastSentSw1/2's own comment in slot_server.h: this exact
    // message may simply be our own OPC_SW_REQ echoing back on the
    // shared LocoNet bus, rather than a genuine, new request from
    // another device. The bus turnaround is normally fast (well under
    // 100ms), so a generous 1000ms window still safely distinguishes
    // "our own echo, arriving late" from "a genuine, later request
    // that happens to use the same bytes" — a real echo essentially
    // always arrives long before this expires, while a stale flag
    // past this point almost certainly means the echo was lost
    // entirely (e.g. a bus collision), so treating a new arrival as
    // genuine again after this is the safer default.
    if (_awaitingOwnSwReqEcho && (millis() - _lastSentSwReqMs) < 1000 &&
        pkt->srq.sw1 == _lastSentSw1 && pkt->srq.sw2 == _lastSentSw2) {
        _awaitingOwnSwReqEcho = false;
        return;
    }

    uint16_t addr  = ((uint16_t)(pkt->srq.sw2 & 0x0F) << 7) |
                      (pkt->srq.sw1 & 0x7F);
    addr++;
    // LocoNet OPC_SW_REQ SW2: OUT bit = coil on/off (activate),
    // DIR bit = direction (1=normal/straight/closed, 0=thrown/diverging —
    // the same convention as RCN-213's R-bit). These two were previously
    // swapped when passed through to cmd.output/cmd.active.
    bool activate = (pkt->srq.sw2 & OPC_SW_REQ_OUT) != 0;
    bool closed   = (pkt->srq.sw2 & OPC_SW_REQ_DIR) != 0;

    Command cmd{};
    cmd.type     = CmdType::ACCESSORY_SET;
    cmd.sourceId = ModuleId::LOCONET_HAL;
    cmd.address  = addr;
    cmd.output   = closed ? 1 : 0;   // direction (RCN-213: 0=thrown,1=straight)
    cmd.active   = activate;
    _cmdBus.dispatch(cmd);

    _publishAccessoryEvent(addr, closed, activate);
}

// _handleSwState() — OPC_SW_STATE: a query for the current state of a
// turnout. Stubbed out: always replies with a plain success LACK
// (ack=0x7F) without actually reporting any real turnout state.
void SlotServer::_handleSwState(LocoNetDispatcher& /*dispatcher*/,
                                 const LnMsg* /*pkt*/)
{
    LnMsg reply = makeLongAck(OPC_SW_STATE & 0x7F, 0x7F);
    _queueMsg(reply);
}

// _handleSwAck() — OPC_SW_ACK: functionally identical to a regular
// OPC_SW_REQ (handled by forwarding to _handleSwReq()), but expects
// an explicit acknowledgement in return, which is sent here as a
// success LACK (ack=0x7F).
void SlotServer::_handleSwAck(LocoNetDispatcher& dispatcher,
                               const LnMsg* pkt)
{
    _handleSwReq(dispatcher, pkt);
    _sendLack(dispatcher, OPC_SW_ACK & 0x7F, 0x7F);
}

// ═══════════════════════════════════════════════════════════════
//  Power / emergency stop
// ═══════════════════════════════════════════════════════════════

// ─────────────────────────────────────────────────────────────
//  _handleGpOn() — OPC_GPON: a device on the bus requests global
//  power on
//
//  An external OPC_GPON (e.g. from a Fred throttle) must NOT
//  automatically resume the station if:
//    - gCentrale.shortCircuit:   a short circuit is currently active
//    - gCentrale.trackPowerOff:  the user has deliberately switched
//                                 power off
//  In both cases the user must explicitly issue power-on via an
//  interface (XpressNet/LAN/USB) instead of having it happen
//  implicitly just because some LocoNet device asked for it.
//
//  DEDUPLICATION: if track power is already ON (gCentrale.trackPowerOff
//  already false), an incoming OPC_GPON is a no-op redundant repeat —
//  neither the CommandBus dispatch nor the EventBus publish happen in
//  that case. Without this guard, any repeated OPC_GPON (whether from
//  multiple genuine LocoNet devices each announcing power-on, or from
//  noise picked up by a floating/unterminated RX pin being misread as
//  a spurious, coincidentally-valid 2-byte OPC_GPON — observed while
//  bench-testing v2 hardware with no LocoNet device actually
//  connected) turns into a fresh, unconditional POWER_ON broadcast to
//  every connected client, which is how a single external OPC_GPON
//  (real or spurious) could flood every protocol module's clients
//  with repeated "track power on" broadcasts.
//
//  Otherwise (state is actually changing from off to on): sets the
//  TRK_POWER_ON bit in the track status byte, dispatches a POWER_ON
//  command onto the CommandBus (so DccHal actually enables track
//  power), and publishes a POWER_ON event so other protocol modules
//  can inform their own clients.
// ─────────────────────────────────────────────────────────────
void SlotServer::_handleGpOn(LocoNetDispatcher& /*dispatcher*/,
                              const LnMsg* /*pkt*/)
{
    if (gCentrale.shortCircuit || gCentrale.trackPowerOff == false) {
        return;  // already on, or blocked — nothing to do
    }
    gCentrale.trackPowerOff = false;  // keep in sync so a later repeat GPON is correctly deduped
    _trkStatus |= TRK_POWER_ON;
    Command cmd{};
    cmd.type = CmdType::POWER_ON;
    cmd.sourceId = ModuleId::LOCONET_HAL;
    _cmdBus.dispatch(cmd);
    _publishPowerEvent(true);
}

// _handleInputRep() — OPC_INPUT_REP: a device on the bus (typically a
// genuine LocoNet feedback/occupancy module) reports one sensor's
// current state. See slot_server.h's own comment on _lnSensorState
// for the full translation rationale (Rob, confirmed) — this decodes
// the 11-bit sensor address and high/low bit per the LocoNet spec,
// updates the persistent per-sensor bitmap cache, rebuilds the full
// 4-bit nibble value from that cache (since a single OPC_INPUT_REP
// only ever reports one of the 4 bits in a nibble, not all 4 at
// once), and publishes it as a standard FEEDBACK event — the exact
// same event RsBusHal already publishes for its own feedback bus, so
// XpressNet/Z21 clients see this exactly like any other feedback
// module without needing separate handling on their end.
void SlotServer::_handleInputRep(LocoNetDispatcher& /*dispatcher*/,
                                  const LnMsg* pkt)
{
    uint8_t in1 = pkt->data[1];
    uint8_t in2 = pkt->data[2];
    // IN2 bit layout per the LocoNet spec: <0,X,I,L,A10,A9,A8,A7>
    //   X (bit6) = 1 always (not used further here)
    //   I (bit5) = 0 for a DS54 "aux" input, 1 for a "switch" input —
    //              CRITICALLY, the spec's own wording is that this is
    //              "effectively a least significant adr bit" — i.e.
    //              part of the ADDRESS itself, not merely a type flag
    //              to note and discard. JMRI's own LnSensorAddress
    //              class confirms this exactly: asInt() computes
    //              high*256 + low*2 + (I bit), matching what's used
    //              below. An earlier version of this handler ignored
    //              I entirely when building addr, which collapsed two
    //              genuinely different sensor addresses (I=0 and I=1,
    //              sharing the same IN1/A10-A7 bits) onto the same
    //              computed address — confirmed via Rob's own log: the
    //              same IN1 byte appeared with all four combinations
    //              of I and L (0x40/0x50/0x60/0x70), which are two
    //              independent sensors' LOW/HIGH pairs, not one
    //              sensor's four states — causing them to overwrite
    //              each other's bit in the cache and reporting the
    //              wrong detector's state to XpressNet/Z21 clients.
    //   L (bit4) = 0 for sensor now 0V (LOW), 1 for sensor >=+6V (HIGH)
    //   A10-A7 (bits3-0) = 4 high address bits
    uint8_t  low  = in1 & 0x7F;         // A6-A0
    uint8_t  high = in2 & 0x0F;         // A10-A7
    uint8_t  iBit = (in2 >> 5) & 0x01;  // least significant address bit
    bool     on   = (in2 & 0x10) != 0;  // "L" bit: sensor HIGH (true) or LOW (false)
    uint16_t addr = ((uint16_t)high * 256) + ((uint16_t)low * 2) + iBit;  // 0-based sensor address

    uint16_t byteIdx = addr / 8;
    uint8_t  bitIdx  = addr % 8;
    if (byteIdx >= sizeof(_lnSensorState)) return;  // out of the cache's range

    if (on) _lnSensorState[byteIdx] |=  (1 << bitIdx);
    else    _lnSensorState[byteIdx] &= ~(1 << bitIdx);

    uint16_t module = (addr / 8) + 1;      // agreed RS-Bus-style translation
    uint8_t  nibble = (addr % 8) / 4;
    uint8_t  nibbleVal = nibble ? (_lnSensorState[byteIdx] >> 4)
                                : (_lnSensorState[byteIdx] & 0x0F);

    Event ev = Ev::feedback(ModuleId::LOCONET_HAL, module, nibble, nibbleVal, false);
    _evtBus.publish(ev);
}

// _handleGpOff() — OPC_GPOFF: a device on the bus requests global
// power off. Unlike _handleGpOn(), a genuine transition is always
// honoured immediately (there is no reason to refuse a request to
// turn power OFF). DEDUPLICATION: if track power is already OFF
// (gCentrale.trackPowerOff already true), an incoming OPC_GPOFF is a
// no-op redundant repeat, for the same reasons described in
// _handleGpOn() above — neither the CommandBus dispatch nor the
// EventBus publish happen in that case. Otherwise clears the
// TRK_POWER_ON bit, dispatches a POWER_OFF command onto the
// CommandBus, and publishes a POWER_OFF event.
void SlotServer::_handleGpOff(LocoNetDispatcher& /*dispatcher*/,
                               const LnMsg* /*pkt*/)
{
    if (gCentrale.trackPowerOff) {
        return;  // already off — nothing to do
    }
    gCentrale.trackPowerOff = true;  // keep in sync so a later repeat GPOFF is correctly deduped
    _trkStatus &= ~TRK_POWER_ON;
    Command cmd{};
    cmd.type = CmdType::POWER_OFF;
    cmd.sourceId = ModuleId::LOCONET_HAL;
    _cmdBus.dispatch(cmd);
    _publishPowerEvent(false);
}

// _handleIdle() — OPC_IDLE: the LocoNet-wide emergency stop message.
// Simply dispatches an EMERGENCY_STOP command onto the CommandBus,
// letting DccHal handle the actual broadcast DCC emergency stop; no
// direct reply is sent and no event is published here (EMERGENCY_STOP
// handling on the DCC side publishes its own event separately).
void SlotServer::_handleIdle(LocoNetDispatcher& /*dispatcher*/,
                              const LnMsg* /*pkt*/)
{
    Command cmd{};
    cmd.type = CmdType::EMERGENCY_STOP;
    cmd.sourceId = ModuleId::LOCONET_HAL;
    _cmdBus.dispatch(cmd);
}

// ═══════════════════════════════════════════════════════════════
//  Slot management
// ═══════════════════════════════════════════════════════════════

// ─────────────────────────────────────────────────────────────
//  _assignSlot() — find or allocate a LocoNet slot for a DCC address
//
//  Under the repository write lock: first scans for an EXISTING
//  active loco with a real slot already assigned to this address. If
//  found, resets that slot's status back to IDLE (rather than leaving
//  it in whatever state it was) and refreshes its last-activity
//  timestamp — this forces the requesting throttle to perform a fresh
//  NULL MOVE to actually claim it, which is the expected LocoNet
//  behaviour for a throttle re-requesting an address it (or another
//  throttle) already has a slot for. Returns that existing slot
//  number.
//
//  If no existing slot was found, allocates a brand new one:
//  _findFreeSlot() picks the first unused slot number, then
//  LocoRepository::findOrCreate() gets (or creates) the loco entry
//  for this address. Initialises the new slot's LocoNet fields
//  (assigned slot number, IDLE status — available for a throttle to
//  claim — default 128-step speed mode matching this codebase's
//  DccHal::setSpeed() convention, the caller-supplied throttle ID
//  bytes, current timestamp, and dirty=false since nothing needs
//  broadcasting yet for a brand new, not-yet-claimed slot).
//
//  Returns LN_NO_SLOT if either the free-slot search or the
//  repository allocation fails (repository full).
// ─────────────────────────────────────────────────────────────
uint8_t SlotServer::_assignSlot(uint16_t addr, uint8_t id1, uint8_t id2)
{
    if (!_repo.lockWrite(500)) return LN_NO_SLOT;

    // Existing slot? — reset to IDLE so a throttle (e.g. FRED) can do a NULL MOVE
    for (uint8_t i = 0; i < _repo.count(); i++) {
        LocoBase* l = const_cast<LocoBase*>(_repo.at(i));
        if (l && l->active && l->address == addr && l->ln.slot != LN_NO_SLOT) {
            // Reset to IDLE — the throttle must perform a fresh NULL MOVE
            l->ln.stat           = LN_STAT_IDLE;
            l->ln.lastActivityMs = millis();
            uint8_t s = l->ln.slot;
            _repo.unlock();
            return s;
        }
    }

    // New slot
    uint8_t slot = _findFreeSlot();
    if (slot == LN_NO_SLOT) { _repo.unlock(); return LN_NO_SLOT; }

    LocoBase* loco = _repo.findOrCreate(addr);
    if (!loco) { _repo.unlock(); return LN_NO_SLOT; }

    loco->ln.slot           = slot;
    loco->ln.stat           = LN_STAT_IDLE;  // IDLE: available to be claimed
    loco->ln.spdMode        = LN_SPD_128;
    loco->stepMode          = 4;              // DCC128 (per DccHal::setSpeed() convention: 0=14,2=28,otherwise=128)
    loco->ln.id1            = id1;
    loco->ln.id2            = id2;
    loco->ln.lastActivityMs = millis();
    loco->ln.dirty          = false;

    _repo.unlock();
    return slot;
}

// _findFreeSlot() — builds a 121-entry "used" table by scanning every
// active repository entry that currently holds a real LocoNet slot,
// marking that slot number used. Then scans slot numbers 1 through
// 120 in order and returns the first one NOT marked used. Returns
// LN_NO_SLOT if all 120 slots are currently taken.
uint8_t SlotServer::_findFreeSlot() const
{
    bool used[121] = {};
    for (uint8_t i = 0; i < _repo.count(); i++) {
        const LocoBase* l = _repo.at(i);
        if (l && l->active && l->ln.slot != LN_NO_SLOT)
            used[l->ln.slot] = true;
    }
    for (uint8_t s = 1; s <= 120; s++)
        if (!used[s]) return s;
    return LN_NO_SLOT;
}

// ═══════════════════════════════════════════════════════════════
//  SL_RD_DATA
// ═══════════════════════════════════════════════════════════════

// ─────────────────────────────────────────────────────────────
//  _fillSlotMsg() — build a complete SL_RD_DATA (OPC_SL_RD_DATA)
//  message from a loco entry
//
//  Sets the fixed opcode and 14-byte message size, and the slot
//  number itself.
//
//  STAT1 byte layout, per the Personal Edition spec + DR5000
//  reference behaviour:
//    bits 5-4: slot state
//      FREE   = 0x00
//      COMMON = 0x10 (ACTIVE only)
//      IDLE   = 0x20 (BUSY only)
//      IN_USE = 0x30 (BUSY|ACTIVE)
//    bits 2-0: speed steps (Personal Edition table 1)
//      011 = 128 steps (SPDEX)
//      010 = 14 steps  (SPD14)
//      001 = 28 steps  (SPD28)
//      000 = 28 steps 3-byte
//
//  Builds the state portion of STAT1 first from loco->ln.stat (via a
//  switch over the four LN_STAT_* values), then ORs in the speed-step
//  portion from loco->ln.spdMode. The speed-step bit combinations per
//  the Personal Edition table are:
//    000 = 28 steps 3-byte (default/fallback)
//    001 = 28 steps Trinary   (SPD28)
//    010 = 14 steps           (SPD14)
//    011 = 128 steps          (SPD14|SPD28) ← what the DR5000 uses
//    100 = 28 steps Advanced  (SPDEX)
//    111 = 128 steps Advanced (SPDEX|SPD14|SPD28)
//
//  Fills in the 14-bit address (split across adr/adr2), the current
//  speed, the shared track status byte, and a fixed ss2 byte (0x08,
//  matching observed DR5000 reference behaviour).
//
//  Rebuilds the DIRF byte from the loco's forward flag and F0-F4 bits
//  (bit5=direction, then F0→bit4, F1→bit0, F2→bit1, F3→bit2, F4→bit3
//  — the same LocoNet-native bit layout used elsewhere in this file),
//  and the SND byte from F5-F8 (F5→bit0 .. F8→bit3).
//
//  Copies the stored throttle ID bytes, and finally computes and
//  writes the message's LocoNet checksum via writeChecksum().
// ─────────────────────────────────────────────────────────────
void SlotServer::_fillSlotMsg(LnMsg& msg, const LocoBase* loco) const
{
    msg.sd.command   = OPC_SL_RD_DATA;
    msg.sd.mesg_size = 14;
    msg.sd.slot      = loco->ln.slot;

    uint8_t stat = 0x00;
    switch (loco->ln.stat) {
        case LN_STAT_IN_USE: stat = STAT1_SL_BUSY | STAT1_SL_ACTIVE; break; // 0x30
        case LN_STAT_IDLE:   stat = STAT1_SL_BUSY;                   break; // 0x20
        case LN_STAT_COMMON: stat = STAT1_SL_ACTIVE;                 break; // 0x10
        default:             stat = 0x00;                            break; // FREE
    }
    switch (loco->ln.spdMode) {
        case LN_SPD_14:  stat |= STAT1_SL_SPD14;                    break; // 010
        case LN_SPD_28:
        case LN_SPD_28T: stat |= STAT1_SL_SPD28;                    break; // 001
        case LN_SPD_28A: stat |= STAT1_SL_SPDEX;                    break; // 100
        default:         stat |= STAT1_SL_SPD14 | STAT1_SL_SPD28;   break; // 011 = 128 steps
    }
    msg.sd.stat = stat;

    msg.sd.adr  = loco->address & 0x7F;
    msg.sd.adr2 = (loco->address >> 7) & 0x7F;
    msg.sd.spd  = loco->speed;
    msg.sd.trk  = _trkStatus;
    msg.sd.ss2  = 0x08;  // per DR5000 reference behaviour

    uint8_t dirf = loco->forward ? 0x20 : 0x00;
    if (loco->functions & 0x001) dirf |= 0x10; // F0
    if (loco->functions & 0x002) dirf |= 0x01; // F1
    if (loco->functions & 0x004) dirf |= 0x02; // F2
    if (loco->functions & 0x008) dirf |= 0x04; // F3
    if (loco->functions & 0x010) dirf |= 0x08; // F4
    msg.sd.dirf = dirf;

    uint8_t snd = 0;
    if (loco->functions & 0x020) snd |= 0x01; // F5
    if (loco->functions & 0x040) snd |= 0x02; // F6
    if (loco->functions & 0x080) snd |= 0x04; // F7
    if (loco->functions & 0x100) snd |= 0x08; // F8
    msg.sd.snd = snd;

    msg.sd.id1 = loco->ln.id1;
    msg.sd.id2 = loco->ln.id2;

    writeChecksum(msg);
}

// _fillEmptySlotMsg() — builds a genuine OPC_SL_RD_DATA message
// reporting slot `slot` as FREE (stat=0x00, no loco assigned) rather
// than a failure LACK. Per the LocoNet convention, a valid-but-unused
// slot number should be reported this way — a failure LACK is meant
// for a genuinely invalid request (e.g. a slot number outside the
// supported range), not "this slot exists but is currently empty".
// Needed specifically because JMRI's own startup behaviour queries
// every slot 1-120 in turn to build its own slot table (confirmed via
// Rob's own JMRI monitor log) — previously, every one of those queries
// for a genuinely free slot got a failure LACK instead, which is valid
// per the spec's own LACK mechanism but produced roughly 119 repeated
// rejection lines in JMRI's own monitor display for a perfectly normal
// startup sequence.
void SlotServer::_fillEmptySlotMsg(LnMsg& msg, uint8_t slot) const
{
    msg.sd.command   = OPC_SL_RD_DATA;
    msg.sd.mesg_size = 14;
    msg.sd.slot      = slot;
    msg.sd.stat      = 0x00;  // FREE
    msg.sd.adr       = 0;
    msg.sd.adr2      = 0;
    msg.sd.spd       = 0;
    msg.sd.trk       = _trkStatus;
    msg.sd.ss2       = 0x08;  // per DR5000 reference behaviour
    msg.sd.dirf      = 0;
    msg.sd.snd       = 0;
    msg.sd.id1       = 0;
    msg.sd.id2       = 0;
    writeChecksum(msg);
}

// _sendSlotData(slot) — under the repository read lock, looks up the
// loco assigned to the given slot number. If none is found, replies
// with a genuine SL_RD_DATA reporting that slot as FREE (see
// _fillEmptySlotMsg()'s own comment for why, rather than a failure
// LACK). Otherwise builds the SL_RD_DATA message via _fillSlotMsg()
// while still holding the lock, releases the lock, and then queues
// both an OPC_BUSY message and the SL_RD_DATA message for
// transmission (see the queuing rationale below).
void SlotServer::_sendSlotData(LocoNetDispatcher& /*dispatcher*/, uint8_t slot)
{
    if (!_repo.lockRead(500)) return;
    LocoBase* loco = _repo.findBySlot(slot);
    LnMsg msg;
    if (!loco) {
        _repo.unlock();
        _fillEmptySlotMsg(msg, slot);
    } else {
        _fillSlotMsg(msg, loco);
        _repo.unlock();
    }
    // Queue OPC_BUSY and SL_RD_DATA on the TX queue
    // so they are sent outside the OPC callback
    // (after the CD backoff timeout has elapsed)
    LnMsg busy = makeMsg(OPC_BUSY, 0, 0);
    _queueMsg(busy);
    _queueMsg(msg);
}

// _sendSlotData(loco) — overload used when the caller already holds a
// valid LocoBase pointer (e.g. from process()'s nextLnDirty() loop),
// avoiding a redundant lookup-by-slot-number. Builds the SL_RD_DATA
// message directly from the given entry and queues it (preceded by
// an OPC_BUSY message) exactly as the slot-number overload does.
void SlotServer::_sendSlotData(LocoNetDispatcher& /*dispatcher*/,
                                const LocoBase* loco)
{
    LnMsg msg;
    _fillSlotMsg(msg, loco);
    LnMsg busy = makeMsg(OPC_BUSY, 0, 0);
    _queueMsg(busy);
    _queueMsg(msg);
}

// _sendLack() — builds a standard LocoNet long-acknowledgement
// message (replying to the given opcode with the given ack byte,
// typically 0x7F for success or 0x00 for failure) and queues it for
// transmission via _queueMsg().
void SlotServer::_sendLack(LocoNetDispatcher& /*dispatcher*/,
                            uint8_t replyToOpc, uint8_t ack)
{
    LnMsg lack = makeLongAck(replyToOpc, ack);
    _queueMsg(lack);
}


// ═══════════════════════════════════════════════════════════════
//  OPC 0xA3 — F9-F12 (RE_OPC_IB2_F9_F12)
//  Format: A3 <slot> <func> <cksum>
//  func: bit0=F9, bit1=F10, bit2=F11, bit3=F12
//
//  LICENSING NOTE: this opcode is NOT part of the Digitrax LocoNet(r)
//  Personal Use Edition 1.0 specification (Digitrax Inc., 16 Oct 1997)
//  — it does not appear anywhere in that document's official OPCODE
//  SUMMARY (which only defines OPC_IDLE/GPON/GPOFF/BUSY, the 0xBx slot/
//  switch family, and OPC_LOCO_SPD/DIRF/SND for F0-F8). 0xA3 is instead
//  a separate, manufacturer-specific message originating from Uhlenbrock
//  Elektronik GmbH's Intellibox II ("RE_OPC_IB2_F9_F12" — the name used
//  in most LocoNet library sources, including this one, reflects that
//  origin). It has since become a de-facto standard also implemented by
//  other, unrelated devices (e.g. the FREMO Fred handheld this project
//  targets), but it is a different rights holder and a different scope
//  of use than the Digitrax Personal Use Edition grant that covers every
//  other opcode this SlotServer handles.
// ═══════════════════════════════════════════════════════════════

// Note: deliberately does NOT update ln.fnOnBus — a Fred's F9-F12
// change is then also reported in D4 format by _echoExtFunctions(),
// so a Piko (which uses D4, not A3) on the same loco sees it too.
//
// _handleLocoF9F12() — an Uhlenbrock/Intellibox-style extension
// opcode (also used by Fred throttles) for setting functions F9-F12,
// which are not covered by the standard OPC_LOCO_SND (F5-F8) message.
// Same slot check as the other loco-update handlers (_slotForUpdate()). Clears the
// existing F9-F12 bits (bits 9-12 of the function bitmap) and rebuilds
// them from the message's func byte, refreshes the slot's last-
// activity timestamp, marks both DCC and LocoNet dirty, and publishes
// a LOCO_STATE event.
void SlotServer::_handleLocoF9F12(LocoNetDispatcher& /*dispatcher*/,
                                   const LnMsg* pkt)
{
    uint8_t slot = pkt->data[1];
    uint8_t func = pkt->data[2];

    if (!_repo.lockWrite(500)) return;
    LocoBase* loco = _slotForUpdate(slot);
    if (loco) {
        uint32_t fn = loco->functions & ~0x1E00; // clear F9-F12 (bits 9-12)
        if (func & 0x01) fn |= (1UL << 9);   // F9
        if (func & 0x02) fn |= (1UL << 10);  // F10
        if (func & 0x04) fn |= (1UL << 11);  // F11
        if (func & 0x08) fn |= (1UL << 12);  // F12
        loco->functions         = fn;
        loco->ln.lastActivityMs = millis();
        _markBothDirty(loco);
        _publishLocoEvent(loco);
    }
    _repo.unlock();
}

// ═══════════════════════════════════════════════════════════════
//  0xD4 0x20 — Uhlenbrock extended functions (F5-F28)
//
//  Like 0xA3 above, NOT part of the Digitrax LocoNet(r) Personal Use
//  Edition 1.0 — an Uhlenbrock (Intellibox II) extension, also sent by
//  e.g. the Piko handheld (Rob, Nov 2026, log with every function key
//  toggled). Six bytes:
//
//      D4 20 <slot> <group> <data> <chk>
//
//      group 07: data bits 0-6 = F5-F11
//      group 05: data bit 4 = F12, bit 5 = F20, bit 6 = F28
//      group 08: data bits 0-6 = F13-F19
//      group 09: data bits 0-6 = F21-F27
//
//  Each message carries the WHOLE group as the sending throttle knows
//  it (not a single key), so the group's bits are replaced, not
//  toggled. Group 07 therefore also sets F5-F8 — the same bits
//  OPC_LOCO_SND (A2) carries.
//
//  Other first data bytes than 0x20, and other groups, are left alone
//  (logged at DEBUG only).
// ═══════════════════════════════════════════════════════════════

// Function bits (layout of LocoBase::functions) per D4 group. The
// *_TRIG masks are the bits a change in which makes _echoExtFunctions()
// send that group: group 07 only for F9-F11, because F5-F8 already
// reach every throttle as A2.
static constexpr uint32_t UHLI_G07_BITS = 0x7FUL << 5;                     // F5-F11
static constexpr uint32_t UHLI_G07_TRIG = 0x07UL << 9;                     // F9-F11
static constexpr uint32_t UHLI_G05_BITS = (1UL << 12) | (1UL << 20) | (1UL << 28);
static constexpr uint32_t UHLI_G08_BITS = 0x7FUL << 13;                    // F13-F19
static constexpr uint32_t UHLI_G09_BITS = 0x7FUL << 21;                    // F21-F27

// Builds one D4 20 message.
static LnMsg _uhliFunMsg(uint8_t slot, uint8_t group, uint8_t data)
{
    LnMsg m;
    memset(&m, 0, sizeof(m));
    m.data[0] = 0xD4;
    m.data[1] = 0x20;
    m.data[2] = slot & 0x7F;
    m.data[3] = group;
    m.data[4] = data & 0x7F;
    writeChecksum(m);
    return m;
}

// _handleUhliFun() — same slot check as the other loco-update
// handlers (_slotForUpdate()). Replaces the group's bits in the function bitmap, records
// them in ln.fnOnBus (so _echoExtFunctions() does not send the
// throttle's own state straight back), marks the loco dirty for DCC
// and the other protocols, and publishes a LOCO_STATE event.
void SlotServer::_handleUhliFun(LocoNetDispatcher& /*dispatcher*/,
                                 const LnMsg* pkt)
{
    if (pkt->data[1] != 0x20) return;           // other D4 uses: not ours
    uint8_t slot  = pkt->data[2];
    uint8_t group = pkt->data[3];
    uint8_t d     = pkt->data[4];

    uint32_t mask, bits;
    switch (group) {
        case 0x07: mask = UHLI_G07_BITS; bits = (uint32_t)(d & 0x7F) << 5;  break;
        case 0x05: mask = UHLI_G05_BITS;
                   bits = ((d & 0x10) ? (1UL << 12) : 0)
                        | ((d & 0x20) ? (1UL << 20) : 0)
                        | ((d & 0x40) ? (1UL << 28) : 0);                break;
        case 0x08: mask = UHLI_G08_BITS; bits = (uint32_t)(d & 0x7F) << 13; break;
        case 0x09: mask = UHLI_G09_BITS; bits = (uint32_t)(d & 0x7F) << 21; break;
        default:
            traceLog().logf(TraceLevel::DEBUG, TraceSource::LNET,
                            "D4 20: unknown group 0x%02X ignored", group);
            return;
    }

    if (!_repo.lockWrite(500)) return;
    LocoBase* loco = _slotForUpdate(slot);
    if (loco) {
        loco->functions         = (loco->functions & ~mask) | bits;
        loco->ln.fnOnBus        = (loco->ln.fnOnBus & ~mask) | bits;
        loco->ln.lastActivityMs = millis();
        _markBothDirty(loco);
        _publishLocoEvent(loco);
    }
    _repo.unlock();
}

// _echoExtFunctions() — called from process100ms() for every IN_USE
// slot (when "ln.fn_ext_echo" is on). For each D4 group whose F9-F28
// bits differ from what LocoNet last saw (ln.fnOnBus), queues the
// group's full current state as D4 20, so an Uhlenbrock-style
// throttle (Piko) shows a change made elsewhere: Rocrail, a MultiMaus,
// Z21, or a Fred using A3. fnOnBus is only updated for a group that
// was actually queued — a full TX queue retries on the next pass.
//
// Throttles that do not know D4 (e.g. Fred) should simply ignore it;
// "ln.fn_ext_echo" (LocoNet page) switches this off if one
// turns out not to.
void SlotServer::_echoExtFunctions(LocoBase* loco)
{
    uint32_t fn   = loco->functions;
    uint32_t diff = fn ^ loco->ln.fnOnBus;
    if (!(diff & (UHLI_G07_TRIG | UHLI_G05_BITS | UHLI_G08_BITS | UHLI_G09_BITS)))
        return;
    uint8_t slot = loco->ln.slot;

    if (diff & UHLI_G07_TRIG) {
        if (_queueMsg(_uhliFunMsg(slot, 0x07, (uint8_t)((fn >> 5) & 0x7F))))
            loco->ln.fnOnBus = (loco->ln.fnOnBus & ~UHLI_G07_BITS) | (fn & UHLI_G07_BITS);
    }
    if (diff & UHLI_G05_BITS) {
        uint8_t d = (uint8_t)((((fn >> 12) & 1) << 4) |
                              (((fn >> 20) & 1) << 5) |
                              (((fn >> 28) & 1) << 6));
        if (_queueMsg(_uhliFunMsg(slot, 0x05, d)))
            loco->ln.fnOnBus = (loco->ln.fnOnBus & ~UHLI_G05_BITS) | (fn & UHLI_G05_BITS);
    }
    if (diff & UHLI_G08_BITS) {
        if (_queueMsg(_uhliFunMsg(slot, 0x08, (uint8_t)((fn >> 13) & 0x7F))))
            loco->ln.fnOnBus = (loco->ln.fnOnBus & ~UHLI_G08_BITS) | (fn & UHLI_G08_BITS);
    }
    if (diff & UHLI_G09_BITS) {
        if (_queueMsg(_uhliFunMsg(slot, 0x09, (uint8_t)((fn >> 21) & 0x7F))))
            loco->ln.fnOnBus = (loco->ln.fnOnBus & ~UHLI_G09_BITS) | (fn & UHLI_G09_BITS);
    }
}


// ═══════════════════════════════════════════════════════════════
//  OPC_IMM_PACKET (0xED) — raw DCC packet from a LocoNet device
//
//      ED 0B 7F <reps> <dhi> <im1> <im2> <im3> <im4> <im5> <chk>
//
//  reps bits 6-4 = number of DCC bytes (2..5, no DCC checksum),
//  bits 2-0 = repeat count; dhi bit n = bit 7 of im(n+1).
//
//  Rocrail (LocoNet-over-TCP) sends F9-F28 this way, e.g. for loco
//  1932 (Rob, Nov 2026):  ED 0B 7F 34 07 47 0C 29 ..  = C7 8C A9
//  (F9-F12: F9) and  ED 0B 7F 44 07 47 0C 5E 10 .. = C7 8C DE 10
//  (F13-F20: F17). Before this handler the LZ210 ignored 0xED, so
//  nothing above F8 from Rocrail reached the loco.
//
//  Only multi-function (loco) FUNCTION packets are taken over: they
//  are decoded into the repository — same as a D4/A2 — so DCC
//  refresh, XpressNet/LAN, Z21 and the D4 report to a Piko all follow
//  from the normal dirty path. ln.fnOnBus is deliberately NOT updated,
//  so the change is reported to a D4 throttle on the same loco.
//
//  Anything else (POM, accessory, speed, ...) is NOT put on the rails
//  — logged at DEBUG. The DCC library has no ready call to send an
//  arbitrary packet; that would need its own investigation.
// ═══════════════════════════════════════════════════════════════
void SlotServer::_handleImmPacket(LocoNetDispatcher& /*dispatcher*/,
                                   const LnMsg* pkt)
{
    if (pkt->data[1] != 0x0B || pkt->data[2] != 0x7F) return;
    uint8_t len = (pkt->data[3] >> 4) & 0x07;
    if (len < 2 || len > 5) return;
    uint8_t dhi = pkt->data[4];
    uint8_t im[5];
    for (uint8_t i = 0; i < 5; i++)
        im[i] = (pkt->data[5 + i] & 0x7F) | (((dhi >> i) & 1) << 7);

    // Address: 1..127 short, 0xC0..0xE7 + next byte long (RCN-211).
    uint16_t addr; uint8_t idx;
    if (im[0] >= 1 && im[0] <= 127)          { addr = im[0]; idx = 1; }
    else if (im[0] >= 0xC0 && im[0] <= 0xE7) { addr = ((uint16_t)(im[0] & 0x3F) << 8) | im[1]; idx = 2; }
    else {
        traceLog().logf(TraceLevel::DEBUG, TraceSource::LNET,
                        "IMM: not a loco packet (0x%02X), ignored", im[0]);
        return;
    }
    if (idx >= len) return;
    uint8_t ins = im[idx];

    uint32_t mask, bits;
    if ((ins & 0xE0) == 0x80) {                  // 100D DDDD: F0 (bit4), F1-F4
        mask = 0x1FUL;
        bits = ((ins & 0x10) ? 1UL : 0) | ((uint32_t)(ins & 0x0F) << 1);
    } else if ((ins & 0xF0) == 0xB0) {           // 1011 DDDD: F5-F8
        mask = 0x0FUL << 5;  bits = (uint32_t)(ins & 0x0F) << 5;
    } else if ((ins & 0xF0) == 0xA0) {           // 1010 DDDD: F9-F12
        mask = 0x0FUL << 9;  bits = (uint32_t)(ins & 0x0F) << 9;
    } else if ((ins == 0xDE || ins == 0xDF) && idx + 1 < len) {
        uint8_t d = im[idx + 1];                 // DE: F13-F20, DF: F21-F28
        uint8_t sh = (ins == 0xDE) ? 13 : 21;
        mask = 0xFFUL << sh; bits = (uint32_t)d << sh;
    } else {
        traceLog().logf(TraceLevel::DEBUG, TraceSource::LNET,
                        "IMM: loco %u instruction 0x%02X not handled", addr, ins);
        return;
    }

    if (!_repo.lockWrite(500)) return;
    LocoBase* loco = _repo.findOrCreate(addr);
    if (loco) {
        loco->functions = (loco->functions & ~mask) | bits;
        if (loco->ln.slot != LN_NO_SLOT) loco->ln.lastActivityMs = millis();
        _markBothDirty(loco);
        _publishLocoEvent(loco);
    }
    _repo.unlock();
}

// ═══════════════════════════════════════════════════════════════
//  Repository write helpers
// ═══════════════════════════════════════════════════════════════

// ─────────────────────────────────────────────────────────────
//  _slotForUpdate() — slot check shared by the speed/function
//  handlers (A0, A1, A2, A3, D4)
//
//  process100ms() demotes an IN_USE slot to IDLE after
//  LN_SLOT_TIMEOUT_MS without throttle activity. Before (Rob, Nov
//  2026), every handler then ignored that throttle completely — it
//  still believes it holds the slot (a Piko left alone for 2 minutes,
//  then a key press: nothing happened on the loco, only after a reset
//  of the Piko). Unnoticed with Rocrail on LocoNet-over-TCP, which
//  reads the throttle's A1 straight off the bus.
//
//  Now a speed/function message on an IDLE slot is taken as the
//  throttle still using it: the slot goes back to IN_USE and the
//  message is executed, as with a Digitrax station. No SL_RD_DATA is
//  sent for this (the throttle already has the slot; the "dirty"
//  broadcast is for slot-lifecycle changes — see _markBothDirty()).
//  A COMMON (dispatched) or FREE slot is still ignored.
//
//  Taking over by another throttle is unaffected: _assignSlot() sets
//  the slot IDLE and the new throttle's NULL MOVE makes it IN_USE
//  regardless of who sent the last command.
// ─────────────────────────────────────────────────────────────
LocoBase* SlotServer::_slotForUpdate(uint8_t slot)
{
    LocoBase* loco = _repo.findBySlot(slot);
    if (!loco) return nullptr;
    if (loco->ln.stat == LN_STAT_IN_USE) return loco;
    if (loco->ln.stat == LN_STAT_IDLE) {
        loco->ln.stat           = LN_STAT_IN_USE;
        loco->ln.lastActivityMs = millis();
        traceLog().logf(TraceLevel::INFO, TraceSource::LNET,
                        "slot %u (loco %u) IDLE -> IN_USE: throttle active again",
                        slot, loco->address);
        return loco;
    }
    return nullptr;
}

// _writeSpeed() — stores the new speed (already in this codebase's
// canonical 0-127 range, regardless of step mode) into the loco
// entry, refreshes its last-activity timestamp, marks both DCC and
// LocoNet dirty flags, and dispatches a LOCO_SPEED command onto the
// CommandBus so DccHal (and any other subscribed module) picks up the
// change.
void SlotServer::_writeSpeed(LocoBase* loco, uint8_t spd)
{
    loco->speed             = spd;   // canonical value (0-127, regardless of step mode)
    loco->ln.lastActivityMs = millis();
    _markBothDirty(loco);

    Command cmd = Cmd::locoSpeed(ModuleId::LOCONET_HAL,
                                     loco->address,
                                     spd,
                                     loco->forward,
                                     loco->stepMode);
    _cmdBus.dispatch(cmd);
}

// _writeDirf() — decodes the DIRF byte's direction bit and F0-F4 bits
// (using the same bit mapping as _fillSlotMsg() uses to encode them:
// F0↔bit4, F1↔bit0, F2↔bit1, F3↔bit2, F4↔bit3), updates the loco's
// forward flag and function bitmap accordingly, refreshes the last-
// activity timestamp, and marks both dirty flags. Dispatches the
// updated speed+direction via the CommandBus (since direction is
// bundled with speed in this codebase's LOCO_SPEED command). For the
// F0-F4 function change itself, rather than dispatching a narrower
// per-function command, simply marks the whole loco dirty via
// LocoRepository::markDirty() — DccHal's dirty-poll loop then resends
// the full function state as a group, which avoids any off-by-one
// risk from trying to address individual function numbers here.
void SlotServer::_writeDirf(LocoBase* loco, uint8_t dirf)
{
    loco->forward = (dirf & 0x20) != 0;

    uint32_t fn = loco->functions & ~0x1F;
    if (dirf & 0x10) fn |= 0x01;
    if (dirf & 0x01) fn |= 0x02;
    if (dirf & 0x02) fn |= 0x04;
    if (dirf & 0x04) fn |= 0x08;
    if (dirf & 0x08) fn |= 0x10;
    loco->functions = fn;

    loco->ln.lastActivityMs = millis();
    _markBothDirty(loco);

    // Send speed+direction via the CommandBus
    _cmdBus.dispatch(Cmd::locoSpeed(ModuleId::LOCONET_HAL,
                                    loco->address, loco->speed,
                                    loco->forward, loco->stepMode));
    // Functions F0-F4: sent as a group via the setFunctions0to4 path,
    // by marking the loco dirty — the DccHal dirty loop picks up the
    // full state. This avoids off-by-one problems with individual
    // function numbering.
    _repo.markDirty(loco->address);
}

// _writeSnd() — decodes the SND byte's F5-F8 bits, rebuilds those
// four bits of the function bitmap while leaving every other function
// untouched, refreshes the last-activity timestamp, and marks both
// dirty flags. As with _writeDirf(), the actual function resend is
// handled by marking the whole loco dirty (LocoRepository::
// markDirty()) rather than dispatching a narrower command — DccHal
// picks up the full state on its next dirty-poll pass.
void SlotServer::_writeSnd(LocoBase* loco, uint8_t snd)
{
    uint32_t fn = loco->functions & ~0x1E0;
    if (snd & 0x01) fn |= 0x020;
    if (snd & 0x02) fn |= 0x040;
    if (snd & 0x04) fn |= 0x080;
    if (snd & 0x08) fn |= 0x100;
    loco->functions = fn;

    loco->ln.lastActivityMs = millis();
    _markBothDirty(loco);

    // Functions F5-F8: via the dirty flag — DccHal picks up the full state
    _repo.markDirty(loco->address);
}

// ─────────────────────────────────────────────────────────────
//  _markBothDirty() — mark the loco dirty for DCC resend, but
//  deliberately NOT for a LocoNet SL_RD_DATA broadcast
//
//  NOTE: does NOT set loco->ln.dirty here. This function is only
//  called from _writeSpeed/_writeDirf/_writeSnd — routine speed/
//  function changes from a throttle that already owns the slot. A
//  reference command station does NOT send an SL_RD_DATA broadcast
//  back in that situation (confirmed by comparison, session of 28
//  June 2026) — that broadcast is reserved for genuine slot-lifecycle
//  changes (claim/dispatch/release/status change — see the other
//  ln.dirty=true call sites elsewhere in this file).
//  _repo.markDirty() is still needed regardless: other protocol
//  modules (XpressNet/LAN/Z21) still need to forward the change on to
//  THEIR OWN clients.
// ─────────────────────────────────────────────────────────────
void SlotServer::_markBothDirty(LocoBase* loco)
{
    _repo.markDirty(loco->address);
}

// ═══════════════════════════════════════════════════════════════
//  EventBus — uses EvType and Event.state per module_arch.h
// ═══════════════════════════════════════════════════════════════

// _publishLocoEvent() — builds and publishes a LOCO_STATE event
// reflecting the given loco's current address, speed, direction and
// function bitmap, tagged with ModuleId::LOCONET_HAL as its source
// (so the LocoNet module itself does not receive this event back —
// see EventBus's own sourceId-skip logic).
void SlotServer::_publishLocoEvent(const LocoBase* loco)
{
    Event ev{};
    ev.type      = EvType::LOCO_STATE;
    ev.sourceId  = ModuleId::LOCONET_HAL;
    ev.address   = loco->address;
    ev.speed     = loco->speed;
    ev.forward   = loco->forward;
    ev.functions = loco->functions;
    _evtBus.publish(ev);
}

// _publishPowerEvent() — builds and publishes a POWER_ON or POWER_OFF
// event depending on `on`, tagged with ModuleId::LOCONET_HAL as its
// source.
void SlotServer::_publishPowerEvent(bool on)
{
    Event ev{};
    ev.type    = on ? EvType::POWER_ON : EvType::POWER_OFF;
    ev.sourceId = ModuleId::LOCONET_HAL;
    _evtBus.publish(ev);
}

// _publishAccessoryEvent() — builds and publishes an ACCESSORY_STATE
// event for the given output address, tagged with ModuleId::
// LOCONET_HAL as its source. `output` is stored in ev.output (0/1),
// and `active` is stored in ev.state (note: the Event struct's field
// is named `state`, not `active`, despite the parameter name here).
void SlotServer::_publishAccessoryEvent(uint16_t addr,
                                         bool output, bool active)
{
    Event ev{};
    ev.type     = EvType::ACCESSORY_STATE;
    ev.sourceId = ModuleId::LOCONET_HAL;
    ev.address  = addr;
    ev.output   = output ? 1 : 0;
    ev.state    = active;   // Event.state, not Event.active
    _evtBus.publish(ev);
}

// onEvent() — EventBus handler. Currently only acts on ACCESSORY_STATE
// (a turnout/accessory command, from whichever protocol module
// originated it — XpressNet, Z21, etc.). Builds a genuine OPC_SW_REQ
// and queues it for transmission on the physical LocoNet bus.
//
// Rationale (Rob): a genuine LocoNet feedback module's own address-
// learning procedure (press its button, then send two OPC_SW_REQ
// commands — one at the module's target address, one at the sensor
// count — which the module itself listens for on the bus while in
// that mode) never worked when driving those turnout commands from
// XpressNet via the LZ210, and worked immediately when using a DR5000
// instead. Investigating confirmed why: DccHal::setAccessory() only
// ever drove the DCC track output for a turnout command — it never
// also put a genuine OPC_SW_REQ onto the physical LocoNet bus, so a
// LocoNet-native device listening for exactly that opcode (like this
// module's own learn mode) never saw it, regardless of the turnout
// itself moving correctly on the rails.
//
// The EventBus itself will not deliver this same event back to this
// handler when SlotServer was the one that originally published it —
// registerHandler()'s moduleId (LOCONET_HAL) matches
// _publishAccessoryEvent()'s own sourceId, and publish() skips a
// handler whose moduleId matches the event's sourceId — so a genuine
// OPC_SW_REQ arriving from the physical bus (which itself already
// publishes this same ACCESSORY_STATE event, for XpressNet/Z21 to see)
// cannot loop back and be re-transmitted here.
void SlotServer::onEvent(const Event& ev)
{
    if (ev.type != EvType::ACCESSORY_STATE) return;
    if (ev.address == 0) return;

    // ev.address is this codebase's 1-based output-address convention
    // (see _handleSwReq()'s own "addr++" for the same conversion in
    // the opposite direction) — the wire value is 0-based.
    uint16_t addr0based = ev.address - 1;
    bool     closed     = ev.output != 0;  // RCN-213: 0=thrown,1=straight
    bool     activate   = ev.state;

    uint8_t sw1 = addr0based & 0x7F;
    uint8_t sw2 = (uint8_t)((addr0based >> 7) & 0x0F)
                | (activate ? OPC_SW_REQ_OUT : 0)
                | (closed   ? OPC_SW_REQ_DIR : 0);

    traceLog().logf(TraceLevel::DEBUG, TraceSource::LNET,
                     "onEvent: queueing OPC_SW_REQ sw1=0x%02X sw2=0x%02X (addr0based=%u)",
                     sw1, sw2, addr0based);

    // Record what we're about to send so _handleSwReq() can recognise
    // this exact message echoing back on the physical bus and skip
    // re-processing it — see this state's own comment in slot_server.h
    // for the full rationale (this is what was causing the command to
    // loop indefinitely before this check existed).
    _lastSentSw1 = sw1;
    _lastSentSw2 = sw2;
    _lastSentSwReqMs = millis();
    _awaitingOwnSwReqEcho = true;

    _queueMsg(makeMsg(OPC_SW_REQ, sw1, sw2));
}
