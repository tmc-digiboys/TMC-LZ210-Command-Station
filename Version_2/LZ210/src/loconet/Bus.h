/**
 * Takes LocoNet messages from several sources and resends them to
 * many destinations. Used for resending messages between LocoNet,
 * Loconet over USB-Serial and LbServer.
 * */

#pragma once

// LZ210 (Dec 2026): the Embedded Template Library (etl::vector) is no
// longer used — the consumer list is a plain fixed-size array below.
#include <stddef.h>

#include "ln_opc.h"

#define BUS_DEBUG_

#ifdef BUS_DEBUG
    #include <Arduino.h>
    #define BUS_DEBUGF(format, ...)  do{ log_printf(ARDUHAL_LOG_FORMAT(I, format), ##__VA_ARGS__); }while(0)
#else
    #define BUS_DEBUGF(...)
#endif

template < class Msg, class Ret >
class Consumer
{
public:
    virtual Ret onMessage (const Msg& msg) = 0;
};

template <class Msg, class Ret, Ret okVal, const size_t MAX_CONSUMERS>
class Bus
{
public:
    using MsgConsumer = Consumer<Msg, Ret>;

    Ret broadcast (const Msg &msg, MsgConsumer* sender = nullptr)
    {

        BUS_DEBUGF ("message %02x %02x...", msg.data[0], msg.data[1]);

        Ret ret = okVal;
        for (size_t i = 0; i < count; i++)
        {
            MsgConsumer* c = consumers[i];
            if (c!=sender)
            {
                Ret v = c->onMessage (msg);
                if (v!=okVal) ret = v;
            }
        }
        return ret;
    }

    // Returns false (and adds nothing) when MAX_CONSUMERS are already
    // registered. (etl::vector::push_back() raised an ETL error then.)
    bool addConsumer (MsgConsumer * c)
    {
        if (count >= MAX_CONSUMERS) return false;
        consumers[count++] = c;
        return true;
    }

    // Removes every registration of c, keeping the order of the others.
    void removeConsumer (MsgConsumer * c)
    {
        size_t j = 0;
        for (size_t i = 0; i < count; i++)
            if (consumers[i] != c) consumers[j++] = consumers[i];
        count = j;
    }

private:
    MsgConsumer* consumers[MAX_CONSUMERS] = {};
    size_t       count = 0;
};

