# LocoNet2 (integrated copy)

This folder contains the parts of the **LocoNet2** library that the TMC-LZ210
firmware uses. They are included in the LZ210 source tree so that no separate
LocoNet library has to be installed to build the firmware.

## Origin

- Library: LocoNet2, version 2.2.3 (TMC fork, `Loconet2-Master-TMC`)
- Original authors: Alex Shepherd, John Plocher, Damian Philipp, Tom Knox,
  Jeffrey Marten Gillmor
- Original project: http://mrrwa.org/loconet-interface/

## Licence

LocoNet2 is licensed under the **GNU Lesser General Public License, version
2.1 or later** (LGPL-2.1-or-later), as stated in the header of each source
file. The licence text is available at
https://www.gnu.org/licenses/old-licenses/lgpl-2.1.html.

The copyright and licence headers in these files must be kept. Parts of the
message formats are copyright Digitrax Inc. and Uhlenbrock Elektronik GmbH and
are used with permission, as described in the file headers.

## Files

Only the files used by the LZ210 (RP2350, LocoNet via `LocoNetStreamRP2040`):

| File | Purpose |
|---|---|
| `LocoNet2.h`, `LocoNet2.cpp` | Core: dispatcher, PHY, message handling |
| `ln_opc.h` | LocoNet opcodes and message structures |
| `Bus.h` | Message bus that the consumers are attached to |
| `LocoNetMessageBuffer.h`, `LocoNetMessageBuffer.cpp` | Receive buffer |
| `LocoNetStream.h`, `LocoNetStream.cpp` | Base class for serial (stream) PHYs |
| `LocoNetStreamRP2040.h`, `LocoNetStreamRP2040.cpp` | RP2040 / RP2350 PHY |
| `LocoNetCVAccess.h` | Declarations only; included by `LocoNet2.h`, not used by the LZ210 |

Not included: the AVR, ESP32, STM32 and UnoR4 PHYs, Throttle, FastClock,
Turnout, SystemVariable, CV access implementation, examples, tests and docs.

## Changes compared to the library

- `LocoNetStreamRP2040.h`: `#include <LocoNetStream.h>` changed to
  `#include "LocoNetStream.h"`.
- `LocoNetStreamRP2040.cpp`: `#include <LocoNetStreamRP2040.h>` changed to
  `#include "LocoNetStreamRP2040.h"`.

  (Angle-bracket includes are only searched in the library folders, not in a
  sketch's `src` folder.)
- `Bus.h`: the consumer list (`etl::vector`) replaced by a plain fixed-size
  array (`MAX_CONSUMERS`, 10 for `LocoNetBus`; the LZ210 uses 3: PHY,
  dispatcher, LocoNet-over-TCP). `addConsumer()` now returns `false` when the
  list is full instead of raising an ETL error.
- `Bus.h`, `LocoNet2.h`: Embedded Template Library includes removed.

## Dependencies

None besides the Arduino core: the Embedded Template Library (ETL) is no
longer needed.

## Building

Remove or rename the separately installed LocoNet2 library in the Arduino
libraries folder, so the compiler cannot find two different versions of
`LocoNet2.h`.
