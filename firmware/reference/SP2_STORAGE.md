# SP2 single-record storage

The host owns archives, rewrite decisions and interrupted-transfer recovery.
The MCU never resumes a transfer or restores an older record. It keeps motors
released while erasing/programming, removes all controller Flash views first,
bounds every write and publishes a record only after CRC and final-marker checks.
Numerical profile validation occurs when the controller is initialized, outside
this storage module. Native settings still pass the native configuration decoder.

## Calibration slot

One 5,120-byte slot contains this little-endian header and the unchanged full
4,844-byte `sp_profile`. There are no reduced tables or old-format migrations.

| Offset | Bytes | Meaning |
|---:|---:|---|
| 0 | 2 | Valid marker `0x5A3C`, written last |
| 2 | 2 | Format 2 |
| 4 | 4 | Nonzero host-selected generation |
| 8 | 4 | CRC32 of the 4,844 body bytes |
| 12 | 4 | CRC32 of header bytes `[2,12)` |
| 16 | 4,844 | Full profile body |
| 4,860 | 260 | Unused erased bytes, outside record CRC |

CRC32 is the reflected IEEE polynomial `0xEDB88320`, initial/final XOR `~0`.
Generation is an identity supplied by the host, not MCU version history.
BEGIN invalidates the old marker before erasing. A loss of power before any
mutation may leave the old record intact; after invalidation, recovery is empty
until the host writes a complete replacement. No second bank or journal exists.

## STS extension

These operations remain addressed native STS READ/WRITE transactions. A1 is
STATUS, A2 COMMAND and A3 the selected raw slot window. No broadcast or staged
extension commands are admitted by the existing router.

Every A2 request begins with ASCII `SP2` and an opcode byte:

| Opcode | Total bytes | Remaining payload |
|---:|---:|---|
| 1 BEGIN | 24 | UID12, generation u32, body CRC32 |
| 2 CHUNK | 8–70, even | Body-relative offset u16, 2–64 body bytes |
| 4 COMMIT | 4 | None |
| 5 ABORT | 4 | None |
| 6 WINDOW | 7 | Slot-relative offset u16, count u8 (1–120) |

BEGIN requires the addressed UID, release and exclusive physical storage access.
CHUNK offsets must equal the RAM `received` count. Duplicate BEGIN/CHUNK/COMMIT
requests are not successful replays. COMMIT requires all 4,844 bytes, header/body
CRC agreement and readback of the final marker. The header/body remain protected
from other writers between CRC calculation and the marker write. ABORT leaves
the interrupted record invalid. Cold boot discards transfer state completely.

STATUS is exactly 32 bytes:

| Offset | Meaning |
|---:|---|
| 0 | `SP2\0` |
| 4 | UID12 |
| 16 | generation u32, zero unless valid or currently updating |
| 20 | body CRC32, zero unless valid or currently updating |
| 24 | received body bytes u16 |
| 26 | flags: valid=1, updating=2 |
| 27 | last command result |
| 28 | body size u16 = 4,844 |
| 30 | maximum chunk size u16 = 64 |

Result values: OK0, malformed1, not released2, wrong UID3, inactive4, busy5,
bad chunk6, bad profile CRC/completeness7, physical Flash failure8.
WINDOW/A3 can read the entire raw slot even when invalid. The host can use
STATUS plus exact raw reads after an uncertain ACK; it must not assume replay
or transfer resumption after a reboot.

## Ordinary settings

One 1,024-byte page holds one 64-byte record: valid marker `0x6E53` at0,
format2 at2, payload size49 at4, reserved zero at6, the exact49 native persistent
bytes at8, erased padding at57–59, CRC32 at60 over bytes `[2,60)`. The rest of
the page is unused. A changed write invalidates and erases the page, programs
the record and writes the marker last; unchanged bytes do not cause an erase.
There is no generation counter or append journal.

Empty, interrupted, CRC-corrupt or native-invalid settings boot released with
ID1 and baud index0 (1 Mbit/s). Standard native PING/READ/unlock/WRITE remains
available. ID changes ACK at the old ID, and baud changes take effect after TX
completion. Failed persistence never applies the proposed live register values.
The host must retain its backup if restoring the previous configuration matters.

## Offline verification

The maintained C tests cover all 4,991 profile mutation interruption points and
1,092 settings interruption cases, CRC corruption, no replay/resume, exclusion,
marker readback, empty-page native recovery, failed persistence, old-ID ACK and
deferred baud. They run under ASan/UBSan. These are software fault-injection
proofs, not physical power-cut, Flash endurance or hardware timing measurements.
