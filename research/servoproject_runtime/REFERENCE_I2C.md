# Shared reference acquisition engine

Only the new reference generator uses `reference_i2c.c`. Released/legacy
`firmware/src` remains unchanged. Generated filenames and the app's
`encoder_bus_tick → encoder_start_read → encoder_read_complete` calls stay the
same.

The one peripheral engine shares START, address, register, repeated START,
receive and error dispatch. MT still reads registers 3 and 4 as **two separate
one-byte transactions** with STOP between them. AS still reads two bytes, or
writes one CONF-low byte. Byte 3 of the existing transaction buffer records
the receive length, as it did in the AS driver; an old AS IRQ cannot advance a
one-byte MT transaction. Each bounded service step preserves PRIMASK and has
no wait loop. Peripheral reset/reinitialization remains the existing driver.

The sensor scheduler, AS priority, 2 kHz MT / 1 kHz AS slots, diagnostic slack,
1 ms acquisition deadline, 0.5 ms diagnostic deadline, normal-slot retries,
clock/unwrap/sign logic and final atomic publication checks remain in the
existing extracted code. Error paths reset the shared transaction state before
another sensor can start. The existing prerequisite of one valid AS sample
before MT scheduling is retained.

## Reproduce

With ARM GCC 13.2.1 and Python Unicorn:

```
python research/servoproject_runtime/test_reference_i2c.py build/reference-i2c
```

The optional `--baseline-generator PATH` accepts the extractor saved from
commit `481bbb1`. The exact same scenarios run against both compiled images.
The test uses actual generated ARM code and simulated I2C register events:

- MT register/address sequence, AS two-byte reads and CONF write/readback;
- 16 NACK, timeout, BUSY and late-result cases plus 16 successful retries;
- six diagnostic registers with timeout and already-completed late data;
- deadline crossing between poll and final MT publication, including wrap;
- atomic count/position/completion-time publication and restored IRQ mask;
- normal 2 kHz / 1 kHz scheduling through clock wrap, raw wrap/reversal;
- repeated AS failures allowing MT acquisitions after a prior valid AS sample.

The focused identical-root LTO link is **3247 → 3210 bytes Flash** (37 bytes
saved); BSS remains **328 bytes**. This includes the same AS diagnostic roots
and fixture on both sides. It is not a whole-application size claim. The
receipt is `proofs/reference-i2c.json`; CI runs the current implementation.

No hardware timing or electrical bus behavior was measured. The normal-rate
test supplies instantaneous legal events and proves scheduling policy, not
physical transfer latency. Final whole-image size and board validation belong
to reference integration; this change does not alter an installed image.
