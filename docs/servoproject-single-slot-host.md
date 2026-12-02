# SP4 unified slot and archive-first host save

This code is not a deployed or physically qualified workflow. No old SP2 record
or old Studio numerical profile is converted. The base ServoProject model and
its original source attribution remain unchanged.

`host/servoproject_slot.py` encodes one exact 5120-byte slot:

| Offset | Field |
|---:|---|
| 0 | `SP4\0` |
| 4 | Nonzero uint32 generation |
| 8 | uint16 model size, explicitly 4844 or 4892 |
| 10 | uint16 native size, 49 |
| 12 | Reserved uint32 zero |
| 16 | Exact model bytes; optional loaded setup is the final 48 bytes |
| after model | Erased FF padding through offset 5047 |
| 5048 | Native `R0..39` plus `R78..86`, then 15 zero bytes |
| 5112 | CRC32 of bytes `[0:5112]` |
| 5116 | Reserved uint16 zero |
| 5118 | Commit marker `0x5a3c`, written separately last |

The SP4 A1 status retains its 32-byte layout. It advertises the compiled model
size even when the slot is invalid. Only the valid flag is used, received is
zero, and an invalid slot reports generation/CRC zero. Its CRC covers the model
only, including loaded setup when present. A2 operation 6 selects a slot-relative
read window; operation 7 selects a raw flash window in `[0:32768]`. Both use
`SP4 + operation + offsetLE16 + count8` and A3 returns 1..120 selected bytes.
There is no runtime BEGIN, CHUNK, COMMIT or ABORT.

`servoproject_image.Application(image, build_id, model_bytes)` requires an
explicit target build and model size, valid target vectors, and at most 0x6400
application bytes. `prepare_bundle(application, model, native49=..., generation=...,
setup_calculator=...)` validates the model and native configuration before I/O.
A 4892-byte model requires a trusted pinned ARM calculator taking the base 4844
bytes and returning the exact 48 setup bytes; missing or different results are
rejected. Python float rounding alone is not an ARM oracle.

The bundle exposes raw `image` (application padded with FF to 0x6400, then the
slot), `bulk_image` with its final marker left FFFF, and a full-image SHA256.
These are unencrypted artifacts, not inputs to the old UART updater. The bundle
contains no bootloader bytes at 0x7800 and above.

`servoproject_archive.replace_profile(endpoint, model, native49=..., application=...,
provisioner=..., expected_uid=..., archives=..., recovery_generation=None,
setup_calculator=None)` performs one explicit save:

1. Validate all outgoing model/native/application data before endpoint I/O.
2. Read the slot twice, native RAM settings and status coherently. Read exact
   prior application bytes through the flash window and bind them to FW1 UID/build.
3. Durably archive the prior application, full raw slot and native RAM snapshot,
   including hashes. Durably save the complete intended application/slot and
   binding. Recheck the original bytes, identity, settings and release.
4. Call `Provisioner.install(bundle, expected_uid=..., archive=receipt)` exactly once.
   This boundary must preserve release, program and verify the marker last, and
   return the new addressed endpoint if native ID changed, at fixed 1 Mbps. A failed or lost
   acknowledgement leaves the intent; this layer never repeats installation.
5. Independently verify the returned FW1 UID/build, all application bytes, the
   complete slot, native RAM settings, model size and released state before
   reporting `verified_complete`. A build ID alone is insufficient.

`restore_profile` restores the archived application, model and native settings
inside the archived slot. The separate native RAM snapshot is evidence and may
differ from saved settings. Invalid/torn slots remain archivable evidence, but
cannot be treated as a valid restore source. Replacing an invalid current slot
requires an explicit nonzero generation; no transfer is resumed.

Archive/intent writes use flush, durable same-directory replacement and exact
disk readback. Hardware/filesystems must honor the flush contract. A lost final
device acknowledgement never becomes success solely because a journal exists.

The concrete PV1 implementation and CLI are described in
`servoproject-provisioner.md`. They reuse only the existing low-level loader
transport, not old `servo_update.execute()` discovery or profile handling. First
legacy migration, physical loader preservation and target fit remain separate
gates. These tests establish software behavior only:

```text
python -m unittest host.test_servoproject_archive host.test_servoproject_image host.test_servoproject_endpoint host.test_servoproject_validation research.servoproject_sts.test_arm
```
