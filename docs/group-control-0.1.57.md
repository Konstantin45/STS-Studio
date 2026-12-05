# Common position and speed control

Studio 0.1.57 fixes a physical broadcast/readback race. Native SYNC_WRITE
updates the listed servo IDs in one frame, without a status reply. Flushing
the PC serial driver does not wait for bridge forwarding and servo dispatch.
An immediate READ can arrive while the source controller's UART is busy.

On the bench, the zero-delay READ to ID1 timed out; repeating only that READ
returned the correct target and speed. ID2 had also accepted its payload.
With 1, 3 and 10 ms between broadcast and readback, both reads completed.

The shared SYNC_WRITE sender now allows 5 ms after flush. Group target and
release verification retry one timed-out READ, without replaying a motion
command. Status errors and data mismatches still report failure. The
calibration acquisition loop does not use this delay.

The physical check used bridge 0.4.6 on GPIO4, source ID1 firmware 0.5.27,
and factory STS3215 ID2. Both accepted common goals 92, 98, 92 degrees at
requested speeds 60, 120, 60 degrees/s. Final native errors were -2/-3,
-1/-3, and 0/+2 counts for ID1/ID2 respectively. Both were released by the
group Stop command, and both monitor streams remained active.

Evidence: [physical run](proofs/group-control-0.1.57-physical.json).
These are internal encoder readings, not external absolute-angle metrology;
one broadcast does not establish identical start microseconds across firmware.

Studio 0.1.58 also keeps the output axis and readout on the right for the
factory single-encoder graph; the motor remains on the left where available.
