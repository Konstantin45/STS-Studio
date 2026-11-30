# Selected report restoration

The former host kept the selected report only in `Session.analysis`. Restarting
discarded it. The browser's history refresh could then select the first entry
(the newest archive), independently of the report the user had selected.

`selected-report.json`, beside `session.json`, now stores only version, physical
UID, selected run ID and optional PWM/segment display choices. It is replaced
atomically after an explicit selection or the normal display of a finished run.
No coefficients, measurement verdicts, device commands or resumable motion are
stored there. The existing archive reader validates the saved UID and receipt
and rebuilds the report without opening a serial connection.

Reset saves an explicit empty-view record for that UID and clears the displayed
analysis. A late replay worker may publish only while its own progress object
remains current. History listing never opens a substitute report. A missing
selected archive is shown as a restoration error, rather than replaced by a
newer run. An attached servo with another UID cannot receive the archived
results. While restoration is pending, the UI shows its status instead of a
new empty wizard and disables calibration launch.

This does not migrate an unsaved selection from an older running host. For the
first upgrade, explicitly open the already selected run once after installation;
later restarts restore that same choice. Saved recordings and device profiles
are unchanged by Reset.

Regression coverage includes new Session startup, repeated page state requests,
older-selected versus newer-available runs, display parameters, duplicate run
IDs under different UIDs, UID switching, reset across restart, delayed replay
publication after reset, missing/corrupt pointers, loading/error UI and history
listing without an automatic selection. Tests use an isolated data directory;
no hardware operations are performed.
