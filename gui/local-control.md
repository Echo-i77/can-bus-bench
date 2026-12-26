# Local GUI control

Run `./gui/run.command --local-control` on macOS or Linux. Add `--sim` for a simulation.
The GUI logs the socket path under `~/.can-bus-<pid>/control.sock`. Any process
running as your user can access it. No network listener is opened.

From the repository root, replace 12345 with the GUI PID.

```sh
python3 gui/control.py 12345 status
python3 gui/control.py 12345 load torque5
python3 gui/control.py 12345 apply
```

Use a saved profile name without the extension. Local mode still sends STOP on
connection but skips the automatic configuration. Load replaces unsaved GUI edits,
sends STOP and selects buses when connected. It does not apply the motor list.
Apply queues the GUI's normal configuration without starting motors. Poll status
until pending is false and check the confirmed version and sample count for each
enabled bus. A timeout leaves the result unknown. Check status before retrying.
The motors array describes GUI settings. Sample slots are board telemetry in
board order and may differ until the board confirms the configuration.
The interface accepts one newline-terminated command per connection and returns
one JSON line. It does not accept raw board commands or start motors.
