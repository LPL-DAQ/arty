# Valve GUI

A browser-based control panel for the valves. It shows the Ranger 1 P&ID with live valve state on top of it,
and lets you power or unpower a valve by clicking it. It does the same job as `vlvseq` (manual valves) and
`status` + `v` (valve table), with a picture instead of a terminal.

## Quick start

Use any one of these:

    python client-new.py        # then type:  gui     (reuses the client's board connection)
    uv run valve_gui.py         # standalone, opens its own connection (--host to change the address)
    uv run valve_gui.py --sim   # fake board, no hardware needed

A browser page opens at http://127.0.0.1:8765. Press Ctrl+C in the terminal to close it. If you started it
from the client, you return to the `CMD>` prompt.

## Using the page

1. Click a valve on the diagram, or a row in the table, to select it.
2. Press **ARM COMMANDS**. Until you do, the buttons stay disabled.
3. Press **OPEN** / **CLOSE**. (Valves with no NC/NO set show **POWER ON** / **POWER OFF** instead.)
4. The marker pulses while the command is waiting for the board, then changes colour once the board's readback
   confirms it. If nothing confirms within 4 seconds, the event log says so.

| What you see | Meaning |
| --- | --- |
| Green marker, `OPEN` | Powered and normally closed (NC), or unpowered and normally open (NO) |
| Red marker, `CLOSED` | The opposite |
| Yellow dashed marker, `?` | The board has not reported this valve's state |
| Dashed grey marker | The valve is on the diagram but has no channel in `valve_map.json` |
| Yellow dot on a marker | GPIO readback says the valve is powered |
| Control column | `MANUAL` (set by hand), `SEQUENCE` (held by a running sequence), or `—` |

Pressure readings: every PT on the diagram shows its live value (psi) in a dark label next to it, and the
**Pressures (psi)** list in the side panel shows all of them, including PTs that are not drawn (PT-005, PT-103...).
Labels turn grey with "(stale)" if no telemetry packet arrived in the last 2 seconds. PT values come from the UDP
telemetry stream, so they only appear when started from the client with `gui` (not with `--no-data`). With
`--sim` they are fake numbers.

Hand valves (valves with no channel in `valve_map.json`, such as GBV, TV, HBV, NVG and BVG): the board can't move
or read these, so you mark them yourself. Click the valve on the diagram to swap its mark between OPEN and CLOSED,
or use MARK OPEN / MARK CLOSED / Clear in the side panel. A blue ring and a `*` (for example `OPEN*`) mean "hand-marked,
not a board reading". Marks are saved in your browser (they survive a refresh, but are per browser and per port).

Other controls:

- **ABORT** is the same as `abort` in `vlvseq`: it aborts the sequence and requests all outputs off. It does not
  need arming, so it is always available.
- **Esc** disarms. Arming also expires after 30 seconds without a command.
- **Fit** resets the zoom. The mouse wheel zooms and dragging the background pans.
- **Edit layout** lets you drag valve markers and PT labels into place; **Save layout** writes `valve_layout.json`.
- **Sizes** (small drop-down under the buttons) has three sliders: valve circles, valve text and PT readings.
  They apply instantly and are saved to `valve_layout.json` automatically.

## Everything that was added or changed

| File | Status | What it is |
| --- | --- | --- |
| `valve_gui.py` | New | The GUI server and the board connection code |
| `gui/index.html` | New | The page: diagram, markers, side panel, buttons |
| `gui/Ranger_1_P_ID.svg` | New (copy) | Your P&ID, unmodified |
| `gui/valve_layout.json` | New | Where each valve sits on the diagram, and whether it is NC or NO |
| `gui/README.md` | New | This file |
| `client-new.py` | Edited, about 12 lines added | A `cmd_valve_gui()` function and one menu entry, `gui` |
| `README.md` | Edited, 1 line added | One table row describing the new files |

The edit to `client-new.py` is only this, placed right after `cmd_valve_sequences`:

    def cmd_valve_gui():
        from valve_gui import run_gui

        def telemetry():  # latest UDP packet and when it arrived, for the PT readings on the diagram
            with packet_lock:
                pkt = latest_packet
            return pkt, _last_packet_time
        run_gui(sock, console, client_commands=client_valve_commands.for_connection(sock), telemetry=telemetry)

plus this menu entry, right after the `vlvseq` entry:

    ('gui', 'valvegui', 'Valve control GUI (P&ID diagram in your browser)', cmd_valve_gui),

Nothing else in `client-new.py` was touched, and `valve_status.py`, `valve_sequence_cli.py`, `named_sequences.py`,
`app_paths.py`, `clover_pb2.py`, the firmware and the sequences are unchanged.

## How it works

    Browser page  <--HTTP, localhost only-->  valve_gui.py  <--TCP, same protocol as vlvseq-->  Board
    (diagram + buttons)                       (poller + commands)

- **Reading state.** A background thread asks the board for `sequence status` about 4 times a second, using
  `named_sequences.exchange`, the same call `status` and `vlvseq` already make. The reply carries the bitmasks
  `powered_channels`, `known_channels`, `manual_override_channels` and `sequence_requested_channels`. The page asks
  the server for the latest copy every 250 ms. The page never talks to the board directly.
- **Names to channels.** Valve names come from `valve_map.json` (the same file the client and firmware use, via
  `app_paths.VALVE_MAP_PATH`). Names are matched to the diagram ignoring case, dashes and underscores, so `SV001`
  in the map matches `SV-001` on the diagram.
- **PT readings.** `telemetry()` above hands the GUI the client's own latest UDP packet (`latest_packet`) under the
  client's own lock. The GUI only reads it. It collects every `analog_sensors` field starting with `pt` and matches
  it to the diagram by name (`PT-001` = `pt001`, `PTG-101` = `ptg101`). The GUI never opens the UDP port itself,
  so it can't compete with the client for telemetry.
- **Hand-valve marks.** These are only a note in your browser; nothing is sent to the board.
- **Open/closed.** The board only reports whether the GPIO is powered. The GUI turns that into open/closed using
  NC/NO from `valve_layout.json`: an NC valve is open when powered, an NO valve is open when unpowered. This is
  inferred, not measured. It is not a position sensor, which is also what your valve guide says about readback.
- **Sending a command.** OPEN/CLOSE is converted to a power on/off for that channel and sent as the same
  `manual_valve` request that `vlvseq` sends (`channel`, `powered`). The command is also recorded in the client's
  `client_valve_commands`, like `vlvseq` does.
- **Blocking.** If the board reports a sequence `running` or `aborting`, the buttons lock and the server refuses
  manual commands. This is the same rule as vlvseq's "MANUAL CONTROL BLOCKED". It also refuses if the firmware
  lacks manual override support.
- **Connection failure.** If a request fails at the transport level, the connection is closed and no command is
  retried, exactly as `vlvseq` does, because a late reply could otherwise be matched to the wrong request. The
  page shows the error and you restart the client.

## Why this should not break anything

- **No existing code was modified.** The only changes to `client-new.py` are one new function and one new menu
  line. No existing function, command or flag changed behavior, so `vlvseq`, `status`, recording, sensor config and
  the rest work as before.
- **It cannot affect the client unless you type `gui`.** `valve_gui` is imported inside `cmd_valve_gui()`, not at
  the top of the file. If the file were missing or broken, the client would still start and every other command
  would work. Only `gui` would fail.
- **It uses the existing, trusted path to the board.** The GUI sends the same protobuf requests through the same
  `named_sequences.exchange` call and applies the same safety rules (blocked while a sequence runs, 3 s timeout, no
  retry after a failure). It adds no new commands, no new message types and no firmware changes.
- **It never has two threads on the socket at once.** Polling and commands share one lock around each
  request/reply, as `ValveSequenceMode` does. While the GUI is open it owns the socket, like `vlvseq`, so the
  `CMD>` prompt waits until you press Ctrl+C. On exit the poller thread is joined, so the client gets the socket
  back cleanly.
- **Leaving the GUI does not stop anything.** Closing it, or closing the browser tab, does not change valve
  outputs and does not stop a running sequence, the same as leaving `vlvseq`. Use **ABORT** (or `abort`) to stop one.
- **Commands are deliberate.** A command needs two steps (arm, then press), arming expires on its own, and nothing
  is sent just by clicking a valve. A command is only treated as done when the board's readback confirms it.
- **It is local only.** The server listens on `127.0.0.1`, so other computers cannot reach it. State-changing
  requests also need a custom header that other websites cannot add, which stops a webpage in your browser from
  sending commands to it.
- **PT readings are read-only.** The GUI only reads the client's latest packet; it does not change the telemetry
  subscription, the UDP port or any recording.
- **It touches very little on disk.** It reads `valve_map.json`, the SVG and `valve_layout.json`. The only file it
  ever writes is `gui/valve_layout.json`, and only when you press Save layout. It never edits `valve_map.json` or
  the sequence files.
- **No new dependencies.** It uses the Python standard library plus `protobuf` and `rich`, which the client already
  needs. The page loads nothing from the internet, so it works on an isolated test network.

## Changing sizes, positions and what is shown

- **Sizes:** use the **Sizes** sliders on the page, or edit `settings` in `gui/valve_layout.json`
  (`marker_scale`, `text_scale`, `pt_scale`; 1.0 is the original large size). One valve can be made bigger or smaller
  with `"r": 70` on its entry (the default is 78, multiplied by `marker_scale`).
- **Move a marker or PT label:** Edit layout, drag it, Save layout. Where a PT label sits relative to its PT is set
  by `"label": "top" | "bottom" | "left" | "right"` on its entry under `sensors`.
- **Add a hand valve (for example a regulator):** add `{"name": "REG-004", "x": 1612, "y": 802}` to `valves`. If the
  name is not in `valve_map.json` it is a hand valve you can click to mark.
- **Add a PT:** add `{"name": "PT-005", "x": ..., "y": ..., "label": "top"}` to `sensors`. The name must match the
  telemetry field once dashes are removed (`PT-005` = `pt005`).

## Known limits

- **PT readings need the client.** From the client (`gui` command) they are live. Standalone `uv run valve_gui.py`
  does not subscribe to the data stream, so PTs show `—` there; use the client for PT values.

- **Not tested on real hardware.** It was tested with a fake board and with stand-ins for `clover_pb2` and
  `named_sequences`, not against your board. Try it with valve loads disconnected first, as the startup checklist in
  your valve guide says.
- **One telemetry listener, two connections.** The board accepts two connections in total. The standalone mode
  uses one, so close another client first if two are already open. The GUI uses the command connection only, so it
  does not take the UDP telemetry port.
- **Marker positions are estimates.** They were placed by reading the drawing. Use Edit layout to correct them.
- **NC/NO values come from the diagram labels.** Check them against your wiring. GBV, TV and HBV valves have no
  NC/NO set, so they show power on/off only.
- **Hand-valve marks can be wrong.** They show what you last marked, not what the valve is really doing.
- **Starting sequences is not in the GUI.** Use `vlvseq` for `run <name>`. The GUI shows the running sequence's
  state and step, and can abort it.

## Troubleshooting

- **"NO BOARD STATUS" banner:** the board has not answered yet, or the connection failed. Read the banner text,
  check the network (169.254.x.x) and restart the client.
- **A valve is dashed grey:** its name is not in `valve_map.json`, or its channel is `null`. Check the spelling
  against the map.
- **Marker is on the wrong spot:** use Edit layout, drag it, then Save layout.
- **Open/closed looks backwards:** NC/NO is wrong for that valve in `valve_layout.json` (`"normally": "NC"` or
  `"NO"`).
- **Port 8765 is in use:** close the other GUI window, or standalone, run `uv run valve_gui.py --port 8766`.

## Removing it

Delete the `cmd_valve_gui` function and the `gui` menu line from `client-new.py`, the `valve_gui.py` file and the
`gui/` folder, and the README row. The client then goes back to exactly what it was.
