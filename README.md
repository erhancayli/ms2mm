# ms2mm: Every millisecond is a millimeter

A collaborative-robot safety guardian, in simulation, for QNX OS 8.0. It
turns reaction time into distance, and it checks its own reaction-time budget
while it runs.

> **Research prototype in simulation. Not a safety product. Do not use to
> protect people.**

Built for the QNX Global Hackathon 2026 (category: Robotics & Medical).

## The idea in one equation

Speed and separation monitoring keeps a person and a moving robot at least the
protective separation distance apart:

    S_p = v_h (T_r + T_s) + v_r T_r + S_s + C + Z_d + Z_r

Every term that contains the reaction time `T_r` grows with every millisecond
of delay. With a person walking at 1.6 m/s and a robot point moving at 1.0 m/s,
each extra millisecond adds about 2.6 mm. ms2mm treats `T_r` as a **budget**
(sensing + software chain + robot reaction). It monitors the software part at
runtime, and it stops the robot safely when the budget is not kept.

## Architecture

One binary, one role per process. All roles share a small POSIX shared-memory
"world" (sequence locks, no mutexes) for state that many readers need.

| Process | Priority (correct / naive) | Job | QNX mechanisms |
|---|---|---|---|
| `scanner` | 60 / 12 | simulated safety sensor, 100 Hz; sends each sample to the guardian | timer pulse, `MsgSend`, `name_open` |
| `guardian` | 60 / 12 | separation, zones, speed scaling, reaction-budget monitor; commands the robot | `name_attach`, `MsgReceive`/`MsgReply`, priority inheritance, `ClockCycles` (internal check) |
| `robot` | 55 | simulated robot controller and cell physics (arm + person), 500 Hz; freshness watchdog and fail-safe stop | timer pulse, `name_attach`, messages handled at the sender's priority |
| `supervisor` | 40 | starts every role, restarts what dies | `posix_spawn`, `procmgr_event_notify_add` (process death, PID in the pulse), `MsgRegisterEvent` |
| `load` | 15 | AI-like CPU load: synthetic bursts on every CPU (not a real model) | priorities, round robin |
| `web` | 10 | operator panel over HTTP: live top view of the cell, the equation, the budget, controls | POSIX sockets; lowest priority of all |

Chain: `scanner --MsgSend--> guardian --MsgSend--> robot`. A QNX server
thread receives a message at the sender's priority (priority inheritance), so
the scanner's priority travels with every sample through the whole chain.

*Naive mode* is the mistake we want to show: the safety chain is left below
the AI-like load. During a load burst, the chain misses its budget, the robot's
watchdog notices that its information is too old, and it stops (fail-safe).
That is safe, but production suffers. In *correct mode*, the same load has no
effect on the chain.

## Run it on QNX OS 8.0

* **QNX version:** QNX OS 8.0, built with QNX SDP 8.0.
* **Toolchain:** `q++` from QNX SDP 8.0 (`-Vgcc_ntox86_64_cxx`,
  `-std=gnu++17`), driven by `make`.
* **Target:** an x86_64 virtual machine created with the QNX Toolkit for
  VS Code. No special hardware is needed.

Build with the QNX SDP 8.0 environment loaded (`QNX_HOST` set):

```
make                      # -> build/qnx-x86_64/ms2mm
```

Copy `ms2mm` to the target (for example `/tmp`) and, in a target shell:

```
./ms2mm selftest                  # built-in checks (simulated time)
./ms2mm supervisor &              # starts robot, guardian, scanner, load, web
                                  # on a desktop virtual machine: supervisor --vm
./ms2mm status -w                 # live status, Ctrl+C to leave
./ms2mm ctl scenario pallet-change
./ms2mm ctl load on               # AI-like load on
./ms2mm ctl mode naive            # the mistake; then: ./ms2mm ctl mode correct
kill -9 $(./ms2mm pid guardian)   # fail-safe stop, restart, recovery
./ms2mm events                    # what happened
```

Then open `http://<target address>:8080/` in a browser for the operator
panel: drag the person around the cell, start scenarios, switch the priorities
and the AI-like load. The panel has no login; use it on a private network
only (for example a virtual machine reachable only from its host).

Public mode is on by default: outputs contain states, counts and design
values, but no measured timing.

### Budget profiles: the price of an unpredictable platform

The reaction budget is a design value chosen for the platform the guardian
runs on. The default profile (`real-time`, T_r = 120 ms) is meant for a
dedicated target. A general-purpose desktop computer that runs the target in
a virtual machine can pause the whole guest now and then; the guardian sees
such a pause as a missed budget and stops the robot, which is safe but
interrupts work. `supervisor --vm` selects the `desktop-vm` profile
(T_r = 180 ms). The profile and its values are shown in every output, and the
larger budget makes the protective distance larger: the price of a less
predictable platform, paid in millimeters. The built-in checks pass with both
profiles.

### With the QNX Toolkit for VS Code

Open the `ms2mm` folder in VS Code with the QNX Toolkit, let it generate its
`.vscode` files (project type: executable), then *Run Without Debugging*. The
Toolkit runs `make BUILD_PROFILE=debug PLATFORM=x86_64 all`, which builds
`build/x86_64-debug/ms2mm` and uploads it to the target. To run another
command than the self test, set `"args"` in `.vscode/launch.json` (for example
`["selftest"]`), or start the binary from an SSH shell on the target.

### What we ran on QNX OS 8.0 (x86_64 virtual machine)

* `ms2mm selftest`: all built-in checks pass on the target.
* `ms2mm supervisor --vm`: every role starts at its designed priority; the
  panel shows the cell live in a browser on the host.
* Scenarios (pallet change, observer, walk-by, fast approach) and a person
  dragged around the cell: the robot slows down in the warning band, holds a
  protective stop inside S_p, and restarts when the person is clear. No
  contact while moving in any run.
* Crashing the guardian (`kill -9`): the robot holds a fail-safe stop on its
  own, the supervisor restarts the guardian, and the cell returns to green.
* AI-like load on: in correct mode the budget is kept; in naive mode the
  chain misses its budget, the robot falls back to fail-safe stops again and
  again, and fewer boxes are placed. Safe in both modes, productive only in
  one.

These are qualitative observations of our own application. No timing
measurements are published (notice 3).

## Build and test on a development machine

```
make test        # g++ or clang++, C++17
make sanitize    # the same with AddressSanitizer and UndefinedBehaviorSanitizer
make host        # the ms2mm tool for this machine (selftest, status, ctl)
make preview     # the panel without a target: build/host/panel_preview, then
                 # open http://localhost:8080/ (one-process simulation, no QNX;
                 # the priority and load switches have no effect there)
```

Key tests:

* The worked example of Wang et al. (arXiv:2607.22877v5, Sec. 4.1) gives
  S_p = 1.90 m.
* All three branches of the ISO 13855 rule.
* Inverting the equation (largest allowed speed) is exact over a grid.
* Closed loop: the robot never touches the person while it is moving, in
  every scenario and across many noise seeds. A negative control proves the
  check works: with safety disabled, the same scenario does produce contact.
* If the guardian goes silent, the robot's fail-safe stop takes effect no
  later than `T_r` after the last valid sample.
* The shared-memory sequence lock and event log stay consistent with
  concurrent writers and readers.

## Repository layout

* `src/core`: portable C++17, no operating-system code (equations, decision
  logic, budget monitor, arm, motion, person, reference simulation)
* `src/app`: shared world, messages, status, operator commands, web panel,
  self test, command line (POSIX)
* `src/qnx`: the QNX process roles and real-time helpers
* `tests`: unit and closed-loop tests; `tools`: developer tools

## Notices

1. Research prototype in simulation. Not a safety product. Do not use to
   protect people. All numeric values are illustrative design inputs for a
   simulation, not values for a real installation.
2. Not affiliated with or endorsed by BlackBerry or QNX. QNX and all other
   trademarks belong to their respective owners.
3. No performance or benchmark results of third-party software are published
   in this repository.
4. Developed with AI assistance (Claude). The demo video uses a synthetic
   voice.

## References

* J. A. Marvel and R. Norcross, "Implementing speed and separation monitoring
  in collaborative robot workcells," *Robotics and Computer-Integrated
  Manufacturing* 44 (2017) 144–155. doi:10.1016/j.rcim.2016.08.001.
  Open copy: https://pmc.ncbi.nlm.nih.gov/articles/PMC5117641/
* A. Pupa, M. Arrfou, G. Andreoni, C. Secchi, "A Safety-Aware Kinodynamic
  Architecture for Human-Robot Collaboration," arXiv:2103.01818 (2021).
* Y. Wang et al., "Towards Trustworthy Physical Intelligence: From Theory to
  Practice Across Life Cycle," arXiv:2607.22877 (2026). The worked example in
  Sec. 4.1 (version 5) is used as a unit test.
* L. M. Amaya-Mejía, N. Duque-Suárez, D. Jaramillo-Ramírez, C. Martinez,
  "Vision-Based Safety System for Barrierless Human-Robot Collaboration,"
  arXiv:2208.02010 (2022).
* KEYENCE, "Light Curtain Installation and Safety Distance (Minimum
  Distance)," Safety Knowledge web page, summary of the ISO 13855 approach-
  speed rule: https://www.keyence.com/ss/products/safetyknowledge/caution/
* Standards cited by name only: ISO/TS 15066:2016 (speed and separation
  monitoring), ISO 13855 (approach speeds of human body parts).

## License

MIT. See [LICENSE](LICENSE).
