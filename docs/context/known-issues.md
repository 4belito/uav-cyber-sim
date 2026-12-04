# Known Issues

Open issues only. Every entry was reproduced experimentally; fixed or
non-reproducible issues are removed, with any lasting insight moved to the
topical file (`mavlink-routing.md`, `mission-planning.md`, `ardupilot-sitl.md`).

---

## [UNSOLVED] QGC Never Shows the Mission Waypoints

**Symptom:** With the QGC visualizer and an `AutoPlan`, QGC connects and follows
the vehicle through its mission items, but the map shows no waypoints (only the
"L" launch marker).

**Root cause:** QGC downloads the mission once, during its
`InitialConnectStateMachine`, right after it connects. Logic uploads the mission
at the start of the plan (`AutoPlan` adds `make_upload_mission` *before*
`Plan.arm()`), and QGC usually connects first, so it receives `count: 0`. It never
downloads again: after the upload ArduPilot broadcasts `MISSION_CURRENT` with the
new total, but QGC only updates its current-item index from it.

**Evidence (2026-12-04, QGC v5.1.5, copter `AutoPlan`, notebook flow):** QGC run
with `--logging:PlanManagerLog,MissionManagerLog,...` showed exactly one
`_handleMissionCount T:Mission count: 0` and no later download in 4 of 4 runs,
while `MissionManagerLog` tracked `currentIndex` 0→5 through the flight. In 2
screenshot runs, one showed the waypoints and one did not, so it is a race on
QGC's connect time, lost most of the time.

**Not implemented (docs only):** earlier versions of this file and
`mission-planning.md` described a `PushMissionToGCS` step (Logic sends
`MISSION_COUNT` to QGC's port 14550 after the upload, so QGC re-downloads from
ArduPilot), an upload moved after `Plan.arm()`, `from_scratch=False`, a DENIED
backoff and a `_MissionCache`. None of these exist in any commit; they are
candidate designs for the fix, not current behavior.

> **Confidence:** Reproduced; fix pending.

---

## [UNSOLVED] `mypy` Not Installed in `.venv`

CLAUDE.md asks for `mypy simulator/` before finishing a task, but `mypy` is not
in the `dev` dependency group (`pyproject.toml` lists only `nbstripout` and
`ruff`), so `uv sync` does not install it. Workaround:
`uv run --with mypy mypy simulator/` (passes with no issues as of 2026-12-04).

> **Confidence:** Confirmed (`.venv/bin` has `ruff`, no `mypy`).
