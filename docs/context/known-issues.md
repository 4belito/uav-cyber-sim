# Known Issues

Open issues only. Every entry was reproduced experimentally; fixed or
non-reproducible issues are removed, with any lasting insight moved to the
topical file (`mavlink-routing.md`, `mission-planning.md`, `ardupilot-sitl.md`).

## `tests/test_doppler_localization.py`: 3 tests fail on an API the code lacks

The failing tests are:

- `DopplerUpdateDiagnosticsTests::test_accepted_update_writes_innovations_and_observer_ages`
- `DopplerUpdateDiagnosticsTests::test_rejected_update_reports_nis_without_changing_track`
- `ObserverTelemetryAgeTests::test_localizer_records_age_at_reception`

All three fail at construction:
`TypeError: Reception.__init__() got an unexpected keyword argument 'observer_sysid'`.
The tests build `Reception(..., observer_sysid=..., state_age_s=...)` and
expect per-update diagnostics: innovations, NIS on a rejected update, and
observer telemetry ages. `simulator/localization/estimate.py`'s `Reception`
has only `pos`, `vel`, `rssi_dbm` and `doppler_hz`.

The tests arrived in commit `cf84037`, and no commit ever gave `Reception`
those fields. So either the tests describe a diagnostics feature that was never
implemented, or that implementation was dropped. The simulator itself is
unaffected: no runtime code builds `Reception` with those fields.

Reproduce: `uv run python -m pytest -q tests/test_doppler_localization.py`
(3 failed, 2026-12-05). Fixing it means either implementing the diagnostics
or deleting the tests. That is a decision about the Doppler estimator, not
a simple bug fix.

> **Confidence:** Reproduced 2026-12-05
