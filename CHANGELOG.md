# Changelog / 变更日志

## Unreleased

- Split the English and Chinese landing pages. Moved workflow-specific setup, signal and code details to the linked guides.
- Added ignored local Simulink configuration, repository cache and output ignore rules, and a Git attribute that preserves trajectory CSV bytes.
- Archived Python CLI runs under `outputs/runs/<run_id>/` beside the local JSON configuration. Each run has its own CarSim files and data, configuration snapshot, and manifest. Explicit `--simfile` in the diagnostic runner remains a caller-managed mode.
- Added requested and actual solver times, a stop reason, and completion status. `simulation_duration_s` in the full runner remains a requested-duration alias. `real_time_factor` now uses actual solver elapsed time.
- Added archive and duration regression tests, a Python 3.7 Actions workflow, the Town04 example and validation record, and citation metadata.

See the [release checklist](docs/releases.md) and [verification scope](docs/validation.md).
