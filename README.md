# Negentropy

The current robot software is **[Version 1](version_1/README.md)**.

- Launch the bench dashboard: `version_1/run_biped_bench.bat`.
- Upload the combined firmware: `version_1/firmware/biped_bench_r4/biped_bench_r4.ino`.
- Isolate sensing problems: `version_1/firmware/r4_bmi270_test/r4_bmi270_test.ino`.
- Earlier development, including CAD, electronics, walking experiments and the
  previous dashboards: `archive/development_pre_v1/`.
- Existing older archives remain under `archive/`.

Version 1 supports calibration and externally supported stepping; it does not
actively balance. Use an appropriate external servo supply and common ground.
See the Version 1 guide before powering motors.

`.runtime/` remains shared local tooling so the installed Python environments
keep working. `.git`, `.gitignore`, and editor/cache metadata remain at the
repository root. New Version 1 logs/settings live under `version_1/data/` and
remain Git-ignored. No source files were deleted or Git history rewritten.
