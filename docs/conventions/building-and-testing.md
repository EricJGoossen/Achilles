# Building and testing

## Building

- Never build unbounded; a full build has crashed WSL. Use at most:
  `(ulimit -v 3500000; nice -n 10 cmake --build <dir> -j6)`.
- Prefer building only the targets you need:
  `cmake --build <dir> --target <test_stem>`.

## Checks

- Format: `scripts/check-format.sh`.
- Tidy: `scripts/check-tidy.sh`, and `scripts/check-tidy-analyzer.sh` for the
  static analyzer. Both skip files that already passed unchanged. `--shard
  I/N` checks one part of N; CI runs four parts of each on separate runners.
- Conventions: `scripts/check-conventions.py`. Checks the rules in these
  docs that a script can check exactly. Use `--since <rev>` to check only
  your changes, `--only <rule>` for one rule, and `--list` to see them all.
  Warnings are heuristics and never fail the run. CI runs it in full; its
  errors fail the build.

## CI's build

- CI builds the tests with Debug's flags but no debug info, which would fill
  the runner's disk. Asserts stay on.
- When the Debug flags in `CMakeLists.txt` change, change the build & test
  job's in `.github/workflows/ci.yml` too.
- `main`'s ruleset requires checks by name: `clang-format`, `clang-tidy`,
  `clang-tidy (analyzer)`, `build & test` and `conventions`. Renaming one of
  those jobs blocks every PR until the ruleset is changed.

## Running tests

- Each `tests/*.cpp` builds into its own executable named after its stem.
- Run one with `ctest --test-dir <dir> -R <test_stem>`.
- Writing tests follows [testing.md](testing.md).

## Examples

- Adding or changing examples follows [examples.md](examples.md).
