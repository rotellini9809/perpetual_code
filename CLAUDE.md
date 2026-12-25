# Perpetual code: instructions for Claude

Rules for the desktop app are in [perpetual_app/AGENTS.md](perpetual_app/AGENTS.md); tests and
diagnostics in [docs/testing/README.md](docs/testing/README.md).

## Agents

The project agents are in `.claude/agents/`: `docs-auditor` (docs against the code) and `pruner`
(dead, duplicated or needlessly complex code). Both only read and report. Title every launch
`<Agent>: <area>`, always the same way, because the agent map shows these titles:
`Docs audit: app docs`, `Docs audit: since vX.Y.Z` (in a delivery), `Pruner: firmware`.

## Commit, push and delivery

- **By default:** commit finished work locally only. Do not push, tag, release or bump the
  umbrella repo.
- **"Push"** means only that: push the local commits of `perpetual_code` (and of `perpetual_pcb`
  if it has any). No tests run for the push, no release, no umbrella bump.
- **"Do the delivery"** (or "delivery") means the whole procedure, in this order:
  1. **Docs audit:** run the `docs-auditor` agent (`.claude/agents/docs-auditor.md`) on the
     changes since the last tag, show the user its findings, fix the agreed ones and commit them.
     The user can also ask for a full audit at any time.
  2. **Final check:** `python tools/run_tests.py --full --desktop` must pass.
  3. **Release**, when the app or the firmware changed since the last tag (`git log <tag>..HEAD
     -- perpetual_app src include tools/device_client.py tools/replay/download_flight.py
     tools/replay/flight_log.py`; the app package includes those tools). Docs-only changes need no release.
     - Next version: patch bump (`v0.1.1` → `v0.1.2`); ask before a minor or major bump.
     - Update the version in `perpetual_app/PORTABLE.txt` and commit `Release vX.Y.Z`.
     - Build the package with `perpetual_app/build.ps1`, then smoke test the built app:
       `.pio/desktop_dist/Perpetual/Perpetual.exe --smoke-test <folder>` must write
       `result.json` with `"ok": true`.
  4. **Push** `perpetual_code` (`main`) and, if it has new commits, `perpetual_pcb`
     (`C:\Users\rotel\Desktop\perpetual_pcb`).
  5. **Publish the release:** tag `vX.Y.Z` on the release commit, push the tag, and create the
     GitHub release with `gh release create`, attaching `.pio/desktop_dist/Perpetual-Windows.zip`.
     Write the notes like the previous release (`gh release view`): whether app and firmware must
     be updated together (only when the board protocol changed), the test status, the changes
     grouped by topic for users, how to install the app, and how to flash the firmware. Links to
     files point to the new tag.
  6. **Umbrella:** in `C:\Users\rotel\Documents\Perpetual_training_accademy_avionics`, move the
     `perpetual_code` and `perpetual_pcb` submodules to the pushed commits, commit
     (`Bump perpetual_code to vX.Y.Z; <main change>`) and push. Its README links stay on `main`
     and `releases/latest`.
- Report each step's outcome, including anything skipped and why.
