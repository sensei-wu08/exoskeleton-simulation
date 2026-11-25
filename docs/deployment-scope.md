# Deployment scope (G10.7)

griplab is a local tool for one person on one computer. It is not a service.

## What it is

- Local, single user only. You run `griplab` from a command line on your own machine.
- No HTTP server, no upload path and no network input. Case files and the model are files you
  choose on disk.
- The output directory comes only from the command line (`--out`). Nothing in a case file can
  choose where results are written.
- Every run writes to its own new folder, `<out>/<run_id>`. An existing folder is never
  overwritten or reused (exit code 2, `output_exists`).

## Risks that are deliberately deferred

These do not matter for one trusted local user. They would matter if griplab were ever put
behind a web page or shared between people, and they would need to be solved first.

- **Path traversal.** The `--out`, `--model` and case paths are trusted as typed. Only the run
  id is checked (no separators or `..`).
- **Shared state.** There is no locking, no per-user separation and no cleanup of results.
- **Concurrent runs.** Two runs into the same `--out` folder are safe from clobbering each
  other (each run id is unique and a result folder is never replaced), but nothing coordinates
  the OpenSim model between processes, and nothing limits how many runs start at once.

## What this means in practice

Do not expose griplab to other people or other machines without first redesigning these three
points. The results are not a validated simulation, a motor selection or a safety result.
