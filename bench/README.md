# Benchmark

Routes a set of boards with this checkout (or any commit), judges every result with KiCad's
own DRC and puts runs side by side, so a change to the router is measured, not guessed.

```sh
bench/fetch_pcbench.sh                                    # once: ~2 GB of boards, not committed
python3 bench/bench.py bench/boards/mini.json bench/runs/mine            # this checkout
python3 bench/bench.py bench/boards/mini.json bench/runs/main --ref main # a frozen commit
python3 bench/compare.py bench/runs/main bench/runs/mine                 # side by side
```

## What it measures

Each board is resaved once by pcbnew, so every run gets the same input. The router runs under
a memory watchdog (`--mem-mb`, default 8192, the resident memory of its process group). Then:

- **clean**: KiCad lists no unconnected items, and no DRC error the input did not already
  have. Errors are compared as instances (type, items, positions), so fixing one error and
  making another does not cancel out. Silkscreen, text, courtyard and library checks are the
  board's own and are not counted. A board whose report hits KiCad's listing cap on some
  type (`capped`) can hide errors past the cap.
- **unconnected**: KiCad's unconnected items after routing (the input's count is kept too).
- **style** (`bench/style.py`): corners where two tracks of a net meet on a layer, not at a
  via: acute (under 90 degrees), under 45, hairpins (out and back, under 5), right angles,
  91-134 degrees; segments under 0.05 mm; segments off the 45-degree grid; vias, and signal
  vias (of nets with no zone: what a hand-routed board is compared on); total track length.
- wall time and peak memory.

On PCBench boards the summary also shows Freerouting's own published result for the board
(from the fetched data), as a reference.

## Board sets

| file | boards |
|---|---|
| `boards/mini.json` | 8 PCBench boards: the hardest the router left open, plus regression guards. Iterate on this |
| `boards/pcbench17.json` | 17 PCBench boards: 3 from each difficulty tier A-D, drawn at random (seed 20261129), plus five four-layer boards with a GND net |

Boards of your own go in `boards/local.json` (not committed), e.g.

```json
[{"name": "myboard", "src": "/path/to/myboard.kicad_pcb", "rip": true}]
```

`rip` removes the board's tracks, vias and outer zones first (inner planes stay), to route
a finished board again from scratch. `args` adds `run.py` options for that board, e.g.
`"--keep-copper"` for a board whose fanout vias are the designer's and stay.

## Other routers

`--other NAME='command {in} {out}'` runs another router on the same inputs, timed and judged
the same way; `--no-hr` runs only those. `{in}` is the input board, `{out}` the routed board
to write. A router that rewrites the project's rules is still judged by the input's rules.

## Options

`--minutes` (default 6) is the router's budget, `--args` passes options to `run.py` (e.g.
`--portfolio 2`), `--boards A,B` limits the set. Results go to `OUTDIR/results.jsonl`, one
line per board and router, with `meta.json` recording the commit. `bench/runs/` is ignored by
git; copy a summary you want to keep into `bench/results/`.
