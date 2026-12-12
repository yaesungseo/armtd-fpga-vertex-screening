# ARMTD vertex screening: MATLAB comparison and VHDL validation

A Georgia Tech robotics safety research prototype exploring a hardware implementation of one computation in the ARMTD safety layer. The work isolates **vertex-based constraint screening**, compares CPU implementations, and checks a parallel VHDL implementation against a fixed-point reference.

## Semester findings

| Experiment | Result | Scope |
|---|---|---|
| Original MATLAB loop | 10.37 ms | 180 frozen constraint groups |
| Vectorized MATLAB, sign creation included | 3.65 ms / 2.84× | Same inputs, CPU timing |
| MATLAB with cached signs | 3.03 ms / 3.42× | Sign preparation excluded |
| Questa RTL regression | 274 cases passed | 180 real-data + 94 synthetic |
| Fixed-point versus double, real-data cases | Max margin error 2.64e-7; no keep/discard changes | Selected 180 groups |

CPU measurements: Apple M4, 24 GiB RAM, MATLAB R2026b; 30 warm trials with rotating method order. Times are medians for an entire 180-group suite, not per replan. Sign preparation alone took 0.73 ms. The speedup ratios above compare **CPU implementations**. RTL results establish tested functional behavior. See [validation details](VALIDATION.md) for boundary cases, coverage, timing scope, and evidence.

## Watch the code walkthrough

https://github.com/user-attachments/assets/7af8014f-ac6b-4777-a06d-233f2a9ccfc1

- [Download English walkthrough (MP4)](https://github.com/yaesungseo/armtd-fpga-vertex-screening/raw/refs/heads/main/media/walkthrough_en.mp4)
- [English transcript](media/narration_en.txt)

The video walks through a two-parameter, two-row example: broadcast coefficients, choose add/subtract using dependency masks, accumulate each row, retain the maximum residual, and produce keep flags. It is an explanatory animation, not a recording of FPGA execution. The final example margins are `[1, 2, -1, -2]`; vertices 2 and 3 are flagged. Use the player above to watch directly in this README, or download the MP4 using the link.

## What the kernel computes

For each vertex `v` of the ±1 parameter box:

```text
sign(v,j) = (-1)^popcount(v & dependency_mask[j])
margin(v) = max_r(sum_j A[r,j] * sign(v,j) - b[r])
keep_raw(v) = margin(v) <= 0
```

The original host retains a constraint group when any vertex is flagged. This is a screening decision, not a safe-motion certificate. At ±1 vertices, multiplication by each term sign becomes addition or subtraction. The RTL broadcasts streamed coefficients to up to 64 parallel lanes.

**Inputs:** A, b, joint dependency masks, dimensions and handshake signals. Coefficients use signed 32-bit fixed point with 24 fractional bits. **Outputs:** signed 48-bit margins, raw keep flags and guarded keep flags. The guard accounts for coefficient rounding. FRS construction, geometry conversion, optimization and robot commands remain outside this kernel. See [DESIGN.md](DESIGN.md) and [source attribution](THIRD_PARTY_NOTICES.md).

## Reproduce the reference and RTL tests

The frozen-input tests do not require the full robot simulator or a board.

1. Install Python 3.10+ (standard library only).
2. From this repository root, run `python3 reference.py`. Expect `REFERENCE PASS: 274 cases, 180 real`.
3. With a licensed Questa installation on PATH, run `vsim -c -do run_batch.do`. Alternatively open Questa, change directory to this root and run `do run.do`.
4. Expect `PASS: 274 vertex cases; all margins, keep bits, cycles and protocol assertions` and exit code 0 in batch mode.

Tested historical Questa environment: Altera Starter 2025.2 on Ubuntu. Simulator installation and licensing are external prerequisites.

For a second simulator, install GHDL (locally tested with 6.0.0), then run:

```sh
python3 run_ghdl.py /path/to/ghdl
```

This regenerates vectors/reference results and writes `results/ghdl.log`; generated build products are ignored. Original dated evidence is kept separately in `evidence/`.

## Reproduce the CPU comparison

In MATLAB R2026b, change to the repository root and run:

```matlab
addpath('matlab');
run_cpu_comparison;
```

Results are written to `rerun/cpu/` without replacing the dated measurements. This isolated benchmark requires base MATLAB and frozen fixtures, not CORA/Robotics/Optimization toolboxes. It checks margin differences and all keep decisions before measuring. Raw historical trials are in [cpu_benchmark.json](evidence/cpu_20261210/cpu_benchmark.json), with a [CSV summary](evidence/cpu_20261210/cpu_summary.csv).

## Next semester

Synthesize the general-input kernel, examine timing and resource use, evaluate performance including host data transfer, expand state/boundary coverage, and integrate the kernel into the full ARMTD pipeline. The current semester conclusion uses MATLAB measurements and RTL simulation; it does not depend on receiving physical-board results.

## Repository map

- `matlab/`: original reference, vectorized/cached implementations and benchmark.
- `rtl/`, `tb/`: VHDL core and assertion-based testbench.
- `reference.py`, `vectors.txt`, `results/`: exact integer oracle and frozen inputs.
- `evidence/`: dated measured results and simulator logs.
- `media/`: code explanation videos and transcripts.

AI-assisted development was used for implementation, testing and documentation. Numerical checks, test scope and limitations are documented so results can be inspected independently.
