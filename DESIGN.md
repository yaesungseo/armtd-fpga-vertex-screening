# Vertex screening: source mapping, contract and evidence

## Source and kernel selection

Original repository: https://github.com/roahmlab/arm_planning, HEAD `8a137cc5e4d2abda1a71ec5476a2d8bc96c654bd`.

CPU path: `replan` → `robot_arm_FRS_rotatotope_fetch.generate_constraints` → `rotatotope.generate_constraints` → vertex loop. The new target is `simulator_files/arm_rotatotope_RTD/rotatotope.m` lines 420–432, especially monomial creation (422–424), matrix-vector multiply/subtract (426) and max (427). Line-profile attribution is approximate and includes MATLAB instrumentation overhead; parent-inclusive times must not be added to descendant-inclusive times.

Two seeds and 0/5/20 random obstacles produced six successful warmed fixed-state replan profiles, with four base obstacles in every scene. Candidate shares ranged 7.71–26.91%, versus roughly 0.51–1.02% for the old support-radius expression in these same runs. At 20 random obstacles, the new candidate represented roughly 26–27% of profiled replan. Profiles are stored individually; this is evidence of relevance, not a statistical bound on all scenes.

The other large costs (FRS construction, geometry conversion, self-intersection and optimization) remain on CPU. The candidate does not move an entire safety layer onto an FPGA.

## Algebra

Let `A` have R rows and D columns, `b` R elements, `K` n×D, n≤6. The inspected source's fully sliceable generator masks contain 0, 1 or NaN; 0 and NaN are replaced by 1 in the product. The fixture generator asserts these conditions and verifies cube vertices exactly equal ±1.

For canonical vertex v, bit j=1 means lambda_j=−1; bit j=0 means +1. Let mask_j select the joint dependencies for column j. The monomial is:

```text
s(v,j) = (-1)^popcount(v & mask_j)
h(v)   = max over rows r of (sum_j A[r,j]*s(v,j) - b[r])
keep(v) = h(v) <= 0
intersection_possible = OR over all keep(v)
```

The all-zero mask means the constant monomial +1. Repeated masks and zero coefficients are allowed. The MATLAB fixture extractor maps original `cubelet_ND` enumeration into this canonical vertex numbering and asserts that every vertex appears exactly once. It directly calls the original `r.generate_constraints` and verifies the returned/emptied A,b,K cells against the replay.

This handles the original **vertex screening heuristic**, not general collision detection. A kept vertex says only that the original screening would retain this constraint group. We do not assert that discarding a group via this heuristic constitutes a general nonintersection proof. General continuous lambda evaluation, gradients and optimizer behavior are outside this kernel.

## CPU comparators and measured scope

`vertex_original` reproduces the monomial loop. `vertex_vectorized` forms all signs by parity, then computes `max(A*S-b,[],1)`. `vertex_cached` assumes the signs already exist. All three use identical frozen input matrices; the latter's precomputation is deliberately excluded and labeled. The benchmark rotates method order, warms each method, and compares checksums. The current benchmark uses 30 trials over 180 fixtures, with calibrated repetitions recorded in the result JSON. The saved timing samples support the reported median, not worst-case latency guarantees.

`constraints_cpu_candidate` additionally reproduces original obstacle buffering, polytope conversion, A/b/K construction, screening and nested-cell storage. It changes vertex evaluation and inlines per-rotatotope preparation inside a sidecar wrapper; it does not isolate arithmetic speed from MATLAB method-call overhead. The full-stage benchmark compares `R.generate_constraints` with this sidecar at one frozen state, seed 1, 20 random + 4 fixed obstacles. All 7,200 groups' A,b,K cells match via `isequaln` after warm-up and after every timed trial. Output comparisons are outside the timing window. This stage's median improved from 1.001487125 s to 0.508596333 s (1.9691×). This is a **CPU** improvement of the obstacle-constraint-generation stage; it excludes FRS building, self-intersection, fmincon and full simulation execution.

These times must not be substituted into the earlier user's 0.264–0.721 s baseline; execution conditions, warmed state and profiling differ. No full-replan CPU replacement was integrated or timed here.

## RTL structure

`vertex_screen` is an internal streaming compute core, not a complete FPGA board top-level or communication interface. It has up to 64 parallel accumulator/max lanes and broadcasts each incoming coefficient to all active lanes. Sign decisions use dependency-mask parity. There are no arithmetic multipliers or square roots in the vertex datapath. A single row consists of one bias followed by D coefficients; the input matrix is streamed once and is not stored in the core.

The large `margins` array is a diagnostic/internal bus, not 3,072 external FPGA pins. A practical integration needs a bus wrapper, FIFO/DMA path and possibly serialized readout or only the final OR decision. None is implemented. GHDL generic synthesis accepted this core; that is not Quartus device synthesis or timing closure. The datapath includes add/subtract plus max comparison in a cycle and may need pipelining depending on the selected FPGA/clock.

### Numeric representation

- A and b: signed 32-bit integer, real value = integer / 2^24. Range [−128, 128−2^−24].
- Margins: signed 48-bit, same 24 fractional bits. No internal rounding or rescaling.
- D≤511, therefore every absolute row sum is ≤(D+1)·2^31≤2^40, safely within 48-bit signed capacity. Every coefficient and bias is widened before addition/subtraction/negation, including the most-negative input.
- Host conversion uses nearest rounding with ties away from zero. The Python reference implements rounding through exact binary rational arithmetic. It rejects NaN, infinity and overflow; it never saturates or silently wraps.
- Input scaling is an experimental contract. Real sampled data fit this range, but arbitrary future scenes must be checked and rejected/fallback handled before use. There is no claim that all possible planner inputs fit.

### Ports and protocol

- `clk`: rising edge; `rst`: synchronous active-high reset, aborts and clears active work.
- `start`: sampled only when `busy=0`. It latches `joints` (0..6), `row_count` (1..65535), `term_count` (0..511). Start during processing, including the final report cycle, is ignored.
- `bias_ready`/`bias_valid`: one signed 32-bit b value per row. Accept only if both high before the edge. A bias on the start edge is ignored. In bias state, term-valid is ignored.
- `term_ready`/`term_valid`: a signed 32-bit A coefficient and 6-bit `dependency_mask` per term. In term state, bias-valid is ignored. Missing valid pauses the transaction without advancing its counter.
- Rows have a common D. For D=0 the row is simply −b; it is supported. For n=0 there is one constant vertex and only mask zero is legal.
- Dependency masks may be repeated, but must contain no bit outside the latched joint count. Invalid mask aborts processing and pulses `fault`; no result is valid.
- A zero row count or n=7 pulses `fault` and remains idle. `fault` is a one-cycle pulse. Inputs are assumed to contain 0/1 logic values; there is no runtime X/Z recovery policy.
- `out_valid`: one-cycle pulse after all rows have been processed and the final report stage completes. At that point `busy=0`; a new request can be accepted on the next rising edge.
- `margins(0..63)`: maximum signed row residual per vertex. Only read on `out_valid`; this diagnostic bus changes during work. Inactive lanes are zero.
- `keep_raw`: bit v is one if the quantized margin ≤0.
- `keep_guarded`: bit v is one if the quantized margin ≤ceil((D+1)/2), a guard in **raw integer units**. Inactive lane bits are zero. If a consumer needs the original group's Boolean, it ORs the respective mask.
- There is no output backpressure. The consumer must capture valid output, ignore data after fault, and use reset to abort lost/partial input streams. A production watchdog/fallback is not implemented.

With start accepted at edge 0 and no bubbles, output is valid just after edge `R*(D+1)+1`. The testbench asserts this latency including inserted bubbles. It tests consecutive requests as well as idle cycles. The 10 ns simulation period is stimulus only, not a demonstrated 100 MHz implementation.

## Quantization checks and guard limits

For finite serialized double inputs, each coefficient and bias incurs at most half an LSB of input-quantization error. Since signs are exactly ±1:

```text
|quantized row residual − exact real row residual| <= (D+1) / (2*2^24)
```

Taking max cannot increase this uniform bound. Thus `h_q <= ceil((D+1)/2)` in raw units conservatively retains vertices that would have `h<=0` in the exact-real evaluation of these inputs. The reference checks each row's coefficient error bound using exact fractions. This bound does not include prior FRS/geometry error or ordinary MATLAB floating-point accumulation error. It is NOT a proof that the full robot safety system is equivalent or safe.

Across 180 real fixtures, quantized and MATLAB vertex decisions matched, including each group's keep decision. Maximum observed margin error was 2.639044842586702e−7. The guarded method added no vertices in this sample. Those are observed results, not universal precision guarantees.

A targeted synthetic test shows why the guard matters. In LSB units, A=[0.51,0.51], b=1.03, both constant terms. Exact residual is −0.01 (keep), but rounding gives A=[1,1], b=1, residual +1 (raw discard). The guard is 2 and correctly retains it. Another near-boundary case checks an extra keep. Neither output is wired into the original planner; adopting conservative extra constraints can alter optimizer feasibility, runtime and fallback behavior and requires independent integration validation.

## HDL validation

The same vector file supports GHDL and Questa. The oracle uses unbounded Python integers; HDL results must exactly equal every active vertex margin and both masks. Independent MATLAB comparisons validate the real reference margins; integer agreement alone is not the only check.

274 cases cover 180 real groups and 94 synthetic cases including all 64 masks, n=0 through 6, zero terms, empty/kept vertex sets, most-negative inputs, 511-term accumulations, 257-row counter transitions, seeded full-range coefficients and near-zero classification. Protocol assertions cover idle input, invalid n/row/mask, reset during partial accumulation, busy-start rejection, both ready/valid stalls, wrong-channel valid signals, inactive lanes, completion latency, one-cycle output validity and back-to-back requests. Reset-abort and invalid requests are extra protocol tests, not counted as vector cases.

The historical Questa run is preserved in `evidence/questa_20261130_summary.txt`; the independent GHDL regression is recorded in `evidence/ghdl_20261211.log`.

Vector-file format: case count; then header `n R D keep_raw_hex64 keep_guarded_hex64`; for each row, `b_hex32 stall_cycles` then D records `A_hex32 mask_hex8 stall_cycles`; finally `2^n` expected margin lines (48-bit two's-complement hex), in canonical vertex order. Mask bits 7..6 are zero. Testbench checks all cases and rejects unread trailing data.

## Transfer-aware evaluation

For R rows and D terms, an unstalled group takes `R*(D+1)+1` cycles under the testbench counting convention. Convert cycles into time only after establishing an achieved clock. A transport must carry coefficients, masks and outputs; host conversion, buffering, transfer and control all contribute. Reuse and overlap must be measured rather than assumed. The semester results report CPU times and functional RTL tests separately.

## Remaining work before acceleration or safety claims

1. Choose FPGA/board and host link, then implement an internal-bus/stream wrapper and measure sustained payload throughput, quantization and command overhead.
2. Quartus synthesize/place/route with actual clocks, report resource use and timing closure, and pipeline if needed. Generic synthesis is insufficient.
3. Benchmark identical frozen data against both original and improved CPU baselines, including all transfers and conversions; then benchmark full replans, not just the core.
4. Broaden numerical and scenario coverage, handle unsupported inputs with explicit CPU fallback, and validate conservative rounding through the entire constraint and optimizer path. Keep physical robot execution out of scope until those checks are complete.
