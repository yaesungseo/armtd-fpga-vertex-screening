# Validation scope and evidence

## Accuracy

The 2026-11-30 Questa log reports 274 passing cases (180 real-data, 94 synthetic). Assertions check margins, raw/guarded bits, cycle counts and protocol behavior against the integer oracle. The fixed-point reference versus double comparison has maximum real-data margin error 2.639044842586702e-7 and no real-data vertex/group decision changes.

Synthetic `near_boundary_false_discard` changes double keep=true to raw keep=false; guarded keep remains true. `near_boundary_extra_keep` changes double keep=false to raw/guarded keep=true. Thus functional RTL agreement does not mean exact equality with double for every input. Guard behavior depends on bounded rounding and valid input/accumulator ranges. This is not a proof of whole-planner safety equivalence.

The real-data corpus consists of 108 earlier groups plus 72 selected additions. There are 8 retained and 172 discarded groups; all eight retained examples come from seed 5. They are correlated initial-state examples, not a broad independent motion-trajectory study. The 6,000 vertices are part of those groups.

## CPU measurements (2026-12-10)

Thirty warm trials, rotating four method orders; each trial averages repeated complete suites. The raw JSON records repetitions, order, per-fixture timing and output checks. Maximum original-versus-vectorized/cached double error is 5.551115123125783e-17, with zero vertex or group decision changes. Saved double references match the original loop exactly.

The measured kernel excludes loading/reconstruction, FRS and constraint construction, optimization, transfers and FPGA execution. Common dispatch/checksum overhead is included. Cached signs require unchanged dependency masks/vertices; their payload is 602,368 bytes excluding object overhead. First-observed suites are not independent cold-start measurements. Repeating a frozen suite does not create independent scene samples.

## Earlier broader CPU result

`evidence/generation_benchmark.json` records 1.001487 s versus 0.508596 s (1.97×) for obstacle constraint generation on one scene (seed 1, 20 random + 4 fixed obstacles, 7,200 groups). Nested output cells were `isequaln` in all nine trials. This historical result excludes FRS, self-intersection and optimization; its full scene-generation harness is not included in this standalone kernel package. It was not rerun as part of packaging.

## Hardware performance scope

Questa host runtime and total testbench simulated time are not FPGA latency measurements. No achieved clock, post-route resources, or transfer-inclusive FPGA speedup is reported here. These are next-semester measurements, not prerequisites for the current simulation-based findings.

## Distribution provenance

The private absolute fixture path in the dated CPU JSON is replaced by a portable label; the historical Questa log is represented by a test-result excerpt, excluding vendor startup/license text. Numeric results are unchanged. RTL, testbench, frozen fixtures and vectors are copied unchanged from the 274-case validation set. `SHA256SUMS` records distributed file contents; newly generated test logs are identified separately.
