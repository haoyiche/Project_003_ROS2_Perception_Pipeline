# L3-R4-04 / EXP032 Performance and R4 Engineering Review

## Scope

Compare equivalent float64 batched transforms, actual Python/C++ diagnostic-node RTT,
and instrumented TF and math-path durations. Benchmark source baseline:
`2e425daa2418ec3dfff0724cccc35a973f18af35`.

## Prior prediction and correction

The recorded first-line prediction states that NumPy/Eigen performance depends on
the workload and backend and that node RTT speedup is not the same as math speedup.
It also predicts a generally greater node-level gap. That direction is not supported
by this run: 1.683x RTT vs 3.331x batch. The comparison uses different workloads.
The longer pasted explanation was not captured by the one-line shell read; its
external benchmark and backend percentages are not evidence from this experiment.
Do not generalize these results to other message sizes, libraries, or hardware.

## A. Batch transform

3 x 307200 column-major float64; identical deterministic inputs, rotation and
translation; preallocated output; 10 warmups and 60 samples per implementation.
Eigen: GCC C++17 -O3 -DNDEBUG, compiler barrier to materialize output.
NumPy: matmul(out=...) then add(out=...). Common thread-count environment limits
were set; actual thread counts were not independently measured. Eigen was measured
before NumPy, not interleaved. Both verified against explicit component formulas.
Maximum component errors both 4.441e-16 m (rounded); checksum parity passed.

| Implementation | n | Median us | P95 us |
|---|---:|---:|---:|
| Eigen | 60 | 2293.689 | 2689.994 |
| NumPy | 60 | 7639.247 | 9905.182 |

Median ratio NumPy/Eigen 3.33055; latency reduction 69.97%.

## B. Production node RTT

Actual Python/C++ nodes rebuilt from the checked source. Separate topics, same
static TF and equivalent diagnostic input; one outstanding exchange at a time,
alternating execution order; 20 warmups and 200 samples per implementation.
Logging level WARN for both. Driver uses its own monotonic clock around publish
and receipt; includes DDS and executor scheduling. Numerical reference, timestamp,
frame, status, count and publishable=False checks pass for each measured reply.
Both node processes exited successfully.

| Implementation | n | Median us | P95 us |
|---|---:|---:|---:|
| Python | 200 | 1029.131 | 1400.658 |
| C++ | 200 | 611.334 | 818.903 |

Median ratio 1.68342; latency reduction 40.60%; absolute reduction 417.797 us.
The batch workload and single-centroid node workload are not identical.

## C. Profiling

Actual node source copied to temporary directories and instrumented. Separate
20-warmup, 100-sample runs per implementation. Sequence IDs match measured samples.
The uninstrumented production RTT is the baseline, not an instrumented RTT.

| Stage | Python median us | Python P95 us | C++ median us | C++ P95 us |
|---|---:|---:|---:|---:|
| TF lookup | 69.019 | 123.003 | 23.337 | 43.646 |
| Math path | 190.352 | 294.559 | 0.522 | 1.044 |

Median ratios: TF 2.95749x; math path 364.659x. The math paths include different
message/array conversions and validation as well as arithmetic; not a pure
floating-point kernel comparison. Clock overhead matters especially for 0.522 us.
The Python math path is the larger of the two measured Python stages. The C++ TF
lookup is the larger of the two measured C++ stages. Other costs were not isolated.
Medians from separate runs are not additive and must not be subtracted from RTT
to report a measured DDS or scheduling cost. No attribution to GIL or serialization
without dedicated measurement. One machine/session, synthetic data, no load sweep,
no full pipeline throughput, no real-time or physical robot evidence.

## Reproduction and evidence

Source ROS2 Jazzy in a clean shell, build l3_interfaces, l3_perception_py and
l3_perception_cpp using the external project colcon workspace (Release), then source
its install/local_setup.bash. From project root:

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 BLIS_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
export ROS_DOMAIN_ID=85
EVIDENCE=$(mktemp -d "$HOME/ai_lab_benchmarks/EXP032.repro.XXXXXXXX")
python3 -B -u tests/benchmark_r4_performance.py --evidence "$EVIDENCE"
```

The benchmark script builds its standalone Eigen executable and temporary profiling
nodes. Raw nanosecond samples, summaries, prediction and environment are archived in
`experiments/EXP032_performance/evidence/`. Full build/node logs remain locally in
the original evidence directory. Reproduction requires the project dependencies
and may produce different timings; no speed threshold is asserted.

Observed: EXP032_BATCH_PARITY_PASS, EXP032_NODE_PARITY_PASS, EXP032_PROFILE_PASS,
EXP032_ALL_SCENARIOS_PASS, EXP032_EXECUTION_COMPLETE.

## R4 engineering assessment

- R4-01: analytic geometry, transform order and inverse checks.
- R4-02: column-major layout, value/reference semantics, measured copy overhead.
- R4-03: rclcpp/Eigen alternate node, Python parity, quaternion mutation, T09.
- R4-04: 10 production GoogleTest cases, successful clean remote CI, performance.
- Independent predictions: rotation-order, reference mutation, quaternion order,
  sign equivalence and workload-specific speedup reasoning (direction revised).
- Independent test design demonstrated in the quaternion-sign exercise;
  production-interface adaptation was guided. Fully independent C++ node
  implementation and broad implementation fluency are not established.
- T2 career-line score and Level 3 final gate remain separate future assessments.
- Original diagnostic contract remains publishable=False; no actuation authorized.

Next: R5 fault handling and performance engineering; do not treat R4 results as
real-time evidence. Git delivery of this archive remains to be verified.
