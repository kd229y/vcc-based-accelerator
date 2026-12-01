# Four CUs sharing the VCC environment read ports

Historical single-read baseline at commit abfe1ab on branch feat/cse-env-rr-arb. The dual-read experiment and current test targets are described in README_DUAL_ENV.md.

Branch: feat/cse-env-rr-arb (based on feature/ple-cse-v2 at 57df108).

## Interface and timing

cse_top.SHARED_ENV=1 gives the four CUs one synchronous read port per
table. DIR, CELL (SC and BOX at the same address), and PTS can each accept
one request in a cycle, so up to three table reads can proceed concurrently.
Each table has an independent round-robin arbiter. A CU holds its address and
state until grant; the returned data is routed to that CU in the following
cycle. The default SHARED_ENV=0 retains dedicated CU read ports.

The native VCC integration uses one environment buffer (N_BUF=1) and the
existing build engine memories. A build starts only when CSE is idle; queries
are blocked while the builder owns the memories. Rebuilding therefore cannot
overlap CSE queries. ple_cse_vcc_build_top combines the current PLE, four
shared-read CUs, and the original VCC build engine.

## Verification

From hw/ple-cse:

    make lint
    make lint-vcc-rr
    make test-cse-mem-rr
    make test-cse-rr
    make test-cse-vcc-build-rr
    make test-ple-cse-rr NCU=4 ARGS="+perf=1 +directed=0 +extra=0"
    make test-cse
    make test-ple-cse NCU=4 ARGS="+perf=1 +directed=0 +extra=0"

The native VCC test runs six build scenes, including failed and empty builds.
Five successful scenes also send 32 overlapping CSE queries and check every
response against a software scoreboard. The shared CSE golden trace test
checks both normal and kill traffic. The PLE+CSE test uses the same 28
hierarchical and 6 flat runs as the dedicated-port baseline.

Verilator 5.032 has an internal error on two nonblocking writes indexed by
low6_of(p_rdata) in build_engine.v. The Makefile generates a test-only copy
that inlines that pure function at those two indices. Vivado synthesis and
implementation use the original build engine source.

## Measured result

Vivado OOC implementation targets xc7a100tcsg324-1 at 75 MHz and excludes
the rest of the SoC. The shared four-CU PLE+CSE+builder design completed
routing with setup WNS +0.270 ns and hold WHS +0.040 ns.

| Resource after route | Used | Available | Utilization |
| --- | ---: | ---: | ---: |
| Slice LUTs | 31,755 | 63,400 | 50.09% |
| Slices | 14,593 | 15,850 | 92.07% |
| Block RAM tiles | 122.5 | 135 | 90.74% |
| DSPs | 152 | 240 | 63.33% |
| Registers | 35,489 | 126,800 | 27.99% |

The previous four-CU-plus-builder design with separate read memories needed
169.5 BRAM tiles at synthesis and did not fit. The new design fits this OOC
target, with only 12.5 BRAM tiles and 1,257 slices remaining for any other
logic.

| PLE+CSE benchmark | Dedicated four CUs | Shared four CUs | Shared penalty |
| --- | ---: | ---: | ---: |
| Hierarchical (28 runs) | 6,324,163 cycles | 8,694,281 cycles | +37.5% |
| Flat (6 runs) | 538,123 cycles | 743,726 cycles | +38.2% |

The shared four-CU design still uses 9.5% fewer hierarchical cycles and
13.7% fewer flat cycles than the previous dedicated two-CU baseline. This is
a simulation comparison; it does not measure the complete SoC or a board.
