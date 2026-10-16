# Current FPGA verification

History & versioning is for version control. Test the current implementation;
port useful fault scenarios when replacing an architecture, then remove obsolete
DUT configurations and their documentation.

The design repository's `tools/mcp_fpga_tools/simulation.py` owns the executable
inventory. Board scenarios instantiate the current consolidator and four tail
cores with complete-bank pull transport. Unit tests isolate public boundaries.

Coverage includes capture ownership/overflow/reset, both impedance parities,
2500-sweep/s throughput, bad parity/header recovery, source gaps, watchdog and
clock bootstrap, local ASIC routing/abort, repeated acquisition, delayed links,
dead/paused legs, USB backpressure/jitter, packetization, CRC and timestamp
coherency. Bench scoreboards judge payload identity and flags independently.

Run `python tools/ci/run_suite.py --suite rtl --jobs 4 --fail-on-any-failure`
from the design checkout. `--simulator mixed` accelerates supported board benches
with cached Verilator executables; scenarios still execute on every run. Icarus
retains four-state smoke and unit checks. `--suite quick` is a subset, while the
default full suite includes separately built host emulators. Logs and JSON go
under the requested output directory. Never count skipped targets as passes.

No simulator establishes pin electrical timing, physical fault response or
clinical safety. Routed timing and identified-image hardware tests are separate.

## Startup alignment

`tail_startup_alignment` runs the production capture, serializer, command decoder
and consolidator reader with independent 2.56 MHz ASIC and 50 MHz SPI clocks.
It checks every payload word and sweep identity, plus parity/header integrity,
across twelve starts. SPI stops during a partial bank; ASIC acquisition keeps
running. Restart phases include the two-clock frame pulse and mid-sweep phases.
The first startup uses the previously reported failing phase. A bounded timeout
prevents missing output from passing. The scoreboard also rejects a one-word
source/frame shift at the first returned word (fault-injection sanity check).

The buffered implementation passes without an RTL correction: frame and data
are captured together on RO_CLK, reset release is synchronized, and a restart
sends the epoch-reset command before admitting another complete bank. This RTL test
does not cover synthesis transformations; the separate netlist gate below
checks those. Neither simulation establishes physical hardware correctness.

## Synthesized memory readout

`tail_bank_readout` drives public tail pins and checks six full sweeps each of
BIST counter data, ACED bit planes and 8000 bit planes. Every bank is read twice,
with exact payload and parity checks. The ordinary suite runs this on RTL.
The tail image build runs the identical bench on LSE's `tail_prim.v`, using the
installed MachXO2 primitive library, before exporting programming files.

The synthesized circuit reproduced the hardware zero-bank fault: sweep 2,
word 1 returned 0000 instead of the incrementing counter. LSE had deep-merged
two banks and tied the merged RAM's read enable to its upper address bit.
Reading all banks concurrently and selecting the registered result prevents
that invalid merge. RTL-only simulation could not expose this transformation.
The fixed netlist passes all 36,882 checks. This is functional netlist testing,
not a substitute for routed timing checks or retesting the flashed board.
