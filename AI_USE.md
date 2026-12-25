# AI use

I directed this project. I set the requirements and constraints, had final say on the design, and am responsible for the result.

Claude, Anthropic's AI model, wrote the code and documentation under my direction and proposed most of the detailed design choices. I made the final call on what went in.

## What I set

- **The target.** A fixed-point LQR controller in Verilog for the DE10-Lite, built with Quartus, with the architecture planned before any implementation.
- **The main constraint.** I have no board and no physical plant, so the plant is simulated, both on the FPGA next to the controller and in a testbench.
- **The plant.** I narrowed it to a 2-D drone or a double pendulum, whichever was more relevant to real engineering work, and settled on the planar quadrotor.
- **The HMI.** I asked for a desktop HMI that is as functional as possible while staying easy to use. I chose to give it two modes: live flight on the bit-exact Python twin, and replay of the same flight through the real Verilog.

## What I decided along the way

- **Architecture.** I approved the [architecture spec](docs/superpowers/specs/2026-12-11-lqr-fpga-architecture-design.md) before implementation started. It fixes the 18-bit default, the 8 to 24-bit study range, round-to-nearest with saturation, two multiply-accumulate units and the 1 ms sample period.
- **Process.** I had the implementation plans run one task at a time, with a separate AI review of each task before the next one started.
- **Verification.** I required checks in both Quartus and MATLAB. Before merging the fixed-point effects study ([PR 12](https://github.com/eoD-141/Fixed-Point-LQR-Controller-on-FPGA/pull/12)), I had the Quartus build and the HMI tests run as well.
- **Drone mass.** I kept 27 g, the datasheet value, over a measured 28.0 g, because the change would not have improved the project.
- **Timing.** The nonlinear plant first met 50 MHz only with extra multiplier latency. I had it pipelined ([PR 10](https://github.com/eoD-141/Fixed-Point-LQR-Controller-on-FPGA/pull/10)), and it now meets 50 MHz without it.
- **Evidence.** I asked for proof that every part works, across all kinds of cases. That became the [verification report](docs/verification/README.md). I also asked for the Quartus RTL schematics in the [paper](docs/paper/main.pdf) and for the [waveforms](docs/waveforms.md).
- **Board demo.** The first version could, in rare cases, tip the drone over. I had that fixed as the next step ([PR 17](https://github.com/eoD-141/Fixed-Point-LQR-Controller-on-FPGA/pull/17)).

Changes reach `main` through pull requests, and I merge them.

## How to check the result

The engineering reasons are in the [design rationale](docs/DESIGN_RATIONALE.md). The results can be reproduced: the [README](README.md#getting-started) lists the commands for the tests, the verification report, the studies and the Quartus builds.

The evidence is simulation, a bit-exact model and Quartus timing analysis. The design has not run on a physical board.
