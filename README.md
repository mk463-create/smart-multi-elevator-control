# Smart Multi-Elevator Control System (FPGA)

A Verilog-based, two-elevator control system developed for the PYNQ-Z2 board (Xilinx Zynq-7000, XC7Z020). The design includes elevator-car control, request storage, hallway-call dispatch, safety handling, traffic generation and statistics, with an AXI memory-mapped register interface.

## Hardware and tools

- **FPGA board:** PYNQ-Z2 (Zynq-7000 / XC7Z020)
- **HDL:** Verilog
- **FPGA design and programming:** Xilinx Vivado
- **Hardware interaction:** XSCT/XSDB Tcl console over JTAG
- **Simulation:** Vivado Simulator / XSim (the waveform helper is written for the XSim Tcl console)

> **Control workflow:** The elevator was controlled from a separate XSCT/XSDB Tcl console connected to the FPGA board over JTAG. The `scripts/elevator_xsdb.tcl` helper uses `mrd`/`mwr` to access the design's memory-mapped registers. This project does not use a Python/Jupyter dashboard.

## Repository layout

```text
smart-multi-elevator-control/
├── rtl/           # Verilog design source and shared definitions
├── testbenches/   # Simulation testbenches
├── constraints/   # XDC pin constraints
├── scripts/       # XSCT/XSDB hardware-control and XSim waveform Tcl scripts
├── docs/          # Add architecture diagrams, FSMs and results here
├── README.md
└── .gitignore
```

## Design overview

The system is organised around two elevator cars serving an eight-floor building. The RTL includes:

- `elevator_car`, `movement_unit`, and `door_fsm` for car scheduling, movement and door sequencing.
- `dispatcher` and `req_memory` for assigning and tracking requests.
- `safety` for emergency, overload and fire-mode handling.
- `traffic_gen` and `lfsr16` for generated hallway traffic.
- `stats` for served-call and wait-time statistics.
- `axi_regs`, `elevator_system`, and `elevator_top` for register access and top-level integration.

The AXI register interface is accessed by the XSCT/XSDB helper script. The Tcl helper provides commands for issuing hallway and in-car calls, setting safety controls, configuring timing, and reading car status and statistics.

## Tcl hardware control

1. Open the project in Vivado and generate the bitstream for the target board.
2. Program the PYNQ-Z2 FPGA with the generated bitstream.
3. Connect to the board through the XSCT/XSDB JTAG workflow used for the project.
4. In the XSCT/XSDB console, source the helper script:

   ```tcl
   source scripts/elevator_xsdb.tcl
   ```

5. Check register access and try basic commands:

   ```tcl
   selftest
   timing 1 3
   hall 3 up
   show
   watch 10
   ```

Other helper commands defined in the script include `incar`, `emergency`, `overload`, `dooropen`, `fire`, `auto`, `statsclear`, and `eventsclear`. See the comments and procedure definitions in `scripts/elevator_xsdb.tcl` for arguments and behavior.

**Important:** Check the `BASE` address at the top of `elevator_xsdb.tcl` against the address assigned to the design in Vivado's Address Editor before running the script. The current script sets it to `0x40000000`.

## Simulation

The `testbenches/` directory contains the supplied simulation testbench files. `scripts/demo_waves.tcl` is a waveform setup helper intended to be sourced in the XSim Tcl console after launching the simulation with `tb_demo` as the top module.

The statistics testbench is currently named `tb_stats.v.txt`; rename it to `tb_stats.v` if it is intended to be compiled as Verilog source. Review simulator compile order and top-module selection in your Vivado project.

## Constraints

`constraints/leds.xdc` contains the supplied LED and car-select pin assignments. Confirm that these ports and package pins match the exact board revision and top-level RTL before implementation.

## Reproducing the build

This repository contains the supplied RTL, testbenches, XDC and Tcl helper scripts. It does **not** currently include a Vivado `.xpr` project, generated bitstream, hardware handoff files, or an automated project-build Tcl script. To make the build fully reproducible, add the Vivado project-creation/build script (or documented project settings), the exact Vivado version, and any required IP configuration.

## Notes

- Simulation testbenches are separate from synthesizable RTL and should not be added to the synthesis source set.
- Generated Vivado output directories (`.Xil/`, `.cache/`, `.runs/`, `.sim/`, etc.) are excluded via `.gitignore`.
- Add board photographs, block diagrams, FSM diagrams, timing/resource reports and verified demo screenshots to `docs/` as available.
