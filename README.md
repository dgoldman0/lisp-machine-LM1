<!-- SPDX-FileCopyrightText: 2026 Daniel Goldman -->
<!-- SPDX-License-Identifier: CC-BY-4.0 -->
# LM-1: A Many-Tile Dynamic-Object Processor for Lisp

**Project Status:** Standards Development + RTL Implementation + Emulator  
**Revision:** 0.1-draft  
**Date:** 2026-02-18

---

## What This Is

LM-1 is a hardware architecture specification for a **many-tile dynamic-object processor** (DOP) designed to make Lisp (and dynamic languages generally) feel native at the silicon level. Instead of one monolithic core fighting the impedance mismatch between static hardware and dynamic semantics, LM-1 decomposes the problem into a **fabric of small, efficient tiles** with:

- **Local SRAM** (nurseries, hot objects, stacks, queues)
- **A network-on-chip (NoC)** with QoS traffic classes
- **Dedicated movement/GC engines** that offload memory management from compute
- **HBM backing** for the cold heap and bulk data

The ISA is designed around ~8 semantic instruction families that map directly to Lisp operations: tagged arithmetic, allocation, barriered stores, inline-cache dispatch, prefetch for pointer graphs, lightweight messaging, bulk region operations, and optional capability-based safety.

## Design Principles

1. **Type is always cheap to know.** Every machine word is self-describing via compact tags.
2. **Fast path is hardware, slow path is runtime.** Keep cores small; trap to software for rare cases.
3. **GC is an architectural citizen.** Barriers, forwarding, scanning are ISA-level concepts.
4. **Many tiles beat one big core.** Area goes to tile count and SRAM, not OoO windows.
5. **Explicit movement beats implicit coherence** at scale. Local heaps + message passing + DMA.

## A Chiplet Beside MegaPad

LM-1 is a chiplet that works beside the [MegaPad-64 Forth Machine](https://github.com/dgoldman0/megapad/). MegaPad handles control, I/O and number crunching, and LM-1 runs Lisp as its partner device. KDOS and Desk, from MegaPad and [Akashic](https://github.com/dgoldman0/akashic), are the system's operating system and desktop. The working name for the combined chip is Leviathan.

This repository holds the chiplet: its specification, RTL, FPGA target, emulator and toolchain. The specification still describes LM-1's own PCIe, Ethernet, NVMe and display interfaces; the chiplet revision replaces them with a link to MegaPad. LM-1's end of that link is in the RTL ([rtl/doc/08-host-link.md](rtl/doc/08-host-link.md)).

LM-1's earlier standalone software stack (its BIOS, the Lispos boot path, a virtual filesystem, a display engine model and the Crystal desktop) is preserved by the tag `archive/lm1-os-desktop-e19aebd-20261027`.

## Status

Assume everything is rough draft, both in this project and in the megapad project. 

Feel free top drop by and discuss this project in the Tinkerers Guild channel of the Barayin-Adamah server: https://discord.gg/AnrXxhs3b2

## Requirements

The emulator, its tests and the toolchain run on CPython 3.13. Where the system's Python is older, [uv](https://docs.astral.sh/uv/) installs 3.13 without administrator rights (`uv python install 3.13`). The chiplet module builds with a C++17 compiler and make, against the MegaPad checkout beside this one (`make -C chiplet`).

## Documentation Map

| Document | Description |
|----------|-------------|
| [spec/00-overview.md](spec/00-overview.md) | Architecture overview and design rationale |
| [spec/01-object-model.md](spec/01-object-model.md) | Universal object word model and tagging scheme |
| [spec/02-isa.md](spec/02-isa.md) | Instruction set architecture specification |
| [spec/03-core.md](spec/03-core.md) | Tile core microarchitecture |
| [spec/04-soc.md](spec/04-soc.md) | SoC fabric: tiles, clusters, NoC, HBM |
| [spec/05-memory-gc.md](spec/05-memory-gc.md) | Memory model, GC invariants, and barrier protocol |
| [spec/06-runtime.md](spec/06-runtime.md) | Runtime strategy and programming model |
| [spec/07-encoding.md](spec/07-encoding.md) | Instruction encoding and binary formats |

### Design Documents

| Document | Description |
|----------|-------------|
| [design/emulator.md](design/emulator.md) | Emulator architecture and bringup plan |

### RTL Implementation

| Directory | Description |
|-----------|-------------|
| [rtl/core/](rtl/core/) | CPU core: ALU, decoder, control FSM, register file, LSU, I-cache, IC table |
| [rtl/tile/](rtl/tile/) | Tile: core + SRAM + message queues |
| [rtl/cluster/](rtl/cluster/) | Cluster: 8 tiles + crossbar + shared SRAM |
| [rtl/gc/](rtl/gc/) | GC engines: scanner, copier, fixup |
| [rtl/link/](rtl/link/) | Host link: LM-1's end of the link to MegaPad, and the boot fetch |
| [rtl/tech/](rtl/tech/) | Technology wrappers: SRAMs, clock gating |
| [rtl/target/xilinx7/](rtl/target/xilinx7/) | FPGA target: Genesys 2 (Kintex-7 325T) constraints |
| [rtl/doc/](rtl/doc/) | RTL design documentation |
| [fpga/](fpga/) | FPGA top-level wrapper + synthesis file lists |
| [tb/](tb/) | Verilator testbench: 56 programs on one core, test generators |
| [tb/cluster/](tb/cluster/) | Cluster bench: SEND and RECV between tiles through the cluster's message router, and the memory model of a cluster's shared memory under contention (`tb/cluster/shared`) |
| [tb/link/](tb/link/) | Host-link benches: against a behavioural MegaPad, and against MegaPad's RTL when `MEGAPAD_ROOT` is set |

### Emulator

| Directory | Description |
|-----------|-------------|
| [emu/lm1/](emu/lm1/) | Python emulator with a C accelerator: core, executor, assembler, Lisp compiler |
| [emu/tests/](emu/tests/) | Emulator test suite: 571 tests, 209 of them in 9 phases and 362 of the chiplet module and the timing model (`make -C emu test`) |

## Influences and Prior Art

- **Classic Lisp machines:** Symbolics 3600, TI Explorer (tagged architectures, microcoded dispatch)
- **Modern tile architectures:** Graphcore GC200 (1472 tiles, 624 KiB SRAM each), Tenstorrent (local SRAM + explicit movement)
- **Tagged memory:** Arm MTE (tag bits on pointers/memory)
- **Capability hardware:** CHERI (bounds, permissions, compartmentalization)
- **JIT/VM techniques:** Inline caches (Smalltalk-80 → V8/SpiderMonkey), generational GC barriers

## License

Code, RTL, tests, and tooling are licensed under the
[Apache License 2.0](LICENSES/Apache-2.0.txt) (`Apache-2.0`).
Documentation and architecture specifications are licensed under
[Creative Commons Attribution 4.0 International](LICENSES/CC-BY-4.0.txt)
(`CC-BY-4.0`). See [REUSE.toml](REUSE.toml) and per-file
`SPDX-License-Identifier` headers for exact file-level licensing.

## Contributing

TBD
