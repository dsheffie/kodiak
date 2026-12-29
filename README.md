# Kodiak

A SPARCstation 20 (sun4m) system-on-chip for the Ultra96-v2 FPGA, built
around the [superdupersparc](https://github.com/dsheffie/superdupersparc)
out-of-order SPARC V8 core (the `superdupersparc/` submodule). It runs Sun's
real OpenBoot PROM 2.25 and boots SunOS 4.1.4, Solaris 2.5.1 and 8, NetBSD 10
and NeXTSTEP 3.3. The operating systems are there as conformance tests for the
RTL, not as end goals.

Kodiak is a fork of Henry, an SGI Indy (IP22) SoC built around the r9999 MIPS
core. The git history is kept, and the SGI devices were retargeted one by one
to their SS-20 counterparts. `docs/` is still largely Henry's platform
specification.

## Layout

```
rtl/              the SoC: kodiak_soc.sv, the SLAVIO misc / counter-timer /
                  interrupt-controller blocks, the ECC memory controller and
                  IOMMU registers, the ARM window and cache-snoop port
superdupersparc/  the CPU core (git submodule)
arm/              kodiak_arm: the ARM-side program on the Ultra96, which runs
                  the remaining devices (ZS serial, NVRAM, ESP + SCSI disks,
                  Lance, TCX/CG14) from ss10sim's C++ sun4m models
tb/               kodiak_tb: Verilator model of the SoC with the same device
                  service code
gen_mipscore.sh   sv2v the SoC + core into the single Verilog file the IP uses
sv2v_defines      the core configuration Kodiak builds with
```

Build: `./gen_mipscore.sh`, then `vivado -mode batch -source
~/fpga/ultra96v2-kodiak/rebuild_kodiak.tcl -tclargs impl_11`.

## Acknowledgments

The CPU core was built from the manuals. The SS-20 around it was not: no
SS-20 was available, so the device behaviour comes from other people's
reverse engineering and drivers. Thank you:

- **QEMU** (https://www.qemu.org). The RTL devices (`slavio_misc.sv`,
  `slavio_timer.sv`, `slavio_intctl.sv`, `ecc_memctl.sv`, `sbus_iommu.sv`)
  reproduce the behaviour of QEMU's MIT-licensed sun4m models by Fabrice
  Bellard and Robert Reif. They are new SystemVerilog, written against those
  models and ss10sim's ports of them; no QEMU code is in the RTL. The C++
  device models the ARM runs are MIT ports of QEMU's (see the submodule's
  `LICENSES/MIT-QEMU.txt`).
- **MAME** (https://www.mamedev.org). Henry's SGI devices, some of which
  are still in `rtl/` and `sim/`, follow MAME's BSD-3 Indy models (Ryan
  Holtz and others).
- **keycodemapdb** (https://gitlab.com/keycodemap/keycodemapdb), the source
  of the keyboard scancode table in `arm/keymap.hh`. It is dual-licensed
  GPL-2+/BSD-3 and used here under BSD-3 (`LICENSES/`).
- **Linux and NetBSD**. Their sparc kernels and drivers (CG14, DBRI, ESP)
  showed how real software drives these devices.
- **Sun's OpenBoot PROM 2.25**, which the SoC boots. It is Sun's
  proprietary code and is not in this repository; the driver loads it at run
  time.
- **Henry**'s ARM window, DMA snoop and staging-ring mechanisms, which are
  reused here.

For how the core was kept free of GPL/LGPL code, see the superdupersparc
README.

## License

BSD 3-Clause (`LICENSE`). `arm/keymap.hh` is BSD-3 from keycodemapdb. The
QEMU-derived C++ models in the submodule keep QEMU's MIT license.
