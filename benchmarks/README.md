# Cortex-M cost and link probe

This probe verifies compilation and minimal linking for representative
Cortex-M configurations, and measures storage and code sections. It does
not execute on hardware or measure real-time performance.

From the repository root, with the Ubuntu package toolchain:

```sh
sudo apt install --no-install-recommends gcc-arm-none-eabi \
  libstdc++-arm-none-eabi-dev libnewlib-arm-none-eabi
mise run bench:size
```

The task builds eight concrete Controller combinations: no optional
components, output slew, scalar feedforward, both, reference profiler,
slew + profiler, profiled feedforward, and all three. Each uses Partial
Integration and the same numeric PID and amplitude configuration. Scalar
feedforward stores one coefficient; profiled feedforward additionally
stores two reference derivatives and uses two coefficients. Their sizes
therefore reflect the chosen callable as well as Controller itself.
For each, it compiles float and double, at `-Os` and `-O2`, for Cortex-M0+
software floating-point and Cortex-M4F single-precision hard float, with
exceptions/RTTI disabled and no LTO.

The runtime-input entry point advances an owned Controller. The
`PIDSTACK_ARM` rows sum relocatable object sections; `PIDSTACK_ARM_LINK`
rows sum corresponding sections of a minimal linked ELF using newlib,
libm and libgcc (no libstdc++). The ELF entry point is not a reset handler.
Each row contains target, scalar type, optimization, component selection,
state object size, text, rodata, data and bss, in bytes. State object size
is the size of the full owned Controller object, not stack use.
No unresolved symbols or defined allocation/exception/RTTI helpers are
permitted in the linked probe.

The section sums are not final firmware flash/RAM size, worst-case stack or
execution time. Compiler runtime helpers and hardware/software floating
point can differ between targets. Measure the actual firmware and control
loop when timing and memory budgets matter.
