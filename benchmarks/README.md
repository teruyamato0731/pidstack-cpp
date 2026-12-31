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
feedforward stores one coefficient; current profiled feedforward stores two
coefficients and consumes the reference derivatives directly. Their sizes
therefore reflect the chosen callable as well as Controller itself.
The additional `all_terms` case uses the same all-component state and
returns the whole `ControlTerms` value instead of only the command.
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

## Initial ARM measurement (v0.1.0 API)

These historical measurements used the previous FF hook API, in which the
profiled callable also stored two reference derivatives. They do not
represent the current typed-reference probe.

[CI run 51536846722](https://github.com/teruyamato0731/pidstack-cpp/actions/runs/51536846722),
Ubuntu 26.04, ARM GCC 14.2.1 (package `15:14.2.rel1-1`),
newlib `4.6.0.20260123-1`. All 64 compile and link combinations passed.
The following are linked `-Os` binary32 results (bytes):

| Components | State | M0+ text | M0+ rodata | M0+ data+bss | M4F text | M4F rodata | M4F data+bss |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| basic | 52 | 8576 | 124 | 52 | 412 | 0 | 52 |
| slew | 64 | 8676 | 124 | 64 | 496 | 0 | 64 |
| ff | 56 | 8600 | 124 | 56 | 428 | 0 | 56 |
| slew + ff | 68 | 8700 | 124 | 68 | 512 | 0 | 68 |
| profile | 108 | 9704 | 132 | 724 | 1172 | 0 | 724 |
| slew + profile | 120 | 9812 | 132 | 732 | 1284 | 0 | 732 |
| ff + profile | 124 | 9756 | 132 | 740 | 1216 | 0 | 740 |
| all | 136 | 9876 | 132 | 748 | 1296 | 0 | 748 |

The all-component binary64 state is 272 bytes (basic: 104 bytes) on both
architectures. Its linked M4F text is 5,336 bytes (basic: 3,152 bytes).
The software-floating-point target includes arithmetic helpers; the linked
profiled cases also include additional C/math runtime data, beyond their
Controller state. These sections are not a standalone estimate of total
application RAM or flash. No target latency is measured.
