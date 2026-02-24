# MSDF Radix-2 Multiplier Wrapper

## Overview

This repository contains a synthesizable wrapper around a verified **MSDF radix-2 online multiplier core**.

The wrapper performs:

- Conversion of fixed-point operands into MSDF signed-digit streams  
- Operand buffering through FIFOs  
- Core execution with correct online delay handling  
- Product digit buffering with backpressure support  
- On-the-fly reconstruction of the final fixed-point result  

The wrapper exposes both:

- A **streaming product digit interface**
- A **final reconstructed fixed-point product**

The primary verification goal is:

> End-to-end correctness under stalls and backpressure, with strict stream integrity (no drop, duplication, or reordering) across FIFO boundaries.

---

## Core Dependency

This wrapper instantiates an already verified multiplier core and associated package types.

The following core files must be present in the compilation set and are treated as stable dependencies:

- MSDF multiplier core  
- Core package definitions  
- Core RTL support modules  

The wrapper project does **not** modify the multiplier core itself.

---

## Design Intent and Interfaces

### Inputs

- `start`  
  Launches one operation by sampling `x_in` and `y_in`

- `x_in`, `y_in`  
  Signed fixed-point inputs (`w_fixed_t`, scaled by `2^W_FRAC_BITS`)

- `ce`  
  Clock enable gating all state updates in the wrapper and sub-blocks

---

### Outputs

- `ready`  
  Indicates wrapper is idle and can accept `start`

- `busy`  
  Indicates an operation is in progress or output digits are draining

- `p_digit`, `p_valid`, `p_ready`  
  Product digit streaming interface with full backpressure support

- `prod_out`, `prod_valid`  
  Final reconstructed product (same scaling as `w_fixed_t`)

- `err_start_while_busy`  
  Flags illegal assertion of `start` while wrapper is not ready

---

## Repository Structure

### RTL Blocks Added in This Wrapper Project

#### `sfix_to_msdf2_stream_r2.vhd`
- Fixed-point to MSDF signed-digit generator (fractional streams)
- `start` and advance handshake
- Pulse-safe `valid` and `done` behavior (cleared every clock)
- Input clamp to (-1, +1) range

---

#### `sd_digit_fifo_r2.vhd`
- Synchronous circular FIFO for `sd_digit_t`
- Simultaneous push and pop supported
- Allows push when full if pop occurs in same cycle
- `push_ok` and `pop_ok` are registered acceptance pulses

---

#### `msdf_mul_otfc_recon_r2.vhd`
- On-the-fly reconstructor for MSDF fractional digit streams
- `start` clears state when `ce` is high
- `out_valid` is a one-cycle pulse aligned to accepted digits
- `digit_count` exposes internal length

---

#### `msdf_mul_wrapper_r2.vhd`

Top-level wrapper integrating:

- Generator  
- Operand FIFOs  
- Multiplier core  
- Product FIFO  
- Reconstruction block  

Key fixes and features:

- `p_push_fire` models FIFO acceptance including full+pop same cycle
- Simulation-only diagnostic:
  - Reconstruct from popped digits
  - Compare to push-side final value
  - Detect shifted/missing streams immediately

---

## Testbenches

### Unit-Level

- `tb_sfix_to_msdf2_stream_r2.vhd`
- `tb_sd_digit_fifo_r2.vhd`
- `tb_msdf_mul_otfc_recon_r2.vhd`

---

### Core + Recon Integration

- `tb_step5_core_plus_recon_strict_v2.vhd`
- `tb_step6_regression_random_strict_v3.vhd`
- `tb_step9_regression_random_longrun_stress.vhd`
- `tb_step10_internal_invariants_strict.vhd`
- `tb_step11_param_sweep_regression.vhd`
- `tb_step12_full_chain_r2.vhd`

---

### Wrapper-Level

- `tb_msdf_mul_wrapper_r2.vhd`
- `tb_msdf_mul_wrapper_r2_stress_v3.vhd`

---

## Verification Coverage Map

### Contract Categories

1. **Protocol and Handshake**
   - `start`, `ready`, `busy`
   - `ce` gating
   - `p_valid` / `p_ready` backpressure behavior

2. **Numeric Correctness**
   - Final product within conservative bound (`w_fixed` scaling)

3. **Invariants**
   - Debug tap consistency
   - Bounded residual behavior
   - Online delay alignment
   - Mandatory output after initialization

4. **Buffering and Stream Integrity**
   - FIFO accept rules
   - No drop
   - No duplication
   - No reordering under stalls

5. **Redundancy**
   - Equivalent signed-digit transformations preserve correctness

---

## Testbench Coverage Summary

| Testbench | Coverage Focus |
|------------|----------------|
| `tb_sfix_to_msdf2_stream_r2` | Protocol, numeric reconstruction |
| `tb_sd_digit_fifo_r2` | FIFO correctness and acceptance rules |
| `tb_msdf_mul_otfc_recon_r2` | Pulse alignment, numeric reconstruction |
| `tb_step6_regression_random_strict_v3` | Strict stream push/pop equivalence |
| `tb_step9_regression_random_longrun_stress` | Online delay correctness under heavy stalls |
| `tb_step11_param_sweep_regression` | OUT ∈ {16,19,24,32}, strict invariants |
| `tb_step12_full_chain_r2` | End-to-end integration with real FIFOs |
| `tb_msdf_mul_wrapper_r2` | Top-level functional validation |
| `tb_msdf_mul_wrapper_r2_stress_v3` | 1000 back-to-back operations with randomized backpressure |

---

## Known Intentional Behaviors

- Wrapper returns `ready` **only after product FIFO is fully drained**  
  Prevents truncation when consumer is slow.

- Some `valid` pulses clear every clock even when `ce = 0`  
  Prevents stuck pulses during stalls.

- Core digit-select may warn about meta values at time 0  
  This is a simulation delta-settle artifact and is benign.

---

## How to Run

1. Add all RTL and TB sources to your simulator.
2. Include required core package and multiplier RTL.
3. Execute testbenches in this order:

### Unit Level

tb_sfix_to_msdf2_stream_r2  
tb_sd_digit_fifo_r2  
tb_msdf_mul_otfc_recon_r2  

### Integration

tb_step11_param_sweep_regression  
tb_step12_full_chain_r2  

### Top-Level Wrapper

tb_msdf_mul_wrapper_r2  
tb_msdf_mul_wrapper_r2_stress_v3  

---

## Status

- `msdf_mul_wrapper_r2` is **functionally locked**
- Stress suite passes with strict stream and numeric checks
- Verified under heavy backpressure and long-run randomized testing

---

## Future Work

Planned next repository:

- MSDF online adder
- MSDF MAC
- MSDF dot-product blocks
- Dedicated verification suites

---

## Summary

This wrapper provides a production-grade, stall-safe, strictly verified integration layer around a radix-2 MSDF online multiplier core with:

- Strict FIFO correctness  
- Backpressure safety  
- Online-delay alignment validation  
- Full-chain numeric guarantees  

The design is suitable for integration into larger MSDF-based accelerator architectures.