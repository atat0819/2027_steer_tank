# BMI088 ADC voltage compensation implementation plan

> **For agentic workers:** Use superpowers:executing-plans task-by-task and superpowers:requesting-code-review before completion. The user explicitly authorized in-place changes in this checkout; no unrelated Git changes or commits are included.

**Goal:** Restore the donor ADC voltage measurement and heater voltage feedforward, preserving the heater enable switch, HI12 and existing peripherals.

**Architecture:** ADC1 samples PC4 channel 4 continuously with 16-bit resolution into a circular DMA2_Stream5 buffer. Completed DMA halves publish a coherent mean voltage and millisecond timestamp. The IMU task owns startup/recovery; temperature control uses the donor `nominal_voltage^2 / measured_voltage^2` factor. Invalid/stale voltage inhibits heating independently of IMU fusion.

**Tech Stack:** CubeMX staged generation, STM32H723 HAL ADC/DMA, existing FreeRTOS IMU task, native C++ regression tests, Keil.

## Task 1: Configure CubeMX first
- [x] Snapshot source/IOC/project to the chat work directory.
- [x] Add ADC1/PC4, 16-bit channel 4, sampling time 32.5 cycles, async /128, continuous circular DMA2_Stream5 halfword transfer, priority 5 IRQ. Reuse existing HSE CKPER clock without altering existing clock users.
- [x] Generate into a staging directory and merge only ADC files, HAL ADC enable, ADC init call, pin definition and the new DMA IRQ.
- [x] Compare all existing pin/DMA/clock/peripheral configuration values with baseline, permitting only new ADC-specific metadata.

## Task 2: Voltage acquisition and safety
- [x] Write failing native tests for ADC conversion, circular half-buffer ownership, stale/invalid/rail/zero samples, errors, recovery and tick rollover.
- [x] Add `bmi088_voltage.h/.cpp`: calibrated ADC startup, bounded HAL operations, half/full DMA callbacks, coherent voltage snapshot and task-side stale/error recovery. Readout formula matches donor `raw / 65536 * 3.3 * 11`.
- [x] Add supply voltage, ADC raw value and validity to the existing coherent IMU snapshot; continue acquisition while heater switch is off.

## Task 3: Restore donor compensation
- [x] Write failing heater regressions at 25.2V, 24V, 12.6V and invalid/unavailable voltage.
- [x] Keep nominal preheat at 1000 counts and PID limits unchanged, multiply by `(25.2 / actual_voltage)^2`, constrain to the donor's full 10000-count PWM period.
- [x] Retain default-off and runtime heater switch. Invalid/stale voltage, ADC error, disabled switch or existing temperature/SPI faults force zero output, including at the final PWM write.

## Task 4: Register, verify and review
- [x] Register ADC HAL/Core and voltage module sources in Keil; update the existing host runner and integration documentation.
- [x] Run full BMI088 host regressions and peripheral-preservation checks.
- [x] Build heater default ON and OFF; restore default OFF and verify ADC/DMA buffer placement in AXI SRAM.
- [x] Obtain read-only code review for ADC DMA/IRQ timing, fresh coherent snapshots, startup/recovery and heater fault-off behavior.
- [x] Report source/build verification separately from unperformed flashing, board voltage calibration and thermal validation.

Validation: all host filter/voltage/driver/platform regressions pass. Heater ON/OFF Keil builds both 0 errors and 4 unchanged remote-task header warnings; final default OFF. DMA buffers are aligned in AXI SRAM. Existing peripherals and HI12 preservation checks pass. Independent review approved after sticky HAL error recovery and live ADC snapshot regressions. No flashing or hardware voltage/thermal validation.
