# BMI088 event-driven migration implementation plan

> **For agentic workers:** Use superpowers:subagent-driven-development for the portable EKF task and independent reviews. Execute the remaining coupled hardware integration in this session. Steps use checkbox tracking.

**Goal:** Replace simple_bmi088 with the supplied open-source BMI088/EKF, using FreeRTOS events, optional heater control, and unchanged HI12 and existing peripheral functions.

Follow-up: the user's subsequent request restores the donor ADC voltage measurement and heater voltage compensation. See `2026-12-10-bmi088-adc-compensation.md`; its implementation supersedes the initial duty-only heater adaptation below.

**Architecture:** EXTI captures a timestamp and starts a serialized SPI2 DMA read. DMA completion queues a complete sample and its captured timestamp. An independent IMU task owns initialization, decoding, EKF state and heater control. TIM2 supplies a 1 MHz clock; TIM3_CH4/PB1 supplies heater PWM, initially zero. Existing buses, pins, IRQ priorities, TIM6, TIM12 and TIM23 remain unchanged.

**Tech Stack:** STM32H723 HAL, CubeMX 6.x IOC, FreeRTOS/CMSIS RTOS2, Keil, C++ and native C++ tests.

## 1. Configure CubeMX first
- [x] Snapshot current source, IOC and Keil configuration under the chat work directory.
- [x] Add TIM2 internal clock (`Prescaler=240-1`, `Period=4294967295`) and TIM3_CH4/PB1 PWM (`Prescaler=240-1`, `Period=10000-1`, initial pulse zero) to `tank_chassis.ioc`.
- [x] Generate into a staging directory with installed CubeMX, never regenerate over the user's current sources.
- [x] Bring back only the added TIM2/TIM3 initialization and heater pin definition; verify existing peripheral configuration keys and existing timer functions against the snapshot.

## 2. Portable quaternion EKF
- [x] Copy the original Basic, Matrix, Quaternion, EKF and PID dependencies, updating only include paths.
- [x] Write failing native tests for stationary orientation, constant rotation, 2000/1600 Hz asynchronous samples, same-time samples, stale timestamps, gap recovery, invalid measurements and quaternion normalization.
- [x] Refactor `user/core/BSP/BMI088/bsp_bmi088.hpp` (or existing `.h`) and `.cpp` into a hardware-independent filter, retaining the original state/observation models, covariance prediction and Joseph update.
- [x] Use explicit timestamped accel/gyro input methods; retain acceleration until the next gyro covers its time; reject stale samples without unsigned subtraction; normalize posterior state and covariance consistently.
- [x] Keep existing physical-unit getters and a global `BSP_BMI088`; use identity accelerometer correction and zero factory bias instead of the author's board-specific calibration.

## 3. Driver and RTOS integration
- [x] Add an SPI2-specific platform adapter and `RtosTask/imu_task.cpp/.hpp`; reuse the original transaction, register mapping and parsing logic.
- [x] Test reset address, zero-valued register writes, bounded initialization retries, signed temperature decoding and DMA sample/timestamp ownership before fixing the drivers.
- [x] Keep DMA buffers in DMA-accessible SRAM; keep IRQ work bounded; use a bounded sample queue with explicit overrun/error counters.
- [x] Add a centralized heater enable switch, default off; retain temperature PID but control bounded PWM duty directly, avoiding unrelated power-switch/ADC dependencies. Turn PWM off on disable, stale temperature, invalid temperature or bus failure.
- [x] Add TIM2 microsecond timestamp handling with serialized rollover extension; initialization waits use RTOS delays and finite attempts.
- [x] Add only the IMU task to `Core/Src/freertos.c`; leave HI12 and all its users unchanged.

## 4. Project registration and removal
- [x] Register new source/include dependencies and matching CMSIS DSP M7 double-FPU library in `MDK-ARM/tank_chassis.uvprojx`.
- [x] Remove only `user/core/BSP/simple_bmi088/simple_bmi088.c`, `.h`, `.hpp` and their Keil entries after the replacement is in place.
- [x] Add a concise integration document describing units, heater switch, diagnostics and required board calibration.

## 5. Verification and review
- [x] Run the native algorithm and driver tests and the IOC/peripheral-preservation checks.
- [x] Build the Keil target with heater default off and on, restore the requested default off, then perform a final build.
- [x] Review requirement compliance, then review concurrency, DMA lifetime, SPI recovery, timestamp ordering and heater shutdown.
- [x] Confirm HI12/remote/image-yaw and unrelated peripheral sources match the initial hashes; inspect the actual diff and report build evidence separately from unperformed hardware validation.

The user explicitly authorized in-place migration in this named checkout. Its containing Git repository reports this checkout as untracked, so no unrelated parent-repository changes or commits are included.

Validation: native EKF/driver/platform regressions passed; heater ON/OFF Keil builds both 0 errors, 4 unchanged remote-task header warnings. Final default OFF. DMA buffers in AXI SRAM, original peripheral and HI12 preservation checks passed. Independent spec and quality reviews approved. No flashing or hardware validation.
