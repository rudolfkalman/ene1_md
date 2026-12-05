# ene1_md DRV8353 SPI check firmware

This is a minimal STM32G431CBTx bring-up image for checking the DRV8353FSRTAR
SPI connection before the MOSFETs are populated. It does not use USB or CAN.
It is adapted from the CMake/toolchain and OpenOCD workflow in
`../decommising2026/can2ethernet_fw`.

## Board pin mapping

Verified from the current `ene1_md.kicad_pcb` U2 footprint nets:

| MCU pin | PCB pad | DRV net |
|---|---:|---|
| PA5 / SPI1_SCK | 13 | SCLK |
| PA6 / SPI1_MISO | 14 | SDO |
| PB5 / SPI1_MOSI | 42 | SDI |
| PB4 / GPIO | 41 | nSCS |
| PB13 / GPIO | 27 | ENABLE |
| PA8, PA9, PA10, PB0, PB1, PC13 | 30, 31, 32, 16, 17, 2 | six PWM inputs |

The firmware configures all six PWM inputs Low before raising ENABLE. SPI is
16-bit, MSB-first, mode 1, at 125 kHz. It reads DRV8353 status/control
registers, inverts and restores only the `OTW_REP` reporting bit in Driver Control
register 0x02, then clears any latched faults and reads both status registers
again. It records results in `drv_spi_diag`. It never commands a gate input
high.

## Build and debugger workflow

Requirements: CMake, Ninja, `arm-none-eabi-gcc`, OpenOCD and an ST-LINK.

```sh
cd fw
./Build.sh
```

Connect the debugger to SWDIO, SWCLK and GND. Keep the motor disconnected and
the MOSFETs unpopulated. The board must be powered from its normal supply so
that 3V3 and DRV VM are present; the debugger is used for SWD only.

In terminal 1:

```sh
./Debug.sh
```

In terminal 2:

```sh
./GDB.sh
```

`GDB.sh` downloads the image, runs it to the end of the SPI check, and stops
at `SPI_TestComplete`. Inspect:

```gdb
p/x drv_spi_diag
p/x drv_spi_diag.test_pass
p/x drv_spi_diag.fault_status_1
p/x drv_spi_diag.fault_status_2
p/x drv_spi_diag.fault_status_1_after_clear
p/x drv_spi_diag.fault_status_2_after_clear
p/x drv_spi_diag.driver_control_before
p/x drv_spi_diag.driver_control_set
p/x drv_spi_diag.driver_control_restored
p/x drv_spi_diag.spi_error_count
```

`test_pass == 1` means SPI init succeeded and the selected writable bit was
read back inverted and then restored. The two status registers are recorded
separately; nonzero fault bits require checking the corresponding condition.
`0x7ff` is rejected as likely MISO stuck high/open-slave behavior. A zero fault
status alone does not prove SPI; the control-register write/readback is the
communication check.

Both SPI diagnostics reject an initial `0x7ff` register response before writing
driver settings and report `spi_response_invalid = 1`. HAL transfer completion
alone does not establish a slave response. On failure, ENABLE is lowered before
the inspection breakpoint. Fault fields after clear are not valid if the clear
operation was skipped.

For flash-only use `./Upload.sh`. To lower SWD speed, prefix either debugger
script with e.g. `SWD_KHZ=400 ./Debug.sh`.

## U-phase gate waveform check

`UPhasePwmCheck` builds as `build/Debug/ene1_u_phase_pwm_check.elf`. It first
checks DRV SPI register read/write and clears/reads faults with all PWM inputs
Low. `u_phase_diag.spi_ok` records SPI success and `u_phase_diag.faults_clear`
records whether both fault registers are clear after the clear command. It
also sets and verifies minimum gate current (`gate_drive_config_ok`). It
stops at `UPhasePwm_SpiCheckComplete` for inspection; if any of these flags is zero,
it keeps ENABLE Low and never starts PWM. Run `./GDBUPhaseCheck.sh` to load the
image and break at this point. Inspect `p/s u_phase_diag`, then use `continue`
to start the waveform only when SPI passed, gate current verified, and faults are clear.

For the unloaded ringing comparison, both HS and LS use the DRV8353F minimum
IDRIVE: **50 mA source / 100 mA sink**, versus reset defaults of 1 A / 2 A.
Registers 0x03 and 0x04 control all three phases. The code explicitly unlocks
the registers, preserves LS CBC/TDRIVE (4 us at reset), and checks full readback
before PWM. In GDB, `gate_drive_hs_set` should be `0x300`,
`gate_drive_ls_set` should be `0x700` with default CBC/TDRIVE, and
`gate_drive_config_ok` must be 1. The `_before` fields retain initial values.
This is a waveform comparison setting, not a loaded-operation qualification:
slower transitions can increase switching loss. See
[TI DRV8353F datasheet, Gate Drive HS/LS registers](https://www.ti.com/lit/ds/symlink/drv8353f.pdf).

After continuing, it uses TIM1 complementary outputs on PA8/INHA and
PC13/INLA to command only the U half-bridge at 20 kHz, 50% nominal duty, with
1 us hardware dead time. The other four DRV PWM inputs remain Low. Flash-only
with `./UploadUPhaseCheck.sh` after `./Build.sh` (this bypasses the GDB pause).
After starting PWM, `u_phase_diag` captures TIM1/GPIO configuration registers
and sets `pwm_started = 1` for inspection.

With only MCU 3V3 present, the unpowered DRV cannot pass SPI, so the normal
U-phase check will not start TIM1. For this supply condition, use
`./UploadUPhaseTimerOnly.sh` to flash `ene1_u_phase_timer_only.elf`. It uses the
same TIM1 configuration (20 kHz, 50% nominal duty, 1 us dead time), skips SPI,
keeps ENABLE Low, and starts automatically. Probe PA8 and PC13 against logic
GND; no gate output from the DRV is expected. `u_phase_diag.timer_only = 1`
identifies this build. MCU-only results do not verify the power stage.

For a slow MCU-pin-only test, `UPhaseGpioCheck` builds as
`build/Debug/ene1_u_gpio_pin_check.elf`. Flash it with
`./UploadUPhaseGpioCheck.sh`. PA8 and PC13 alternate between 0 V and 3.3 V
every 500 ms while DRV ENABLE remains Low, so the MOSFETs stay disabled. Probe
the MCU pads relative to logic GND to check soldering and continuity. This
image has no breakpoint and runs normally after reset.

This is a scope-only gate-drive check: leave the motor disconnected and start
with a low, current-limited bus if available. Verify the U high-side and
low-side Vgs separately (probe tip at Gate, probe ground at that FET's Source).
For PC13/INLA, TIM1_CH1N is a hardware complementary output; dead time is
generated by TIM1. The GPIO alternate functions differ: PA8 uses AF6 for
TIM1_CH1, while PC13 uses AF4 for TIM1_CH1N (PC13 AF6 selects TIM8_CH4N).
Keep the power stage disabled if any unexpected current or
heating appears. The test runs continuously until power is removed or the MCU
is reset.

CubeMX may regenerate `Core/Src/main.c`, the shared HAL configuration and MSP
file. These CMake diagnostic targets select their own main files; they do not
run the generated `Core/Src/main.c`. Its current output-compare timing setup
is not the 20 kHz PWM check. Keep SPI/TIM HAL modules and the SPI1 pin mapping
available when regenerating, then rebuild the diagnostics.

On this PCB, the MCU's PB8 is also connected to CAN_Rx and has the BOOT0
alternate function. If reset does not enter the flashed image because that
line is high/floating, see `boot0_cfg.txt` for the matching STM32G431 option
byte procedure; inspect the current option bits first and only update the two
BOOT fields, preserving the rest.

## SPI test safety

This is intentionally only a low-energy logic/SPI test. Do not populate the
MOSFETs or connect the motor for this test. The firmware holds the six DRV PWM
inputs Low. It raises ENABLE because DRV8353 sleep mode disables SPI, charge
pump and regulators. Stop if the board has abnormal current, heating, smell or
unexpected gate activity.

## Six-step open-loop and CAN telemetry (experimental)

`OpenLoopCan/main.c` builds `build/Debug/ene1_open_loop_can.elf`. It commands
U+V−, U+W−, V+W−, V+U−, W+U−, W+V− in that order: one high-side 20 kHz PWM,
one other low-side held on, and the third phase floating. It begins at 10% duty
with 30 ms/sector, then 20 ms after 1 s and 10 ms after 3 s. It does not use
Hall position or perform closed-loop current regulation. A 1 ms all-off interval
separates sectors. Rotor direction depends on phase wiring; speed and startup
under motor load are not guaranteed.

Before any gate pulse it checks 30–62 V on the 330 kΩ / 10 kΩ battery
divider, verifies DRV SPI and 100 mA source / 200 mA sink HS/LS drive,
checks the DRV CSA
default (VREF/2, 20 V/V, shunt input), and sets VDS overcurrent to latched mode.
It then calibrates the four current ADC zero points with the DRV enabled but
all PWM inputs Low. The three CSA outputs must be near midscale. It stops at
`OpenLoop_ReadyToRun` in
GDB. Run `./Debug.sh` in one terminal and `./GDBOpenLoopCan.sh` in another.
Inspect `p/s open_loop_diag` (especially `ready==1`, `vbus_mv`) and
`p/x u_phase_diag.gate_drive_hs_set`; `continue` starts commutation. Use reset
or remove the motor supply to stop the test. Halting the CPU in GDB after
commutation starts does not necessarily stop the TIM1 PWM outputs. The fault
field shows why a running image stopped itself.
To adjust drive in this image, change `DRV_GATE_DRIVE_CODE` near the top of
`OpenLoopCan/main.c`, rebuild and reflash. Code 0 is 50/100 mA, 2 is
100/200 mA, and 3 is 150/300 mA (source/sink). The register readback in
`u_phase_diag` must match: code 2 gives HS `0x322` and LS `0x722` with the
default LS CBC/TDRIVE bits. The separate U-phase scope image keeps code 0.
In this six-step image only the selected high-side input is PWM; the selected
low-side input is held High for the sector, and the other low-side inputs Low.
Power loss, SPI failure, ADC failure, nFAULT, DRV fault status, or bus outside
30–62 V stops PWM and lowers ENABLE. Software battery/phase current trips are
temporarily disabled for the motor bring-up test by
`ENABLE_SOFTWARE_CURRENT_TRIP=0` in `OpenLoopCan/main.c`. The ADC values and
CAN current telemetry remain active. Restore the switch to 1 to enable the
5 A battery and 8 A absolute phase checks; they sample once per millisecond
and are not cycle-by-cycle protection. The DRV's hardware OCP remains enabled,
but its VDS threshold is left at the high power-on default, so it does not
replace a low-current software limit. Low-side shunts only measure phase
current accurately during suitable conduction intervals, so the three CAN
current samples are diagnostic estimates, not simultaneous phase-current
feedback. A stalled rotor can draw current without rotating.

Build only this image with `./BuildOpenLoopCan.sh`. `./Build.sh` builds all
diagnostic images, including this one. `./UploadOpenLoopCan.sh` rebuilds this
image and flashes it over ST-LINK; its `reset` starts commutation immediately
after the firmware's startup checks. For a pause before the first PWM pulse,
use `./Debug.sh` and `./GDBOpenLoopCan.sh` instead.
If a standalone run has no waveform, connect ST-LINK, start `./Debug.sh`,
and run `./InspectOpenLoopCan.sh` in a second terminal. This attaches to the
running image and reads `open_loop_diag` without reloading or resetting it.
`ready=0` means startup checks did not finish; `fault` gives the stop reason.

CAN is classic 11-bit 500 kbit/s, 100 ms period, little-endian 16-bit values:

| ID | Bytes 0–1 | Bytes 2–3 | Bytes 4–5 | Bytes 6–7 |
|---|---|---|---|---|
| `0x520` | Bus voltage, 10 mV/LSB unsigned | Battery current, 10 mA/LSB signed | Raw bus ADC count | Raw battery ADC count |
| `0x521` | U current, 10 mA/LSB signed | V current, 10 mA/LSB signed | W current, 10 mA/LSB signed | Sector index, fault byte |

Positive battery current denotes discharge from battery into the bridge. Current
zero points are measured at each boot before gate enable. The measured reference
voltage is assumed to be 3.300 V, so absolute current/voltage accuracy depends
on VREF and resistor/shunt tolerance. CAN telemetry requires the board's CAN
transceiver, connector wiring and bus termination to be populated. The firmware
can run without a CAN receiver but `can_errors` may rise and no telemetry will
appear. The image has not been exercised on a motor; inspect first pulses and
current at reduced bus voltage before sustained running.

`open_loop_diag.fault` codes: 1=ADC init, 2=ADC conversion,
3=CAN init, 4=bus out of range before start, 5=DRV SPI/configuration,
6=runtime voltage (or sampled current if enabled), 7=TIM1 init,
8=nFAULT or DRV fault-status register. A nonzero code leaves gates disabled.

On a runtime `fault=8`, `n_fault_level` records the sampled PA4 level
(1=High). `fault_detail` is a bit mask: 1=nFAULT Low, 2=status-1 SPI read
failed, 4=status-1 nonzero, 8=status-2 SPI read failed, 16=status-2 nonzero.
The DRV status words are saved before ENABLE goes Low. PA4 is explicitly set
as a digital input; on this MCU its reset mode is analog, which otherwise
reads as Low and caused a false `fault=8` at the first runtime check.

## Hall wiring diagnostic

`HallCheck/main.c` reads the three Hall inputs without enabling the DRV or
starting TIM1. Build with `./BuildHallCheck.sh`. Start OpenOCD using
`./Debug.sh`, then run `./GDBHallCheck.sh`; it flashes the diagnostic and
stops at `Hall_ReadyToObserve`. Continue, turn the motor by hand, interrupt
GDB, and inspect `p/s hall_diag`.

`stable` and `history` encode PA15=bit0, PB3=bit1, PB10=bit2. `history_count`
is cumulative; `history` is a 16-entry ring indexed by count modulo 16.
For a complete slow electrical turn, expect six transitions that repeat in
the same order, each changing one bit. `seen_mask` shows which states were
observed; `multibit_changes` counts skipped or noisy transitions. The
`electrical_mhz` reading is only an estimate from the last Hall edge and
assumes six evenly spaced edges per electrical turn. It becomes zero after
500 ms without an edge. The Hall sensor needs its 5 V supply, so ST-Link
3V3 alone may leave all three pulled-up inputs High.

Record the observed forward and reverse sequences before assigning Hall
states to U/V/W commutation or a sine electrical-angle offset. Harness
ordering and motor Hall phase cannot be inferred from the PCB pin names.
To determine motor pole pairs, mark the shaft and housing, note
`hall_diag.net_sectors` after the Hall supply is stable, rotate the shaft
exactly one mechanical revolution slowly in one direction, and read the
counter again. The absolute difference divided by six is the pole-pair
count, and twice that is the rotor magnet pole count. The signed counter
uses the observed Hall cycle `1,3,2,6,4,5` and cancels accidental backward
motion; `sequence_errors` must remain zero. `hu_rising_edges` is a useful
cross-check only when the shaft does not move backwards across a Hall edge.
`hall_diag.transitions` counts all three Hall edges, including reversals.
Finish at the same mechanical mark and repeat to verify. A non-multiple of
six for the signed sector difference means an edge was missed or the
start/end position was inconsistent. The manual's connector cable "poles"
is its contact count, not the rotor pole count.
Measured on the installed motor: one mechanical shaft revolution gave
`net_sectors=42` with `sequence_errors=0`, so the rotor has seven pole pairs
(14 magnetic poles). Thus 16.667 electrical Hz is about 142.9 mechanical rpm.
The installed phase harness is DRV A/B/C -> motor U/W/V. To keep each motor
Hall label with its corresponding DRV phase, connect motor Hall U to J4.4
(PA15/TIM2_CH1), Hall W to J4.5 (PB3/TIM2_CH2), and Hall V to J4.3
(PB10/TIM2_CH3). This is a naming convention for the harness; the actual
Hall-to-phase angle and forward sequence still require measurement.

## Open-loop sine PWM / CAN test

`SinePwmCan/main.c` is a separate firmware image. Build it with
`./BuildSinePwmCan.sh`; its ELF is `build/Debug/ene1_sine_pwm_can.elf`.
With OpenOCD running through `./Debug.sh`, use `./GDBSinePwmCan.sh` to
flash and stop at `Sine_ReadyToRun`. Inspect `sine_diag.ready` and
`sine_diag.vbus_mv`, then `continue` starts the power stage.
`./UploadSinePwmCan.sh` rebuilds and flashes without a breakpoint; its
reset starts the motor as soon as startup checks finish.

The DRV stays in verified 6x PWM mode. TIM1 generates 20-kHz complementary
PWM with 1-us dead time for all three bridge legs: U=PA8/PC13, V=PA9/PB0,
W=PA10/PB1. All three compares are initially equal; updates use a 64-step
quarter-wave lookup with interpolation and CCR preload. The commanded line
voltage is sinusoidal at an amplitude of 40/800 PWM ticks per phase. The
image holds one electrical angle for 300 ms, then ramps from 0.5 to 16.667
electrical Hz over 20 s. It stops automatically after 30 s (`fault=9`).
These constants are at the top of `SinePwmCan/main.c`.

This is an open-loop modulation test, not Hall-synchronised commutation or
FOC. It can still lose synchronism, especially under load. The software
current trip is disabled to match the preceding six-step bench test; ADC
measurement and the existing 0x520/0x521 CAN telemetry remain active.
`0x521` byte 6 is the commanded electrical sector (0..5). Inspect phase
current as well as battery current: low DC battery current does not bound
phase current. The voltage, SPI, nFAULT, DRV, and timed-stop trips remain.
Use short unloaded runs until phase current and gate/phase waveforms are
verified.

The additional `0x522` frame is sent every 100 ms: bytes 0–1 are commanded
electrical frequency in mHz, 2–3 are electrical angle (0..65535 per turn),
4–5 are U-phase compare ticks (0..799), byte 6 is state (1=alignment,
2=ramp, 3=hold), and byte 7 is reserved. All 16-bit fields are little-endian.

The sine test also reads the Hall inputs without using them to control the
bridge. `0x523` is sent every 100 ms, offset 50 ms from `0x520`–`0x522`
because the STM32G431 Tx FIFO holds only three frames. It reports raw Hall
state (byte 0), debounced state (byte 1),
estimated actual electrical frequency in mHz (bytes 2–3), commanded sine
angle at the most recent Hall edge (bytes 4–5), valid-edge count modulo 256
(byte 6), and multi-bit plus invalid-state event count modulo 256 (byte 7).
The Hall GDB record is `hall_run_diag`; `edge_command_angle[1..6]` stores
the latest command angle when each Hall state was entered. Polling is at
1 ms with 2 ms debounce, so these angles are for coarse phase calibration,
not precise high-speed commutation. No Hall fault is allowed to control
the gate outputs in this image.

Observed on the installed harness at a 16.667 Hz electrical command:
the hand-turned Hall sequence was `6,4,5,1,3,2` in one direction. During
the sine run the inferred order of increasing command angle was
`5,4,6,2,3,1` (opposite hand-turn direction), with approximate command
angles on entry: state 5 = 39 deg, 4 = 99 deg (interpolated; not directly
logged), 6 = 157 deg, 2 = 221 deg, 3 = 278 deg, 1 = 336 deg. The edge count
grew by about 10 every 100 ms, consistent with 16.667 electrical Hz. These
angles include the rotor's load-dependent lag and the 1 ms poll error;
they are observations, not a fixed commutation table or current calibration.

## Hall-assisted high-speed sine USB bench image

`HallSineCan/main.c` uses the measured **7 pole pairs** and the observed
forward Hall order `5 -> 4 -> 6 -> 2 -> 3 -> 1`. The existing `SinePwmCan`
image remains available. Build the new image with `./BuildHallSineCan.sh`;
the output is `build/Debug/ene1_hall_sine_usb.elf`. Run `./Debug.sh` in one
terminal and `./GDBHallSineCan.sh` in another. The debugger stops at
`HallSine_ReadyToRun` before any PWM pulse. Inspect `p/s hall_sine_diag`
and `p/s sine_diag`; `continue` starts the motor. `./UploadHallSineCan.sh`
flashes and resets immediately, so it does not pause at the breakpoint.
During a run, use the board's USB-C connector for live speed/current readings.
The board is self-powered from the motor battery; USB alone does not power it.
The Hall sine image does not initialize CAN. Halting the CPU in
GDB does not guarantee that TIM1 outputs turn off; stop the motor supply
before inspecting a running image at a breakpoint.

The 20 kHz complementary PWM and 1 us dead time are unchanged. A 10 kHz
TIM1 update interrupt calculates the three sinusoidal duties. TIM2 captures
both edges of all three Hall lines with a digital input filter (about 16 us)
and a 1 us timestamp. Edges closer than 80 us are rejected. This path does
not rely on the 1 ms Hall poll used by the older sine image. The PWM starts
with the previously tested 300 ms alignment and
20 s open-loop ramp to 16.667 electrical Hz. The alignment voltage starts
at 15 PWM ticks and rises gradually to 40 ticks during this ramp. It then
requires at least
12 consecutive forward Hall edges and switches smoothly to a Hall-interpolated
electrical angle. The electrical phase offset measured at handover is held
rather than faded out. It holds 16.667 electrical Hz for another 5 s,
then advances the target only while measured speed is at least 90% of
the present target. The nominal 60 s ramp reaches **300 electrical Hz**,
about **2571 mechanical rpm** at seven pole pairs. The test stops at
100 s even if the ramp pauses. These speeds are targets; this revision
has only been built, not tested on the assembled motor.

The Hall angle table uses the approximate command angles measured at
16.667 electrical Hz. Its alignment may change with load and speed. Voltage
amplitude rises from 40 to about 350 PWM ticks out of 400 available on
each side of centre; it is a voltage feedforward with limited proportional
and integral speed trim, not phase-current control or FOC. Test initially
without a mechanical load and inspect the phase and gate waveforms, Hall sequence,
actual speed and battery current as speed rises. Change
`HALL_SINE_TARGET_MHZ`, `HALL_SINE_ACCEL_MS` and
`HALL_SINE_MAX_AMPLITUDE` in `HallSineCan/main.c` for later tuning.

This image checks a suspect Hall state again after 100 us; a persistent
wrong Hall sequence after handover turns off all gates and DRV ENABLE.
Hall-edge timeout and actual speed above
330 electrical Hz, actual speed below 85% of target for over 2 s
once the target exceeds 25 electrical Hz,
bus voltage outside 30–62 V,
DRV SPI/nFAULT/status failure, or the 100 s run limit. Battery and
phase currents remain in the USB telemetry; neither has a software
trip threshold in this image.
Fault codes in `sine_diag.fault` are:
4 bus at startup; 5 DRV setup; 6 bus while running; 8 DRV status; 10
invalid Hall at startup; 11 Hall order; 12 Hall not acquired at handover;
13 Hall timeout; 14 overspeed; 15 speed slip; 20 timed stop.
The current ADC readings are not synchronised to PWM and are diagnostic
values, not cycle-by-cycle current regulation.
For a Hall-order fault, inspect `hall_sine_diag.last_bad_from`,
`last_bad_to`, `last_bad_interval_us`, `reverse_edges`,
`multibit_edges`, `invalid_state_edges`, `capture_overruns`, and
`simultaneous_captures` to distinguish reverse-order Hall signals from
skipped or noisy edges. `glitch_edges` counts rejected transitions under 80 us;
`suspect_edges`, `rejected_bad_edges`, and `confirmed_bad_edges`
show what happened during the 100 us confirmation.
The handover angle and frequency are saved in `handover_open_angle`,
`handover_hall_angle`, `handover_offset`, and `handover_actual_mhz`;
`ramp_progress_ms` shows how far the speed ramp actually advanced.

USB CDC sends newline-terminated, comma-separated records. On Linux,
connect the USB-C cable and read `/dev/ttyACM0` (or the matching ttyACM
device) with `./ReadHallSineUsb.sh /dev/ttyACM0`. The script records all
output to a timestamped text file as well as the terminal. Open the reader
before starting the motor if startup and Hall transition records matter.
The serial baud setting is ignored by USB CDC. USB connection does not
arm the gates; the existing flash/debug start behavior still applies.

`S` is the 100 ms status record. Fields after the prefix are, in order:
`time_ms, vbus_mV, ibat_mA, iu_mA, iv_mA, iw_mA, adc_vbus, adc_ibat,
adc_iu, adc_iv, adc_iw, sector, mode, hall_state, actual_mHz, target_mHz,
mechanical_rpm, amplitude_ticks, command_angle_u16, duty_u, duty_v, duty_w,
hall_edges, sequence_errors, drv_fs1, drv_fs2, n_fault_level, fault,
adc_errors, event_drops`. `mode` is 1 during startup and 2 after Hall handover.
Frequency fields are full 32-bit values and do not saturate at 65.535 Hz.

`H` is the 100 ms Hall diagnostic record. Its fields are
`time_ms, forward_streak, hall_period_us, last_edge_us, tim1_updates,
tim2_counter, slip_ms, glitch_edges, capture_overruns,
simultaneous_captures, last_bad_from, last_bad_to, last_bad_interval_us,
reverse_edges, multibit_edges, invalid_state_edges, suspect_edges,
rejected_bad_edges, confirmed_bad_edges, last_suspect_from,
last_suspect_to, speed_trim_ticks, handover_offset, handover_open_angle,
handover_hall_angle, handover_actual_mHz, ramp_progress_ms`.

`E` records a Hall transition as
`time_us, kind, from, to, command_angle_u16, actual_mHz, amplitude_ticks`.
The kinds are 1 accepted, 2 suspect, 3 rejected after verification and
4 confirmed bad. Accepted edges above 50 electrical Hz are logged every
eighth edge to bound the USB traffic. `F` is the latched trip record:
`time_ms, fault, mode, hall_state, last_bad_from, last_bad_to,
last_bad_interval_us, confirmed_bad_edges, capture_overruns,
simultaneous_captures, actual_mHz, target_mHz, amplitude_ticks,
vbus_mV, drv_fs1, drv_fs2, event_drops`. The gates and DRV enable turn off
before the `F` record is transmitted. After a trip, the final `S` and `H`
records are also transmitted. A USB connection is therefore needed
to receive the fault record, but a disconnect cannot block motor control.
If USB cannot keep up, Hall edge records are dropped and `event_drops`
increases. The latest `S` snapshot and fault record remain pending.

## FOC hardware foundation (`Core/Src/foc_fw.c`)

Build only this image with `./BuildFoc.sh` from `fw/`; the output is
`build/Debug/ene1_foc.elf`. This is a hardware acquisition and gate-control
foundation; the FOC control loop is not implemented. On reset, DRV EN is low
and TIM1 MOE is clear. Nothing automatically arms the power stage.
`Core/Src/main.c` is CubeMX-owned: its preserved USER CODE blocks include
`foc_fw.h`, call `FocFw_Init()` after generated peripheral initialization,
call `FocFw_Poll()` in the main loop, and disarm on `Error_Handler()`.
Application snapshots and polling live in `Core/Src/foc_fw.c`; register-level
runtime controls and interrupts live in `Core/Src/foc_hw.c`. The clock, GPIO,
SPI, TIM1, TIM2 and ADC channel/trigger configuration now belongs to CubeMX.
`FocHw_Init()` checks the generated setup, then starts the timer counters and
injected ADC with TIM1 MOE clear. It no longer reinitializes those peripherals.

The checked-in `fw.ioc` and generated `main.c` contain the FOC peripheral
settings. `FocHw_Init()` checks their runtime register configuration and
`Error_Handler()` leaves DRV EN low and TIM1 MOE clear on mismatch. In GDB, inspect
`p/x foc_hw_init_errors` to see which group failed: bit 0 clock, 1 GPIO,
2 PWM, 3 Hall timer, 4 ADC, 5 SPI, 6 ADC calibration/start.

| CubeMX block | Required FOC setting |
| --- | --- |
| Clock | HSI16 -> PLL M=4, N=85, R=2; SYSCLK/HCLK/APB1/APB2 = 170 MHz; voltage scale 1 boost, flash latency 4. Configure a valid 48 MHz USB clock separately. |
| GPIO | PB13 DRV EN output low at boot; PB4 DRV nCS output high; PA4 DRV nFAULT EXTI falling. PA8/9/10 TIM1 CH1/2/3 AF6; PC13 CH1N AF4; PB0/1 CH2N/3N AF6. PA15/PB3/PB10 TIM2 CH1/2/3 AF1. PA5/6 and PB5 SPI1 AF5. PA0/PA1/PA7/PB2/PB12 analog. |
| SPI1 | Master, two-line, 16-bit, CPOL low, CPHA second edge, software NSS, MSB first, prescaler 256, NSS pulse disabled. |
| TIM1 | Center-aligned mode 1, PSC=0, ARR=4250, RCR=1, ARR preload on. CH1/2/3 PWM1 with complementary outputs, high polarity and compare preload; initial CCR1/2/3=2125. CH4 PWM2, compare preload, CCR4=3825, no pin. TRGO2=OC4REF. Dead time=85 timer ticks (500 ns), automatic output disabled. |
| TIM2 | Free-running up counter, PSC=169 (1 MHz), ARR=4294967295, no Hall/XOR slave mode. CH1/2/3 independent direct input capture, both edges, digital filter=15. The firmware starts all three captures. |
| ADC1 | Synchronous PCLK/4, 12-bit, regular rank 1 = IN11/PB12 (battery current) at 92.5 cycles; injected rank 1 = IN1/PA0 (U current) at 12.5 cycles, TIM1 TRGO2 rising. Software-start single regular conversion. |
| ADC2 | Same clock/resolution and regular mode, scan enabled. Regular rank 1 = IN12/PB2 (bus voltage) at 92.5 cycles; injected ranks 1/2 = IN2/PA1 (V) and IN4/PA7 (W), each 12.5 cycles, TIM1 TRGO2 rising. |

Leave TIM2, ADC1_2 and EXTI4 interrupt handler generation disabled in CubeMX:
`foc_hw.c` owns these three vector handlers and enables their NVIC lines when
it starts acquisition. Generating handlers for the same vectors in
`stm32g4xx_it.c` causes duplicate definitions. `FocHw_Init()` validates
CubeMX pin and peripheral settings; it only sets the initial zero-voltage PWM
compares, enables capture/output channels with MOE clear, and starts sampling.

`Core/Inc/foc_hw.h` exposes the board interface:

- `FocHw_GetCurrent`: most recent TIM1-synchronized injected ADC sample.
  ADC1 measures U; ADC2 measures V then W. Raw counts are available even
  before zero-current calibration; milliamp values become valid after
  `FocHw_BeginCurrentOffsetCalibration()` collects 1024 samples. The DRV
  current-sense amplifiers must be awake and settled before calling that
  function, while TIM1 outputs remain disabled.
- `FocHw_GetHall`: Hall state, electrical sector, edge time and period, plus
  reverse and invalid transition counts. TIM2 is a 1 MHz free-running timer.
  Forward state order is `1,5,4,6,2,3`; this is an uncalibrated 60-degree
  sector, not a continuous rotor angle.
- `FocHw_ReadSlowAdc`: battery voltage and battery current ADC raw readings.
  `vbus_mv` uses the nominal 34:1 divider and 3.3 V ADC reference.
- `FocHw_SetPwmTicks`: writes three center-aligned PWM compares, with a
  restricted 10–80% range so the fixed ADC trigger remains in the all-low
  interval. The FOC loop must refresh the command within 2 ms while armed.
- `FocHw_PrepareGateDriver`: checks a 30–62 V bus, wakes the DRV, verifies
  SPI read/write and gate-current registers, clears startup faults, and
  calibrates current offsets with PWM outputs disabled. The inherited gate
  current setting is code 2 (100 mA source / 200 mA sink).
- `FocHw_GetDriverStatus`, `FocHw_DrvReadRegister` and
  `FocHw_DrvWriteRegister`: read DRV status/registers or configure registers
  with outputs disabled. `FocHw_Arm` explicitly enables TIM1 MOE after
  preparation, a fresh PWM command, valid Hall state, fault status and bus
  voltage checks. `FocHw_Disarm` forces DRV EN low and clears TIM1 MOE.

The clock is HSI PLL at 170 MHz. TIM1 runs center-aligned at 20 kHz with
500 ns deadtime; CH4/TRGO2 triggers injected ADC conversion once per carrier
period. nFAULT falling, about 30 A measured phase current for two samples,
2 ms without a new PWM command, or a polled DRV/bus fault disarms the stage.
These are software protections; they do not replace a hardware comparator or
validated current control. Hall electrical-angle calibration and the FOC
current/velocity loops remain application work.
For debugger inspection, `foc_current_diag`, `foc_hall_diag`,
`foc_slow_adc_diag` and `foc_driver_diag` in `foc_fw.c` refresh every 10 ms.
Current offset calibration is deliberately not started while the driver is
asleep. A debugger halt stops software/interrupt watchdog handling, so do
not leave the gates armed at a breakpoint.
