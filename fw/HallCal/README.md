# Hall electrical-angle calibration

This is a separate bench image; it does not use the work-in-progress
`Core/Src/main.c`. It starts with TIM1 MOE and DRV EN off. It energizes the
motor only after the USB CDC host sends `S`. Send `X` to disarm at any time.

```sh
cd fw
./UploadHallCal.sh
python3 HallCal/log_hall_cal.py /dev/ttyACM0
```

The Python script sends `S`, records all USB lines to a timestamped CSV file
under `logs/`, then writes an offset summary to `.summary.json`. It sends `X`
on Ctrl-C or timeout. Use `--listen` to record without starting and `--output`
to choose a file.

To plot a completed or failed capture (requires Pillow):

```sh
python3 HallCal/plot_hall_cal.py logs/hall_cal_YYYYMMDD_HHMMSS.csv
```

The PNG is written beside the CSV and shows d/q and phase currents, the
commanded angle at each Hall edge, and the Hall-state sequence.

The sequence is:

1. Verify the DRV over SPI and calibrate ADC current zero with outputs off.
2. Ramp the commanded d-axis current from 0 to 1.5 A over 0.5 s at electrical
   angle 0°, then hold until 1.5 s.
3. Sweep the commanded angle forward at 0.5 electrical Hz for 70 electrical
   turns (ten mechanical turns for this seven-pole-pair motor).
4. Hold 0° for 0.5 s, then sweep back over ten mechanical turns.
5. Disarm and output `DONE`. A fault or missing Hall motion outputs `FAIL`.

Each sweep lasts 140 s, so the complete run takes about 282 s. The logger
defaults to a 330 s timeout. A valid sweep should have about 420 Hall edges
in each direction; the firmware rejects fewer than 418.

The 20 kHz PWM-triggered ADC interrupt runs a d/q current PI at the commanded
angle and uses a min/max zero-sequence offset to produce centered three-phase
PWM. Initial gains are `Kp=0.15 V/A`, `Ki=20 V/(A·s)` and voltage magnitude is
limited to 2.0 V. This is a ceiling for the current PI output, not a fixed
applied voltage. These gains have **not** been checked on the motor. The
calibration image stops on two consecutive phase-current samples above 6 A,
DRV fault, invalid Hall transition, USB disconnect, or a 5 ms main-loop stall.
The firmware's existing 30 A phase-current trip and 2 ms PWM-command
watchdog remain enabled. Phase-current scaling assumes the DRV8353 CSA is in
20 V/V, VREF/2 shunt mode with the board's 2 mΩ phase shunts (40 mV/A);
the image checks that CSA mode over SPI before energizing the motor.
For this calibration it also sets the DRV shunt-overcurrent threshold to
0.25 V (about 6.25 A), then verifies the register readback before arming.
That register setting remains until the DRV is reset or reconfigured.

Do not halt the MCU in a debugger while the motor is energized: software
watchdogs and the current PI stop executing while the PWM outputs can retain
their last state.

USB records use millidegrees for the commanded electrical angle:

```text
STATE,FORWARD,time_ms,0
EDGE,F,time_us,angle_mdeg,from_state,to_state,edge_count,iu_mA,iv_mA,iw_mA
EDGE,R,time_us,angle_mdeg,from_state,to_state,edge_count,iu_mA,iv_mA,iw_mA
STATUS,time_ms,state,vbus_mV,iu_mA,iv_mA,iw_mA,id_mA,iq_mA,Hall_edges,CCR_U,CCR_V,CCR_W
DONE,0,time_ms,forward_edges,reverse_edges
FAIL,reason,time_ms,forward_edges,reverse_edges
```

The script derives the Hall order seen as the commanded angle increases,
pairs forward `A→B` with reverse `B→A`, then circular-averages the six
boundaries. The reported offset uses the boundary entering Hall state `1` as
the 0° reference and advances 60° per state in the measured order. This
assumes the rotor follows the commanded d-axis field. Check the per-boundary
forward/reverse difference and current log before using the estimate in FOC.
An offset from this method still needs confirmation against torque direction
and phase wiring on the actual motor.
