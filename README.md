# GPS receiver baseband for the DE10-Standard

Takes I/Q samples from an RF front end, finds and tracks GPS L1 C/A satellites, and hands an ESP32 everything it needs to compute a position over SPI.

```
              +--------------------------- FPGA ----------------------------+
 ADC I/Q ---> | adc_frontend --+--> acq_capture --> acq_engine (your FFT)   |     SPI
 ADC clock -> |                |                         | satellite list    | <--------> ESP32
              |                +--> tracking_channel x8 -+-> record FIFO     | ---IRQ--->
              |                          ^ frequency words from the ESP32    |
              +--------------------------------------------------------------+
```

`docs/INTERFACE.md` is for whoever writes the firmware: wiring, SPI format, register map, timing rules.

## Build

1. Open `gps_fpga.qpf` in Quartus Prime 20.1.1 Standard.
2. Set your front end's parameters (below).
3. Compile, then check in the Timing Analyzer that the 100 MHz PLL clock has positive setup slack.

If Quartus cannot open `rtl/fft/twiddle_4096x18.hex`, set `TW_FILE` to `""` in `rtl/board/de10_gps_top.sv`. The table is then computed during compilation, as in the original FFT.

## Match it to the RF front end

Parameters of `de10_gps_top`, or `set_parameter` lines in `gps_fpga.qsf`:

| Parameter | Default | Meaning |
|---|---|---|
| `FS_HZ` | 4 000 000 | ADC sample rate, 2.1 to 20 MSPS |
| `ADC_W` | 1 | bits per sample, 1 to 8 with this pinout |
| `ADC_FMT` | 0 | 0 = two's complement or sign bit, 1 = sign-magnitude, 2 = offset binary |
| `IQ` | 1 | 0 = real samples at a low IF, on the I input |
| `N_CH` | 8 | tracking channels, up to 16 |

The defaults are the 6.111 report's interface: 1-bit I, 1-bit Q, 4 MSPS. The IF is not a parameter; the ESP32 sets it (`gps_init`).

ADCs of 4 bits or more get DC removal and automatic gain in the FPGA. With 1 to 3 bits the front end has to set its own level and offset.

- A 2-bit ADC gains about 1.5 dB over 1-bit. That is worth having if the front end offers it.
- Avoid a sample rate that is an exact multiple of 1.023 MHz if you can choose. The samples then always fall on the same spots of each chip and the code measurement gets coarser.
- The front end needs a TCXO. All timing counts ADC samples, so the FPGA board's own oscillator does not matter.

Pins: ADC clock GPIO[0], I data GPIO[1] upwards, Q data GPIO[9] upwards, SPI on GPIO[26] to [30].

LEDs: 0 heartbeat, 1 ADC clock present, 2 searching, 3 FIFO overflowed, 4 IRQ, 9:5 number of running channels. HEX1:0 shows the PRN being searched, HEX3:2 how many were found.

## What came from the old project

| | Files |
|---|---|
| Unchanged | `agu_*`, `fft_agu`, `mem_system`, `dp_ram`, `addr_mux3`, `sync_mux2`, `delay_line`, `twiddle_pkg` |
| Adapted | `fft` → `fft_bfp` (4096 points, scales itself), `TwiddleROM` (sign stored in the table, extra register, optional file), `sdp_ram` → `ram_sdp` (its zeroing loop stops Quartus above 4096 words, so it is gone) |
| Replaced | `ButterflySwitch`, `ComplexMultiplication`, `ComplexAdder` → `butterfly_bfp` |
| Dropped | all VGA files, `signal_gen`, `cordic_sincos`, `sample_store`, `spectrum_engine`, `key_debounce`, `lab_*`, the old tops and testbenches |

Why the butterfly changed: without scaling, 4096 points need 22-bit multipliers or overflow. The new one measures each stage and shifts only when needed, so 18 bits are enough for any input.

Why the search uses exactly 4096 points per millisecond: the C/A code repeats every millisecond, so a circular correlation is exact when the FFT spans exactly one code period. At 4 MSPS a plain 4096-point FFT spans 1.024 ms, which would explain the aliasing the 6.111 team hit. `acq_capture` resamples first, so no zero padding is needed.

## Status

Tested in simulation only. It has not been compiled in Quartus or run on a board yet.

- Size, estimated with open-source tools: about 15 to 20% of the logic, 40% of the block RAM (most of it stored signal spectra) and under a third of the DSP blocks.
- Speed: three trial placements on a comparable Lattice ECP5 reached 123 to 134 MHz against the 100 MHz needed. The Quartus timing report is the one that counts.
- Results: `docs/test_results.txt`. With 1-bit, 2-bit and 8-bit ADC models every satellite of 41 dB-Hz or more was found and locked, with no data bit errors, and the position came out within 8 m.
- The simulated sky has noise, Doppler, data bits and oscillator error, but no ionosphere, multipath or interference. Real position errors will be larger than in the tests.

## Tests

`sim/run_tests.sh` runs the quick checks in about 5 minutes, `sim/run_tests.sh all` adds the end-to-end runs. Needs Verilator 5, Icarus Verilog and Python with numpy (`pip install verilator` works).

The end-to-end test feeds synthetic satellites into the ADC pins, and the C code in `fw_ref/` runs the receiver through the SPI pins.
