# F280025 NDT Auxiliary Board — L(0,2) Pulse-Echo, Single Element

Firmware for a 100 kHz guided-wave ultrasonic collar (NDT auxiliary board) built around a TI **TMS320F280025C** (C2000, 100 MHz). The board screens 100 m of pipe using the **L(0,2)** mode (longitudinal + flexural, cp ≈ 5290–5300 m/s) by **pulse-echo on one element at a time**: each of the 8 PZT channels fires a bipolar tone burst through a MAX14808 octal pulser and then listens on *itself* for the full round-trip window. Detected echo envelopes are served to a master MCU over I²C, and can be archived to and recalled from an on-board M24M01E EEPROM.

The firmware is split into a policy layer (state machine, configuration), a board layer (pins, initialisation, acquisition), and three driver stacks (EEPROM, pulser, I²C slave).

---

## The method: eight strictly serial shots, each stored before the next

One FIRE command performs **eight separate pulse-echo shots, one after another**, and each shot produces **exactly one 1024-reading (2 KB) record** that is written to the EEPROM before the next element pulses. An element pulses, flips to receive, and listens until it hears an echo or until its 40 ms time-of-flight deadline expires. No two elements are ever active at the same time, and nothing is sampled on any channel other than the one that just fired.

```
 t=0       0.55ms                      ~138ms                            ~1.1s
  |-- ch0 --|-- ch0 receive --|-- save --|-- ch1 --| ... |-- ch7 recv --|-- save --|
   settle+    up to 40 ms      ~97 ms     settle+
   pulse+dead  (ToF deadline)  (9 pages)  pulse

  per shot:  HV settle 500 us
             -> burst 5 cyc / 50 us
             -> 5 us dead time   (T/R OPEN through the ringdown)
             -> T/R switch to receive
             -> listen: 1024-sample ring free-runs; on the PPB threshold
                crossing keep 512 more samples and stop. No crossing within
                40 ms (106 m one-way) -> give up, no record for this channel.
             -> unwrap the ring into one time-ordered 1024-sample record,
                crossing at index 512
             -> write it to the EEPROM: 9 pages, ~97 ms
  sweep:     8 shots x up to ~138 ms = ~1.1 s
```

Saving per channel is what keeps RAM to one record: 2 KB of ring plus 2 KB of record, rather than a pool holding the whole sweep. The next shot overwrites both.

**This replaced an earlier scheme** that kept up to eight 100-sample envelopes *per channel* (64 per sweep, 12.8 KB of RAM) and saved them only when a separate `0x06` command arrived. That scheme had no pre-trigger history at all — its record began *at* the crossing, so the echo's rise out of the noise was never captured. The ring exists to capture it.
That serialisation is what makes a single 1 MSps ADC sufficient: the whole conversion budget goes to one channel instead of being shared eight ways. It is enforced structurally — `fire_channel()` does not return until the window has closed — and the state machine steps one element per `ndt_sm_step()` so the loop gets a turn between shots.

### Transmit-to-receive dead time

The burst saturates its own transducer. If the T/R switch closed immediately, the element would listen to itself and the first "echo" would be the pulse. `NDT_TR_DEADTIME_US` (5 µs) holds the switch **open** through the ringdown, after `NDT_burst()` has already clamped every drive pin low.

It costs range only at the near end — 5 µs is 13 mm, against a 0.53 m dead zone the blanking already imposes — and it costs no accuracy at all: the fire → first-sample delay is timed with CPU Timer 0, so every recorded arrival time already includes it.

### Sweep sequence

1. A trigger arrives — master writes `[0x01][idL][idH]` over I²CB, or the periodic timer
   elapses, depending on `NDT_TRIGGER_SOURCE` in `ndt_config.h`. Both produce the same
   internal event; the periodic source supplies command ID 0.
2. Supply rails are measured once (ADCA SOC4–8); the sweep is **blocked** if any rail is
   out of tolerance.
3. HV supply enabled (`Pulser_EN`). Watchdog serviced.
4. For `ch = 0 … 7`: 500 µs settle → receive SOC retargeted to `ch` → 5–10 cycle
   100 kHz bipolar burst on **`ch` alone** → 5 µs dead time → T/R switch to receive →
   up-to-40 ms listen, then the ~97 ms EEPROM save of that record.
5. Within each shot, ePWM1 paces one ADC SOC every 1.000 µs and the CPU polls every
   conversion. When the post-processing block says a sample crossed the threshold, that
   sample and the next 99 go straight into a record.
6. HV disabled, pulser back to octal-3L, summary published, board returns to idle.

An over-temperature pulser is caught **between shots**, so the remaining elements are
not fired and `SWEEP_ABORTED` tells the master the sweep is incomplete.

### Why there is no DMA

The only sample storage in the firmware is the record pool itself: **eight envelopes of 100 samples per channel**. A sample that is not part of a record is never wanted again, so nothing has to be buffered between the ADC and a record. The CPU polls each conversion and either writes it into the open record or throws it away.

```
PPB trip on sample s  (the threshold crossing itself)
         |
   ...   v────────────── 1024 samples = 2 KB, crossing at index 512 ──────────────|
       rec[0]                                                      rec[99]
       = s                                                         = s+99
```

Dropping the DMA also **sharpened detection**. The earlier DMA design could only examine the latched PPB flag once per 50-sample block, so a trip was up to 50 µs stale and a pre-roll had to be copied back out of a circular ring to recover the echo's leading edge. Polling sees the flag on the very sample that set it, so the trip *is* the threshold crossing — there is no staleness to compensate for, hence no ring, no RAMGS0 constraint, no block interrupt and no pre-roll. The record is simply "the 100 µs window starting where the threshold was crossed".

The PPB detects; the CPU records. A PPB has no storage and compares raw RF samples rather than a rectified envelope, so it trips on carrier peaks. That is correct for detection (one sample over threshold proves something is there) and wrong for measurement — amplitude is measured off-board from the raw samples in the record.

### The cost of polling

The capture loop owns the CPU for the whole listen window (up to 40 ms), so **any interrupt taken during it steals sample slots**. The I2CB slave ISR is the one that can, and it must stay enabled — otherwise the master could not read `STATUS` for a second at a stretch.

Lost samples are detected, not guessed at. The ADC sets `ADCINTOVF` when a conversion completes while the previous flag is still pending, which on a polled capture means exactly "the CPU was elsewhere". That raises `ACQ_DEGRADED` and increments `missed`, because a lost sample shifts every later arrival time in that shot.

The loop was verified against its 100-cycle budget by disassembly rather than by estimate — see **Timing**.

### What a record carries

Each stored envelope is stamped with the **firing-command ID**, the **channel** that both transmitted and received it, and its **arrival time**:

```
t(i) = t_ns + i * sample_period_ns      t = 0 at that channel's burst start
range_cm = cp * t_ns / 2                one-way, at cp nominal
```

`t_ns` marks the sample that crossed the threshold, which is also `rec[0]`. Note that a threshold crossing is **not** the echo's true onset: the envelope rises out of the noise before it first exceeds the trip level, so `t_ns` carries a small threshold-dependent bias. Off-board analysis that needs the true onset should fit the rise in the stored samples rather than take `t_ns` at face value.

Each channel produces **exactly one** record, so `per_ch[c]` is 0 or 1 — 1 where that element crossed the threshold inside its ToF deadline, 0 where it did not. This replaces the old `c*8 … c*8+7` slot ownership, which indexed up to eight short envelopes per channel held in RAM at once. Trips suppressed during the pre-trigger fill are counted in `early`.

---

## I²C command protocol (I2CB slave, address 0x21)

| Write bytes            | Function                                             |
|------------------------|------------------------------------------------------|
| `[0x01][idL][idH]`     | **FIRE** — 8 serial shots, tag every envelope with this ID |
| `[0x02][n]`            | Set burst cycles, clamped to 5..10                   |
| `[0x03]`               | Select **STATUS** stream → read 2 bytes              |
| `[0x05]`               | Select **TAPS** stream → read 10 bytes               |
| `[0x06][idL][idH]`     | **DEPRECATED no-op**, republishes SUMMARY. The sweep saves itself. |
| `[0x07][sL][sH]`       | Load EEPROM slot *s* into envelope 0                 |
| `[0x09]`               | Select **SUMMARY** stream → read 28 bytes            |
| `[0x0A][k]`            | Select **RECORD INFO** → read 18 bytes (`k` vestigial) |
| `[0x0B][k]`            | Select **RECORD SAMPLES** → read 2048 bytes (`k` vestigial) |
| `[0x0C][tL][tH]`       | Set PPB trip threshold, in ADC counts                |

A plain **read** returns bytes from the currently selected stream. All multi-byte values are little-endian.

> **Breaking change from the parallel-capture firmware.** `0x01` now takes two ID bytes, and `0x04` (8-channel waveform) and `0x08` (A-scan header) are **retired** — neither data shape exists in a single-element build. Both opcodes are rejected and counted as bad commands rather than silently misread. The master's I²C code must be updated to match.

**Summary stream (28 bytes):** `cmd_id(2) status(2) count(2) early(2) timedout(2) missed(2) channels_done(2) per_ch(8×1) sample_period_ns(2) save_first_slot(2) save_count(2)`. `early` and `timedout` occupy the byte positions the retired `dropped` and `truncated` held, so the length and every offset are unchanged — only those two meanings moved.

`save_first_slot` / `save_count` close the save→load round trip: a FIRE saves each channel as it goes, so by the time the sweep ends the master already knows where its records landed and can walk slots `save_first_slot … save_first_slot + save_count - 1` with `0x07` (each index modulo 56, since a sweep can wrap the end of the store). `save_count` is 8 when every element echoed and less when some timed out.

**Info stream (18 bytes):** `cmd_id(2) channel(1) valid(1) t_ns(4) range_cm(2) peak(2) trip_flags(1) pad(1) samples(2) trig_index(2)`. `t_ns` is the arrival time of the **crossing**, which sits at sample `trig_index` — not at sample 0. Sample *i* is at `t_ns + (i - trig_index) * sample_period_ns`, so samples before the crossing carry negative offsets.

Envelope slot `k = channel * 8 + echo`. The summary's `per_ch[c]` says how many echoes channel *c* actually recorded, so channel *c*'s valid envelopes are slots `c*8` through `c*8 + per_ch[c] - 1`.

**Status word bits:**

| Bit    | Flag                | Meaning                                  |
|--------|---------------------|------------------------------------------|
| 0x0001 | `VPP_OK`            | HV rail in tolerance                     |
| 0x0002 | `12V_OK`            | 12 V rail in tolerance                   |
| 0x0004 | `7V_VFD_OK`         | 7 V VFD rail in tolerance                |
| 0x0008 | `5V_PULSE_OK`       | 5 V pulser rail in tolerance             |
| 0x0010 | `5V_VFD_OK`         | 5 V VFD rail in tolerance                |
| 0x0020 | `DATA_VALID`        | Envelope table holds a valid sweep       |
| 0x0040 | `THERMAL_FAULT`     | MAX14808 over-temperature                |
| 0x0080 | `VOLTAGE_FAULT`     | Last sweep blocked by bad rail(s)        |
| 0x0100 | `EEPROM_BUSY`       | Save/load in progress (~0.7 s for save)  |
| 0x0200 | `EEPROM_FAIL`       | Last EEPROM operation failed / no EEPROM |
| 0x0400 | `ACQ_DEGRADED`      | A sample was lost — arrival times suspect |
| 0x0800 | `WD_RESET`          | Last boot was a watchdog reset           |
| 0x1000 | `SWEEP_ABORTED`     | Sweep stopped before channel 7           |

**Master usage notes**

- Commands `0x01`, `0x06`, `0x07` are **queued** (8 deep) and executed as soon as the board returns to idle; they are dropped only on queue overflow. Poll `DATA_VALID` / `EEPROM_BUSY` to sequence operations.
- **`STATUS` and `TAPS` stay readable during a sweep.** The record info and sample streams return `0xFF` while the buffer is being rewritten — eight times per sweep, once per channel. A sweep takes ~1.1 s, and a master that could not read `STATUS` for that long would be unable to distinguish a running sweep from a hung board.
- Every I²C transaction during a sweep costs the board samples (see **The cost of polling**). Polling `STATUS` at a few hertz is free in practice; hammering the bus through a sweep will raise `ACQ_DEGRADED`.
- Unknown and retired command bytes are counted, not acted on.
- Rail tolerance is ±5 % of the tap targets listed below.

---

## Configuration (`ndt_config.h`)

Every policy decision lives in one header, including both channel maps.

| Symbol | Default | Effect |
|--------|---------|--------|
| `PZT_FREQ_HZ` / `BURST_HALF_TICKS` | 100 kHz / 500 | Carrier. 500 SYSCLK ticks is 5.000 µs exactly — no tick alternation needed. |
| `NDT_BURST_CYCLES_MIN/MAX/DEFAULT` | 5 / 10 / 5 | Clamp applied to command `0x02`. 5 cycles = tenv = 50 µs. |
| `NDT_TR_DEADTIME_US` | 5 | Transmit-to-receive dead time; T/R stays open through the ringdown. |
| `SAMPLE_PERIOD_EPWM_TICKS` | 50 | 1.000 µs, 1.00 MSps. See **Timing**. |
| `NDT_TOF_TIMEOUT_MS` | 40 | Time-of-flight deadline per shot, enforced by CPUTimer1 (TCR.TIF polled, no interrupt). Bounds the pre-trigger wait only — once the threshold trips the post half always completes. |
| `NDT_REC_PRE/POST_SAMPLES` | 512 / 512 | Record = 1024 readings (2 KB), crossing at index 512. Must stay a power of two: the capture loop masks the ring index. |
| `NDT_REC_WINDOW` | 1024 | Stored record = 2 KB: 512 pre-trigger + 512 from the crossing. |
| `NDT_REC_PER_CH` | 1 | One record per channel, 8 per sweep. Each is saved to the EEPROM before the next element fires, so RAM holds one record (2 KB) plus the ring (2 KB). |
| `NDT_BLANK_SAMPLES` | 200 | Main-bang blanking → 0.53 m dead zone. |
| `NDT_PPB_TRIP_COUNTS` | 150 | **Needs bench calibration** — see below. |
| `NDT_CP_MPS_SLOW` / `_NOM` | 5290 / 5300 | Slow end sizes the window; nominal converts time to range. |
| `NDT_WD_ENABLED` | 1 | Watchdog, ~209.7 ms, reset mode. |
| `NDT_TRIGGER_SOURCE` | `NDT_TRIG_I2C` | `NDT_TRIG_I2C`, `NDT_TRIG_PERIODIC`, or `NDT_TRIG_BOTH`. |
| `NDT_THERMAL_LATCHED` | 0 | 1 requires a reset to leave the thermal state. |
| `NDT_I2CB_ADDRESS` | 0x21 | Slave address (must match SysConfig). |

### Two things that need confirming on hardware

1. **The receive map is a schematic inference.** In pulse-echo the transmitter *is* the receiver, so `NDT_RX_MAP_INIT` is load-bearing. It was derived from the `tlv1_out1..4` / `tlv2_out1..4` signal names, because the inherited record-row order was grouped by ADC rather than by transducer and so could not settle it. **If a row is wrong the board fires one element and listens on another, producing data that looks entirely plausible and means nothing.** Verify against the schematic; the fix is one row of one table.

2. **The PPB trip threshold is a guess.** The inherited value was ±7 counts — inside the noise floor, which would trip on every sample. 150 is a starting point only. Command `0x0C` sets it at run time so the real floor can be found without a rebuild. Thresholds are deliberately in **counts**, not millivolts: `ADC_setVREF` selects an *external* reference, so full scale is the board's VREFHI rather than the 3300 mV `MV_TO_COUNTS` assumes.

---

## Timing

SYSCLK = 100 MHz. On the F28002x, **EPWMCLK = SYSCLK = 100 MHz** — the device has no `PERCLKDIVSEL` ePWM divider at all, no `SysCtl_setEPWMClockDivider()`, and no divider node in the SysConfig clock tree, so with both ePWM prescalers at /1 all ePWM tick maths is in **10 ns units**.

> **Corrected 2026-10-18.** This section previously claimed EPWMCLK was "hard-fixed at SYSCLK/2 = 50 MHz", i.e. 20 ns units — which is what `epwm.h`'s stale "at reset EPWMCLK is half of SYSCLK" boilerplate says. It is wrong for this part. Measured on a LAUNCHXL-F280025C: **1000.01 ns/sample with TBPRD = 99**, confirmed independently by a 100 kHz carrier plotting at 10 samples per cycle. Because `EPWMCLK_TICK_NS` read 20, this project ran `TBPRD = 49` and actually sampled at **500 ns**, while every range figure derived from `SAMPLE_PERIOD_NS` assumed 1 µs — a factor of two. `SAMPLE_PERIOD_EPWM_TICKS` is now 100.
>
> The ADC prescaler is **not** part of that error — `ADC_CLK_DIV_8_0` is correct. Per datasheet SPRSP45C Table 6-14, tEOC is tabulated per prescaler in SYSCLK cycles and is *not* a flat 10.5 ADCCLK: at ratio 8 it is 10.1 ADCCLK = **81 SYSCLK = 810 ns**. With tSH = (ACQPS+1) = 17 SYSCLK = 170 ns that is 980 ns of the 1000 ns slot — it fits, leaving 190 ns of slot for S+H against a 75 ns datasheet minimum. On 2026-10-18 this was briefly "corrected" to `/4` on the false premise that 10.5 ADCCLK applies at every prescaler (which would have made it 840 ns and the total 1010 ns); that change was reverted the same day. Do not repeat it.

| Item              | Value                                                      |
|-------------------|------------------------------------------------------------|
| Burst frequency   | **100.000 kHz** exactly (500 SYSCLK ticks per half-cycle)  |
| Burst length      | 5–10 cycles (default 5 → tenv = 50 µs), cmd `0x02`         |
| T/R dead time     | **5 µs** after the burst, before the switch closes         |
| ADCCLK            | SYSCLK/8 = 12.5 MHz (prescale ratio 8)                     |
| ADC per sample    | tSH = (ACQPS+1) = 17 SYSCLK = **170 ns**; tEOC = **810 ns** = 81 SYSCLK; total **980 ns** of the 1000 ns slot |
| Sample pacer      | ePWM1 SOCA every 100 EPWMCLK ticks (TBPRD = 99) = **1.000 µs**           |
| Sample rate       | **1.00 MSps** on the single active channel                 |
| ADC sample budget | 160 + 810 = 970 ns < 1000 ns ✓ (30 ns slack)               |
| Capture loop cost | **~41 cycles** of 100 steady-state, ~62 worst case         |
| Listen window     | 40 ms time-of-flight deadline (CPUTimer1) → 106 m one-way    |
| Range resolution  | 1 sample = **2.65 mm**                                     |
| Dead zone         | 200 µs blanking = **0.53 m**                               |
| Sweep duration    | 8 × (0.5 ms settle + 55 µs pulse+dead + ≤40 ms listen + ~97 ms save) ≈ **1.1 s** |
| Timestamp base    | CPU Timer 0, free-running, 10 ns/tick                      |
| Millisecond tick  | Polled off CPU Timer 0 — no ISR, so nothing steals a sample |
| ToF deadline      | CPU Timer 1, 40 ms, interrupt disabled, TCR.TIF polled      |

**Why 1.000 µs and not the 980 ns floor.** At `ADC_CLK_DIV_8_0` one sample costs tSH 170 ns + tEOC 810 ns = **980 ns** (SPRSP45C Table 6-14, ratio 8). At 10 ns ticks that is 98 ticks, so 98 is the true floor. 100 ticks is chosen because it makes every figure in the spec an integer — 1 sample = 1 µs, tenv = 50 samples, the record = 1024 µs — and because ePWM and ADC are both clocked from SYSCLK, so the 20 ns of margin is deterministic rather than statistical. If samples are ever being dropped, raise `SAMPLE_PERIOD_EPWM_TICKS` to 120 (1.2 µs); that costs rate, not range.

> Previously this paragraph reasoned from a "970 ns floor" and concluded 50 ticks. The floor was nearly right (970 vs 980 — it used ACQPS rather than ACQPS+1 for tSH) but the tick size was not: 50 ticks at 10 ns is 500 ns, not 1 µs, which is the two-times error above.

**Why the deadline is 40 ms.** 2 × 100 m / 5290 m/s = 37.807 ms at the slow end of cp, so 40 ms covers 105.8 m at 5290 and 106.0 m at 5300 — comfortably past the 100 m requirement, following the "slower velocity sizes the window so range is never short" convention.

It is enforced as **wall-clock time on CPUTimer1**, not as a sample count. A sample count is a duration only at one particular sample rate, and this project has already been wrong about its own rate once (see the correction above); a timer stays right whatever `TBPRD` ends up being. The timer runs with its interrupt disabled and the capture loop polls `TCR.TIF`, so the deadline itself cannot cost the very sample it is waiting for.

**The pre-trigger half costs minimum range.** The ring must bank 512 samples before a crossing is honoured, so the first 512 µs after the burst is blind: **no echo nearer than ~1.36 m one-way can be recorded.** Such trips are counted as `early` in the sweep result rather than silently discarded, so a collar whose echoes all arrive inside the blind zone is distinguishable from a dead board. `NDT_BLANK_SAMPLES` (200) is subsumed by this and is now documentation only.

### The capture loop's cycle budget

This project is compiled **`-Ooff`**, which makes the 100-cycle-per-sample budget a real constraint rather than a formality. `ndt_captureWindow()` was therefore checked by disassembling the actual generated code, not by estimating:

- It lives in `.TI.ramfunc`, so instruction fetches pay no flash wait states.
- **No calls remain inside it** — every driverlib helper in the hot path was replaced by a direct `HWREGH` access on an address hoisted out of the loop.
- The watchdog service is **open-coded** (`NDT_WD_KICK`). `SysCtl_serviceWatchdog()` is a `static inline`, but at `-Ooff` the compiler emits it as an `LCR` to a flash-resident copy — roughly 90 cycles once wait states are paid, which would have cost the sample right after every trip, i.e. exactly the start of the echo.
- Nothing is computed inside the loop that can be computed after the window closes. Peak amplitudes, arrival times and ranges are all derived afterwards, so a burst of work inside one 1 µs slot cannot cost the sample after it.

Measured paths: **41 cycles** steady-state (record filling, no trip), **~62 cycles** on the record-close path including the inline watchdog kick. Add a few cycles for peripheral-frame wait states on the four register accesses and there is still roughly 40 % headroom.

If the loop is ever extended, re-check it the same way:

```
cl2000 ... -Ooff --skip_assembler --asm_directory=. ndt_acq.c
# then confirm no LCR/CALL appears between ||ndt_captureWindow||: and the next label
```

---

## Watchdog

`Device_init()` disables the watchdog; `NDT_wdInit()` re-enables it last in `NDT_initAll()`, after the EEPROM probe and the AFE/pulser settles (which block for tens of milliseconds).

```
WDCLK   = INTOSC1 (10 MHz) / PREDIV_512 / PRESCALE_16 = 1220.7 Hz
timeout = 256 WDCLK periods = 209.7 ms      mode = reset
```

Serviced at:

- the **top of every `ndt_sm_step()`** — covers idle, between shots, and all fault states;
- **FIRE start**, before anything long-running;
- **each PPB envelope open and each envelope close**, inside the capture loop (open-coded, see above);
- **each EEPROM page write** (a 64-envelope save runs ~0.7 s, far longer than the timeout) and each directory-scan read.

Deliberately **not** serviced on every sample, so a capture loop that stops making progress — or a wedged main loop — still resets the device. Worst case between services is one silent listen window — the full ToF deadline, since the loop's in-window services never run — plus the post half and HV settle: 40 + 0.512 + 0.5 = ~41 ms, a 5.1× margin. **Any increase to `NDT_TOF_TIMEOUT_MS` must be checked against this.** The ~97 ms per-channel EEPROM save is longer but services the watchdog once per page.

At boot `SysCtl_getResetCause()` is read; a watchdog reset latches `STATUS_WD_RESET`, so the master learns the board rebooted mid-sweep instead of just seeing a sweep that never produced data.

---

## Memory

The F28002x has **24 KB SRAM total**. Measured from the map file after the ring/record rework:

| Section | Contents | Words |
|---------|----------|-------|
| `.bss` → RAMLS4567 | `g_record` (1024) | 1024 |
| | `g_window` ring (1024) | 1024 |
| | `ndt_store` page staging buffer (one page) | 256 |
| | everything else | ~586 |
| | **total** | **2890 / 8192** |
| `.TI.ramfunc` → RAMM0 | capture loop, burst, flash API | **535 / 728** |
| `.stack` → RAMM1 | | 512 |
| RAMGS0 | **unused** — the DMA ring is gone | **0 / 2040** |

- Removing the DMA freed RAMGS0 entirely. It was the only RAM the DMA could reach (TRM 3.11 makes M0/M1 and the LSx banks CPU-dedicated), which is why the ring had to live there; a CPU-polled capture has no such constraint. The `ramgs0` output section in the linker file is now unallocated and harmless.
- `ndt_store`'s 232-word page staging buffer is a **static, not a local** — `uint8_t` is a 16-bit container on C28x and `.stack` is only 0x200. The module is single-context by contract.
- `ndt_captureWindow` and `NDT_burst` are placed in `.TI.ramfunc`.

### Build configuration

The build config is named **`CPU1_RAM`, but `28002x_generic_ram_lnk.cmd` is a flash memory map** — `.text` alone is far larger than the SRAM left after the ring and record buffers. The compiler therefore **must** define `_FLASH`, which is what makes `Device_init()` copy `.TI.ramfunc` from flash to RAMM0 and configure flash wait-states. Without it the capture loop and the tone burst execute uninitialised RAM. (`--define=RAM` is also present but gates nothing; it is a leftover.)

---

## Hardware reference

### Transmit / receive channel map

In pulse-echo these two tables describe the same transducer from both ends, and they must agree. See the warning above.

| ch | Pulser | DINP | DINN | Signal | ADC | Input |
|----|--------|------|------|--------|-----|-------|
| 0 | CH1 | GPIO6  | GPIO14 | tlv1_out1 | ADCA | ADCIN6  |
| 1 | CH2 | GPIO15 | GPIO34 | tlv1_out2 | ADCC | ADCIN6  |
| 2 | CH3 | GPIO10 | GPIO9  | tlv1_out3 | ADCA | ADCIN3  |
| 3 | CH4 | GPIO5  | GPIO45 | tlv1_out4 | ADCA | ADCIN2  |
| 4 | CH5 | GPIO1  | GPIO0  | tlv2_out1 | ADCA | ADCIN9  |
| 5 | CH6 | GPIO40 | GPIO23 | tlv2_out2 | ADCC | ADCIN14 |
| 6 | CH7 | GPIO41 | GPIO22 | tlv2_out3 | ADCC | ADCIN11 |
| 7 | CH8 | GPIO7  | GPIO44 | tlv2_out4 | ADCC | ADCIN10 |

Only one SOC is enabled per ADC for RF (SOC0, retargeted per shot by `NDT_rxSelect`), with PPB1 watching it. SysConfig muxes every analog pin (`useCase = ALL`), which is what makes run-time retargeting possible. ADCA ADCIN2/3/9 share package pins with ADCC C9/C5/C8 — harmless, because exactly one ADC is ever converting.

ADCINT1 is enabled on both ADCs in **continuous mode**: it is not routed to the PIE, it exists purely as the "conversion complete" flag the capture loop polls, and continuous mode is what makes the flag set on every EOC regardless of whether the previous one was cleared in time. `ADCINTOVF` on the same interrupt is the lost-sample detector.

### Voltage taps (`g_voltBuf`, ADCA SOC4–8, software-triggered, 640 ns window)

| Index | Tap           | ADC input | Target   |
|-------|---------------|-----------|----------|
| 0     | vpp_tap       | ADCIN12   | 2.912 V  |
| 1     | 12V_tap       | ADCIN5    | 1.714 V  |
| 2     | 7v_vfd_tap    | ADCIN1    | 1.750 V  |
| 3     | 5v_pulse_tap  | ADCIN11   | 1.250 V  |
| 4     | 5v_vfd_tap    | ADCIN0    | 1.250 V  |

ADCINT2 is enabled with EOC8 as its source, which is what `NDT_checkSupplies()` polls.

### Key control pins (schematic rev-A, 80QFP)

| Function      | GPIO   | Pin | Function      | GPIO   | Pin |
|---------------|--------|-----|---------------|--------|-----|
| Analog_EN     | GPIO17 | 40  | MODE0         | GPIO39 | 56  |
| Pulser_EN     | GPIO25 | 42  | MODE1         | GPIO42 | 57  |
| THP (fault)   | GPIO13 | 35  | EEPROM_WC     | GPIO33 | 38  |
| MCU LED       | GPIO16 | 39  | I2CB SDA/SCL  | GPIO2/3 | 61/60 |
| EEPROM I2CA   | SDA GPIO26 (43), SCL GPIO27 (44) |||||

The MAX14808 CC pins are hard-wired for 2 A on the PCB; MODE0=1 / MODE1=0 selects octal three-level mode.

> `max14808_set_mode()` writes only the MODE pins — it does **not** reset DINP/DINN, and `max14808_enter_receive_mode()` leaves all sixteen drive pins high (clamp + damp). `NDT_burst()` therefore drives everything low before its first edge, so each shot's first half-cycle starts from a known state. That first edge is what every recorded arrival time is referenced to, and it is also what the 5 µs dead time measures from.

---

## Record storage (EEPROM)

**One record, nine pages.** 2048 bytes of samples plus 32 bytes of metadata need nine 256-byte M24M01E pages: page 0 metadata, pages 1–8 samples. That gives 2304-byte slots and **56 slots** in the 128 KB part — exactly seven eight-channel sweeps, so a sweep never straddles the end of the ring. The metadata page is written **last**, so a save torn by a reset leaves a slot the directory scan still reads as blank.

```
┌ slot k, base = k * 256 ──────────────────────────────────────────────┐
│ [ 0.. 31] magic, cmd_id, channel, t_ns, range, peak, seq, checksum   │
│ [32..231] 100 samples, little-endian uint16                          │
└──────────────────────────────────────────────────────────────────────┘
```

Slots are written as a ring in sequence order, oldest evicted first. The write cursor and next sequence number are recovered by a directory scan in `ndt_store_init()` — 512 reads of 32 bytes, roughly a third of a second at 400 kHz, paid once at boot rather than on every save. There is deliberately no on-chip superblock holding the cursor: a torn superblock write would lose the whole store's ordering, and the scan cannot.

A missing or failing EEPROM is non-fatal: `EEPROM_FAIL` is set at boot and sweeps continue to work; only storage is unavailable.

---

## Fault handling

- **Thermal fault** (`THP` low, active-low open-drain): HV disabled, pulser outputs disabled, LED blinks at `NDT_THERMAL_BLINK_MS`. Checked **between shots** as well as in idle, so a sweep aborts part-way rather than continuing to drive an over-temperature pulser; `SWEEP_ABORTED` reports it. The blink is timer-driven, so the main loop keeps draining commands while the fault is active.
- **Voltage fault**: sweep is blocked, `VOLTAGE_FAULT` set, board returns to idle. The master may retry `0x01` once rails recover.
- **Lost sample**: `ACQ_DEGRADED` set and `missed` incremented. An interrupt — in practice the I2CB ISR — held the CPU while a conversion completed, so a sample was dropped and every arrival time after it in that shot is shifted. Detected by the ADC's own `ADCINTOVF`, checked once per shot.
- **EEPROM missing/failed**: non-fatal, as above.

---

## Source files

| File | Layer | Contents |
|------|-------|----------|
| `ndt_config.h` | policy | Every tunable: timing, geometry, both channel maps, watchdog, thresholds, trigger source, fault behaviour |
| `ndt_sm.c/h` | policy | State machine, event queue, per-channel sweep stepping |
| `main.c` | board | Hook table and `main()` — nothing else |
| `ndt_init.c/h` | board | Peripheral bring-up, shared state, per-channel tone burst, RX retargeting, watchdog |
| `ndt_acq.c/h` | board | CPU-polled capture loop, PPB-gated envelope recording |
| `ndt_i2cb.c/h` | interface | I2CB slave protocol and ISR; posts events, serves streams |
| `ndt_store.c/h` | record | One-envelope-per-page format: magic, sequence, ring cursor, checksum, stream serialisation |
| `m24m01e.c/h` | chip | M24M01E EEPROM driver — addressing, paging, ACK polling, feature registers |
| `i2ca_eeprom.c/h` | transport | `m24m01e_io_t` callbacks bound to F280025 I2CA, polled, timeout-bounded |
| `max14808.c/h` | driver | MAX14808 octal pulser: mode, current, T/R switching |
| `board.c/h` | platform | SysConfig-generated peripheral init (`ndt_board.syscfg` — edit via SysConfig only) |
