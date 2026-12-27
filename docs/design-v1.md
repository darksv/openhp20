# OpenHP20 v1.0 — Engineering & UX Design Specification

Unified architecture for **OpenHP20 v1.0** synthesized from thermal/SMT control, embedded functional safety, and 2-button industrial UX reviews. Hardware facts live in [hardware.md](hardware.md) and [protocol.md](protocol.md). This file is the **single source of truth** for v1.0 behaviour.

**[Δ]** marks a rule that differs from, or adds to, the decision agreed in the plan review, with the reason next to it.

**Evidence levels:**

| Level | Covers |
| :--- | :--- |
| Measured on hardware | Clock, LCD, buttons, USB, fan, buzzer, RGB, NV flash, WDT counter, ADC channels at rest, heater outputs in the OFF state only |
| Read from the stock V1.8 binary | Heater pin polarity (`PA6`, `PB8`, `PC15`), pre-heat check, `CH2`/`CH4` thresholds, thermocouple LUT |
| From the user manual | 20–32 V DC input, 28 V max on USB-C, heating times per supply |
| Assumed until measured | Heater resistance, pin states in reset and bootloader, thermal cutoff, plate-to-pad ΔT, `CH2` current scale, all PID gains |

**Design Goals:**
- Zero fluff: no boot animations (`< 250 ms` to `HOME`), English-only UI, flat settings (zero nested menus).
- Full feature parity with stock HP20 (`HEAT`, `REFLOW`, 4 `REPAIR` presets, full settings & protections) while fixing lead-free `SAC305` reflow and clunky navigation.
- Single-fault safety mindset: impossible accidental heater start, 1-action instant emergency STOP, RX pin disconnected on Bluetooth, power-loss-safe NV flash.

### Stock `V1.8` vs. OpenHP20 v1.0 (Evidence from Decompilation)

| Area | Stock `V1.8` (Verified in Binary) | **OpenHP20 v1.0** |
| :--- | :--- | :--- |
| **Hardware Watchdog** | **None (`0` references to `M4_WDT` / `M4_SWDT`)** — a hang while heating leaves the heater ON indefinitely | **Hardware `M4_WDT` (`2.68 s`)**, fed once per `20 ms` loop (kept fed in `FaultLatched` so latches stay visible) |
| **Runaway / Open-TC** | No thermal runaway, no detached/open thermocouple detection, no welded-MOSFET check | All stock interlocks **+** energy-normalized runaway (`> 3 °C`), open/glitch TC, boot & runtime off-state `CH2` check |
| **PID & Honest Readout** | Simple **PI (`Kd = 0`) in raw `%` PWM**; `FUN_00025d10` cosmetically clamps displayed temp to setpoint for up to `+8 °C` overshoot | **Power-domain PID (Watts)** + physical feed-forward + derivative-on-measurement + **100% honest readout** |
| **Reflow (`SAC305`)** | Rigid wall-clock timers (`Up/Keep/Weld/Cool`), no ramp-rate ceiling, no FR-4 ΔT compensation, no TAL tracking | Piecewise-linear `T(t)` (`<= 3 °C/s`), power-gated ramp pacing, pre-start feasibility check, dual TAL & `tal_max` abort |
| **Bluetooth** | Bidirectional, unauthenticated BLE control (remote phone can start heating) | Default **radio OFF** (`AT+SBSW0`/`AT+SSSW0`); optional **RO TELEMETRY** with `PB5` RX physically disconnected |
| **Runtime USB** | **None (`0` references to `USBFS`)** — USB only works in bootloader | Native `/dev/openhp20`: `25 Hz` CSV telemetry + hands-free flashing (`< 50 °C` guard) |
| **NV Flash Storage** | Erases entire 8 KB Sector `0x7C000` on every config save | Unified 64-byte **A/B ping-pong log** across Sectors 61–62 with CRC-32, two-phase commit & atomic header swap |

---

## 1. System Architecture & Loop Cadence

| Cadence | Subsystem | Responsibilities |
| ---: | :--- | :--- |
| **1 kHz** (`1 ms`, `SysTick`) | `buttons`, `buzzer` | 20 ms saturating debounce (`PC13`, `PH2`), hold timers, **STOP cutoff (4.4)**, monotonic `millis()`, non-blocking piezo tone shutoff. |
| **50 Hz** (`20 ms`, base loop) | `adc`, `safety`, `gestures`, `usb`/`bt`, `wdt` | Burst-averaged `ADC1` read (`CH0..CH4`), `SafetySupervisor::step()`, `GestureDetector::update()`, USB CDC-ACM + TX-only BT drain, **single-point `wdt::feed()`** once the loop has completed a full safety pass (see 4.3). |
| **25 Hz** (`40 ms`, every 2nd tick) | `pid`, `reflow`, `repair`, `fan` | Power-domain PID + feed-forward, piecewise-linear `T(t)` profile / repair timer advance, active fan arbitration, `Heater::set_power_permille()` via `SafetySupervisor`. |
| **10 Hz** (`100 ms`, or immediate on gesture/arm/fault) | `ui`, `rgb`, `ch224q` | Opaque dirty-region LCD updates (`320×172`), drawn in slices within a time budget (1.1), WS2812B LED animation, `1 Hz` `CH224Q` PD contract polling. |

### 1.1 Loop Timing
- LCD SPI is blocking at 25 MHz: at least 35 ms for a full screen and about 16 ms for the 278×92 graph. Drawing is therefore split into slices that never push the base loop past 20 ms. DMA2 CH3 (as in stock) is the later target.
- PID uses the real elapsed time from `millis()`, clamped to `20..=100 ms`. A longer gap skips one derivative update.
- USB output goes through a non-blocking ring buffer that drops the oldest frames. No I/O path feeds the watchdog.
- `flashtest` is removed from production firmware. `dumpboot` is refused unless the heater is disarmed and the plate is `< 50 °C`.

---

## 2. Operating Modes & Thermal Physics

### 2.1 Why Stock HP20 Struggles with Lead-Free (`SAC305`)
A 1.6 mm FR-4 PCB on a bottom-heated plate is cooler at the top pads than the plate. The working assumption is **10–16 °C**, to be replaced by external thermocouple measurements. OpenHP20 uses **plate-compensated peak targets**, **progress-gated ramp pacing** ($T_{\text{sp}}$ advances only while $T_{\text{sp}} - T_{\text{plate}} \le 8.0\ ^\circ\text{C}$), and **dual TAL tracking** (plate TAL + estimated joint TAL).

**Plant model [Δ].** Fitted to the heating-time table in the user manual (13 points, about 5% RMS error). It replaces the earlier 120 J/K estimate:

- $C_{\text{th}} \approx 85$ J/K bare. A loaded plate is modelled as 125 and 165 J/K.
- $P_{\text{loss}}(T) = 1.5 \cdot [\,0.14(T - T_{\text{amb}}) + 2.6\times10^{-10}(T_K^4 - T_{\text{amb},K}^4)\,]$: about 60 W at 217 °C, 74 W at 252 °C, 97 W at 300 °C, 124 W at 350 °C.

Simulated with an ideal controller, 1.5 °C/s cooling, and the PD power budgets from 3.1:

| Supply | Budget | Plateau | SAC305 (252 °C) | Sn63/Pb37 (220 °C) | Sn42/Bi58 (172 °C) |
| :--- | ---: | ---: | :--- | :--- | :--- |
| 65 W | 58 W | ~212 °C | never reaches liquidus | cut by `tal_max` | cut by `tal_max` (165 °C bare) |
| 100 W | 91 W | ~288 °C | cut by `tal_max` (250 °C bare, 236–241 °C loaded) | bare plate only | up to 125 J/K |
| 140 W | 129 W | ~358 °C | OK | OK | OK |
| 200 W DC | 200 W | above range | OK | OK | OK |

### 2.2 Reflow Profile Model (`REFLOW`)
States: `Idle -> Preheat -> Soak -> ReflowRamp -> PeakDwell -> Cooldown -> Complete` (plus `ReflowAborted` / `Fault`).

- **Warm-start:** Initializes $T_{\text{sp}} = \max(T_{\text{plate}}, 25.0\ ^\circ\text{C})$; jumps straight to `Soak` if already above `preheat_end`.
- **Slope ceiling:** Clamped to $\le 3.0\ ^\circ\text{C/s}$ (IPC J-STD-020 thermal shock limit).
- **TAL ceiling (`tal_max_s`):** Forces transition to `Cooldown` even during `ReflowRamp`/`PeakDwell` so a weak PSU never bakes a PCB above liquidus. The run then ends as `ReflowAborted`, never `Complete`.

| Parameter | **SAC305 (Lead-Free)** | **Sn63/Pb37 (Leaded)** | **Sn42/Bi58 (Low-Temp)** | `CUSTOM` Editable Bounds |
| :--- | ---: | ---: | ---: | :--- |
| Alloy Liquidus | **217 °C** | **183 °C** | **138 °C** | `100..=260 °C` (step `1 °C`, `<= peak - 15 °C`) |
| Preheat End | **150 °C** | **130 °C** | **95 °C** | `60..=200 °C` (step `5 °C`, `< soak_end`) |
| Preheat Max Ramp | **2.0 °C/s** | **2.0 °C/s** | **1.5 °C/s** | `0.5..=3.0 °C/s` (step `0.1 °C/s`) |
| Soak End | **185 °C** | **160 °C** | **120 °C** | `80..=240 °C` (step `5 °C`, `>= preheat_end`) |
| Soak Duration | **75 s** | **65 s** | **60 s** | `10..=180 s` (step `5 s`) |
| Reflow Max Ramp | **2.0 °C/s** | **2.0 °C/s** | **1.5 °C/s** | `0.5..=3.0 °C/s` (step `0.1 °C/s`) |
| Plate Peak Target | **252 °C** *(~240 °C joint)* | **220 °C** *(~210 °C joint)* | **172 °C** *(~162 °C joint)* | `120..=300 °C` (step `1 °C`, `>= soak + 10 °C`) |
| Peak Dwell | **20 s** | **20 s** | **25 s** | `5..=60 s` (step `5 s`) |
| Hard Max Plate TAL | **115 s** | **105 s** | **110 s** | `30..=180 s` (step `5 s`, `tal_max` invariant below) |

- **`CUSTOM` invariant:** `tal_max >= (peak - liquidus)/reflow_rate + dwell + (peak - liquidus)/2.0 + 15 s`, where `reflow_rate` is the smaller of the configured ramp and the ramp the supply can sustain.
- **Peak values are provisional.** They are approved only after external measurement on the plate and on a PCB pad.

**Feasibility check:**
1. Before start, simulate the profile for a bare plate with the current power budget. If even that fails, refuse to start and show the missing power.
2. At the end of `Preheat`, estimate the real $C_{\text{th}}$ from energy and temperature rise, then simulate the rest. If it fails, abort while the board is still below liquidus.

**[Δ] Below 100 W all default profiles are refused.** The plan was to offer Sn42/Bi58 on 65 W, but the model has `tal_max` cutting it off even on a bare plate. Stock also disables reflow below 100 W ("Power low"). SAC305 on 100 W is refused too.

### 2.3 Constant Temperature (`HEAT`)
- Range `40..=350 °C` (`104..=662 °F`), configurable step (`1 / 5 / 10 °C`), configurable heating timeout (`Off` or `1..=60 min`, default `15 min`).
- Toggleable **Normal** (large hero readout) and **Curve** (live rolling `278`-column plot @ 1 Hz) views.

### 2.4 Timed Rework Presets (`REPAIR`)
Countdown starts **once `T_plate >= target - 3.0 °C`**, chimes at `0:10` and `0:00`, then enters active `Cooldown`. All 4 presets are user-editable (`50..=300 °C`, `0:30..=30:00`) and persisted in NV Flash.

| Preset | Typical Use | Default Temp | Default Timer | Max Ramp |
| :--- | :--- | ---: | ---: | ---: |
| **Debonding** | Screen/adhesive removal (raise to `~160 °C` for BGA underfill) | **100 °C** | **2:00** | `2.0 °C/s` |
| **Delamination** | Display/OCA separation (raise to `~190 °C` for dual-layer boards) | **80 °C** | **2:00** | `2.0 °C/s` |
| **Lamination** | Display/OCA re-bonding (raise to `~185 °C` for dual-layer boards) | **80 °C** | **2:00** | `1.5 °C/s` |
| **Reballing** | BGA solder ball reflow (`SAC305`; dial to `220 °C` for `SnPb`) | **255 °C** | **2:00** | `2.5 °C/s` |

Defaults match stock HP20's conservative display-safe temperatures (`100 / 80 / 80 °C`) so users coming from stock cannot accidentally overheat a phone display; all 4 presets are editable (`50..=300 °C`, `0:30..=30:00`) and persisted in NV flash.

---

## 3. Power-Domain PID, PD Derating & Active Fan Policy

### 3.1 Power-Domain PID + Physical Feed-Forward (`dt = 40 ms`, `f32` Cortex-M4F FPU)
Running control in **Watts (`u_w`)** eliminates the ~8× gain swing across supply voltages:
- **Feed-forward** (about 67% of the fitted losses) **[Δ]:** the `95.0` ramp term is above the fitted 85 J/K, so it over-drives ramps. Start at `68.0` (80%) and retune on hardware:
  $$P_{\text{ff}} = 0.14(T_{\text{sp}} - T_{\text{amb}}) + 2.6\times 10^{-10}\!\left((T_{\text{sp}}+273.15)^4 - (T_{\text{amb}}+273.15)^4\right) + 68.0\,\max(0, \dot{T}_{\text{sp}})$$
- **PID (`Kp = 14.0 W/°C`, `Ki = 0.85 W/(°C·s)`, `Kd = 22.0 W·s/°C`):**
  - Derivative-on-measurement with 1st-order LPF ($\tau_d = 0.40\text{ s}$, clamped `±60 W`) — zero setpoint kick. Overshoot target `< 2 °C`, to be shown on hardware.
  - Back-calculation anti-windup ($K_b = 0.80\text{ s}^{-1}$).
- **Dynamic Power Cap (`P_cap`) & PWM Mapping:**
  - **USB-PD:** $I_{\text{lim}} = 0.95 \cdot I_{\text{PD}}$, $P_{\text{pd}} = \max(0, V_{\text{in}} \cdot I_{\text{lim}} - 4.0\text{ W})$. The maximum is 28 V × 5 A = 140 W.
  - **DC (`CH224Q == None`):** no PD limit, so $P_{\text{cap}} = \min(200\text{ W}, P_{\text{user}}, V_{\text{in}} \cdot 10\text{ A}, V_{\text{in}}^2/R_{\text{est}})$. **[Δ]** `P_user` defaults to 140 W on DC, as in stock, because the firmware cannot know the rating of a DC supply. 200 W is an explicit user choice.
  - `None` must persist for 3 polls and the input must be `>= 15 V` before it counts as DC. A single I2C error keeps the previous PD limit.
  - Soft foldback in the window `min_v .. min_v + 0.5 V`, or on `> 1.2 V` load droop.
  - Slowly adapts $R_{\text{est}} \in [1.6, 2.8]\ \Omega$ from `ADC1 CH2` when $d \ge 0.25$; converts $u_k / (V_{\text{in}}^2 / R_{\text{est}})$ into active-LOW `M4_TMRA4 CH3` duty (`0..=980‰`).

### 3.2 Cooling Fan Arbitration (`PA5` PWM + `PA9` Rail)
- Minimum non-zero duty `30%`, with **`500 ms` `100%` kickstart pulse** on `0% -> >0%`.
- **Priority 1 (Chassis safety, always active):** `NtcFault` or `T_ntc >= 50 °C` → `100%`. Proactive linear ramp `35% @ 38 °C -> 100% @ 48 °C` (off `<= 36 °C`).
- **Priority 2 (Active heating):** `0%` while `T_ntc < 38 °C` (except optional `60%` step-down assist in `HEAT`/`REPAIR` if `T_plate > T_sp + 15 °C`).
- **Priority 3 (Reflow `Cooldown`):** `50%` while `T_plate > liquidus - 10 °C` (or first `5 s`), then `100%` down to `50 °C`, throttling back to `50%` if `dT/dt < -4.5 °C/s` (IPC `-6 °C/s` limit).
- **Pre-arm test:** a short 100% spin with a `CH4` check before every arming. Spin time and threshold versus `Vin` are measured in Stages 3 and 5, because stock waits about 3 s before checking.
- **Priority 4 (Post-heat safe-touch, also after a reset onto a hot plate):** `>= 80 °C` → `100%`; `50..80 °C` → `60%`; off at `<= 46 °C` hysteresis.

---

## 4. Functional Safety & Fault Interlocks

### 4.1 Protection Layers

| Pin | OFF | ON |
| :--- | :--- | :--- |
| `PA6` | HIGH | LOW |
| `PB8` (`TMRA4` CH3) | HIGH | LOW (PWM) |
| `PC15` | LOW | HIGH |

1. **Three-pin static cutoff:** every OFF path drives all three pins to OFF, with `PB8` on GPIO func `0` and `CMPAR3 = 0x681`. Readback runs every `20 ms` while disarmed. The pins are **not proven independent**: they may all act on one MOSFET, and none of them helps if that MOSFET is shorted.
2. **Ownership:** `SafetySupervisor` solely owns `Heater`. PID, UI, USB, and BT cannot arm heating. The only exception is the STOP cutoff in the `SysTick` ISR, which can only switch off (4.4).
3. **Pre-heat open/short test:** runs only on a user-initiated start with `vin_mv >= min_voltage_mv`. Stock sequence: `PB8 = 150‰`, `PC15 = HIGH`, `PA6 = LOW`, read `CH2`, then `PC15 = LOW`, `PA6 = HIGH`. Limits scale with `Vin / R_nom`. Stock takes up to 500 reads, so a pulse of `< 1.5 ms` is unproven. Pulse length and limits are set in Stage 3.
4. **Hardware watchdog (`M4_WDT`, 2.68 s):** resets hung firmware. It protects the plate only if the three pins fall to OFF during reset and in the bootloader, which Stage 0 must show.
5. **Panic / `HardFault`:** IRQs off, `PA6=H`, `PB8=H`, `PC15=L`, `CMPAR3=0x681`, fan `100%`, breadcrumbs to `SRAM_RET`, then the watchdog resets the MCU and the hot-start rule (4.3) restarts the fan.

All safety limits use the plate temperature **without** the user `Temp Offset`.

### 4.2 Fault Matrix (`FaultFlags: u16`)

| Bit | Fault | Trigger & Debounce | Policy |
|---:|:---|:---|:---|
| 0 | `HeatingTimeout` | Active timer expired or reflow `> nominal + 180 s` | Latched (button ack -> `Idle`) |
| 1 | `HeaterShort` | Pre-heat `CH2` above the `Vin`-scaled limit (stock: `> 1020`) OR runtime `CH2 >= 4060` (`100 ms`) | Hard Latch, persistent |
| 2 | `HeaterOpen` | Pre-heat `CH2` below the `Vin`-scaled limit (stock: `< 200`) OR runtime `d >= 300‰ && CH2 < 60` (`2.0 s`) | Latched |
| 3 | `FanFault` | `vin >= min_v` & `fan >= 50%` for `> 3.0 s` & `fan_mv < 111 mV` (`1.0 s`) *(skipped on 5 V USB)* | Latched |
| 4 | `NtcFault` | `ntc_raw < 259 || > 3847` (`100 ms`) | Latched while heating / auto-clear in `Idle` |
| 5 | `Undervoltage` | `vin_mv < min_voltage_mv` (default `15.0 V`, range `9.0..=24.0 V`; `200 ms`, fast drop `60 ms`), which locks out 5 V USB. At this default a 15 V supply will trip under load; those users must lower it to about `13.5 V` | Inhibit in `Idle` (+0.5 V hyst) / Latched if mid-heat |
| 6 | `CaseOvertemp` | `T_ntc >= 50.0 °C` (`200 ms`) | Auto-clear inhibit at `<= 45.0 °C` (never auto-heats), fan `100%` |
| 7 | `PlateOvertemp` | `T_plate > 365.0 °C` (`60 ms`, unconditional) OR `> target + 25.0 °C` (`5.0 s`, armed as described in 4.5) | Hard Latch (ack only `<= 340 °C`), fan `100%` |
| 8 | `ThermocoupleFault` | `tc_mv >= 2950 mV` (`60 ms`) OR `\|ΔT\| > 12 °C/40 ms` (`200 ms`) OR drop `> 15 °C/1 s` while `d > 10%` *(note: cold TC `0..10 mV` @ `<34 °C` is valid!)* | Hard Latch, fan `100%` |
| 9 | `ThermalRunaway` | Net energy without a temperature rise (4.5) OR active `T > sp + 18 °C` with `dT/dt > +0.2 °C/s` (`3 s`) OR off-state creep `> +5 °C` after `10 s` off | Hard Latch, fan `100%` |
| 10 | `AdcOrGateFault` | `ADC1` timeout (`40 ms`) OR disarmed `pin_levels() != (High, High, Low)` OR heater current with all pins OFF (`500 ms`, limit from Stage 3) | Hard Latch, persistent (`UNPLUG POWER!`) |
| 11 | `Overvoltage` | `vin_mv > 33.5 V` (`60 ms`). Covers 28 V PD +5% (29.4 V) and the 32 V DC rating | Latched until `<= 32.5 V` + ack |

An underpowered supply is not a fault. If the plate stalls below target for `45 s` at the power cap, `HEAT` shows `POWER LIMITED` and keeps regulating; `REFLOW` ends as `ReflowAborted`.

### 4.3 Latched Faults, Watchdog & Startup
- In `FaultLatched` the heater stays off, the fan runs, and the **watchdog keeps being fed**, even if the ADC is dead. The watchdog resets hung firmware only.
- The latch and panic breadcrumbs go to `SRAM_RET` with a magic word and CRC, because its content is random after power-up.
- **[Δ]** Persistent faults are also written to NV flash. `SRAM_RET` loses power when the user follows `UNPLUG POWER!`, so a RAM-only latch would vanish. The record clears only on user acknowledgement after a passing heater-off current check.
- **[Δ]** Every boot measures `CH2` with all pins OFF before anything can be armed.
- `RSTF0` is read and cleared at boot but is only a hint: the bootloader issues its own software reset before starting the app, so the original cause may be hidden. The breadcrumb is the primary evidence. Stage 4 checks both.
- Plate `>= 50 °C` at boot starts the fan and the `HOT` warning immediately.

### 4.4 STOP in the 1 kHz ISR
- Once debounce completes, the `SysTick` ISR sets `STOP_LATCH`, then drives `PA6 = HIGH` and `PC15 = LOW` through the atomic `POSR`/`PORR` registers. Total delay is the 20 ms debounce (40 ms for `L+R`) plus at most 1 ms.
- **[Δ]** `Heater::set_power_permille()` must check `STOP_LATCH` and write the pins in **one critical section**. Otherwise the ISR can fire between the check and the write, and the main loop switches the heater back on. Only a new arming sequence clears the latch.
- STOP always bypasses `ReleaseGate`. The `L+R` hold that armed the heater does not count as STOP: each button becomes a STOP input once it has been released. Arming requires both buttons to be seen released first, so a stuck button prevents a start.

### 4.5 Armed Conditions for Temperature Faults
- **`PlateOvertemp` relative to target** arms after the plate first reaches the target. Lowering the target suspends it until `T_plate <= target + 5 °C`. **[Δ]** While suspended, the plate must not rise more than `5 °C` above its lowest reading since the change; otherwise it latches. Without this, a stuck-on heater would go unnoticed up to 365 °C.
- **`ThermalRunaway`** integrates `P_net = P_meas - P_loss_hi(T_plate)` with `P_loss_hi = 1.25 × P_loss` (2.1), and latches at `1200 J` (`3500 J` below `38 °C`) without a `+2.0 °C` rise. Each `+2.0 °C` rise resets the sum.
- **[Δ]** It integrates while `T_sp - T_plate > 3 °C`, not `> 8 °C`. Ramp pacing holds that difference at `<= 8 °C`, so with a detached thermocouple the setpoint would stop right at the threshold and the monitor could stay inactive during reflow. At steady state the difference is below 3 °C and `P_net` is negative, so holding 350 °C does not trip it.
- **Known gap:** a sensor that reads plausibly but too low is not detected. Only an independent thermal cutoff covers that.

---

## 5. NV Flash Storage (Sectors 61 & 62)

Config and profile records share **one append-only log that alternates between both sectors (A/B)**. Slots are 64 bytes (`16 × u32`) with IEEE 802.3 **CRC-32** and `commit_magic = 0xA55A_C33C` programmed last, so a torn write is rejected.

- **Slot 0 is the sector header [Δ]:** magic, `schema_ver`, `generation`, CRC-32, `commit_magic`. It is written **after** all live records have been copied. At boot the valid header with the highest generation wins, so a half-finished copy is never selected.
- **Records:** `ConfigRecord` (`"HPCF"`), `ProfileRecord` (`"HPPR"`, one per `profile_id` 0..4: `CUSTOM` + 4 `REPAIR` presets), and `FaultRecord` (`"HPFL"`, 4.3). Each has a monotonic `seq`.
- **`ConfigRecord` fields:** target temp, `min_voltage_mv` (default `15000`), `max_power_w` (PD default `200`, DC default `140`), `max_heat_time_s` (default `900`), `temp_offset_deci_c`, `temp_step_c`, `brightness_pct`, `buzzer_vol`, `sleep_min`, `bt_mode`, `temp_unit`, `active_profile_idx`, `heat_view`.
- **Sector change:** erase the spare sector if it is not blank → copy live records → verify CRC and `commit_magic` → write the header → only then erase the old sector.
- **First start after stock:** neither sector has a valid header, so the first save erases stock settings in both.
- **Write gate:** `!heater.is_armed() && pin_levels() == (High, High, Low) && vin_mv >= 4_500 mV`. One erase blocks interrupts, so erases never happen while a STOP could be needed.

---

## 6. Strictly Read-Only Bluetooth Telemetry (`USART4`, `PB4` TX-Only)

- **RX disconnected:** `PB5` (`USART4_RX`) is configured as analog High-Z (`func 0`) and never muxed to `USART4`. `USART4.CR1` keeps `RE = 0`, `RIE = 0`, `EIE = 0`. Zero RX buffer or command parser exists in firmware.
- **`BT = OFF` (default):** After `300 ms` boot settle, blind-fires `AT+SBSW0\r\n` + `AT+SSSW0\r\n` twice (`50 ms` spacing) @ 115200 bps on `PB4`, then parks `PB4 = HIGH`, disables `USART4`, and gates `FCG1` bit 27.
- **`BT = RO TELEM`:** Sends `AT+SBNOpenHP20\r\n`, `AT+SBSW1\r\n`, `AT+SSSW0\r\n` (BLE Notify only, SPP off) and streams non-blocking `2 Hz` NMEA-style CSV frames (`<= 64 B`):
  ```text
  $HP20,1,<up_s>,<st>,<plate_dC>,<tgt_dC>,<case_dC>,<vin_mV>,<cur_mA>,<duty_pm>,<fan_pct>,<act_hex>,<lat_hex>*<xor>\r\n
  ```
- The same record is sent on USB CDC-ACM (`/dev/openhp20`) at `25 Hz`, in step with the PID.

### 6.1 Telemetry While Heating [Δ]
USB telemetry is not available in the powered tests as planned. With USB-PD the charger occupies the only USB-C port, and the manual forbids connecting DC and USB-C together because it may damage the device. Options for 20 V+ logging, to be chosen in Stage 0:
1. `PB0` debug UART (`USART1_TX`, 115200) through an **isolated** USB-UART adapter. Preferred: 25 Hz fits, with no second power source.
2. Bluetooth `RO TELEM` at 2 Hz. Enough for profiles, too slow for PID tuning.

---

## 7. 2-Button UX & 320×172 IPS UI (IronOS-Inspired, Zero Fluff)

### 7.1 Button Gesture Contract (`L = PC13`, `R = PH2`)
- **Debounce:** `20 ms` (`SysTick` 1 kHz). **Chord skew:** `<= 80 ms`. **ReleaseGate:** `50 ms` both UP after transitions/STOP/wake. It gates navigation and arming only, never STOP.
- **Tap `L`/`R` (`20..350 ms`, on release):** Previous/Next or `-step`/`+step`.
- **Hold `L`/`R` (`450 ms` nav, `400 ms` numeric auto-repeat with 3-tier acceleration `140 -> 70 -> 35 ms`):** Back/Enter on lists, fast scroll on numbers (`HOME` `Hold L 800 ms` = `SLEEP`).
- **Short `L+R` (`40..300 ms`):** Open/Toggle/Cycle focus (`TEMP <-> OPT`).
- **Start Heating (`Hold L+R 900 ms`, Standby screens ONLY):** Live `300..900 ms` `ARMING HEATER...` progress bar; releasing early aborts with zero PWM. No single-button action can ever start heating.
- **Instant Emergency STOP (Leading Edge, zero release wait):**
  - `REFLOW ACTIVE` / `REPAIR ACTIVE`: **ANY button (`L`, `R`, or `L+R`, `20 ms`)** cuts the heater in the ISR (4.4).
  - `HEAT ACTIVE`: **`L+R` (`40 ms`)** cuts the heater in the ISR, leaving single `L`/`R` for live setpoint adjustment. A long hold of either button as an extra STOP is open until the 5 V ergonomics check; it conflicts with hold-to-repeat.
- **Bootloader DFU (`Hold L+R 2500 ms` on `HOME` / `SETTINGS` / `FAULT`):** Yellow `600..2500 ms` countdown → `0x2002_6FFC` mailbox reset. Blocked at `T_plate >= 50 °C` with `COOL PLATE <50C FOR DFU`. **[Δ]** The USB `boot` and `reboot` commands follow the same rule, since they also stop the fan. Holding `R` at power-up always works and cannot be blocked, so recovery stays possible if the sensor fails.

### 7.2 Screens & Flat Settings
- **`HOME`:** Large `28×48` hero plate temp (`fill_solid` per-digit cached), live `SUPPLY / PD MAX / CASE / FAN` card, 4-tile bottom dock (`HEAT`, `REFLOW`, `REPAIR`, `CONFIG`), top bar with `READY` / `▲ HOT` / `● HEATING` badge.
- **`HEAT`:** Normal hero view + Curve rolling plot (`34, 56, 278×92`), target card, power/arming bar.
- **`REFLOW`:** 4-profile selector (`SAC305`, `Sn63Pb37`, `Sn42Bi58`, `CUSTOM`) with mini preview curve, inline `CUSTOM` parameter editor with live curve preview, and full-width `T(t)` run graph with dashed target, liquidus marker, live trace, phase pill, elapsed & TAL timers.
- **`REPAIR`:** 2×2 preset grid (`DEBONDING`, `DELAMINATION`, `LAMINATION`, `REBALLING`) → Ready/Active screen with hero temp, editable temp & countdown timer, progress + PWM bars.
- **`SETTINGS` (13 flat items, 5 visible rows × 24 px, inline amber edit, auto-save to NV on exit):**
  `Temp Unit (C/F)`, `Temp Step (1/5/10)`, `Heat Timeout`, `Max Power (20-200W)`, `Min Voltage (9-24V)`, `Temp Offset`, `Backlight (10-100%)`, `Buzzer Vol`, `Sleep Timer`, `Bluetooth (OFF/RO)`, `FW Upgrade`, `Factory Reset`, `System Info`.
- **`SLEEP` & `FAULT_OVERLAY`:** `SLEEP` dims backlight to `10%` (`25%` + bold orange `▲ CAUTION: HOT PLATE` if `plate >= 50 °C`); `FAULT_OVERLAY` shows full-width red banner, fault name, live cause, plate temp, and recovery instructions.

### 7.3 WS2812B LED & Buzzer Priority Feedback
- **LED (`PA8`):** (1) Safety Fault = 2 Hz red strobe; (2) DFU = magenta; (3) Arming = ramp white→orange; (4) Heating ramp/peak = breathing orange-red; (5) At target/soak = solid amber; (6) Hot plate `>= 50 °C` (incl. `SLEEP`) = slow 0.5 Hz orange pulse; (7) Undervoltage idle = dim yellow; (8) Cool idle = dim teal.
- **Buzzer (`PA15`):** Crisp `2400 Hz` 12 ms taps, rising dual-tone on confirm/heat start, falling dual-tone on back/STOP, 3-tone completion fanfare, and 3× loud `2700 Hz` fault alarm (overrides `Quiet`).

---

## 8. Work Order & Exit Criteria

1. **Stage 0: hardware facts, heater unpowered.**
   - Done in code: `PC15 = LOW` in every OFF path.
   - Trace `PA6`, `PB8`, and `PC15` on the board: which part each one drives, and which external pull resistors exist.
   - Scope all three pins through power-up, reset, watchdog reset, and the bootloader. **Exit:** all three stay OFF throughout. If not, fit pull resistors before Stage 3.
   - Look for a thermal cutoff. If there is none, decide whether to add one before Stage 5.
   - Choose the telemetry path (6.1).
2. **This specification** is the only design document.
3. **Stage 1: `hp20-core` + host tests.**
   - Runaway and overtemperature: 30 min at 350 °C, setpoint 300 → 150 °C, weak supply, thermocouple detached before start / during a paced ramp / at steady state, heater stuck on after a setpoint drop.
   - Flash log: power loss at every word write and during each erase, both sectors torn, foreign stock data.
   - Feasibility per 2.1: 65 W refuses all profiles, 100 W refuses SAC305, 140 W and 200 W complete it at 85, 125, and 165 J/K.
   - STOP during a power update, stuck button, arming hold.
4. **Stage 2: firmware integration at 5 V, heater locked out.** `AdcError::Timeout`, sliced LCD drawing, `bt.rs`, persistent faults, `flashtest` removal. Walk through every screen, check settings across reboots, measure the worst-case loop time and STOP delay on a pin.
5. **Stage 3: heater path at 5 V** (separate build, about 12 W max). Raise `PC15` only here for the first time. Verify polarity, whether each pin alone stops the current, the pre-heat pulse, `CH2` scale, and off-state current.
6. **Stage 4: fault injection at 5 V.** Hung loop, detached thermocouple, reset during PWM, latch survival across a watchdog reset and across unplugging.
7. **Stage 5: 20 V+.** Check the reference sensors against each other and at 0 °C and 100 °C first: MAX31855 resolves 0.25 °C but is only accurate to about ±2 °C, plus probe error. Then calibrate plate and pad, starting at 80 °C, tune the PID, and approve the final profiles.
