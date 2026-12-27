# OpenHP20 v1.0 — Engineering & UX Design Specification

Unified architecture for **OpenHP20 v1.0** synthesized from thermal/SMT control, embedded functional safety, and 2-button industrial UX reviews. Every hardware parameter is grounded in verified HP20 silicon measurements ([hardware.md](hardware.md), [protocol.md](protocol.md)).

**Design Goals:**
- Zero fluff: no boot animations (`< 250 ms` to `HOME`), English-only UI, flat settings (zero nested menus).
- Full feature parity with stock HP20 (`HEAT`, `REFLOW`, 4 `REPAIR` presets, full settings & protections) while fixing lead-free `SAC305` reflow and clunky navigation.
- Single-fault safety mindset: impossible accidental heater start, 1-action instant emergency STOP, hardware RX air-gap on Bluetooth, power-loss-safe NV flash.

---

## 1. System Architecture & Loop Cadence

| Cadence | Subsystem | Responsibilities |
| ---: | :--- | :--- |
| **1 kHz** (`1 ms`, `SysTick`) | `buttons`, `buzzer` | Hardware 20 ms saturating debounce (`PC13`, `PH2`), hold timers, monotonic `millis()`, non-blocking piezo tone shutoff. |
| **50 Hz** (`20 ms`, base loop) | `adc`, `safety`, `gestures`, `usb`/`bt`, `wdt` | Burst-averaged `ADC1` read (`CH0..CH4`), `SafetySupervisor::step()`, `GestureDetector::update()`, USB CDC-ACM + TX-only BT drain, **single-point `wdt::feed()`** only after ADC + safety + disarmed pin readback succeed. |
| **25 Hz** (`40 ms`, every 2nd tick) | `pid`, `reflow`, `repair`, `fan` | Power-domain PID + feed-forward, piecewise-linear `T(t)` profile / repair timer advance, active fan arbitration, `Heater::set_power_permille()` via `SafetySupervisor`. |
| **10 Hz** (`100 ms`, or immediate on gesture/arm/fault) | `ui`, `rgb`, `ch224q` | Opaque zero-flicker dirty-region LCD updates (`320×172`), WS2812B LED animation, `1 Hz` `CH224Q` PD contract polling. |

---

## 2. Operating Modes & Thermal Physics

### 2.1 Why Stock HP20 Struggles with Lead-Free (`SAC305`)
On a bottom-heated conduction hot plate (100×60 mm CNC aluminum, $C_{\text{th}} \approx 120\text{ J/K}$ bare / $180\text{–}260\text{ J/K}$ loaded, $R_{\text{elem}} \approx 2.0\ \Omega$), a 1.6 mm FR-4 PCB has a **10–16 °C plate-to-top-pad $\Delta T$**. Stock HP20 peaks too low/short and uses blind wall-clock stage timers that time out on 65–100 W PD supplies. OpenHP20 uses **plate-compensated peak targets**, **progress-gated ramp pacing** (advances $T_{\text{sp}}$ only while $T_{\text{sp}} - T_{\text{plate}} \le 8.0\ ^\circ\text{C}$), and **dual TAL tracking** (plate TAL + estimated joint TAL at $+10\ ^\circ\text{C}$).

### 2.2 Reflow Profile Model (`REFLOW`)
States: `Idle -> Preheat -> Soak -> ReflowRamp -> PeakDwell -> Cooldown -> Complete` (plus `Aborted` / `Fault`).

- **Warm-start:** Initializes $T_{\text{sp}} = \max(T_{\text{plate}}, 25.0\ ^\circ\text{C})$; jumps straight to `Soak` if already above `preheat_end`.
- **Slope ceiling:** Clamped to $\le 3.0\ ^\circ\text{C/s}$ (IPC J-STD-020 thermal shock limit).
- **TAL ceiling (`tal_max_s`):** Forces transition to `Cooldown` even during `ReflowRamp`/`PeakDwell` so a weak PSU never bakes a PCB above liquidus.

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
| Hard Max Plate TAL | **115 s** | **105 s** | **110 s** | `30..=180 s` (step `5 s`, `>= dwell + 15 s`) |

### 2.3 Constant Temperature (`HEAT`)
- Range `40..=350 °C` (`104..=662 °F`), configurable step (`1 / 5 / 10 °C`), configurable heating timeout (`Off` or `1..=60 min`, default `15 min`).
- Toggleable **Normal** (large hero readout) and **Curve** (live rolling `278`-column plot @ 1 Hz) views.

### 2.4 Timed Rework Presets (`REPAIR`)
Countdown starts **once `T_plate >= target - 3.0 °C`**, chimes at `0:10` and `0:00`, then enters active `Cooldown`. All 4 presets are user-editable (`50..=300 °C`, `0:30..=30:00`) and persisted in NV Flash.

| Preset | Typical Use | Default Temp | Default Timer | Max Ramp |
| :--- | :--- | ---: | ---: | ---: |
| **Debonding** | BGA underfill / glue softening (dial to `85 °C` for OCA/glass) | **160 °C** | **3:00** | `2.0 °C/s` |
| **Delamination** | Dual-layer smartphone logic-board separation | **190 °C** | **2:30** | `2.0 °C/s` |
| **Lamination** | Dual-layer board re-bonding & alignment | **185 °C** | **2:00** | `1.5 °C/s` |
| **Reballing** | BGA solder ball reflow (SAC305; dial to `220 °C` for SnPb) | **255 °C** | **1:30** | `2.5 °C/s` |

---

## 3. Power-Domain PID, PD Derating & Active Fan Policy

### 3.1 Power-Domain PID + Physical Feed-Forward (`dt = 40 ms`, `f32` Cortex-M4F FPU)
Running control in **Watts (`u_w`)** eliminates the ~8× gain swing across `12–28 V` supplies:
- **Feed-forward (~80% nominal plant):**
  $$P_{\text{ff}} = 0.14(T_{\text{sp}} - T_{\text{amb}}) + 2.6\times 10^{-10}\!\left((T_{\text{sp}}+273.15)^4 - (T_{\text{amb}}+273.15)^4\right) + 95.0\,\max(0, \dot{T}_{\text{sp}})$$
- **PID (`Kp = 14.0 W/°C`, `Ki = 0.85 W/(°C·s)`, `Kd = 22.0 W·s/°C`):**
  - Derivative-on-measurement with 1st-order LPF ($\tau_d = 0.40\text{ s}$, clamped `±60 W`) — zero setpoint kick, `< 1.5 °C` overshoot.
  - Back-calculation anti-windup ($K_b = 0.80\text{ s}^{-1}$).
- **Dynamic Power Cap (`P_cap`) & PWM Mapping:**
  - `CH224Q` PD budget: $I_{\text{lim}} = \min(0.95 \cdot I_{\text{PD}}, 10.0\text{ A})$, $P_{\text{pd}} = \max(0, V_{\text{in}} \cdot I_{\text{lim}} - 4.0\text{ W})$.
  - Soft sag foldback within `1.0 V` of `min_voltage_mv` or `> 1.2 V` load droop prevents USB-PD OCP reset loops.
  - Slowly adapts $R_{\text{est}} \in [1.6, 2.8]\ \Omega$ from `ADC1 CH2` when $d \ge 0.25$; converts $u_k / (V_{\text{in}}^2 / R_{\text{est}})$ into active-LOW `M4_TMRA4 CH3` duty (`0..=980‰`).

### 3.2 Cooling Fan Arbitration (`PA5` PWM + `PA9` Rail)
- Minimum non-zero duty `30%`, with **`500 ms` `100%` kickstart pulse** on `0% -> >0%`.
- **Priority 1 (Chassis safety, always active):** `NtcFault` or `T_ntc >= 50 °C` → `100%`. Proactive linear ramp `35% @ 38 °C -> 100% @ 48 °C` (off `<= 36 °C`).
- **Priority 2 (Active heating):** `0%` while `T_ntc < 38 °C` (except optional `60%` step-down assist in `HEAT`/`REPAIR` if `T_plate > T_sp + 15 °C`).
- **Priority 3 (Reflow `Cooldown`):** `50%` while `T_plate > liquidus - 10 °C` (or first `5 s`), then `100%` down to `50 °C`, throttling back to `50%` if `dT/dt < -4.5 °C/s` (IPC `-6 °C/s` limit).
- **Priority 4 (Post-heat safe-touch):** `>= 80 °C` → `100%`; `50..80 °C` → `60%`; off at `<= 46 °C` hysteresis.

---

## 4. Functional Safety & Fault Interlocks

### 4.1 5-Layer Hardware Defense-in-Depth
1. **Dual-Pin Static Cutoff:** Disarmed state sets `PA6` and `PB8` to GPIO func `0` driven `HIGH` (preserving `PCR` bit 0 `POUT`) + `TMRA4.CMPAR3 = 0x681`. Verified by physical pin readback every `20 ms`.
2. **Ownership Isolation:** `SafetySupervisor` solely owns `Heater`. PID/UI/USB/BT never access `&mut Heater`. Neither USB nor BT can arm heating.
3. **Gated Pre-Heat Open/Short Test:** Runs **only on user-initiated `Idle -> Heating/Reflow`** when `vin_mv >= min_voltage_mv` (never on 5 V USB boot!). RAII-guarded `< 1.5 ms` pulse (`PA6=HIGH`, `PC15=LOW`, `PB8=150‰`, 4-sample median `ADC1 CH2`): `> 1020` → `HeaterShort`, `< 200` → `HeaterOpen`.
4. **Hardware Watchdog (`M4_WDT`, 2.68 s):** Fed once per `20 ms` loop only after ADC, safety checks, and disarmed pin readback pass.
5. **Fail-Safe Panic / `HardFault`:** Disables IRQs, forces `PA6=H, PB8=H, PC15=H, CMPAR3=0x681`, drives fan `100%` to cool a hot plate, writes 16 B crash breadcrumbs to `SRAM_RET` (`0x200F_0000`), and lets `M4_WDT` reset the MCU.

### 4.2 Fault Matrix (`FaultFlags: u16`)

| Bit | Fault | Trigger & Debounce | Policy |
|---:|:---|:---|:---|
| 0 | `HeatingTimeout` | Active timer expired or reflow `> nominal + 180 s` | Latched (button ack -> `Idle`) |
| 1 | `HeaterShort` | Pre-heat `CH2 > 1020` OR runtime `CH2 >= 4060` (`100 ms`) | Hard Latch |
| 2 | `HeaterOpen` | Pre-heat `CH2 < 200` OR runtime `d >= 300‰ && CH2 < 60` (`2.0 s`) | Latched |
| 3 | `FanFault` | `vin >= min_v` & `fan >= 50%` for `> 3.0 s` & `fan_mv < 111 mV` (`1.0 s`) *(skipped on 5 V USB)* | Latched |
| 4 | `NtcFault` | `ntc_raw < 259 || > 3847` (`100 ms`) | Latched while heating / auto-clear in `Idle` |
| 5 | `Undervoltage` | `vin_mv < min_voltage_mv` (default `11.5 V`, range `9.0..=24.0 V`; `200 ms`, fast drop `60 ms`) — **locks out 5 V USB!** | Inhibit in `Idle` (+0.5 V hyst) / Latched if mid-heat |
| 6 | `CaseOvertemp` | `T_ntc >= 50.0 °C` (`200 ms`) | Auto-clear inhibit at `<= 45.0 °C` (never auto-heats), fan `100%` |
| 7 | `PlateOvertemp` | `T_plate > 365.0 °C` (`60 ms`) OR `> target + 25.0 °C` (`5.0 s`) | Hard Latch (ack only `<= 340 °C`), fan `100%` |
| 8 | `ThermocoupleFault` | `tc_mv >= 2950 mV` (`60 ms`) OR `\|ΔT\| > 12 °C/40 ms` (`200 ms`) OR drop `> 15 °C/1 s` while `d > 10%` *(note: cold TC `0..10 mV` @ `<34 °C` is valid!)* | Hard Latch, fan `100%` |
| 9 | `ThermalRunaway` | **Energy-normalized monitor:** net delivered energy `E_net >= 1200 J` (`3500 J` if cold `< 38 °C`) without `+2.0 °C` rise; OR `45 s` power-starved stall; OR active `T > sp + 18 °C` with `dT/dt > +0.2 °C/s` (`3 s`); OR off-state creep `> +5 °C` after `10 s` off | Hard Latch, fan `100%` |
| 10 | `AdcOrGateFault` | `ADC1` timeout (`40 ms`) OR disarmed `pin_levels() != (High, High)` OR welded FET (`d == 0 && I > 300 mA`, `500 ms`) | Permanent Latch (`UNPLUG POWER!`) |
| 11 | `Overvoltage` | `vin_mv > 29.0 V` (`60 ms`) | Latched until `<= 28.0 V` + ack |

---

## 5. NV Flash Storage (Sectors 61 & 62)

Both sectors use a shared `hp20-core` **64-byte (`16 × u32`) append-only wear-leveling log** (128 slots per 8 KB sector = **> 1.2M saves** endurance) with IEEE 802.3 **CRC-32** and **two-phase commit** (`commit_magic = 0xA55A_C33C` programmed as the final `u32` word so torn writes are rejected cleanly while the previous slot remains intact):

- **Sector 62 (`0x0007_C000`, `ConfigRecord`, 64 B):** `magic ("HPCF")`, `schema_ver=1`, `seq`, target temp, `min_voltage_mv` (default `11500`), `max_power_w` (default `200`), `max_heat_time_s` (default `900`), `temp_offset_deci_c`, `temp_step_c` (`1/5/10`), `brightness_pct`, `buzzer_vol`, `sleep_min`, `bt_mode` (`Off`/`ReadOnly`), `temp_unit` (`C`/`F`), `active_profile_idx`, `heat_view` (`Normal`/`Curve`), `crc32`, `commit_magic`.
- **Sector 61 (`0x0007_A000`, `ProfileRecord`, 64 B):** stores `CUSTOM` reflow profile (`ReflowProfile` fields) + the 4 `REPAIR` preset overrides (`profile_id` 0..4), with `magic ("HPPR")`, `schema_ver=1`, `seq`, `crc32`, `commit_magic`.
- **Write Gate:** NV flash erase/program is hard-gated to `!heater.is_armed() && pin_levels() == (High, High) && vin_mv >= 4_500 mV`, preceded by `wdt::feed()`.

---

## 6. Strictly Read-Only Bluetooth Telemetry (`USART4`, `PB4` TX-Only)

- **Hardware RX Air-Gap:** `PB5` (`USART4_RX`) is configured as analog High-Z (`func 0`) and never muxed to `USART4`. `USART4.CR1` keeps `RE = 0`, `RIE = 0`, `EIE = 0`. Zero RX buffer or command parser exists in firmware.
- **`BT = OFF` (default):** After `300 ms` boot settle, blind-fires `AT+SBSW0\r\n` + `AT+SSSW0\r\n` twice (`50 ms` spacing) @ 115200 bps on `PB4`, then parks `PB4 = HIGH`, disables `USART4`, and gates `FCG1` bit 27.
- **`BT = RO TELEM`:** Sends `AT+SBNOpenHP20\r\n`, `AT+SBSW1\r\n`, `AT+SSSW0\r\n` (BLE Notify only, SPP off) and streams non-blocking `2 Hz` NMEA-style CSV frames (`<= 64 B`):
  ```text
  $HP20,1,<up_s>,<st>,<plate_dC>,<tgt_dC>,<case_dC>,<vin_mV>,<cur_mA>,<duty_pm>,<fan_pct>,<act_hex>,<lat_hex>*<xor>\r\n
  ```
- The exact same telemetry record is available on USB CDC-ACM (`/dev/openhp20`) for live plotting and PID verification.

---

## 7. 2-Button UX & 320×172 IPS UI (IronOS-Inspired, Zero Fluff)

### 7.1 Button Gesture Contract (`L = PC13`, `R = PH2`)
- **Debounce:** `20 ms` (`SysTick` 1 kHz). **Chord skew:** `<= 80 ms`. **ReleaseGate:** `50 ms` both UP after transitions/STOP/wake.
- **Tap `L`/`R` (`20..350 ms`, on release):** Previous/Next or `-step`/`+step`.
- **Hold `L`/`R` (`450 ms` nav, `400 ms` numeric auto-repeat with 3-tier acceleration `140 -> 70 -> 35 ms`):** Back/Enter on lists, fast scroll on numbers (`HOME` `Hold L 800 ms` = `SLEEP`).
- **Short `L+R` (`40..300 ms`):** Open/Toggle/Cycle focus (`TEMP <-> OPT`).
- **Start Heating (`Hold L+R 900 ms`, Standby screens ONLY):** Live `300..900 ms` `ARMING HEATER...` progress bar; releasing early aborts with zero PWM. No single-button action can ever start heating.
- **Instant Emergency STOP (Leading Edge, zero release wait):**
  - `REFLOW ACTIVE` / `REPAIR ACTIVE`: **ANY button (`L`, `R`, or `L+R`, `20 ms`)** immediately cuts `PA6=H, PB8=H`.
  - `HEAT ACTIVE`: **`L+R` (`40 ms`)** immediately cuts `PA6=H, PB8=H` (allowing single `L`/`R` live setpoint adjustment).
- **Bootloader DFU (`Hold L+R 2500 ms` on `HOME` / `SETTINGS` / `FAULT`):** Yellow `600..2500 ms` countdown → `0x2002_6FFC` mailbox reset.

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

## 8. Implementation Milestones

1. **Milestone 1 (`hp20-core` + host simulation tests):** `config`, `reflow`, `repair`, `pid`, `safety`, `storage` (wear-leveled flash log + CRC32), `gestures`, and `ui` v1.0 screens — all verified with host unit tests + simulated thermal plant (`SAC305` / `Sn63Pb37` / `Sn42Bi58` curves, 65 W vs 200 W PD, detached TC runaway, torn flash writes).
2. **Milestone 2 (`hp20-hal` + `hp20-fw` on 5 V USB — heater locked out by `Vin < 11.5 V`):** Upgrade `Adc1` timeout handling, add `bt` (`USART4` TX-only air-gapped driver), wire full v1.0 firmware, flash hands-free, click through all screens/settings/NV persistence/USB & BT telemetry on 5 V USB.
3. **Milestone 3 (Powered PD 20 V+ thermal tuning):** Low-temp `80 °C` step response → CSV telemetry plot → PID gain fine-tuning → full `SAC305` (`252 °C` plate) verification run.
