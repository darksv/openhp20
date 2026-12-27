//! Power-loss-safe A/B ping-pong NV flash log over Sectors 61 & 62 (`0x0007_A000`, `0x0007_C000`).
//!
//! Architecture (per `docs/design-v1.md` Section 5):
//! - Both sectors (`8 KB` each = `128 × 64-byte` slots) store a unified append-only log.
//! - Slot `0` is a `SectorHeader` (`magic = "HPHD"`, `generation`, CRC-32, `commit_magic`),
//!   written **strictly after** all live records have been copied during compaction.
//! - Slots `1..128` store 64-byte records (`Config`, `Custom` reflow profile, 4 `Repair` presets,
//!   and `PersistentFault`), each protected by IEEE 802.3 CRC-32 and a two-phase `commit_magic`
//!   written as the final `u32` word.
//! - On wrap-around (`next_slot == 128`), live records are copied to the standby sector, verified,
//!   committed via Slot `0` (`generation + 1`), and **only then** is the old sector erased.
//!   A power failure at *any* single word write or mid-erase leaves a complete valid sector intact.

use core::fmt;

use crate::config::{
    BtMode, BuzzerLevel, HeatView, PersistedState, PersistentFault, ProfileId, ReflowProfile,
    RepairPreset, RepairPresetId, TempStep, TempUnit, UserConfig,
};

/// Sector 61 base address (`8 KB`, Sector A).
pub const SECTOR_A_ADDR: usize = 0x0007_A000;
/// Sector 62 base address (`8 KB`, Sector B).
pub const SECTOR_B_ADDR: usize = 0x0007_C000;
/// Size of one HC32F460 flash sector in bytes (`8 KB`).
pub const SECTOR_BYTES: usize = 0x2000;
/// Size of one log slot in bytes (`64 B` = `16 × u32`).
pub const SLOT_BYTES: usize = 64;
/// Words per 64-byte log slot (`16 × u32`).
pub const SLOT_WORDS: usize = SLOT_BYTES / 4;
/// Total slots per 8 KB sector (`128`; slot 0 = header, slots 1..128 = records).
pub const SLOTS_PER_SECTOR: usize = SECTOR_BYTES / SLOT_BYTES;

const HEADER_MAGIC: u32 = 0x4850_4844; // "HPHD"
const CONFIG_MAGIC: u32 = 0x4850_4346; // "HPCF"
const PROFILE_MAGIC: u32 = 0x4850_5052; // "HPPR"
const FAULT_MAGIC: u32 = 0x4850_464C; // "HPFL"
const COMMIT_MAGIC: u32 = 0xA55A_C33C;
const SCHEMA_VER_V1: u16 = 1;
const ERASED_WORD: u32 = 0xFFFF_FFFF;

const PROFILE_SUB_CUSTOM: u16 = 0;
const PROFILE_SUB_REPAIR_BASE: u16 = 1; // 1..=4 map to RepairPresetId 0..4

/// Hardware flash abstraction so `FlashLog` runs identically on HC32F460 EFM and host tests.
pub trait FlashBackend {
    /// Backend error type.
    type Error: fmt::Debug;

    /// Reads 32-bit words starting at `addr` into `dst`.
    ///
    /// # Errors
    ///
    /// Returns an error if the range is out of bounds or unaligned.
    fn read_words(&self, addr: usize, dst: &mut [u32]) -> Result<(), Self::Error>;

    /// Erases the 8 KB sector starting at `sector_addr` to `0xFFFF_FFFF`.
    ///
    /// # Errors
    ///
    /// Returns an error on bounds/alignment violation or EFM hardware fault.
    fn erase_sector(&mut self, sector_addr: usize) -> Result<(), Self::Error>;

    /// Programs 32-bit words sequentially from `words[0]` to `words[len - 1]` and verifies readback.
    ///
    /// **Ordering invariant:** the final word (`commit_magic`) must be programmed last.
    ///
    /// # Errors
    ///
    /// Returns an error on bounds/alignment violation, hardware fault, or verify mismatch.
    fn write_words(&mut self, addr: usize, words: &[u32]) -> Result<(), Self::Error>;
}

/// Active NV flash sector identifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ActiveSector {
    /// Sector 61 (`0x0007_A000`).
    SectorA,
    /// Sector 62 (`0x0007_C000`).
    SectorB,
}

impl ActiveSector {
    /// Flash base address of this sector.
    #[must_use]
    pub const fn base_addr(self) -> usize {
        match self {
            Self::SectorA => SECTOR_A_ADDR,
            Self::SectorB => SECTOR_B_ADDR,
        }
    }

    /// Returns the complementary standby sector.
    #[must_use]
    pub const fn other(self) -> Self {
        match self {
            Self::SectorA => Self::SectorB,
            Self::SectorB => Self::SectorA,
        }
    }
}

/// Errors returned by [`FlashLog`] operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StorageError {
    /// Underlying flash backend failed to read, erase, or program.
    BackendFault,
}

impl fmt::Display for StorageError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::BackendFault => f.write_str("NV flash backend read/write/erase fault"),
        }
    }
}

impl core::error::Error for StorageError {}

/// Outcome of loading state from NV flash at boot.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoadOutcome {
    /// Recovered committed state from an active A/B sector.
    Loaded,
    /// No valid `OpenHP20` sector header existed (blank or foreign stock flash); using defaults.
    InitializedDefaults,
}

/// A/B ping-pong NV flash log manager holding cached RAM state and log cursors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FlashLog {
    state: PersistedState,
    active_sector: ActiveSector,
    generation: u32,
    next_slot: usize,
    next_seq: u32,
    formatted: bool,
}

impl FlashLog {
    /// Scans Sectors 61 and 62, recovering the highest-generation valid sector.
    ///
    /// Never erases or writes during `load`; if no valid sector exists (fresh chip or
    /// stock `V1.8` flash data), returns fail-safe defaults and defers formatting to
    /// the first write.
    ///
    /// # Errors
    ///
    /// Returns [`StorageError::BackendFault`] if flash reads fail.
    pub fn load<B: FlashBackend>(backend: &B) -> Result<(Self, LoadOutcome), StorageError> {
        let hdr_a = read_sector_header(backend, ActiveSector::SectorA)?;
        let hdr_b = read_sector_header(backend, ActiveSector::SectorB)?;

        let chosen = match (hdr_a, hdr_b) {
            (Some(gen_a), Some(gen_b)) => {
                if gen_b > gen_a {
                    Some((ActiveSector::SectorB, gen_b))
                } else {
                    Some((ActiveSector::SectorA, gen_a))
                }
            }
            (Some(gen_a), None) => Some((ActiveSector::SectorA, gen_a)),
            (None, Some(gen_b)) => Some((ActiveSector::SectorB, gen_b)),
            (None, None) => None,
        };

        let Some((active_sector, generation)) = chosen else {
            return Ok((
                Self {
                    state: PersistedState::default(),
                    active_sector: ActiveSector::SectorA,
                    generation: 0,
                    next_slot: SLOTS_PER_SECTOR, // forces clean A/B format on first write
                    next_seq: 1,
                    formatted: false,
                },
                LoadOutcome::InitializedDefaults,
            ));
        };

        let (state, next_slot, max_seq) = scan_sector_records(backend, active_sector)?;
        Ok((
            Self {
                state: state.validated(),
                active_sector,
                generation,
                next_slot,
                next_seq: max_seq.saturating_add(1).max(1),
                formatted: true,
            },
            LoadOutcome::Loaded,
        ))
    }

    /// Returns the currently active persisted state snapshot.
    #[must_use]
    pub const fn state(&self) -> &PersistedState {
        &self.state
    }

    /// Returns the currently active NV flash sector.
    #[must_use]
    pub const fn active_sector(&self) -> ActiveSector {
        self.active_sector
    }

    /// Returns the current sector generation counter (`0` if not yet formatted).
    #[must_use]
    pub const fn generation(&self) -> u32 {
        self.generation
    }

    /// Persists an updated [`UserConfig`], skipping the flash write if unchanged.
    ///
    /// # Errors
    ///
    /// Returns [`StorageError::BackendFault`] if flash programming or compaction fails.
    pub fn save_config<B: FlashBackend>(
        &mut self,
        backend: &mut B,
        config: UserConfig,
    ) -> Result<(), StorageError> {
        let clean = config.validated();
        if self.formatted && self.state.config == clean {
            return Ok(());
        }
        let mut next_state = self.state;
        next_state.config = clean;
        self.commit_single(backend, next_state, |seq| encode_config_record(clean, seq))
    }

    /// Persists an updated `CUSTOM` [`ReflowProfile`], skipping the write if unchanged.
    ///
    /// # Errors
    ///
    /// Returns [`StorageError::BackendFault`] if flash programming or compaction fails.
    pub fn save_custom_profile<B: FlashBackend>(
        &mut self,
        backend: &mut B,
        profile: ReflowProfile,
    ) -> Result<(), StorageError> {
        let clean = profile.validated(30);
        if self.formatted && self.state.custom_profile == clean {
            return Ok(());
        }
        let mut next_state = self.state;
        next_state.custom_profile = clean;
        self.commit_single(backend, next_state, |seq| {
            encode_custom_profile_record(clean, seq)
        })
    }

    /// Persists an updated `REPAIR` preset, skipping the write if unchanged.
    ///
    /// # Errors
    ///
    /// Returns [`StorageError::BackendFault`] if flash programming or compaction fails.
    pub fn save_repair_preset<B: FlashBackend>(
        &mut self,
        backend: &mut B,
        id: RepairPresetId,
        preset: RepairPreset,
    ) -> Result<(), StorageError> {
        let clean = preset.validated();
        if self.formatted && self.state.repair_presets[id.index()] == clean {
            return Ok(());
        }
        let mut next_state = self.state;
        next_state.repair_presets[id.index()] = clean;
        self.commit_single(backend, next_state, |seq| {
            encode_repair_preset_record(id, clean, seq)
        })
    }

    /// Persists or clears a critical [`PersistentFault`] latch across power cycles.
    ///
    /// # Errors
    ///
    /// Returns [`StorageError::BackendFault`] if flash programming or compaction fails.
    pub fn save_fault<B: FlashBackend>(
        &mut self,
        backend: &mut B,
        fault: PersistentFault,
    ) -> Result<(), StorageError> {
        if self.formatted && self.state.fault == fault {
            return Ok(());
        }
        let mut next_state = self.state;
        next_state.fault = fault;
        self.commit_single(backend, next_state, |seq| encode_fault_record(fault, seq))
    }

    /// Resets user config and profiles to defaults while preserving any latched critical fault.
    ///
    /// # Errors
    ///
    /// Returns [`StorageError::BackendFault`] if sector compaction fails.
    pub fn factory_reset<B: FlashBackend>(&mut self, backend: &mut B) -> Result<(), StorageError> {
        let next_state = PersistedState {
            fault: self.state.fault,
            ..PersistedState::default()
        };
        self.compact_into_standby(backend, next_state)
    }

    fn commit_single<B, F>(
        &mut self,
        backend: &mut B,
        next_state: PersistedState,
        encode: F,
    ) -> Result<(), StorageError>
    where
        B: FlashBackend,
        F: FnOnce(u32) -> [u32; SLOT_WORDS],
    {
        if !self.formatted || self.next_slot >= SLOTS_PER_SECTOR {
            return self.compact_into_standby(backend, next_state);
        }

        let seq = self.next_seq;
        let words = encode(seq);
        let addr = slot_addr(self.active_sector, self.next_slot);
        // Advance `next_slot` even on partial failure so a torn slot is never reused.
        self.next_slot += 1;
        backend
            .write_words(addr, &words)
            .map_err(|_| StorageError::BackendFault)?;
        self.next_seq = seq.saturating_add(1).max(1);
        self.state = next_state;
        Ok(())
    }

    /// Atomic A/B sector compaction:
    /// 1. Erase standby sector if not blank.
    /// 2. Write all live records into standby slots `1..=K`.
    /// 3. Verify readback of every copied record.
    /// 4. Write Slot 0 `SectorHeader` (`generation + 1`) **strictly last**.
    /// 5. Only after Slot 0 commits, erase the old sector.
    fn compact_into_standby<B: FlashBackend>(
        &mut self,
        backend: &mut B,
        next_state: PersistedState,
    ) -> Result<(), StorageError> {
        let old_sector = self.active_sector;
        let dst_sector = if self.formatted {
            old_sector.other()
        } else {
            ActiveSector::SectorA
        };

        if !sector_is_blank(backend, dst_sector)? {
            backend
                .erase_sector(dst_sector.base_addr())
                .map_err(|_| StorageError::BackendFault)?;
        }

        let mut seq = self.next_seq.max(1);
        let mut slot = 1usize;

        let records: [[u32; SLOT_WORDS]; 7] = [
            encode_config_record(next_state.config, bump_seq(&mut seq)),
            encode_custom_profile_record(next_state.custom_profile, bump_seq(&mut seq)),
            encode_repair_preset_record(
                RepairPresetId::Debonding,
                next_state.repair_presets[0],
                bump_seq(&mut seq),
            ),
            encode_repair_preset_record(
                RepairPresetId::Delamination,
                next_state.repair_presets[1],
                bump_seq(&mut seq),
            ),
            encode_repair_preset_record(
                RepairPresetId::Lamination,
                next_state.repair_presets[2],
                bump_seq(&mut seq),
            ),
            encode_repair_preset_record(
                RepairPresetId::Reballing,
                next_state.repair_presets[3],
                bump_seq(&mut seq),
            ),
            encode_fault_record(next_state.fault, bump_seq(&mut seq)),
        ];

        for rec in &records {
            let addr = slot_addr(dst_sector, slot);
            backend
                .write_words(addr, rec)
                .map_err(|_| StorageError::BackendFault)?;
            let mut verify = [0u32; SLOT_WORDS];
            backend
                .read_words(addr, &mut verify)
                .map_err(|_| StorageError::BackendFault)?;
            if verify != *rec {
                return Err(StorageError::BackendFault);
            }
            slot += 1;
        }

        let new_gen = self.generation.saturating_add(1).max(1);
        let header = encode_sector_header(new_gen);
        backend
            .write_words(dst_sector.base_addr(), &header)
            .map_err(|_| StorageError::BackendFault)?;
        let mut verify_hdr = [0u32; SLOT_WORDS];
        backend
            .read_words(dst_sector.base_addr(), &mut verify_hdr)
            .map_err(|_| StorageError::BackendFault)?;
        if verify_hdr != header {
            return Err(StorageError::BackendFault);
        }

        // New sector is now committed and highest-generation: safe to erase old/standby sector.
        let erase_target = dst_sector.other();
        if !sector_is_blank(backend, erase_target)? {
            backend
                .erase_sector(erase_target.base_addr())
                .map_err(|_| StorageError::BackendFault)?;
        }

        self.active_sector = dst_sector;
        self.generation = new_gen;
        self.next_slot = slot;
        self.next_seq = seq;
        self.state = next_state;
        self.formatted = true;
        Ok(())
    }
}

/// Computes IEEE 802.3 CRC-32 (`poly = 0xEDB8_8320`, init `0xFFFF_FFFF`, xorout `0xFFFF_FFFF`).
#[must_use]
pub fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in bytes {
        crc ^= u32::from(b);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

fn bump_seq(seq: &mut u32) -> u32 {
    let cur = *seq;
    *seq = cur.saturating_add(1).max(1);
    cur
}

const fn slot_addr(sector: ActiveSector, slot: usize) -> usize {
    sector.base_addr() + slot * SLOT_BYTES
}

fn sector_is_blank<B: FlashBackend>(
    backend: &B,
    sector: ActiveSector,
) -> Result<bool, StorageError> {
    let mut buf = [0u32; SLOT_WORDS];
    for slot in 0..SLOTS_PER_SECTOR {
        backend
            .read_words(slot_addr(sector, slot), &mut buf)
            .map_err(|_| StorageError::BackendFault)?;
        if buf.iter().any(|&w| w != ERASED_WORD) {
            return Ok(false);
        }
    }
    Ok(true)
}

fn read_sector_header<B: FlashBackend>(
    backend: &B,
    sector: ActiveSector,
) -> Result<Option<u32>, StorageError> {
    let mut words = [0u32; SLOT_WORDS];
    backend
        .read_words(sector.base_addr(), &mut words)
        .map_err(|_| StorageError::BackendFault)?;
    Ok(decode_sector_header(&words))
}

fn scan_sector_records<B: FlashBackend>(
    backend: &B,
    sector: ActiveSector,
) -> Result<(PersistedState, usize, u32), StorageError> {
    let mut state = PersistedState::default();
    let mut config_seq = 0u32;
    let mut custom_seq = 0u32;
    let mut repair_seq = [0u32; 4];
    let mut fault_seq = 0u32;
    let mut max_seq = 0u32;
    let mut last_non_erased = 0usize; // slot 0 is the header

    let mut words = [0u32; SLOT_WORDS];
    for slot in 1..SLOTS_PER_SECTOR {
        backend
            .read_words(slot_addr(sector, slot), &mut words)
            .map_err(|_| StorageError::BackendFault)?;
        if words.iter().all(|&w| w == ERASED_WORD) {
            continue;
        }
        last_non_erased = slot;
        if !validate_record_framing(&words) {
            continue;
        }
        let magic = words[0];
        let sub_id = (words[1] >> 16) as u16;
        let seq = words[2];
        max_seq = max_seq.max(seq);

        match magic {
            CONFIG_MAGIC if seq > config_seq => {
                state.config = decode_config_payload(&words);
                config_seq = seq;
            }
            PROFILE_MAGIC if sub_id == PROFILE_SUB_CUSTOM && seq > custom_seq => {
                state.custom_profile = decode_custom_profile_payload(&words);
                custom_seq = seq;
            }
            PROFILE_MAGIC
                if (PROFILE_SUB_REPAIR_BASE..PROFILE_SUB_REPAIR_BASE + 4).contains(&sub_id) =>
            {
                let idx = usize::from(sub_id - PROFILE_SUB_REPAIR_BASE);
                if seq > repair_seq[idx] {
                    state.repair_presets[idx] = decode_repair_preset_payload(&words);
                    repair_seq[idx] = seq;
                }
            }
            FAULT_MAGIC if seq > fault_seq => {
                state.fault = decode_fault_payload(&words);
                fault_seq = seq;
            }
            _ => {}
        }
    }

    Ok((state, last_non_erased + 1, max_seq))
}

fn finalize_slot(mut words: [u32; SLOT_WORDS]) -> [u32; SLOT_WORDS] {
    let mut raw = [0u8; 56];
    for (i, &w) in words[..14].iter().enumerate() {
        raw[i * 4..(i + 1) * 4].copy_from_slice(&w.to_le_bytes());
    }
    words[14] = crc32(&raw);
    words[15] = COMMIT_MAGIC;
    words
}

fn validate_record_framing(words: &[u32; SLOT_WORDS]) -> bool {
    if words[15] != COMMIT_MAGIC {
        return false;
    }
    let schema = (words[1] & 0xFFFF) as u16;
    if schema != SCHEMA_VER_V1 {
        return false;
    }
    let seq = words[2];
    if seq == 0 || seq == u32::MAX {
        return false;
    }
    let mut raw = [0u8; 56];
    for (i, &w) in words[..14].iter().enumerate() {
        raw[i * 4..(i + 1) * 4].copy_from_slice(&w.to_le_bytes());
    }
    crc32(&raw) == words[14]
}

fn encode_sector_header(generation: u32) -> [u32; SLOT_WORDS] {
    let mut w = [0u32; SLOT_WORDS];
    w[0] = HEADER_MAGIC;
    w[1] = u32::from(SCHEMA_VER_V1);
    w[2] = generation;
    finalize_slot(w)
}

fn decode_sector_header(words: &[u32; SLOT_WORDS]) -> Option<u32> {
    if words[0] != HEADER_MAGIC || !validate_record_framing(words) {
        return None;
    }
    Some(words[2])
}

fn pack_u16s(lo: u16, hi: u16) -> u32 {
    u32::from(lo) | (u32::from(hi) << 16)
}

fn unpack_u16s(word: u32) -> (u16, u16) {
    ((word & 0xFFFF) as u16, (word >> 16) as u16)
}

fn encode_config_record(cfg: UserConfig, seq: u32) -> [u32; SLOT_WORDS] {
    let mut w = [0u32; SLOT_WORDS];
    w[0] = CONFIG_MAGIC;
    w[1] = u32::from(SCHEMA_VER_V1);
    w[2] = seq;
    w[3] = pack_u16s(cfg.heat_target_deci_c as u16, cfg.min_voltage_mv);
    w[4] = pack_u16s(cfg.max_power_pd_w, cfg.max_power_dc_w);
    w[5] = pack_u16s(cfg.max_heat_time_s, cfg.temp_offset_deci_c as u16);
    w[6] = u32::from_le_bytes([
        cfg.temp_step as u8,
        cfg.brightness_pct,
        cfg.buzzer_level as u8,
        cfg.sleep_min,
    ]);
    w[7] = u32::from_le_bytes([
        cfg.bt_mode as u8,
        cfg.temp_unit as u8,
        cfg.active_profile as u8,
        cfg.heat_view as u8,
    ]);
    finalize_slot(w)
}

fn decode_config_payload(w: &[u32; SLOT_WORDS]) -> UserConfig {
    let (target_u16, min_voltage_mv) = unpack_u16s(w[3]);
    let (max_power_pd_w, max_power_dc_w) = unpack_u16s(w[4]);
    let (max_heat_time_s, offset_u16) = unpack_u16s(w[5]);
    let b6 = w[6].to_le_bytes();
    let b7 = w[7].to_le_bytes();
    UserConfig {
        heat_target_deci_c: target_u16.cast_signed(),
        min_voltage_mv,
        max_power_pd_w,
        max_power_dc_w,
        max_heat_time_s,
        temp_offset_deci_c: offset_u16.cast_signed(),
        temp_step: TempStep::from_u8(b6[0]),
        brightness_pct: b6[1],
        buzzer_level: BuzzerLevel::from_u8(b6[2]),
        sleep_min: b6[3],
        bt_mode: BtMode::from_u8(b7[0]),
        temp_unit: TempUnit::from_u8(b7[1]),
        active_profile: ProfileId::from_u8(b7[2]),
        heat_view: HeatView::from_u8(b7[3]),
    }
    .validated()
}

fn encode_custom_profile_record(p: ReflowProfile, seq: u32) -> [u32; SLOT_WORDS] {
    let mut w = [0u32; SLOT_WORDS];
    w[0] = PROFILE_MAGIC;
    w[1] = (u32::from(PROFILE_SUB_CUSTOM) << 16) | u32::from(SCHEMA_VER_V1);
    w[2] = seq;
    w[3] = pack_u16s(p.preheat_end_deci_c as u16, p.preheat_rate_deci_c_s);
    w[4] = pack_u16s(p.soak_end_deci_c as u16, p.soak_duration_s);
    w[5] = pack_u16s(p.reflow_rate_deci_c_s, p.peak_deci_c as u16);
    w[6] = pack_u16s(p.peak_dwell_s, p.liquidus_deci_c as u16);
    w[7] = u32::from(p.tal_max_s);
    finalize_slot(w)
}

fn decode_custom_profile_payload(w: &[u32; SLOT_WORDS]) -> ReflowProfile {
    let (preheat_end, preheat_rate) = unpack_u16s(w[3]);
    let (soak_end, soak_dur) = unpack_u16s(w[4]);
    let (reflow_rate, peak) = unpack_u16s(w[5]);
    let (dwell, liquidus) = unpack_u16s(w[6]);
    let (tal_max, _) = unpack_u16s(w[7]);
    ReflowProfile {
        preheat_end_deci_c: preheat_end.cast_signed(),
        preheat_rate_deci_c_s: preheat_rate,
        soak_end_deci_c: soak_end.cast_signed(),
        soak_duration_s: soak_dur,
        reflow_rate_deci_c_s: reflow_rate,
        peak_deci_c: peak.cast_signed(),
        peak_dwell_s: dwell,
        liquidus_deci_c: liquidus.cast_signed(),
        tal_max_s: tal_max,
    }
    .validated(30)
}

fn encode_repair_preset_record(
    id: RepairPresetId,
    preset: RepairPreset,
    seq: u32,
) -> [u32; SLOT_WORDS] {
    let sub_id = PROFILE_SUB_REPAIR_BASE + (id as u16);
    let mut w = [0u32; SLOT_WORDS];
    w[0] = PROFILE_MAGIC;
    w[1] = (u32::from(sub_id) << 16) | u32::from(SCHEMA_VER_V1);
    w[2] = seq;
    w[3] = pack_u16s(preset.target_deci_c as u16, preset.duration_s);
    w[4] = u32::from(preset.ramp_rate_deci_c_s);
    finalize_slot(w)
}

fn decode_repair_preset_payload(w: &[u32; SLOT_WORDS]) -> RepairPreset {
    let (target, duration_s) = unpack_u16s(w[3]);
    let (ramp_rate, _) = unpack_u16s(w[4]);
    RepairPreset {
        target_deci_c: target.cast_signed(),
        duration_s,
        ramp_rate_deci_c_s: ramp_rate,
    }
    .validated()
}

fn encode_fault_record(fault: PersistentFault, seq: u32) -> [u32; SLOT_WORDS] {
    let mut w = [0u32; SLOT_WORDS];
    w[0] = FAULT_MAGIC;
    w[1] = u32::from(SCHEMA_VER_V1);
    w[2] = seq;
    w[3] = pack_u16s(fault.fault_bits, fault.plate_deci_c.cast_unsigned());
    w[4] = pack_u16s(fault.curr_raw, fault.vin_mv);
    finalize_slot(w)
}

fn decode_fault_payload(w: &[u32; SLOT_WORDS]) -> PersistentFault {
    let (fault_bits, plate_u16) = unpack_u16s(w[3]);
    let (curr_raw, vin_mv) = unpack_u16s(w[4]);
    PersistentFault {
        fault_bits,
        plate_deci_c: plate_u16.cast_signed(),
        curr_raw,
        vin_mv,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// In-memory NOR flash emulator modeling bit-AND programming and injectable power cuts.
    #[derive(Clone)]
    struct MockFlash {
        /// 16 KB = Sector A (2048 words) + Sector B (2048 words).
        words: [u32; 4096],
        /// Optional countdown of individual word writes / erase steps before simulated power loss.
        fail_after_ops: Option<usize>,
        ops_done: usize,
        erase_count: usize,
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum MockErr {
        PowerCut,
        OutOfBounds,
        NotErased,
    }

    impl MockFlash {
        fn new_erased() -> Self {
            Self {
                words: [ERASED_WORD; 4096],
                fail_after_ops: None,
                ops_done: 0,
                erase_count: 0,
            }
        }

        fn word_index(addr: usize) -> Result<usize, MockErr> {
            if !(SECTOR_A_ADDR..SECTOR_B_ADDR + SECTOR_BYTES).contains(&addr) || (addr & 3) != 0 {
                return Err(MockErr::OutOfBounds);
            }
            Ok((addr - SECTOR_A_ADDR) / 4)
        }

        fn tick_op(&mut self) -> Result<(), MockErr> {
            if let Some(limit) = self.fail_after_ops
                && self.ops_done >= limit
            {
                return Err(MockErr::PowerCut);
            }
            self.ops_done += 1;
            Ok(())
        }
    }

    impl FlashBackend for MockFlash {
        type Error = MockErr;

        fn read_words(&self, addr: usize, dst: &mut [u32]) -> Result<(), Self::Error> {
            let start = Self::word_index(addr)?;
            if start + dst.len() > self.words.len() {
                return Err(MockErr::OutOfBounds);
            }
            dst.copy_from_slice(&self.words[start..start + dst.len()]);
            Ok(())
        }

        fn erase_sector(&mut self, sector_addr: usize) -> Result<(), Self::Error> {
            if sector_addr != SECTOR_A_ADDR && sector_addr != SECTOR_B_ADDR {
                return Err(MockErr::OutOfBounds);
            }
            let start = (sector_addr - SECTOR_A_ADDR) / 4;
            // Simulate partial erase corruption if power fails mid-erase!
            for i in 0..2048 {
                if self.tick_op().is_err() {
                    // Half-erased sector: leave torn garbage at boundary.
                    self.words[start + i] = 0xDEAD_BEEF;
                    return Err(MockErr::PowerCut);
                }
                self.words[start + i] = ERASED_WORD;
            }
            self.erase_count += 1;
            Ok(())
        }

        fn write_words(&mut self, addr: usize, words: &[u32]) -> Result<(), Self::Error> {
            let start = Self::word_index(addr)?;
            if start + words.len() > self.words.len() {
                return Err(MockErr::OutOfBounds);
            }
            for (i, &w) in words.iter().enumerate() {
                self.tick_op()?;
                // NOR flash can only clear 1->0; writing over non-erased bits fails verify.
                let cur = self.words[start + i];
                if cur != ERASED_WORD {
                    return Err(MockErr::NotErased);
                }
                self.words[start + i] = cur & w;
            }
            Ok(())
        }
    }

    #[test]
    fn foreign_stock_flash_falls_back_to_defaults_and_recovers_cleanly() {
        let mut flash = MockFlash::new_erased();
        // Seed stock V1.8-like garbage in both sectors (0x0000_000E at 0x7A000, etc.).
        flash.words[0] = 0x0000_000E;
        flash.words[2048] = 0x1234_5678;

        let (mut log, outcome) = FlashLog::load(&flash).expect("load foreign flash");
        assert_eq!(outcome, LoadOutcome::InitializedDefaults);
        assert_eq!(*log.state(), PersistedState::default());

        let mut cfg = log.state().config;
        cfg.heat_target_deci_c = 2_450;
        cfg.bt_mode = BtMode::ReadOnly;
        log.save_config(&mut flash, cfg)
            .expect("first save formats A/B");

        let (reloaded, outcome2) = FlashLog::load(&flash).expect("reload");
        assert_eq!(outcome2, LoadOutcome::Loaded);
        assert_eq!(reloaded.state().config.heat_target_deci_c, 2_450);
        assert_eq!(reloaded.state().config.bt_mode, BtMode::ReadOnly);
    }

    #[test]
    fn roundtrip_all_record_types_and_skip_noop_writes() {
        let mut flash = MockFlash::new_erased();
        let (mut log, _) = FlashLog::load(&flash).expect("load blank");

        let cfg = UserConfig {
            min_voltage_mv: 18_000,
            brightness_pct: 55,
            ..UserConfig::default()
        };
        log.save_config(&mut flash, cfg).expect("save config");
        let ops_after_cfg = flash.ops_done;
        log.save_config(&mut flash, cfg).expect("noop save");
        assert_eq!(
            flash.ops_done, ops_after_cfg,
            "unchanged config must not write flash"
        );

        let mut custom = ReflowProfile::SAC305;
        custom.peak_deci_c = 2_480;
        log.save_custom_profile(&mut flash, custom)
            .expect("save custom");

        let preset = RepairPreset {
            target_deci_c: 1_900,
            duration_s: 150,
            ramp_rate_deci_c_s: 20,
        };
        log.save_repair_preset(&mut flash, RepairPresetId::Delamination, preset)
            .expect("save repair");

        let fault = PersistentFault {
            fault_bits: 0x0400,
            plate_deci_c: 2_310,
            curr_raw: 850,
            vin_mv: 20_100,
        };
        log.save_fault(&mut flash, fault).expect("save fault");

        let (reloaded, outcome) = FlashLog::load(&flash).expect("reload");
        assert_eq!(outcome, LoadOutcome::Loaded);
        assert_eq!(reloaded.state().config, cfg);
        assert_eq!(reloaded.state().custom_profile, custom);
        assert_eq!(
            reloaded.state().repair_presets[RepairPresetId::Delamination.index()],
            preset
        );
        assert_eq!(reloaded.state().fault, fault);
    }

    #[test]
    fn torn_write_at_every_single_word_preserves_previous_state() {
        let mut base_flash = MockFlash::new_erased();
        let (mut base_log, _) = FlashLog::load(&base_flash).expect("load");
        let cfg1 = UserConfig {
            heat_target_deci_c: 1_800,
            ..UserConfig::default()
        };
        base_log.save_config(&mut base_flash, cfg1).expect("seed");

        let mut cfg2 = cfg1;
        cfg2.heat_target_deci_c = 2_600;

        // Cut power before word 0..16 of the append write (15 = commit_magic).
        for cut_word in 0..SLOT_WORDS {
            let mut f = base_flash.clone();
            let mut log = base_log;
            f.ops_done = 0;
            f.fail_after_ops = Some(cut_word);
            let err = log.save_config(&mut f, cfg2);
            assert!(err.is_err(), "cut at word {cut_word} must fail");

            f.fail_after_ops = None;
            let (mut recovered, outcome) = FlashLog::load(&f).expect("recover");
            assert_eq!(outcome, LoadOutcome::Loaded);
            assert_eq!(
                recovered.state().config.heat_target_deci_c,
                1_800,
                "cut at word {cut_word} lost previous state"
            );
            // Subsequent save after power returns must skip the torn slot and succeed!
            recovered
                .save_config(&mut f, cfg2)
                .expect("save after recovery");
            let (final_log, _) = FlashLog::load(&f).expect("final reload");
            assert_eq!(final_log.state().config.heat_target_deci_c, 2_600);
        }
    }

    #[test]
    fn power_loss_at_every_point_during_ab_compaction_and_erase_never_loses_data() {
        let mut base_flash = MockFlash::new_erased();
        let (mut base_log, _) = FlashLog::load(&base_flash).expect("load");

        // Seed initial format into Sector A, then fill all remaining slots up to 128
        // so the very next write triggers an A -> B compaction.
        let mut last_temp = 1_000i16;
        let mut init_cfg = base_log.state().config;
        init_cfg.heat_target_deci_c = last_temp;
        base_log
            .save_config(&mut base_flash, init_cfg)
            .expect("format sector A");
        assert_eq!(base_log.active_sector(), ActiveSector::SectorA);

        while base_log.next_slot < SLOTS_PER_SECTOR {
            last_temp = if last_temp == 2_500 {
                1_000
            } else {
                last_temp + 10
            };
            let mut cfg = base_log.state().config;
            cfg.heat_target_deci_c = last_temp;
            base_log
                .save_config(&mut base_flash, cfg)
                .expect("fill sector A");
        }
        assert_eq!(base_log.active_sector(), ActiveSector::SectorA);
        let before_state = *base_log.state();

        let mut next_cfg = before_state.config;
        next_cfg.heat_target_deci_c = 3_100;
        let mut after_state = before_state;
        after_state.config = next_cfg;

        // First measure total ops for a complete compaction (copy 7 records + header + erase old sector).
        let mut probe_flash = base_flash.clone();
        probe_flash.ops_done = 0;
        let mut probe_log = base_log;
        probe_log
            .save_config(&mut probe_flash, next_cfg)
            .expect("full compaction");
        assert_eq!(probe_log.active_sector(), ActiveSector::SectorB);
        assert_eq!(probe_log.generation(), base_log.generation() + 1);
        let total_ops = probe_flash.ops_done;

        // Test power cut at EVERY word of copy + header (0..140) AND representative points during old-sector erase!
        let mut cut_points = [0usize; 160];
        let mut n = 0usize;
        for i in 0..140.min(total_ops) {
            cut_points[n] = i;
            n += 1;
        }
        for frac in [145, 200, 500, 1000, 1500, 2000, total_ops.saturating_sub(1)] {
            if frac < total_ops && n < cut_points.len() {
                cut_points[n] = frac;
                n += 1;
            }
        }

        for &cut in &cut_points[..n] {
            let mut f = base_flash.clone();
            let mut log = base_log;
            f.ops_done = 0;
            f.fail_after_ops = Some(cut);
            let res = log.save_config(&mut f, next_cfg);
            assert!(res.is_err(), "cut at op {cut} must fail");

            f.fail_after_ops = None;
            let (recovered, outcome) = FlashLog::load(&f).expect("recover after compaction cut");
            assert_eq!(outcome, LoadOutcome::Loaded);
            // Must recover EITHER exact before_state OR exact after_state — NEVER defaults or corruption!
            assert!(
                *recovered.state() == before_state || *recovered.state() == after_state,
                "cut at op {cut} corrupted state: got {:?}",
                recovered.state()
            );
        }
    }

    #[test]
    fn corrupt_crc_is_ignored_in_favor_of_previous_valid_record() {
        let mut flash = MockFlash::new_erased();
        let (mut log, _) = FlashLog::load(&flash).expect("load");
        let cfg1 = UserConfig {
            heat_target_deci_c: 1_950,
            ..UserConfig::default()
        };
        log.save_config(&mut flash, cfg1).expect("save 1");

        let mut cfg2 = cfg1;
        cfg2.heat_target_deci_c = 2_850;
        let slot_of_cfg2 = log.next_slot;
        log.save_config(&mut flash, cfg2).expect("save 2");

        // Flip a bit in the payload of cfg2 -> CRC-32 mismatch!
        let word_idx = (slot_addr(log.active_sector(), slot_of_cfg2) - SECTOR_A_ADDR) / 4;
        flash.words[word_idx + 3] ^= 0x0001_0000;

        let (recovered, _) = FlashLog::load(&flash).expect("reload");
        assert_eq!(recovered.state().config.heat_target_deci_c, 1_950);
    }

    #[test]
    fn both_sectors_torn_falls_back_to_safe_defaults_and_recovers() {
        let mut flash = MockFlash::new_erased();
        // Corrupt both sector headers (torn headers without COMMIT_MAGIC).
        flash.words[0] = HEADER_MAGIC;
        flash.words[1] = u32::from(SCHEMA_VER_V1);
        flash.words[2] = 5;
        flash.words[2048] = HEADER_MAGIC;
        flash.words[2049] = u32::from(SCHEMA_VER_V1);
        flash.words[2050] = 6;

        let (mut log, outcome) = FlashLog::load(&flash).expect("load torn dual sectors");
        assert_eq!(outcome, LoadOutcome::InitializedDefaults);
        assert_eq!(*log.state(), PersistedState::default());

        let cfg = UserConfig {
            heat_target_deci_c: 2_250,
            ..UserConfig::default()
        };
        log.save_config(&mut flash, cfg)
            .expect("reformat cleanly over torn sectors");
        let (reloaded, outcome2) = FlashLog::load(&flash).expect("reload");
        assert_eq!(outcome2, LoadOutcome::Loaded);
        assert_eq!(reloaded.state().config.heat_target_deci_c, 2_250);
    }
}
