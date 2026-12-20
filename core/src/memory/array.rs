//! Independent serial rows of PairedMemory. Rows share neither request
//! wiring nor a clock input. The caller tracks each port's local phase.
use super::PairedMemory;
use alloc::vec::Vec;

struct Deep {
    period: u16,
    pitch: u32,
    banks: Vec<Vec<u64>>,
}
pub struct SerialArray {
    deep: Option<Deep>,
    shared: bool,
    columns: u8,
    rows: u32,
    modules: Vec<PairedMemory>,
}

#[derive(Debug, Clone, Copy)]
pub struct Transfer {
    pub row: u32,
    pub id: u8,
    pub wait: u64,
    pub response: u64,
    pub data: Option<u64>,
}

impl SerialArray {
    /// Select a longer physical circulation period without changing the
    /// logical word count. One ID per bank; the last column and row reflect
    /// the exposed edges of the final bank. Small memories keep the fast path.
    pub fn with_period(address_bits: usize, word_bits: usize, period: u16) -> Option<Self> {
        if period == 512 {
            return Self::for_ram(address_bits, word_bits);
        }
        if !matches!(period, 1024 | 2048 | 4096)
            || address_bits > 31
            || !(1..=64).contains(&word_bits)
        {
            return None;
        }
        let words = 1u32 << address_bits;
        let slots = u32::from(period) / 64;
        if words < slots {
            return Self::for_ram(address_bits, word_bits);
        }
        let cols = (words / slots).min(8);
        let rows = words / slots / cols;
        let pitch = (u32::from(period) / 2 - 3).div_ceil(24) + 2;
        rows.checked_mul(pitch)?.checked_add(1)?;
        let banks = (0..cols as u8)
            .map(|i| super::ring::deep_bank(i, period, pitch as usize))
            .collect();
        Some(Self {
            columns: cols as u8,
            rows,
            shared: true,
            modules: Vec::new(),
            deep: Some(Deep {
                period,
                pitch,
                banks,
            }),
        })
    }
    pub fn period(&self) -> u16 {
        self.deep.as_ref().map_or(512, |d| d.period)
    }
    /// Each row has two west-facing buses. Addresses count 64-bit words.
    pub fn new(columns: u8, rows: u32) -> Option<Self> {
        if columns == 0 || columns > 128 || rows == 0 {
            return None;
        }
        rows.checked_mul(PairedMemory::HEIGHT)?;
        rows.checked_mul(u32::from(columns) * 32)?;
        Some(Self {
            deep: None,
            shared: false,
            columns,
            rows,
            modules: (0..columns).map(PairedMemory::new).collect::<Option<_>>()?,
        })
    }
    pub fn width(&self) -> u32 {
        if self.deep.is_some() {
            return u32::from(self.columns) * 12 + 1;
        }
        u32::from(self.columns) * PairedMemory::WIDTH
    }
    pub fn height(&self) -> u32 {
        if let Some(d) = &self.deep {
            return self.rows * d.pitch + 1;
        }
        if self.shared {
            self.rows * 26 + 1
        } else {
            self.rows * PairedMemory::HEIGHT
        }
    }
    pub fn words(&self) -> u32 {
        if let Some(d) = &self.deep {
            return self.rows * u32::from(self.columns) * (u32::from(d.period) / 64);
        }
        self.rows * u32::from(self.columns) * 32
    }
    pub fn lut(&self, x: u32, y: u32) -> u64 {
        if x >= self.width() || y >= self.height() {
            return 0;
        }
        if let Some(d) = &self.deep {
            let col = (x / 12) as usize;
            let row = (y % d.pitch) as usize;
            let mut v = 0;
            if let Some(bank) = d.banks.get(col) {
                if y + 1 < self.height() {
                    v |= bank[24 * row + (x % 12) as usize];
                }
                if y > 0 && row == 0 {
                    v |= bank[24 * d.pitch as usize + (x % 12) as usize];
                }
            }
            if col > 0 && x.is_multiple_of(12) {
                v |= d.banks[col - 1][24 * row + 12];
            }
            return v;
        }
        let m = &self.modules[(x / PairedMemory::WIDTH) as usize];
        let x = x % PairedMemory::WIDTH;
        if !self.shared {
            return m.lut(x, y % PairedMemory::HEIGHT);
        }
        // Each shared seam echoes north while routing REQ/DOUT horizontally.
        let mut lut = if y + 1 == self.height() {
            0
        } else {
            m.shared_lut(x, y % 13)
        };
        if y > 0 && y.is_multiple_of(13) {
            lut |= m.shared_lut(x, 13);
        }
        lut
    }
    /// phase is the elapsed tick count modulo period() at this port, relative
    /// to the zero state. The bus must be idle when scheduling a request.
    pub fn transfer(&self, address: u32, phase: u16, data: Option<u64>) -> Option<Transfer> {
        if address >= self.words() || phase >= self.period() {
            return None;
        }
        if let Some(d) = &self.deep {
            let slots = u32::from(d.period) / 64;
            let bank = address / slots;
            let id = (bank % u32::from(self.columns)) as u8;
            let delay = 12 * u64::from(id) + 20 + 2 * u64::from(data.is_some());
            let period = u64::from(d.period);
            let wait = (u64::from(address % slots) * 64 + period
                - (u64::from(phase) + delay) % period)
                % period;
            return Some(Transfer {
                row: bank / u32::from(self.columns) * d.pitch,
                id,
                wait,
                response: 23 + 24 * u64::from(id),
                data,
            });
        }
        let unit = address / 32;
        let hop = (unit % u32::from(self.columns)) as u8;
        let word = (address % 32) as u8;
        let (port, id) = PairedMemory::port(hop, word)?;
        let now = u64::from(phase);
        Some(Transfer {
            row: if self.shared {
                unit / u32::from(self.columns) * 26 + port / 14 * 13
            } else {
                unit / u32::from(self.columns) * PairedMemory::HEIGHT + port
            },
            id,
            wait: PairedMemory::start(word, hop, data.is_some(), now)? - now,
            response: PairedMemory::response(word, hop)?,
            data,
        })
    }
}

impl Transfer {
    /// REQ and DIN at local tick t since scheduling, including phase wait.
    pub fn drive(&self, t: u64) -> (bool, bool) {
        let Some(d) = t.checked_sub(self.wait) else {
            return (false, false);
        };
        let din = match d {
            1..=16 => self.id >> ((d - 1) / 2) & 1 != 0,
            17 | 18 => self.data.is_some(),
            21..=84 => self.data.is_some_and(|word| word >> (d - 21) & 1 != 0),
            _ => false,
        };
        (d < 82, din)
    }
    /// Bit index for a read. A write opens DOUT two ticks before its word.
    pub fn bit(&self, t: u64) -> Option<u32> {
        if self.data.is_some() {
            return None;
        }
        let k = t.checked_sub(self.wait + self.response)?;
        (k < 64).then_some(k as u32)
    }
    /// First tick after both the request and return window have finished.
    pub fn duration(&self) -> u64 {
        self.wait + 85.max(self.response + 64)
    }
}

/// One NCG2 synchronous RAM operation. The read response is the old word
/// even when a write is requested. Both transfers use the same physical row.
#[derive(Clone, Copy, Debug)]
pub struct RamCycle {
    read: Transfer,
    write: Option<Transfer>,
}
impl SerialArray {
    /// One logical word per 64-bit slot. Short words use the low lanes.
    /// At most eight modules share a row, keeping the return window below
    /// the next write phase (510 ticks after the read request).
    pub fn for_ram(address_bits: usize, word_bits: usize) -> Option<Self> {
        if !(1..=64).contains(&word_bits) || address_bits > 31 {
            return None;
        }
        let units = 1u32 << address_bits.saturating_sub(5);
        let cols = units.min(8);
        Some(Self {
            deep: None,
            columns: cols as u8,
            rows: units / cols,
            shared: true,
            modules: (0..cols as u8).map(PairedMemory::shared).collect(),
        })
    }
    /// One read from an idle port, or one write with no preceding read.
    pub fn transfer_bound(&self) -> u64 {
        let last = self.words() - 1;
        let op = self.transfer(last, 0, None).unwrap();
        u64::from(self.period()) - 1 + 85.max(op.response + 64)
    }
    /// Time relative to address availability. WE and DIN may arrive later.
    pub fn finish_bound(&self, write_delay: u64) -> u64 {
        self.cycle_bound()
            .max(write_delay.saturating_add(self.transfer_bound()))
    }
    /// Choose the smallest array that fits the logic window, or the
    /// smallest overrun when none fits. All times are physical ticks.
    pub fn timed(
        address_bits: usize,
        word_bits: usize,
        window: u64,
        write_delay: u64,
    ) -> Option<Self> {
        [512, 1024, 2048, 4096]
            .into_iter()
            .filter_map(|p| Self::with_period(address_bits, word_bits, p))
            .min_by_key(|m| {
                let duration = m.finish_bound(write_delay);
                (
                    duration.saturating_sub(window),
                    u64::from(m.width()) * u64::from(m.height()),
                    duration,
                )
            })
    }
    pub fn cycle(&self, address: u32, phase: u16, data: Option<u64>) -> Option<RamCycle> {
        self.staged_cycle(address, phase, data, 0)
    }
    /// Write delay is measured from the time the address becomes valid.
    /// Until that tick the bus waveform is independent of the write data.
    pub fn staged_cycle(
        &self,
        address: u32,
        phase: u16,
        data: Option<u64>,
        write_delay: u64,
    ) -> Option<RamCycle> {
        let read = self.transfer(address, phase, None)?;
        let write = if let Some(word) = data {
            let elapsed = read.duration().max(write_delay);
            elapsed.checked_add(self.transfer_bound())?;
            let mut write = self.transfer(
                address,
                ((u64::from(phase) + elapsed) % u64::from(self.period())) as u16,
                Some(word),
            )?;
            write.wait += elapsed;
            Some(write)
        } else {
            None
        };
        Some(RamCycle { read, write })
    }
    /// Upper bound over all addresses and initial phases, including writes.
    pub fn cycle_bound(&self) -> u64 {
        let last = self.words() - 1;
        let wait = self.transfer(last, 0, None).unwrap().wait;
        self.cycle(
            last,
            ((wait + 1) % u64::from(self.period())) as u16,
            Some(0),
        )
        .unwrap()
        .duration()
    }
}
impl RamCycle {
    pub fn row(&self) -> u32 {
        self.read.row
    }
    pub fn drive(&self, t: u64) -> (bool, bool) {
        if t < self.read.duration() {
            self.read.drive(t)
        } else {
            self.write.map_or((false, false), |w| w.drive(t))
        }
    }
    pub fn bit(&self, t: u64) -> Option<u32> {
        self.read.bit(t)
    }
    pub fn duration(&self) -> u64 {
        self.write.unwrap_or(self.read).duration()
    }
}
