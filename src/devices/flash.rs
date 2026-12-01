//! The embedded flash memory's interface (RM0399 section 4): two banks of
//! 1 MB at `0x0800_0000` and `0x0810_0000`, eight sectors of 128 KB each.
//!
//! A bank is programmed by flash words of 256 bits written through the AXI
//! while PG is set: the bytes of one flash word gather in the bank's write
//! buffer, which is programmed once full, or padded with ones when FW forces
//! it. A bank or one of its sectors is erased by START with BER or SER and
//! SNB. Programs and erases clear bits to 0 and set them back to 1, and keep
//! QW and BSY set for their typical duration (by PSIZE), then raise EOP;
//! the memory changes when they are requested. CR1/2 are unlocked by their
//! two keys and OPTCR by its own; a wrong key, or a second unlock, locks the
//! register until the next reset. The error flags follow the sequences:
//! PGSERR for a write without PG or with PGSERR or INCERR set, INCERR for a
//! write to another flash word before the buffer is full, STRBERR for a byte
//! written twice, WRPERR for a write-protected sector. OPTSTART takes the
//! option bytes written in the `_PRG` registers (an RDP regression from
//! level 1 to 0 erasing both banks); MER erases both banks.
//!
//! Not modelled: bank swapping, the CRC unit, ECC errors, the PCROP and
//! secure-only areas (kept, not enforced), the bus stalls of a full write
//! queue.

use super::regfile::{RegFile, sub_read, sub_write};

pub const BANK_SIZE: u32 = 1 << 20;
pub const SECTOR_SIZE: u32 = 128 << 10;
pub const FLASH_WORD: usize = 32;
const PS_PER_US: u64 = 1_000_000;
const PS_PER_MS: u64 = 1_000_000_000;

const ACR: u32 = 0x000;
const KEYR: u32 = 0x004;
const OPTKEYR: u32 = 0x008;
const CR: u32 = 0x00C;
const SR: u32 = 0x010;
const CCR: u32 = 0x014;
const OPTCR: u32 = 0x018;
const OPTSR_CUR: u32 = 0x01C;
const OPTSR_PRG: u32 = 0x020;
const OPTCCR: u32 = 0x024;
const PRAR_CUR: u32 = 0x028;
const PRAR_PRG: u32 = 0x02C;
const SCAR_CUR: u32 = 0x030;
const SCAR_PRG: u32 = 0x034;
const WPSN_CUR: u32 = 0x038;
const WPSN_PRG: u32 = 0x03C;
const BOOT7_CUR: u32 = 0x040;
const BOOT7_PRG: u32 = 0x044;
const BOOT4_CUR: u32 = 0x048;
const BOOT4_PRG: u32 = 0x04C;

const KEY1: u32 = 0x4567_0123;
const KEY2: u32 = 0xCDEF_89AB;
const OPTKEY1: u32 = 0x0819_2A3B;
const OPTKEY2: u32 = 0x4C5D_6E7F;

// CR1/2
const LOCK: u32 = 1 << 0;
const PG: u32 = 1 << 1;
const SER: u32 = 1 << 2;
const BER: u32 = 1 << 3;
const FW: u32 = 1 << 6;
const START: u32 = 1 << 7;
const CR_RESET: u32 = 0x31;
/// The bits CR1/2 keep: LOCK, PG, SER, BER, PSIZE, SNB, CRC_EN, the
/// interrupt enables.
const CR_BITS: u32 = 0x1FEF_873F;

// SR1/2 and CCR1/2
const BSY: u32 = 1 << 0;
const WBNE: u32 = 1 << 1;
const QW: u32 = 1 << 2;
const EOP: u32 = 1 << 16;
const WRPERR: u32 = 1 << 17;
const PGSERR: u32 = 1 << 18;
const STRBERR: u32 = 1 << 19;
const INCERR: u32 = 1 << 21;
/// The flags CCR clears (and CR's interrupt enables, one for one).
const SR_FLAGS: u32 = 0x1FEF_0000;

// OPTCR
const OPTLOCK: u32 = 1 << 0;
const OPTSTART: u32 = 1 << 1;
const MER: u32 = 1 << 4;
const OPTCHANGEERRIE: u32 = 1 << 30;
const SWAP_BANK: u32 = 1 << 31;
// OPTSR
const OPT_BUSY: u32 = 1 << 0;
const OPTCHANGEERR: u32 = 1 << 30;
const RDP_LEVEL0: u32 = 0xAA;
const RDP_LEVEL2: u32 = 0xCC;

/// The option bytes in effect (the `_CUR` registers), kept across resets.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct OptionBytes {
    /// OPTSR: RDP in bits 15:8 (0xAA level 0, 0xCC level 2, others level
    /// 1), BOR_LEV, the watchdogs' modes, SWAP_BANK_OPT in bit 31.
    pub optsr: u32,
    /// PCROP areas of banks 1 and 2.
    pub prar: [u32; 2],
    /// Secure-only areas of banks 1 and 2.
    pub scar: [u32; 2],
    /// Write protection of the sectors of banks 1 and 2: a cleared bit
    /// protects its sector.
    pub wpsn: [u32; 2],
    /// The Cortex-M7's boot addresses (BOOT_ADD0 bits 15:0, BOOT_ADD1 bits
    /// 31:16, each an address's top 16 bits), and the Cortex-M4's.
    pub boot7: u32,
    pub boot4: u32,
}

impl Default for OptionBytes {
    /// The factory values: RDP level 0, no protection, boot from the flash
    /// (BOOT_ADD0) or the system memory (BOOT_ADD1).
    fn default() -> Self {
        Self {
            optsr: 0x03C6_AAF0,
            prar: [0x0000_00FF; 2],
            scar: [0x0000_00FF; 2],
            wpsn: [0x0000_00FF; 2],
            boot7: 0x1FF0_0800,
            boot4: 0x1000_0810,
        }
    }
}

impl OptionBytes {
    /// The readout protection level: 0, 1 or 2.
    pub fn rdp_level(&self) -> u8 {
        match (self.optsr >> 8) & 0xFF {
            RDP_LEVEL0 => 0,
            RDP_LEVEL2 => 2,
            _ => 1,
        }
    }
}

/// How long the operations take, picoseconds, by PSIZE (parallelism of 8,
/// 16, 32, 64 bits).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FlashTiming {
    /// Programming a flash word.
    pub program: [u64; 4],
    /// Erasing a sector of 128 KB.
    pub sector_erase: [u64; 4],
    /// Erasing a bank, or both (mass erase).
    pub bank_erase: [u64; 4],
    /// Changing the option bytes.
    pub option_change: u64,
}

impl Default for FlashTiming {
    /// The typical durations of the STM32H7's datasheet.
    fn default() -> Self {
        Self {
            program: [290, 180, 130, 100].map(|us| us * PS_PER_US),
            sector_erase: [2000, 1800, 1100, 1000].map(|ms| ms * PS_PER_MS),
            bank_erase: [13_000, 8000, 6000, 5000].map(|ms| ms * PS_PER_MS),
            option_change: 10 * PS_PER_MS,
        }
    }
}

/// A change of the flash content, for the memory holding it: offsets from
/// the start of bank 1.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FlashOp {
    /// The bytes of a flash word programmed: each stored byte ANDed with
    /// these.
    Program { offset: u32, word: [u8; FLASH_WORD] },
    /// Bytes set back to 0xFF.
    Erase { offset: u32, len: u32 },
}

#[derive(Default)]
struct WriteBuffer {
    /// The flash word's offset in the bank.
    offset: u32,
    bytes: [u8; FLASH_WORD],
    /// The bytes written, one bit each.
    written: u32,
}

struct Bank {
    cr: u32,
    /// EOP and the error flags.
    flags: u32,
    first_key: bool,
    /// Locked until the next reset by a wrong key sequence.
    stuck: bool,
    buffer: Option<WriteBuffer>,
    /// QW and BSY are set until then.
    busy_until: u64,
    /// EOP is raised then.
    end_of_operation: Option<u64>,
    prar_prg: u32,
    scar_prg: u32,
    wpsn_prg: u32,
}

impl Bank {
    fn new() -> Self {
        Self {
            cr: CR_RESET,
            flags: 0,
            first_key: false,
            stuck: false,
            buffer: None,
            busy_until: 0,
            end_of_operation: None,
            prar_prg: 0,
            scar_prg: 0,
            wpsn_prg: 0,
        }
    }

    fn psize(&self) -> usize {
        ((self.cr >> 4) & 3) as usize
    }

    fn snb(&self) -> u32 {
        (self.cr >> 8) & 7
    }

    /// Advances to `now`: raises EOP at the end of the operations.
    fn update(&mut self, now: u64) {
        if self.end_of_operation.is_some_and(|t| now >= t) {
            self.end_of_operation = None;
            self.flags |= EOP;
        }
    }

    fn sr(&self, now: u64) -> u32 {
        let mut sr = self.flags;
        if now < self.busy_until {
            sr |= QW | BSY;
        }
        if self.buffer.is_some() {
            sr |= WBNE;
        }
        sr
    }

    /// Queues an operation of `duration` after those under way.
    fn occupy(&mut self, now: u64, duration: u64) {
        self.busy_until = self.busy_until.max(now) + duration;
        self.end_of_operation = Some(self.busy_until);
    }

    fn irq(&self) -> bool {
        self.flags & self.cr & SR_FLAGS != 0
    }
}

pub struct Flash {
    acr: u32,
    banks: [Bank; 2],
    optcr: u32,
    first_optkey: bool,
    optstuck: bool,
    optsr_prg: u32,
    boot7_prg: u32,
    boot4_prg: u32,
    /// OPT_BUSY is set until then.
    option_busy_until: u64,
    optchangeerr: bool,
    /// The registers not modelled further (CRC, ECC fail addresses).
    other: RegFile,
    /// The option bytes in effect.
    pub option_bytes: OptionBytes,
    pub timing: FlashTiming,
    /// Changes of the content for the memory, in order.
    pub(crate) ops: Vec<FlashOp>,
    /// Programs and erases since the start: goes up with each.
    pub generation: u64,
}

impl Default for Flash {
    fn default() -> Self {
        Self::new(OptionBytes::default(), FlashTiming::default())
    }
}

impl Flash {
    pub fn new(option_bytes: OptionBytes, timing: FlashTiming) -> Self {
        let mut flash = Self {
            acr: 0x37,
            banks: [Bank::new(), Bank::new()],
            optcr: OPTLOCK,
            first_optkey: false,
            optstuck: false,
            optsr_prg: 0,
            boot7_prg: 0,
            boot4_prg: 0,
            option_busy_until: 0,
            optchangeerr: false,
            other: RegFile::default(),
            option_bytes,
            timing,
            ops: Vec::new(),
            generation: 0,
        };
        flash.reload_programmable();
        flash
    }

    /// The interface at a system reset: what the flash keeps (its option
    /// bytes, the timing, the count of operations) and the rest at its reset
    /// state.
    pub fn after_reset(&self) -> Self {
        let mut flash = Self::new(self.option_bytes.clone(), self.timing.clone());
        flash.generation = self.generation;
        flash
    }

    /// The `_PRG` registers read what is in effect until written.
    fn reload_programmable(&mut self) {
        let o = &self.option_bytes;
        self.optsr_prg = o.optsr & !(OPTCHANGEERR | OPT_BUSY);
        self.boot7_prg = o.boot7;
        self.boot4_prg = o.boot4;
        for (i, bank) in self.banks.iter_mut().enumerate() {
            bank.prar_prg = o.prar[i];
            bank.scar_prg = o.scar[i];
            bank.wpsn_prg = o.wpsn[i];
        }
    }

    /// Takes the changes of the content since the last call.
    pub(crate) fn take_ops(&mut self) -> Vec<FlashOp> {
        std::mem::take(&mut self.ops)
    }

    /// Advances to `now`; returns when the next operation ends.
    pub fn update(&mut self, now: u64) -> Option<u64> {
        for bank in &mut self.banks {
            bank.update(now);
        }
        self.banks.iter().filter_map(|b| b.end_of_operation).min()
    }

    /// The FLASH interrupt line: an enabled flag of either bank, or an
    /// option byte change error.
    pub fn irq(&self) -> bool {
        self.banks.iter().any(Bank::irq) || (self.optchangeerr && self.optcr & OPTCHANGEERRIE != 0)
    }

    fn optsr_cur(&self, now: u64) -> u32 {
        let mut optsr = self.option_bytes.optsr & !(OPTCHANGEERR | OPT_BUSY);
        if self.optchangeerr {
            optsr |= OPTCHANGEERR;
        }
        if now < self.option_busy_until {
            optsr |= OPT_BUSY;
        }
        optsr
    }

    pub fn read(&mut self, offset: u32, size: u32, now: u64) -> u32 {
        self.update(now);
        let bank = usize::from(offset & 0x100 != 0);
        let b = &self.banks[bank];
        let o = &self.option_bytes;
        let word = match offset & 0xFC {
            ACR => self.acr,
            KEYR | OPTKEYR | CCR | OPTCCR => 0,
            CR => b.cr,
            SR => b.sr(now),
            OPTCR => {
                let swap = if o.optsr & SWAP_BANK != 0 {
                    SWAP_BANK
                } else {
                    0
                };
                (self.optcr & !SWAP_BANK) | swap
            }
            OPTSR_CUR => self.optsr_cur(now),
            OPTSR_PRG => self.optsr_prg,
            PRAR_CUR => o.prar[bank],
            PRAR_PRG => b.prar_prg,
            SCAR_CUR => o.scar[bank],
            SCAR_PRG => b.scar_prg,
            WPSN_CUR => o.wpsn[bank],
            WPSN_PRG => b.wpsn_prg,
            BOOT7_CUR => o.boot7,
            BOOT7_PRG => self.boot7_prg,
            BOOT4_CUR => o.boot4,
            BOOT4_PRG => self.boot4_prg,
            _ => return self.other.read(offset, size),
        };
        sub_read(word, offset, size)
    }

    pub fn write(&mut self, offset: u32, size: u32, value: u32, now: u64) {
        self.update(now);
        let bank = usize::from(offset & 0x100 != 0);
        let reg = offset & 0xFC;
        let word = |old: u32| sub_write(old, offset, size, value);
        let opt_unlocked = self.optcr & OPTLOCK == 0;
        match reg {
            ACR => self.acr = word(self.acr) & 0x3F,
            KEYR => self.key(bank, word(0)),
            OPTKEYR => self.optkey(word(0)),
            CR => self.write_cr(bank, word(self.banks[bank].cr), now),
            CCR => self.banks[bank].flags &= !(word(0) & SR_FLAGS),
            OPTCR => self.write_optcr(word(self.optcr), now),
            OPTCCR => {
                if word(0) & OPTCHANGEERR != 0 {
                    self.optchangeerr = false;
                }
            }
            // the programmable option bytes change only with OPTCR unlocked
            OPTSR_PRG if opt_unlocked => self.optsr_prg = word(self.optsr_prg),
            PRAR_PRG if opt_unlocked => self.banks[bank].prar_prg = word(self.banks[bank].prar_prg),
            SCAR_PRG if opt_unlocked => self.banks[bank].scar_prg = word(self.banks[bank].scar_prg),
            WPSN_PRG if opt_unlocked => {
                self.banks[bank].wpsn_prg = word(self.banks[bank].wpsn_prg) & 0xFF;
            }
            BOOT7_PRG if opt_unlocked => self.boot7_prg = word(self.boot7_prg),
            BOOT4_PRG if opt_unlocked => self.boot4_prg = word(self.boot4_prg),
            OPTSR_CUR | OPTSR_PRG | PRAR_CUR | PRAR_PRG | SCAR_CUR | SCAR_PRG | WPSN_CUR
            | WPSN_PRG | BOOT7_CUR | BOOT7_PRG | BOOT4_CUR | BOOT4_PRG | SR => {}
            _ => self.other.write(offset, size, value),
        }
    }

    fn key(&mut self, bank: usize, key: u32) {
        let b = &mut self.banks[bank];
        if b.stuck || b.cr & LOCK == 0 {
            // a key while unlocked locks the register until the next reset
            b.stuck = true;
            b.cr |= LOCK;
        } else if !b.first_key && key == KEY1 {
            b.first_key = true;
        } else if b.first_key && key == KEY2 {
            b.first_key = false;
            b.cr &= !LOCK;
        } else {
            b.first_key = false;
            b.stuck = true;
        }
    }

    fn optkey(&mut self, key: u32) {
        if self.optstuck || self.optcr & OPTLOCK == 0 {
            self.optstuck = true;
            self.optcr |= OPTLOCK;
        } else if !self.first_optkey && key == OPTKEY1 {
            self.first_optkey = true;
        } else if self.first_optkey && key == OPTKEY2 {
            self.first_optkey = false;
            self.optcr &= !OPTLOCK;
        } else {
            self.first_optkey = false;
            self.optstuck = true;
        }
    }

    fn write_cr(&mut self, bank: usize, value: u32, now: u64) {
        let b = &mut self.banks[bank];
        if b.cr & LOCK != 0 {
            return;
        }
        let was_programming = b.cr & PG != 0;
        b.cr = value & CR_BITS;
        if was_programming && b.cr & PG == 0 {
            // what the buffer held is lost
            b.buffer = None;
        }
        if value & FW != 0 {
            self.commit(bank, now);
        }
        if value & START != 0 {
            self.erase(bank, now);
        }
    }

    fn write_optcr(&mut self, value: u32, now: u64) {
        if self.optcr & OPTLOCK != 0 {
            return;
        }
        self.optcr = value & (OPTLOCK | OPTCHANGEERRIE);
        if value & OPTSTART != 0 {
            self.change_options(now);
        }
        if value & MER != 0 {
            self.mass_erase(now);
        }
    }

    /// OPTSTART: the `_PRG` registers take effect.
    fn change_options(&mut self, now: u64) {
        let before = self.option_bytes.rdp_level();
        let o = &mut self.option_bytes;
        o.optsr = (self.optsr_prg & !(OPTCHANGEERR | OPT_BUSY)) | (o.optsr & OPTCHANGEERR);
        o.boot7 = self.boot7_prg;
        o.boot4 = self.boot4_prg;
        for (i, bank) in self.banks.iter().enumerate() {
            o.prar[i] = bank.prar_prg;
            o.scar[i] = bank.scar_prg;
            o.wpsn[i] = bank.wpsn_prg;
        }
        self.option_busy_until = now + self.timing.option_change;
        if before == 1 && self.option_bytes.rdp_level() == 0 {
            self.mass_erase(now);
        }
    }

    fn mass_erase(&mut self, now: u64) {
        for bank in 0..2 {
            let duration = self.timing.bank_erase[self.banks[bank].psize()];
            self.banks[bank].occupy(now, duration);
        }
        self.ops.push(FlashOp::Erase {
            offset: 0,
            len: 2 * BANK_SIZE,
        });
        self.generation += 1;
    }

    /// START: a bank erase with BER, else a sector erase with SER.
    fn erase(&mut self, bank: usize, now: u64) {
        let b = &self.banks[bank];
        let wpsn = self.option_bytes.wpsn[bank];
        let (first, sectors, duration) = if b.cr & BER != 0 {
            (0, 8, self.timing.bank_erase[b.psize()])
        } else if b.cr & SER != 0 {
            (b.snb(), 1, self.timing.sector_erase[b.psize()])
        } else {
            return;
        };
        let protected = (first..first + sectors).any(|s| wpsn & (1 << s) == 0);
        let b = &mut self.banks[bank];
        if protected {
            b.flags |= WRPERR;
            return;
        }
        b.occupy(now, duration);
        self.ops.push(FlashOp::Erase {
            offset: bank as u32 * BANK_SIZE + first * SECTOR_SIZE,
            len: sectors * SECTOR_SIZE,
        });
        self.generation += 1;
    }

    /// The write buffer of `bank` programmed, its bytes not written left at
    /// 1 (nothing when no bit is cleared).
    fn commit(&mut self, bank: usize, now: u64) {
        let Some(buffer) = self.banks[bank].buffer.take() else {
            return;
        };
        let mut word = [0xFF; FLASH_WORD];
        for (i, byte) in word.iter_mut().enumerate() {
            if buffer.written & (1 << i) != 0 {
                *byte = buffer.bytes[i];
            }
        }
        if word == [0xFF; FLASH_WORD] {
            return;
        }
        let sector = buffer.offset / SECTOR_SIZE;
        let b = &mut self.banks[bank];
        if self.option_bytes.wpsn[bank] & (1 << sector) == 0 {
            b.flags |= WRPERR;
            return;
        }
        b.occupy(now, self.timing.program[b.psize()]);
        self.ops.push(FlashOp::Program {
            offset: bank as u32 * BANK_SIZE + buffer.offset,
            word,
        });
        self.generation += 1;
    }

    /// A write of `data` by the AXI at `offset` from the start of bank 1.
    pub fn program(&mut self, offset: u32, data: &[u8], now: u64) {
        self.update(now);
        for (i, &byte) in data.iter().enumerate() {
            self.program_byte(offset + i as u32, byte, now);
        }
    }

    fn program_byte(&mut self, offset: u32, byte: u8, now: u64) {
        let bank = (offset / BANK_SIZE) as usize;
        if bank > 1 {
            return;
        }
        let in_bank = offset % BANK_SIZE;
        let word_offset = in_bank & !(FLASH_WORD as u32 - 1);
        let index = (in_bank as usize) % FLASH_WORD;
        let b = &mut self.banks[bank];
        if b.cr & PG == 0 || b.flags & (PGSERR | INCERR) != 0 {
            b.flags |= PGSERR;
            b.buffer = None;
            return;
        }
        if b.buffer.as_ref().is_some_and(|w| w.offset != word_offset) {
            // another flash word before this one was complete: both lost
            b.flags |= INCERR;
            b.buffer = None;
            return;
        }
        let buffer = b.buffer.get_or_insert_with(|| WriteBuffer {
            offset: word_offset,
            ..WriteBuffer::default()
        });
        if buffer.written & (1 << index) != 0 {
            b.flags |= STRBERR;
        }
        buffer.bytes[index] = byte;
        buffer.written |= 1 << index;
        if buffer.written == u32::MAX {
            self.commit(bank, now);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const US: u64 = PS_PER_US;

    fn unlocked() -> Flash {
        let mut flash = Flash::default();
        flash.write(KEYR, 4, KEY1, 0);
        flash.write(KEYR, 4, KEY2, 0);
        flash.write(0x100 | KEYR, 4, KEY1, 0);
        flash.write(0x100 | KEYR, 4, KEY2, 0);
        flash
    }

    fn sr(flash: &mut Flash, bank: u32, now: u64) -> u32 {
        flash.read((bank * 0x100) | SR, 4, now)
    }

    #[test]
    fn the_keys_unlock_and_a_wrong_sequence_locks_until_reset() {
        let mut flash = Flash::default();
        assert_eq!(flash.read(CR, 4, 0), CR_RESET);
        flash.write(CR, 4, PG, 0);
        assert_eq!(flash.read(CR, 4, 0), CR_RESET, "locked");
        let mut flash = unlocked();
        flash.write(CR, 4, PG | (3 << 4), 0);
        assert_eq!(flash.read(CR, 4, 0), PG | (3 << 4));
        // a second unlock while unlocked
        flash.write(KEYR, 4, KEY1, 0);
        assert_eq!(flash.read(CR, 4, 0) & LOCK, LOCK);
        flash.write(KEYR, 4, KEY1, 0);
        flash.write(KEYR, 4, KEY2, 0);
        assert_eq!(flash.read(CR, 4, 0) & LOCK, LOCK, "until the next reset");
        let mut flash = flash.after_reset();
        flash.write(KEYR, 4, KEY1, 0);
        flash.write(KEYR, 4, KEY2, 0);
        assert_eq!(flash.read(CR, 4, 0) & LOCK, 0);
        // bank 2 has its own
        assert_eq!(flash.read(0x100 | CR, 4, 0) & LOCK, LOCK);
    }

    #[test]
    fn a_flash_word_is_programmed_once_its_32_bytes_are_written() {
        let mut flash = unlocked();
        flash.write(0x100 | CR, 4, PG | (3 << 4), 0);
        let at = BANK_SIZE + 7 * SECTOR_SIZE;
        for i in 0..7 {
            flash.program(at + 4 * i, &(0x1111_1111 * i).to_le_bytes(), 0);
        }
        assert_eq!(sr(&mut flash, 1, 0), WBNE);
        assert!(flash.take_ops().is_empty());
        flash.program(at + 28, &[0; 4], 10 * US);
        let ops = flash.take_ops();
        let [FlashOp::Program { offset, word }] = &ops[..] else {
            panic!("{ops:?}");
        };
        assert_eq!(*offset, at);
        assert_eq!(word[4..8], [0x11; 4]);
        assert_eq!(flash.generation, 1);
        // busy for 100 us (PSIZE 64 bits), then EOP
        assert_eq!(sr(&mut flash, 1, 50 * US), QW | BSY);
        assert_eq!(flash.update(50 * US), Some(110 * US));
        assert_eq!(sr(&mut flash, 1, 110 * US), EOP);
        flash.write(0x100 | CCR, 4, EOP, 110 * US);
        assert_eq!(sr(&mut flash, 1, 110 * US), 0);
    }

    #[test]
    fn a_forced_write_pads_with_ones() {
        let mut flash = unlocked();
        flash.write(CR, 4, PG, 0);
        flash.program(0x40, &[0x12, 0x34], 0);
        flash.write(CR, 4, PG | FW, 0);
        let ops = flash.take_ops();
        let mut expected = [0xFF; FLASH_WORD];
        expected[..2].copy_from_slice(&[0x12, 0x34]);
        assert_eq!(
            ops,
            vec![FlashOp::Program {
                offset: 0x40,
                word: expected
            }]
        );
        assert_eq!(flash.read(CR, 4, 0), PG, "FW clears itself");
    }

    #[test]
    fn sequence_errors() {
        // without PG
        let mut flash = unlocked();
        flash.program(0, &[0], 0);
        assert_eq!(sr(&mut flash, 0, 0), PGSERR);
        flash.write(CR, 4, PG, 0);
        flash.program(0, &[0], 0);
        assert_eq!(sr(&mut flash, 0, 0), PGSERR, "blocked until cleared");
        flash.write(CCR, 4, PGSERR, 0);
        // another flash word before the first is complete
        flash.program(0, &[0], 0);
        flash.program(0x20, &[0], 0);
        assert_eq!(sr(&mut flash, 0, 0), INCERR);
        flash.write(CCR, 4, INCERR, 0);
        // a byte twice: the new one is kept
        flash.program(0, &[1, 2], 0);
        flash.program(1, &[3], 0);
        assert_eq!(sr(&mut flash, 0, 0), STRBERR | WBNE);
        flash.program(2, &[0; 30], 0);
        let ops = flash.take_ops();
        assert!(matches!(&ops[..], [FlashOp::Program { word, .. }] if word[..2] == [1, 3]));
    }

    #[test]
    fn sector_and_bank_erases() {
        let mut flash = unlocked();
        flash.write(0x100 | CR, 4, SER | (3 << 4) | (7 << 8), 0);
        flash.write(0x100 | CR, 4, SER | (3 << 4) | (7 << 8) | START, 0);
        assert_eq!(
            flash.take_ops(),
            vec![FlashOp::Erase {
                offset: BANK_SIZE + 7 * SECTOR_SIZE,
                len: SECTOR_SIZE
            }]
        );
        assert_eq!(flash.read(0x100 | CR, 4, 0) & START, 0);
        assert_eq!(sr(&mut flash, 1, 999_999 * US), QW | BSY);
        assert_eq!(sr(&mut flash, 1, 1_000_000 * US), EOP);
        flash.write(CR, 4, BER | SER | START, 0);
        assert_eq!(
            flash.take_ops(),
            vec![FlashOp::Erase {
                offset: 0,
                len: BANK_SIZE
            }]
        );
    }

    #[test]
    fn write_protected_sectors_are_left_alone() {
        let mut flash = unlocked();
        flash.option_bytes.wpsn[0] = 0xFE;
        flash.write(CR, 4, SER | START, 0);
        assert_eq!(sr(&mut flash, 0, 0), WRPERR);
        flash.write(CR, 4, PG, 0);
        flash.program(SECTOR_SIZE, &[0; 32], 0);
        flash.program(0, &[0; 32], 0);
        assert_eq!(flash.take_ops().len(), 1, "sector 1 only");
    }

    #[test]
    fn option_bytes_change_only_unlocked() {
        let mut flash = Flash::default();
        assert_eq!(flash.read(OPTSR_CUR, 4, 0), 0x03C6_AAF0);
        assert_eq!(flash.option_bytes.rdp_level(), 0);
        assert_eq!(flash.read(OPTCR, 4, 0), OPTLOCK);
        flash.write(OPTSR_PRG, 4, 0x03C6_AAF4, 0);
        assert_eq!(
            flash.read(OPTSR_PRG, 4, 0),
            0x03C6_AAF0,
            "ignored while locked"
        );
        flash.write(OPTKEYR, 4, OPTKEY1, 0);
        flash.write(OPTKEYR, 4, OPTKEY2, 0);
        flash.write(OPTSR_PRG, 4, 0x03C6_AAF4, 0);
        flash.write(OPTCR, 4, OPTSTART, 0);
        assert_eq!(flash.read(OPTSR_CUR, 4, 0), 0x03C6_AAF5, "busy");
        assert_eq!(flash.read(OPTSR_CUR, 4, 20 * PS_PER_MS), 0x03C6_AAF4);
        let kept = flash.after_reset();
        assert_eq!(kept.option_bytes.optsr, 0x03C6_AAF4);
    }
}
