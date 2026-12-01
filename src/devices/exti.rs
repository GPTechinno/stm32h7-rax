//! EXTI, the extended interrupt controller, for the Cortex-M7 (RM0399
//! section 21): the configurable lines 0 to 15, each the pin of that number
//! of the port SYSCFG_EXTICR selects, raise their pending bit (C1PR) on the
//! edges RTSR and FTSR select, or on a write of SWIER, while unmasked in
//! C1IMR; a pending line holds its NVIC line high until C1PR is written
//! with 1. The other registers keep what is written.

use super::regfile::{RegFile, sub_read, sub_write};

const RTSR1: u32 = 0x00;
const FTSR1: u32 = 0x04;
const SWIER1: u32 = 0x08;
const C1IMR1: u32 = 0x80;
const C1PR1: u32 = 0x88;
/// The configurable lines (the GPIO pins).
const LINES: u32 = 0xFFFF;

/// The NVIC lines of EXTI lines 0 to 15: EXTI0-4, EXTI9_5, EXTI15_10.
pub const IRQ_EXTI0: u16 = 6;
pub const IRQ_EXTI9_5: u16 = 23;
pub const IRQ_EXTI15_10: u16 = 40;

pub struct Exti {
    rtsr: u32,
    ftsr: u32,
    imr: u32,
    pending: u32,
    other: RegFile,
}

impl Default for Exti {
    fn default() -> Self {
        Self::new()
    }
}

impl Exti {
    pub fn new() -> Self {
        Self {
            rtsr: 0,
            ftsr: 0,
            // the direct lines 22 to 31 unmasked
            imr: 0xFFC0_0000,
            pending: 0,
            other: RegFile::default(),
        }
    }

    /// An edge on line `line` (0-15): rising, or falling.
    pub fn edge(&mut self, line: u32, rising: bool) {
        let bit = 1 << line;
        let selected = if rising { self.rtsr } else { self.ftsr };
        if selected & bit != 0 {
            self.trigger(bit);
        }
    }

    fn trigger(&mut self, lines: u32) {
        self.pending |= lines & self.imr & LINES;
    }

    /// The NVIC lines that are high.
    pub fn irq_lines(&self) -> impl Iterator<Item = u16> + '_ {
        let pending = self.pending & self.imr;
        let single = (0..5).filter(move |l| pending & (1 << l) != 0);
        let shared = [(0x03E0, IRQ_EXTI9_5), (0xFC00, IRQ_EXTI15_10)]
            .into_iter()
            .filter(move |&(mask, _)| pending & mask != 0)
            .map(|(_, irq)| irq);
        single.map(|l| IRQ_EXTI0 + l as u16).chain(shared)
    }

    pub fn read(&self, offset: u32, size: u32) -> u32 {
        let word = match offset & !3 {
            RTSR1 => self.rtsr,
            FTSR1 => self.ftsr,
            SWIER1 => 0,
            C1IMR1 => self.imr,
            C1PR1 => self.pending,
            _ => return self.other.read(offset, size),
        };
        sub_read(word, offset, size)
    }

    pub fn write(&mut self, offset: u32, size: u32, value: u32) {
        let word = |old: u32| sub_write(old, offset, size, value);
        match offset & !3 {
            RTSR1 => self.rtsr = word(self.rtsr) & 0x003F_FFFF,
            FTSR1 => self.ftsr = word(self.ftsr) & 0x003F_FFFF,
            SWIER1 => self.trigger(word(0)),
            C1IMR1 => self.imr = word(self.imr),
            C1PR1 => self.pending &= !word(0),
            _ => self.other.write(offset, size, value),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn selected_edges_of_unmasked_lines_pend_until_cleared() {
        let mut exti = Exti::new();
        exti.write(FTSR1, 4, 1 << 0);
        exti.write(RTSR1, 4, (1 << 3) | (1 << 8));
        exti.write(FTSR1, 4, (1 << 0) | (1 << 8));
        exti.edge(0, false);
        assert_eq!(exti.read(C1PR1, 4), 0, "masked");
        exti.write(C1IMR1, 4, 0xFFC0_0000 | (1 << 0) | (1 << 8) | (1 << 12));
        exti.edge(0, true);
        assert_eq!(exti.read(C1PR1, 4), 0, "not a selected edge");
        exti.edge(0, false);
        exti.edge(8, true);
        assert_eq!(exti.read(C1PR1, 4), (1 << 0) | (1 << 8));
        assert_eq!(
            exti.irq_lines().collect::<Vec<_>>(),
            [IRQ_EXTI0, IRQ_EXTI9_5]
        );
        exti.write(C1PR1, 4, 1 << 0);
        assert_eq!(exti.irq_lines().collect::<Vec<_>>(), [IRQ_EXTI9_5]);
        // a software trigger
        exti.write(SWIER1, 4, 1 << 12);
        assert_eq!(exti.read(SWIER1, 4), 0);
        assert_eq!(
            exti.irq_lines().collect::<Vec<_>>(),
            [IRQ_EXTI9_5, IRQ_EXTI15_10]
        );
    }
}
