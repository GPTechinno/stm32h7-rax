//! DMA1, DMA2 (RM0399 section 16) and DMAMUX1 (section 17): eight streams
//! each, the request of stream `n` of DMA1 (of DMA2) being the one DMAMUX1
//! channel `n` (`8 + n`) selects by DMAREQ_ID.
//!
//! An enabled stream moves NDTR data items of PSIZE while its request is up
//! (memory-to-memory streams without one): peripheral to memory, memory to
//! peripheral or memory to memory (DIR), the addresses incremented by PINC
//! and MINC, the memory side taken by the same item size (its FIFO packing
//! to MSIZE has the same effect on memory). HTIF at half the items, TCIF at
//! the end, which disables the stream unless circular (CIRC) or double
//! buffered (DBM, the memory address switching between M0AR and M1AR with
//! CT); a stream disabled by software sets TCIF. An access outside the
//! memories DMA1 and DMA2 reach (the TCMs) sets TEIF and disables the
//! stream. The items move between slices of instructions, the machine
//! doing the accesses ([`DmaItem`]), so a transfer takes no time.
//!
//! Not modelled: priorities (streams are served in turn), bursts, the FIFO
//! threshold and its errors, DMAMUX1's synchronisation and request
//! generators.

use super::regfile::{RegFile, sub_read, sub_write};

const LISR: u32 = 0x00;
const HISR: u32 = 0x04;
const LIFCR: u32 = 0x08;
const HIFCR: u32 = 0x0C;
const STREAMS: u32 = 0x10;

// SxCR
const EN: u32 = 1 << 0;
const DMEIE: u32 = 1 << 1;
const TEIE: u32 = 1 << 2;
const HTIE: u32 = 1 << 3;
const TCIE: u32 = 1 << 4;
const CIRC: u32 = 1 << 8;
const PINC: u32 = 1 << 9;
const MINC: u32 = 1 << 10;
const DBM: u32 = 1 << 18;
const CT: u32 = 1 << 19;
// SxFCR
const FEIE: u32 = 1 << 7;
// the flags of a stream
const FEIF: u32 = 1 << 0;
const DMEIF: u32 = 1 << 2;
const TEIF: u32 = 1 << 3;
const HTIF: u32 = 1 << 4;
const TCIF: u32 = 1 << 5;
/// Where each stream's flags sit in LISR (streams 0-3) and HISR (4-7).
const FLAG_SHIFT: [u32; 4] = [0, 6, 16, 22];

/// The interrupt lines of DMA1 and DMA2's streams.
pub const IRQS: [[u16; 8]; 2] = [
    [11, 12, 13, 14, 15, 16, 17, 47],
    [56, 57, 58, 59, 60, 68, 69, 70],
];

#[derive(Default)]
struct Stream {
    cr: u32,
    ndtr: u32,
    par: u32,
    m0ar: u32,
    m1ar: u32,
    fcr: u32,
    flags: u32,
    /// The items of the transfer (NDTR at the start), and the addresses of
    /// the next one.
    total: u32,
    peripheral: u32,
    memory: u32,
}

impl Stream {
    fn new() -> Self {
        Self {
            fcr: 0x21,
            ..Self::default()
        }
    }

    fn enabled(&self) -> bool {
        self.cr & EN != 0
    }

    /// DIR: 0 peripheral to memory, 1 memory to peripheral, 2 memory to
    /// memory.
    fn direction(&self) -> u32 {
        (self.cr >> 6) & 3
    }

    fn item_size(&self) -> u32 {
        1 << ((self.cr >> 11) & 3).min(2)
    }

    fn start(&mut self) {
        self.total = self.ndtr & 0xFFFF;
        self.peripheral = self.par;
        self.memory = if self.cr & (DBM | CT) == DBM | CT {
            self.m1ar
        } else {
            self.m0ar
        };
        if self.total == 0 {
            self.cr &= !EN;
        }
    }

    fn irq(&self) -> bool {
        let on = |enable: bool, flag: u32| enable && self.flags & flag != 0;
        on(self.cr & TCIE != 0, TCIF)
            || on(self.cr & HTIE != 0, HTIF)
            || on(self.cr & TEIE != 0, TEIF)
            || on(self.cr & DMEIE != 0, DMEIF)
            || on(self.fcr & FEIE != 0, FEIF)
    }
}

pub struct Dma {
    streams: [Stream; 8],
}

impl Default for Dma {
    fn default() -> Self {
        Self::new()
    }
}

/// One data item a stream moves: `size` bytes from `source` to
/// `destination`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DmaItem {
    /// 0-7 for DMA1's streams, 8-15 for DMA2's.
    pub stream: usize,
    pub source: u32,
    pub destination: u32,
    pub size: usize,
}

impl Dma {
    pub fn new() -> Self {
        Self {
            streams: std::array::from_fn(|_| Stream::new()),
        }
    }

    /// The interrupt lines of the streams that are high.
    pub fn irqs(&self) -> [bool; 8] {
        std::array::from_fn(|i| self.streams[i].irq())
    }

    /// The streams wanting to move an item: enabled, with items left; and
    /// whether each needs a request (not memory to memory). Their DMAMUX
    /// channel is their index (plus 8 for DMA2).
    pub fn active(&self) -> impl Iterator<Item = (usize, bool)> + '_ {
        self.streams
            .iter()
            .enumerate()
            .filter(|(_, s)| s.enabled() && s.ndtr > 0)
            .map(|(i, s)| (i, s.direction() != 2))
    }

    /// The next item of stream `index`.
    pub fn item(&self, index: usize, controller: usize) -> DmaItem {
        let s = &self.streams[index];
        let (source, destination) = match s.direction() {
            1 => (s.memory, s.peripheral),
            _ => (s.peripheral, s.memory),
        };
        DmaItem {
            stream: 8 * controller + index,
            source,
            destination,
            size: s.item_size() as usize,
        }
    }

    /// Stream `index` moved its item, or failed to.
    pub fn moved(&mut self, index: usize, ok: bool) {
        let s = &mut self.streams[index];
        if !ok {
            s.flags |= TEIF;
            s.cr &= !EN;
            return;
        }
        let size = s.item_size();
        s.ndtr -= 1;
        // memory to memory takes the source from PAR and increments it by PINC
        if s.cr & PINC != 0 {
            s.peripheral += size;
        }
        if s.cr & MINC != 0 {
            s.memory += size;
        }
        if s.ndtr == s.total / 2 {
            s.flags |= HTIF;
        }
        if s.ndtr == 0 {
            s.flags |= TCIF;
            if s.cr & DBM != 0 {
                s.cr ^= CT;
                s.ndtr = s.total;
                s.peripheral = s.par;
                s.memory = if s.cr & CT != 0 { s.m1ar } else { s.m0ar };
            } else if s.cr & CIRC != 0 {
                s.ndtr = s.total;
                s.peripheral = s.par;
                s.memory = s.m0ar;
            } else {
                s.cr &= !EN;
            }
        }
    }

    pub fn read(&self, offset: u32, size: u32) -> u32 {
        let word = match offset & !3 {
            LISR | HISR => {
                let first = if offset & !3 == HISR { 4 } else { 0 };
                (0..4).fold(0, |isr, i| {
                    isr | (self.streams[first + i].flags << FLAG_SHIFT[i])
                })
            }
            LIFCR | HIFCR => 0,
            o @ STREAMS..0xD0 => {
                let s = &self.streams[((o - STREAMS) / 0x18) as usize];
                match (o - STREAMS) % 0x18 {
                    0x00 => s.cr,
                    0x04 => s.ndtr,
                    0x08 => s.par,
                    0x0C => s.m0ar,
                    0x10 => s.m1ar,
                    _ => s.fcr,
                }
            }
            _ => 0,
        };
        sub_read(word, offset, size)
    }

    pub fn write(&mut self, offset: u32, size: u32, value: u32) {
        let word = |old: u32| sub_write(old, offset, size, value);
        match offset & !3 {
            o @ (LIFCR | HIFCR) => {
                let first = if o == HIFCR { 4 } else { 0 };
                let clear = word(0);
                for (stream, shift) in self.streams[first..first + 4].iter_mut().zip(FLAG_SHIFT) {
                    stream.flags &= !((clear >> shift) & 0x3D);
                }
            }
            o @ STREAMS..0xD0 => {
                let s = &mut self.streams[((o - STREAMS) / 0x18) as usize];
                match (o - STREAMS) % 0x18 {
                    0x00 => {
                        let was_enabled = s.enabled();
                        s.cr = word(s.cr) & 0x03FF_FFFF;
                        if !was_enabled && s.enabled() {
                            s.start();
                        } else if was_enabled && !s.enabled() {
                            s.flags |= TCIF;
                        }
                    }
                    // the configuration only changes while the stream is off
                    0x04 if !s.enabled() => s.ndtr = word(s.ndtr) & 0xFFFF,
                    0x08 if !s.enabled() => s.par = word(s.par),
                    0x0C => s.m0ar = word(s.m0ar),
                    0x10 => s.m1ar = word(s.m1ar),
                    0x14 => s.fcr = (word(s.fcr) & 0x87) | (s.fcr & 0x38),
                    _ => {}
                }
            }
            _ => {}
        }
    }
}

/// DMAMUX1: its 16 channels' request selections, the rest kept.
pub struct DmaMux {
    channels: [u32; 16],
    other: RegFile,
}

impl Default for DmaMux {
    fn default() -> Self {
        Self::new()
    }
}

impl DmaMux {
    pub fn new() -> Self {
        Self {
            channels: [0; 16],
            other: RegFile::default(),
        }
    }

    /// The request channel `channel` selects (DMAREQ_ID), 0 for none.
    pub fn request(&self, channel: usize) -> u32 {
        self.channels[channel] & 0x7F
    }

    pub fn read(&self, offset: u32, size: u32) -> u32 {
        match offset & !3 {
            o @ 0..0x40 => sub_read(self.channels[(o / 4) as usize], offset, size),
            _ => self.other.read(offset, size),
        }
    }

    pub fn write(&mut self, offset: u32, size: u32, value: u32) {
        match offset & !3 {
            o @ 0..0x40 => {
                let channel = &mut self.channels[(o / 4) as usize];
                *channel = sub_write(*channel, offset, size, value);
            }
            _ => self.other.write(offset, size, value),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const S5CR: u32 = STREAMS + 5 * 0x18;

    /// Stream 5 from memory at 0x2400_0000 to a peripheral, `items` bytes.
    fn stream5(items: u32, cr: u32) -> Dma {
        let mut dma = Dma::new();
        dma.write(S5CR + 0x04, 4, items);
        dma.write(S5CR + 0x08, 4, 0x4001_3020);
        dma.write(S5CR + 0x0C, 4, 0x2400_0000);
        dma.write(S5CR, 4, (1 << 6) | MINC | TCIE | cr | EN);
        dma
    }

    #[test]
    fn a_stream_moves_its_items_then_stops() {
        let mut dma = stream5(4, HTIE);
        assert_eq!(dma.active().collect::<Vec<_>>(), [(5, true)]);
        for i in 0..4 {
            let item = dma.item(5, 1);
            assert_eq!(
                (item.stream, item.source, item.destination, item.size),
                (13, 0x2400_0000 + i, 0x4001_3020, 1)
            );
            dma.moved(5, true);
            if i == 1 {
                assert_eq!(dma.read(HISR, 4), HTIF << 6);
                assert!(dma.irqs()[5]);
                dma.write(HIFCR, 4, HTIF << 6);
            }
        }
        assert_eq!(dma.read(HISR, 4), TCIF << 6);
        assert_eq!(dma.read(S5CR, 4) & EN, 0, "disabled at the end");
        assert_eq!(dma.read(S5CR + 0x04, 4), 0);
        assert!(dma.active().next().is_none());
    }

    #[test]
    fn a_circular_stream_starts_again() {
        let mut dma = stream5(2, CIRC);
        dma.moved(5, true);
        dma.moved(5, true);
        assert_eq!(dma.read(S5CR + 0x04, 4), 2);
        assert_eq!(dma.item(5, 1).source, 0x2400_0000);
        assert_eq!(dma.read(S5CR, 4) & EN, EN);
    }

    #[test]
    fn an_error_or_a_software_disable_stop_the_stream() {
        let mut dma = stream5(4, TEIE);
        dma.moved(5, false);
        assert_eq!(dma.read(HISR, 4), TEIF << 6);
        assert_eq!(dma.read(S5CR, 4) & EN, 0);
        let mut dma = stream5(4, 0);
        dma.moved(5, true);
        dma.write(S5CR, 4, (1 << 6) | MINC);
        assert_eq!(dma.read(HISR, 4), TCIF << 6);
        assert_eq!(dma.read(S5CR + 0x04, 4), 3);
    }
}
