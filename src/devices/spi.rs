//! SPI (RM0399 section 52), as a master: the board's [`SpiDevice`] answers
//! each frame as it starts.
//!
//! With SPE, CSTART starts a transfer of TSIZE frames (0: until suspended
//! or disabled) of DSIZE + 1 bits. In full duplex, simplex transmit and
//! half-duplex transmit (HDDIR) a frame goes out once the firmware has
//! written it to TXDR and the bus is free; in simplex receive and
//! half-duplex receive the master clocks frames out by itself. A frame
//! takes its bits at SCK, the kernel clock from the RCC divided by MBR (/2
//! to /256); MSSI idle cycles go before the first frame of a transfer, MIDI
//! after each frame. Without a kernel clock a frame takes no time. Frames
//! received, once their last bit is in, fill the RX FIFO. In full
//! duplex a frame received with the RX FIFO full is lost and sets OVR,
//! unless MASRX is set or the RX DMA reads the FIFO (standing in for its
//! pace): then the full FIFO holds the transfer until RXDR is read, as it
//! always does when only receiving. An
//! access of TXDR or RXDR wider than a frame packs several. The FIFOs hold
//! 16 bytes (SPI1-3) or 8 (SPI4-6). TXP and RXP follow the FIFO levels by
//! packets of FTHLV + 1 frames, RXWNE and RXPLVL the frames received; TXTF
//! once TSIZE frames are written, EOT and TXC once they are out, which ends
//! the transfer (CSTART clears). CSUSP suspends it (SUSP). Clearing SPE
//! empties the FIFOs, drops the frame on the bus and clears OVR, the other
//! flags waiting for IFCR. NSS driven by the SPI (SSOE) reaches the device:
//! active from the first frame of a transfer to its end, and between frames
//! with SSOM and MIDI above 1. TXDMAEN and RXDMAEN ask the DMA for frames on
//! TXP and RXP while SPE is set.
//!
//! Not modelled: slave mode, CRC, I2S, underrun, the mode fault.

use std::collections::VecDeque;

use super::regfile::{sub_read, sub_write};

const PS_PER_S: u64 = 1_000_000_000_000;

const CR1: u32 = 0x00;
const CR2: u32 = 0x04;
const CFG1: u32 = 0x08;
const CFG2: u32 = 0x0C;
const IER: u32 = 0x10;
const SR: u32 = 0x14;
const IFCR: u32 = 0x18;
const TXDR: u32 = 0x20;
const RXDR: u32 = 0x30;
const CRCPOLY: u32 = 0x40;
const UDRDR: u32 = 0x4C;
const I2SCFGR: u32 = 0x50;

// CR1
const SPE: u32 = 1 << 0;
const MASRX: u32 = 1 << 8;
const CSTART: u32 = 1 << 9;
const CSUSP: u32 = 1 << 10;
const HDDIR: u32 = 1 << 11;
// CFG1
const RXDMAEN: u32 = 1 << 14;
const TXDMAEN: u32 = 1 << 15;
// CFG2
const MASTER: u32 = 1 << 22;
const SSOM: u32 = 1 << 30;
const SSOE: u32 = 1 << 29;
// SR, IER, IFCR
const RXP: u32 = 1 << 0;
const TXP: u32 = 1 << 1;
const DXP: u32 = 1 << 2;
const EOT: u32 = 1 << 3;
const OVR: u32 = 1 << 6;
const TXTF: u32 = 1 << 4;
const SUSP: u32 = 1 << 11;
const TXC: u32 = 1 << 12;
const RXWNE: u32 = 1 << 15;
/// The flags IFCR clears: EOT, TXTF, UDR, OVR, CRCE, TIFRE, MODF, TSERF,
/// SUSP.
const CLEARABLE: u32 = 0x0FF8;

/// The device on an SPI bus.
pub trait SpiDevice: Send {
    /// A frame of `bits` bits (4 to 32) the master shifts out, `word` on
    /// MOSI: what the device shifts back on MISO.
    fn transfer(&mut self, word: u32, bits: u8) -> u32;
    /// [`SpiDevice::transfer`] for a frame whose first bit starts at `at`
    /// picoseconds, at `sck_hz` (0 without a kernel clock).
    fn transfer_at(&mut self, word: u32, bits: u8, _at: u64, _sck_hz: u64) -> u32 {
        self.transfer(word, bits)
    }
    /// The NSS output the SPI drives itself (SSOE) becomes active or
    /// inactive (whatever its polarity, SSIOP).
    fn nss(&mut self, _active: bool) {}
}

/// The frame on the bus.
struct Shifting {
    /// What the device shifted back.
    back: u32,
    /// Whether it goes to the RX FIFO.
    receiving: bool,
    /// When its last bit is in, picoseconds.
    end: u64,
}

pub struct Spi {
    cr1: u32,
    cr2: u32,
    cfg1: u32,
    cfg2: u32,
    ier: u32,
    crcpoly: u32,
    udrdr: u32,
    i2scfgr: u32,
    /// EOT, TXTF, OVR, SUSP.
    flags: u32,
    tx: VecDeque<u32>,
    rx: VecDeque<u32>,
    /// FIFO size, bytes.
    fifo_bytes: usize,
    /// A transfer under way (CSTART), and its frames out.
    started: bool,
    sent: u32,
    /// Frames written to TXDR for the transfer.
    loaded: u32,
    nss_active: bool,
    /// The kernel clock, Hz.
    clock_hz: u64,
    /// The last time seen, picoseconds.
    now: u64,
    shifting: Option<Shifting>,
    /// When the bus can start the next frame: MIDI after the last one.
    free_at: u64,
    /// The next frame is the transfer's first: MSSI goes before it.
    first: bool,
    pub device: Option<Box<dyn SpiDevice>>,
}

impl Spi {
    /// An SPI whose FIFOs hold `fifo_bytes` each.
    pub fn new(fifo_bytes: usize) -> Self {
        Self {
            cr1: 0,
            cr2: 0,
            cfg1: 0x0007_0007,
            cfg2: 0,
            ier: 0,
            crcpoly: 0x107,
            udrdr: 0,
            i2scfgr: 0,
            flags: 0,
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            fifo_bytes,
            started: false,
            sent: 0,
            loaded: 0,
            nss_active: false,
            clock_hz: 0,
            now: 0,
            shifting: None,
            free_at: 0,
            first: false,
            device: None,
        }
    }

    /// The kernel clock, Hz, from the RCC.
    pub fn set_clock(&mut self, hz: u64) {
        self.clock_hz = hz;
    }

    /// The MBR divisor: 2 to 256.
    fn divisor(&self) -> u64 {
        2 << ((self.cfg1 >> 28) & 7)
    }

    /// SCK, Hz; 0 without a kernel clock.
    pub fn sck_hz(&self) -> u64 {
        self.clock_hz / self.divisor()
    }

    /// The length of `cycles` SCK cycles, picoseconds; 0 without a kernel
    /// clock.
    fn cycles(&self, cycles: u64) -> u64 {
        if self.clock_hz == 0 {
            return 0;
        }
        cycles * self.divisor() * PS_PER_S / self.clock_hz
    }

    /// No frame on the bus: [`Spi::update`] has nothing to do.
    pub fn is_idle(&self) -> bool {
        self.shifting.is_none()
    }

    /// Bits a frame.
    pub fn bits(&self) -> u8 {
        ((self.cfg1 & 0x1F) as u8 + 1).max(4)
    }

    fn mask(&self) -> u32 {
        if self.bits() >= 32 {
            u32::MAX
        } else {
            (1 << self.bits()) - 1
        }
    }

    fn frame_bytes(&self) -> usize {
        match self.bits() {
            0..=8 => 1,
            9..=16 => 2,
            _ => 4,
        }
    }

    fn capacity(&self) -> usize {
        (self.fifo_bytes / self.frame_bytes()).max(1)
    }

    /// Frames a packet: FTHLV + 1.
    fn packet(&self) -> usize {
        ((self.cfg1 >> 5) & 0xF) as usize + 1
    }

    fn tsize(&self) -> u32 {
        self.cr2 & 0xFFFF
    }

    /// COMM: 0 full duplex, 1 simplex transmit, 2 simplex receive, 3
    /// half-duplex.
    fn comm(&self) -> u32 {
        (self.cfg2 >> 17) & 3
    }

    fn transmitting(&self) -> bool {
        match self.comm() {
            0 | 1 => true,
            3 => self.cr1 & HDDIR != 0,
            _ => false,
        }
    }

    fn receiving(&self) -> bool {
        match self.comm() {
            0 | 2 => true,
            3 => self.cr1 & HDDIR == 0,
            _ => false,
        }
    }

    fn drives_nss(&self) -> bool {
        self.cfg2 & (MASTER | SSOE) == MASTER | SSOE
    }

    fn set_nss(&mut self, active: bool) {
        if self.nss_active != active {
            self.nss_active = active;
            if let Some(device) = self.device.as_mut() {
                device.nss(active);
            }
        }
    }

    /// Whether the DMA is asked for a frame to transmit, or to read one:
    /// only while the SPI is enabled, TXP and RXP following the FIFOs then.
    pub fn tx_request(&self) -> bool {
        self.cr1 & SPE != 0 && self.cfg1 & TXDMAEN != 0 && self.sr() & TXP != 0
    }

    pub fn rx_request(&self) -> bool {
        self.cr1 & SPE != 0 && self.cfg1 & RXDMAEN != 0 && self.sr() & RXP != 0
    }

    /// Whether a full RX FIFO loses the frames received rather than holding
    /// the transfer: in full duplex, without MASRX nor the RX DMA.
    fn overruns(&self) -> bool {
        self.comm() == 0 && self.cr1 & MASRX == 0 && self.cfg1 & RXDMAEN == 0
    }

    /// Advances to `now`: the frame on the bus ends once its last bit is
    /// in, and the next starts when it can; returns when the frame on the
    /// bus ends.
    pub fn update(&mut self, now: u64) -> Option<u64> {
        self.advance(now);
        self.shifting.as_ref().map(|frame| frame.end)
    }

    /// Ends the frames whose last bit is in by `now` and starts those that
    /// can go. A frame waiting at the last call was ready then: it starts
    /// at that time, or when the bus becomes free after it.
    fn advance(&mut self, now: u64) {
        let ready = self.now;
        self.now = self.now.max(now);
        loop {
            if let Some(end) = self.shifting.as_ref().map(|frame| frame.end) {
                if end > self.now {
                    return;
                }
                self.end_frame();
            }
            if !self.start_frame(ready) {
                return;
            }
        }
    }

    /// Puts the next frame on the bus, if one can go; it starts once the
    /// bus is free and not before `ready`.
    fn start_frame(&mut self, ready: u64) -> bool {
        if !self.started || self.cr1 & SPE == 0 || self.cfg2 & MASTER == 0 {
            return false;
        }
        let (transmitting, receiving) = (self.transmitting(), self.receiving());
        let (tsize, bits, mask) = (self.tsize(), self.bits(), self.mask());
        if tsize != 0 && self.sent >= tsize {
            return false;
        }
        if receiving && self.rx.len() >= self.capacity() && !self.overruns() {
            return false;
        }
        let word = if transmitting {
            match self.tx.pop_front() {
                Some(word) => word,
                None => return false,
            }
        } else {
            mask
        };
        if self.drives_nss() {
            self.set_nss(true);
        }
        let mut start = self.free_at.max(ready);
        if self.first {
            self.first = false;
            start += self.cycles(u64::from(self.cfg2 & 0xF));
        }
        let sck_hz = self.sck_hz();
        let back = self
            .device
            .as_mut()
            .map_or(mask, |d| d.transfer_at(word & mask, bits, start, sck_hz));
        let end = start + self.cycles(u64::from(bits));
        self.shifting = Some(Shifting {
            back: back & mask,
            receiving,
            end,
        });
        true
    }

    /// The frame on the bus is out, and received.
    fn end_frame(&mut self) {
        let Some(frame) = self.shifting.take() else {
            return;
        };
        if frame.receiving {
            if self.rx.len() < self.capacity() {
                self.rx.push_back(frame.back);
            } else {
                self.flags |= OVR;
            }
        }
        self.sent += 1;
        self.free_at = frame.end + self.cycles(u64::from((self.cfg2 >> 4) & 0xF));
        let tsize = self.tsize();
        let interleaved = self.cfg2 & SSOM != 0 && (self.cfg2 >> 4) & 0xF > 1;
        if interleaved && self.drives_nss() && (tsize == 0 || self.sent < tsize) {
            self.set_nss(false);
        }
        if tsize != 0 && self.sent >= tsize {
            self.flags |= EOT;
            self.started = false;
            self.loaded = 0;
            self.set_nss(false);
        }
    }

    fn sr(&self) -> u32 {
        let mut sr = self.flags;
        let room = self.capacity().saturating_sub(self.tx.len());
        let all_loaded = self.tsize() != 0 && self.flags & TXTF != 0;
        if room >= self.packet() && !all_loaded {
            sr |= TXP;
        }
        let ended = self.flags & EOT != 0 || !self.started;
        if self.rx.len() >= self.packet() || (ended && !self.rx.is_empty()) {
            sr |= RXP;
        }
        if sr & (TXP | RXP) == TXP | RXP {
            sr |= DXP;
        }
        if self.tx.is_empty() && !self.started && self.shifting.is_none() {
            sr |= TXC;
        }
        let rx_bytes = self.rx.len() * self.frame_bytes();
        if rx_bytes >= 4 {
            sr |= RXWNE;
        } else if self.frame_bytes() < 4 {
            sr |= (self.rx.len() as u32 & 3) << 13;
        }
        let left = self.tsize().saturating_sub(self.sent);
        sr | (left << 16)
    }

    /// The interrupt line.
    pub fn irq(&self) -> bool {
        // EOTIE covers EOT, SUSP and TXC
        let sr = self.sr();
        let mut enabled = self.ier & 0x7FF;
        if enabled & EOT != 0 {
            enabled |= SUSP | TXC;
        }
        sr & enabled & (0x7FF | SUSP | TXC) != 0
    }

    /// A read at `now` picoseconds.
    pub fn read(&mut self, offset: u32, size: u32, now: u64) -> u32 {
        self.advance(now);
        let word = match offset & !3 {
            CR1 => self.cr1 | if self.started { CSTART } else { 0 },
            CR2 => self.cr2,
            CFG1 => self.cfg1,
            CFG2 => self.cfg2,
            IER => self.ier,
            SR => self.sr(),
            CRCPOLY => self.crcpoly,
            UDRDR => self.udrdr,
            I2SCFGR => self.i2scfgr,
            RXDR => {
                // as many frames as the access holds, from the low bits
                let frames = (size as usize / self.frame_bytes()).max(1);
                let width = 8 * self.frame_bytes() as u32;
                let mut value = 0;
                for i in 0..frames {
                    let frame = self.rx.pop_front().unwrap_or(0);
                    if width < 32 {
                        value |= frame << (width * i as u32);
                    } else {
                        value = frame;
                    }
                }
                self.advance(now);
                return value;
            }
            _ => 0,
        };
        sub_read(word, offset, size)
    }

    /// A write at `now` picoseconds.
    pub fn write(&mut self, offset: u32, size: u32, value: u32, now: u64) {
        self.advance(now);
        let word = |old: u32| sub_write(old, offset, size, value);
        match offset & !3 {
            CR1 => {
                let was_enabled = self.cr1 & SPE != 0;
                let new = word(self.cr1);
                self.cr1 = new & !(CSTART | CSUSP);
                if new & SPE == 0 {
                    if was_enabled {
                        self.disable();
                    }
                } else {
                    if !was_enabled {
                        self.loaded = 0;
                    }
                    if new & CSUSP != 0 && self.started {
                        self.started = false;
                        self.flags |= SUSP;
                        self.set_nss(false);
                    } else if new & CSTART != 0 && !self.started && self.cfg2 & MASTER != 0 {
                        self.started = true;
                        self.first = true;
                        self.sent = 0;
                        self.flags &= !EOT;
                    }
                }
            }
            CR2 => self.cr2 = word(self.cr2),
            CFG1 => self.cfg1 = word(self.cfg1),
            CFG2 => self.cfg2 = word(self.cfg2),
            IER => self.ier = word(self.ier),
            IFCR => self.flags &= !(word(0) & CLEARABLE),
            CRCPOLY => self.crcpoly = word(self.crcpoly),
            UDRDR => self.udrdr = word(self.udrdr),
            I2SCFGR => self.i2scfgr = word(self.i2scfgr),
            TXDR => {
                let frames = (size as usize / self.frame_bytes()).max(1);
                let width = 8 * self.frame_bytes() as u32;
                for i in 0..frames {
                    if self.tx.len() >= self.capacity() {
                        break;
                    }
                    let frame = if width < 32 {
                        (value >> (width * i as u32)) & ((1 << width) - 1)
                    } else {
                        value
                    };
                    self.tx.push_back(frame);
                    self.loaded += 1;
                }
                if self.tsize() != 0 && self.loaded >= self.tsize() {
                    self.flags |= TXTF;
                }
            }
            _ => {}
        }
        self.advance(now);
    }

    /// SPE cleared: the transfer stops, the frame on the bus is dropped, the
    /// FIFOs empty and OVR clears (the other flags wait for IFCR).
    fn disable(&mut self) {
        self.started = false;
        self.shifting = None;
        self.tx.clear();
        self.rx.clear();
        self.flags &= !OVR;
        self.set_nss(false);
    }
}

#[cfg(test)]
mod tests {
    use std::sync::{Arc, Mutex};

    use super::*;

    /// Answers each frame with its complement; records frames and NSS.
    struct Device(Arc<Mutex<Vec<String>>>);

    impl SpiDevice for Device {
        fn transfer(&mut self, word: u32, bits: u8) -> u32 {
            self.0.lock().unwrap().push(format!("{word:#x}/{bits}"));
            !word
        }
        fn nss(&mut self, active: bool) {
            self.0.lock().unwrap().push(format!("nss {active}"));
        }
    }

    fn spi(cfg2: u32) -> (Spi, Arc<Mutex<Vec<String>>>) {
        let log = Arc::new(Mutex::new(Vec::new()));
        let mut spi = Spi::new(16);
        spi.device = Some(Box::new(Device(log.clone())));
        spi.write(CFG2, 4, MASTER | cfg2, 0);
        (spi, log)
    }

    #[test]
    fn a_full_duplex_transfer_of_tsize_frames() {
        let (mut spi, log) = spi(0);
        spi.write(CR2, 4, 3, 0);
        spi.write(CR1, 4, SPE, 0);
        spi.write(CR1, 4, SPE | CSTART, 0);
        assert_eq!(spi.read(SR, 4, 0) & (TXP | RXP | EOT), TXP);
        spi.write(TXDR, 1, 0x12, 0);
        assert_eq!(spi.read(SR, 4, 0) & (RXP | RXWNE), RXP);
        assert_eq!(spi.read(RXDR, 1, 0), 0xED);
        // two frames packed in a half-word
        spi.write(TXDR, 2, 0x5634, 0);
        assert_eq!(spi.read(SR, 4, 0) & (TXTF | EOT | TXC), TXTF | EOT | TXC);
        assert_eq!(spi.read(CR1, 4, 0) & CSTART, 0, "ended");
        assert_eq!(spi.read(RXDR, 2, 0), 0xA9CB);
        spi.write(IFCR, 4, EOT | TXTF, 0);
        assert_eq!(spi.read(SR, 4, 0) & (EOT | TXTF), 0);
        assert_eq!(*log.lock().unwrap(), ["0x12/8", "0x34/8", "0x56/8"]);
    }

    #[test]
    fn full_duplex_without_reading_overruns_unless_masrx() {
        // HAL_SPI_Transmit keeps full duplex and never reads RXDR
        let (mut spi, log) = spi(0);
        spi.write(CR2, 4, 480, 0);
        spi.write(CR1, 4, SPE | CSTART, 0);
        for i in 0..480 {
            assert_ne!(spi.read(SR, 4, 0) & TXP, 0, "frame {i}");
            spi.write(TXDR, 1, i, 0);
        }
        assert_eq!(log.lock().unwrap().len(), 480);
        assert_eq!(spi.read(SR, 4, 0) & (EOT | OVR), EOT | OVR);
        // disabling the SPI clears OVR, not EOT
        spi.write(CR1, 4, 0, 0);
        assert_eq!(spi.read(SR, 4, 0) & (EOT | OVR), EOT);
        spi.write(IFCR, 4, EOT, 0);
        assert_eq!(spi.read(SR, 4, 0) & EOT, 0);
        // with MASRX the full RX FIFO holds the transfer
        let (mut spi, log) = self::spi(0);
        spi.write(CR2, 4, 32, 0);
        spi.write(CR1, 4, SPE | MASRX | CSTART, 0);
        for i in 0..32 {
            spi.write(TXDR, 1, i, 0);
        }
        assert_eq!(log.lock().unwrap().len(), 16, "16 out, 16 in the TX FIFO");
        assert_eq!(spi.read(SR, 4, 0) & (TXP | OVR), 0);
        // four frames read: four more go
        spi.read(RXDR, 4, 0);
        assert_eq!(log.lock().unwrap().len(), 20);
    }

    #[test]
    fn the_dma_is_asked_for_frames_only_while_the_spi_is_enabled() {
        let (mut spi, _) = spi(1 << 17);
        spi.write(CFG1, 4, TXDMAEN | 7, 0);
        spi.write(CR2, 4, 4, 0);
        assert!(!spi.tx_request(), "SPE clear");
        spi.write(CR1, 4, SPE, 0);
        assert!(spi.tx_request());
    }

    #[test]
    fn simplex_transmit_drives_nss_and_receives_nothing() {
        // TX only, NSS by the SPI, pulsed between frames (SSOM, MIDI 2)
        let (mut spi, log) = spi((1 << 17) | SSOE | SSOM | (2 << 4));
        spi.write(CR2, 4, 2, 0);
        spi.write(CR1, 4, SPE | CSTART, 0);
        spi.write(TXDR, 1, 0xA, 0);
        spi.write(TXDR, 1, 0xB, 0);
        assert_eq!(spi.read(SR, 4, 0) & (RXP | EOT), EOT);
        assert_eq!(
            *log.lock().unwrap(),
            [
                "nss true",
                "0xa/8",
                "nss false",
                "nss true",
                "0xb/8",
                "nss false"
            ]
        );
    }

    #[test]
    fn simplex_receive_waits_for_room_in_the_fifo() {
        let (mut spi, log) = spi(2 << 17);
        spi.write(CFG1, 4, 7, 0); // 8 bits
        spi.write(CR2, 4, 20, 0);
        spi.write(CR1, 4, SPE | CSTART, 0);
        assert_eq!(log.lock().unwrap().len(), 16, "the FIFO is full");
        assert_eq!(spi.read(SR, 4, 0) & RXWNE, RXWNE);
        assert_eq!(spi.read(RXDR, 4, 0), 0);
        assert_eq!(log.lock().unwrap().len(), 20);
        assert_eq!(spi.read(SR, 4, 0) & EOT, EOT);
    }

    /// The frames' start times and SCKs, as the device sees them.
    type Starts = Arc<Mutex<Vec<(u64, u64)>>>;

    struct Timed(Starts);

    impl SpiDevice for Timed {
        fn transfer(&mut self, _word: u32, _bits: u8) -> u32 {
            unreachable!("the SPI gives the time")
        }
        fn transfer_at(&mut self, word: u32, _bits: u8, at: u64, sck_hz: u64) -> u32 {
            self.0.lock().unwrap().push((at, sck_hz));
            word
        }
    }

    /// A full-duplex SPI of 8-bit frames, MBR `mbr`, from a 120 MHz kernel
    /// clock, its device recording the frames' times.
    fn timed(mbr: u32, cfg2: u32) -> (Spi, Starts) {
        let seen = Arc::new(Mutex::new(Vec::new()));
        let mut spi = Spi::new(8);
        spi.set_clock(120_000_000);
        spi.device = Some(Box::new(Timed(seen.clone())));
        spi.write(CFG1, 4, (mbr << 28) | 7, 0);
        spi.write(CFG2, 4, MASTER | cfg2, 0);
        (spi, seen)
    }

    #[test]
    fn a_frame_takes_its_bits_at_the_clock_mbr_gives() {
        // MBR /16 from 120 MHz: 7.5 MHz, 8 bits in 1066.666 ns
        let (mut spi, seen) = timed(3, 0);
        assert_eq!(spi.sck_hz(), 7_500_000);
        spi.write(CR2, 4, 2, 0);
        spi.write(CR1, 4, SPE | CSTART, 1_000);
        spi.write(TXDR, 2, 0xBBAA, 1_000);
        assert_eq!(spi.read(SR, 4, 1_000) & RXP, 0, "nothing in yet");
        assert_eq!(spi.update(1_000), Some(1_000 + 1_066_666));
        assert_eq!(spi.read(SR, 4, 1_067_665) & RXP, 0, "a picosecond early");
        // the second frame starts as the first ends
        assert_eq!(spi.update(1_067_666), Some(1_067_666 + 1_066_666));
        assert_eq!(spi.read(RXDR, 1, 1_067_666), 0xAA);
        assert_eq!(spi.read(SR, 4, 2_134_332) & EOT, EOT);
        assert_eq!(spi.read(RXDR, 1, 2_134_332), 0xBB);
        assert_eq!(
            *seen.lock().unwrap(),
            [(1_000, 7_500_000), (1_067_666, 7_500_000)]
        );
        assert!(spi.is_idle());
        // read late, the frames still end on time
        let (mut spi, seen) = timed(0, 0);
        spi.write(CR2, 4, 3, 0);
        spi.write(CR1, 4, SPE | CSTART, 0);
        spi.write(TXDR, 1, 1, 0);
        spi.write(TXDR, 2, 0x0302, 0);
        assert_eq!(spi.read(SR, 4, 1_000_000) & EOT, EOT);
        let starts: Vec<u64> = seen.lock().unwrap().iter().map(|&(at, _)| at).collect();
        assert_eq!(starts, [0, 133_333, 266_666], "60 MHz: 133.333 ns a frame");
    }

    #[test]
    fn a_frame_written_after_the_bus_went_idle_starts_then() {
        let (mut spi, seen) = timed(0, 0);
        spi.write(CR1, 4, SPE | CSTART, 0);
        spi.write(TXDR, 1, 1, 0);
        spi.write(TXDR, 1, 2, 500_000);
        assert_eq!(spi.update(500_000), Some(500_000 + 133_333));
        let starts: Vec<u64> = seen.lock().unwrap().iter().map(|&(at, _)| at).collect();
        assert_eq!(starts, [0, 500_000]);
    }

    #[test]
    fn mssi_goes_before_the_first_frame_and_midi_after_each() {
        // MBR /2 from 120 MHz: 16.666 ns a cycle; MSSI 3, MIDI 2
        let (mut spi, seen) = timed(0, (2 << 4) | 3);
        spi.write(CR2, 4, 2, 0);
        spi.write(CR1, 4, SPE | CSTART, 0);
        spi.write(TXDR, 2, 0x0201, 0);
        assert_eq!(spi.read(SR, 4, 1_000_000) & EOT, EOT);
        let starts: Vec<u64> = seen.lock().unwrap().iter().map(|&(at, _)| at).collect();
        assert_eq!(starts, [50_000, 50_000 + 133_333 + 33_333]);
    }

    #[test]
    fn without_a_kernel_clock_a_frame_takes_no_time() {
        let (mut spi, seen) = timed(3, 0);
        spi.set_clock(0);
        spi.write(CR2, 4, 2, 0);
        spi.write(CR1, 4, SPE | CSTART, 7);
        spi.write(TXDR, 2, 0x0201, 7);
        assert_eq!(spi.read(SR, 4, 7) & EOT, EOT);
        assert_eq!(*seen.lock().unwrap(), [(7, 0), (7, 0)]);
    }

    #[test]
    fn disabling_the_spi_drops_the_frame_on_the_bus() {
        let (mut spi, _) = timed(7, 0);
        spi.write(CR2, 4, 1, 0);
        spi.write(CR1, 4, SPE | CSTART, 0);
        spi.write(TXDR, 1, 1, 0);
        assert!(!spi.is_idle());
        spi.write(CR1, 4, 0, 10);
        assert!(spi.is_idle());
        assert_eq!(spi.read(SR, 4, 100_000_000) & (RXP | EOT), 0);
    }
}
