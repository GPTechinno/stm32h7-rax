//! USB OTG controller (RM0433 section 57), in host mode, at full speed: the
//! root port, the frames, the host channels and their FIFOs as software
//! drives them in slave mode (no DMA). What is on the port is the board's
//! [`UsbBus`]: a device, or a hub and the devices behind it.
//!
//! Received data and the channels' events go through the RX FIFO: an IN
//! data packet is an entry with its words, the end of an IN transfer an
//! entry that raises XFRC once popped from GRXSTSP, the halt of an IN channel
//! an entry that raises CHH once popped. An OUT channel sends what software
//! wrote to its FIFO, a packet per transaction; its halt is at once. A
//! non-periodic channel NAKed waits for software to re-enable or halt it,
//! as it does after each IN data packet; a periodic channel halts. A NAKed
//! channel is tried again at the next frame at the soonest, which keeps the
//! interrupts of a bulk IN endpoint with nothing to send to one a frame.
//! A transaction takes the time of its bytes at 12 Mbit/s.
//!
//! Not modelled: DMA, high speed and split transactions, isochronous
//! transfers, device mode (its registers keep what is written), the FIFO
//! RAM limits (the TX FIFOs always report room).

use std::collections::VecDeque;

const PS_PER_US: u64 = 1_000_000;
const FRAME_PS: u64 = 1_000 * PS_PER_US;
/// A transaction at the soonest after the one before, ps.
const MIN_TRANSACTION_PS: u64 = 5 * PS_PER_US;
/// Before data written late to an OUT channel's FIFO is looked at again.
const FIFO_WAIT_PS: u64 = 2 * PS_PER_US;
/// How often an empty powered port looks for a device.
const ATTACH_POLL_PS: u64 = FRAME_PS;
pub const CHANNELS: usize = 16;

const GAHBCFG: u32 = 0x008;
const GUSBCFG: u32 = 0x00C;
const GRSTCTL: u32 = 0x010;
const GINTSTS: u32 = 0x014;
const GINTMSK: u32 = 0x018;
const GRXSTSR: u32 = 0x01C;
const GRXSTSP: u32 = 0x020;
const GRXFSIZ: u32 = 0x024;
const HNPTXFSIZ: u32 = 0x028;
const HNPTXSTS: u32 = 0x02C;
const CID: u32 = 0x03C;
const HPTXFSIZ: u32 = 0x100;
const HCFG: u32 = 0x400;
const HFIR: u32 = 0x404;
const HFNUM: u32 = 0x408;
const HPTXSTS: u32 = 0x410;
const HAINT: u32 = 0x414;
const HAINTMSK: u32 = 0x418;
const HPRT: u32 = 0x440;
const HC_BASE: u32 = 0x500;
const HC_END: u32 = HC_BASE + 0x20 * CHANNELS as u32;
const FIFO_BASE: u32 = 0x1000;
const FIFO_END: u32 = FIFO_BASE + 0x1000 * CHANNELS as u32;

/// The core's identity: the second DWC2 version of the STM32H7.
const CORE_ID: u32 = 0x0000_2300;

const GAHBCFG_GINT: u32 = 1 << 0;
const GUSBCFG_FHMOD: u32 = 1 << 29;
const GRSTCTL_CSRST: u32 = 1 << 0;
const GRSTCTL_RXFFLSH: u32 = 1 << 4;
const GRSTCTL_TXFFLSH: u32 = 1 << 5;
const GRSTCTL_AHBIDL: u32 = 1 << 31;

const GINT_CMOD: u32 = 1 << 0;
const GINT_SOF: u32 = 1 << 3;
const GINT_RXFLVL: u32 = 1 << 4;
const GINT_NPTXFE: u32 = 1 << 5;
const GINT_HPRTINT: u32 = 1 << 24;
const GINT_HCINT: u32 = 1 << 25;
const GINT_PTXFE: u32 = 1 << 26;
const GINT_DISCINT: u32 = 1 << 29;
/// The bits software clears by writing 1.
const GINT_LATCHED: u32 = GINT_SOF | GINT_DISCINT | (1 << 1) | (1 << 30) | (1 << 31);

const HPRT_PCSTS: u32 = 1 << 0;
const HPRT_PCDET: u32 = 1 << 1;
const HPRT_PENA: u32 = 1 << 2;
const HPRT_PENCHNG: u32 = 1 << 3;
const HPRT_POCCHNG: u32 = 1 << 5;
const HPRT_PRST: u32 = 1 << 8;
const HPRT_PPWR: u32 = 1 << 12;
/// PSPD: full speed.
const HPRT_FULL_SPEED: u32 = 1 << 17;
const HPRT_W1C: u32 = HPRT_PCDET | HPRT_PENCHNG | HPRT_POCCHNG;

const HCCHAR_EPDIR: u32 = 1 << 15;
const HCCHAR_ODDFRM: u32 = 1 << 29;
const HCCHAR_CHDIS: u32 = 1 << 30;
const HCCHAR_CHENA: u32 = 1 << 31;

const HCINT_XFRC: u32 = 1 << 0;
const HCINT_CHH: u32 = 1 << 1;
const HCINT_STALL: u32 = 1 << 3;
const HCINT_NAK: u32 = 1 << 4;
const HCINT_ACK: u32 = 1 << 5;
const HCINT_TXERR: u32 = 1 << 7;
const HCINT_DTERR: u32 = 1 << 10;

/// GRXSTSR's packet status, in host mode.
const PKT_IN_DATA: u32 = 0b0010;
const PKT_IN_DONE: u32 = 0b0011;
const PKT_HALTED: u32 = 0b0111;

/// HCTSIZ's PID.
const DPID_DATA0: u32 = 0;
const DPID_DATA1: u32 = 2;
const DPID_SETUP: u32 = 3;

/// A device's answer to a transaction.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Handshake {
    Ack,
    Nak,
    Stall,
    /// IN data, and whether it came as DATA1.
    Data(Vec<u8>, bool),
    /// No answer: no device at that address, or not listening.
    Timeout,
}

/// What the root port reaches, at full speed.
pub trait UsbBus: Send {
    /// A device pulls the port's D+ up.
    fn attached(&mut self) -> bool;
    /// The port resets the bus.
    fn reset(&mut self);
    /// A start of frame, `frame` its number.
    fn frame(&mut self, frame: u16) {
        let _ = frame;
    }
    /// A SETUP transaction to endpoint `ep` of the device at `address`.
    fn setup(&mut self, address: u8, ep: u8, packet: [u8; 8]) -> Handshake;
    /// An OUT transaction carrying `data` as DATA1 or DATA0.
    fn transact_out(&mut self, address: u8, ep: u8, data: &[u8], data1: bool) -> Handshake;
    /// An IN transaction.
    fn transact_in(&mut self, address: u8, ep: u8) -> Handshake;
}

/// An RX FIFO entry: GRXSTSR's value and its data.
struct RxEntry {
    status: u32,
    data: Vec<u32>,
}

#[derive(Default)]
struct Channel {
    hcchar: u32,
    hcsplt: u32,
    hcint: u32,
    hcintmsk: u32,
    hctsiz: u32,
    /// OUT data software wrote to the FIFO.
    tx: Vec<u8>,
    /// Waits for software to re-enable or halt it (after a NAK, after an IN
    /// data packet).
    paused: bool,
    /// The IN transfer ended: no more tokens until it is set up again.
    done: bool,
    /// A halt waits in the RX FIFO.
    halting: bool,
    /// No transaction before this time.
    next_at: u64,
    /// The frame of its last periodic transaction.
    last_frame: Option<u16>,
}

impl Channel {
    fn enabled(&self) -> bool {
        self.hcchar & HCCHAR_CHENA != 0
    }

    fn is_in(&self) -> bool {
        self.hcchar & HCCHAR_EPDIR != 0
    }

    fn periodic(&self) -> bool {
        // EPTYP: isochronous 1, interrupt 3
        (self.hcchar >> 18) & 1 == 1
    }

    fn mps(&self) -> usize {
        (self.hcchar & 0x7FF) as usize
    }

    fn address(&self) -> u8 {
        ((self.hcchar >> 22) & 0x7F) as u8
    }

    fn ep(&self) -> u8 {
        ((self.hcchar >> 11) & 0xF) as u8
    }

    fn xfrsiz(&self) -> u32 {
        self.hctsiz & 0x7FFFF
    }

    fn pktcnt(&self) -> u32 {
        (self.hctsiz >> 19) & 0x3FF
    }

    fn dpid(&self) -> u32 {
        (self.hctsiz >> 29) & 3
    }

    /// One packet of `len` bytes went: the size, the count and the PID move
    /// on.
    fn packet_done(&mut self, len: u32) {
        let xfrsiz = self.xfrsiz().saturating_sub(len);
        let pktcnt = self.pktcnt().saturating_sub(1);
        let dpid = match self.dpid() {
            DPID_DATA0 => DPID_DATA1,
            _ => DPID_DATA0,
        };
        self.hctsiz = (self.hctsiz & (1 << 31)) | (dpid << 29) | (pktcnt << 19) | xfrsiz;
    }
}

pub struct Otg {
    gahbcfg: u32,
    gusbcfg: u32,
    /// The latched GINTSTS bits.
    gintsts: u32,
    gintmsk: u32,
    grxfsiz: u32,
    hnptxfsiz: u32,
    hptxfsiz: u32,
    gccfg: u32,
    hcfg: u32,
    hfir: u32,
    haintmsk: u32,
    hprt: u32,
    pcgcctl: u32,
    /// The other registers, which keep what is written.
    other: std::collections::BTreeMap<u32, u32>,
    channels: Vec<Channel>,
    rx: VecDeque<RxEntry>,
    /// The words of the entry popped last, for FIFO reads.
    rx_data: VecDeque<u32>,
    frame: u16,
    next_sof: Option<u64>,
    /// The bus is busy with a transaction until then.
    bus_free: u64,
    next_attach_check: u64,
    /// The channel served first, in turn.
    turn: usize,
    pub bus: Option<Box<dyn UsbBus>>,
    /// What happened that the board may want to know.
    pub notes: Vec<String>,
}

impl Default for Otg {
    fn default() -> Self {
        Self::new()
    }
}

impl Otg {
    pub fn new() -> Self {
        Self {
            gahbcfg: 0,
            gusbcfg: 0,
            gintsts: 0,
            gintmsk: 0,
            grxfsiz: 0x200,
            hnptxfsiz: 0x0200_0200,
            hptxfsiz: 0x0200_0600,
            gccfg: 0,
            hcfg: 0,
            hfir: 48_000,
            haintmsk: 0,
            hprt: 0,
            pcgcctl: 0,
            other: Default::default(),
            channels: (0..CHANNELS).map(|_| Channel::default()).collect(),
            rx: VecDeque::new(),
            rx_data: VecDeque::new(),
            frame: 0,
            next_sof: None,
            bus_free: 0,
            next_attach_check: 0,
            turn: 0,
            bus: None,
            notes: Vec::new(),
        }
    }

    /// The core back to its reset state, the bus kept.
    fn core_reset(&mut self) {
        let bus = self.bus.take();
        let notes = std::mem::take(&mut self.notes);
        *self = Self::new();
        self.bus = bus;
        self.notes = notes;
    }

    fn host_mode(&self) -> bool {
        self.gusbcfg & GUSBCFG_FHMOD != 0
    }

    fn haint(&self) -> u32 {
        self.channels
            .iter()
            .enumerate()
            .filter(|(_, c)| c.hcint & c.hcintmsk != 0)
            .fold(0, |a, (i, _)| a | (1 << i))
    }

    fn gintsts(&self) -> u32 {
        let mut v = self.gintsts | GINT_NPTXFE | GINT_PTXFE;
        if self.host_mode() {
            v |= GINT_CMOD;
        }
        if !self.rx.is_empty() {
            v |= GINT_RXFLVL;
        }
        if self.hprt & HPRT_W1C != 0 {
            v |= GINT_HPRTINT;
        }
        if self.haint() & self.haintmsk != 0 {
            v |= GINT_HCINT;
        }
        v
    }

    /// The global interrupt line.
    pub fn irq(&self) -> bool {
        self.gahbcfg & GAHBCFG_GINT != 0 && self.gintsts() & self.gintmsk != 0
    }

    fn fifo_status(&self, periodic: bool, depth: u32) -> u32 {
        let used: usize = self
            .channels
            .iter()
            .filter(|c| c.periodic() == periodic)
            .map(|c| c.tx.len().div_ceil(4))
            .sum();
        let free = depth.saturating_sub(used as u32).min(0xFFFF);
        // eight free request queue entries
        (8 << 16) | free
    }

    pub fn read(&mut self, offset: u32, _size: u32) -> u32 {
        match offset {
            GAHBCFG => self.gahbcfg,
            GUSBCFG => self.gusbcfg,
            GRSTCTL => GRSTCTL_AHBIDL,
            GINTSTS => self.gintsts(),
            GINTMSK => self.gintmsk,
            GRXSTSR => self.rx.front().map_or(0, |e| e.status),
            GRXSTSP => self.pop_rx(),
            GRXFSIZ => self.grxfsiz,
            HNPTXFSIZ => self.hnptxfsiz,
            HNPTXSTS => self.fifo_status(false, self.hnptxfsiz >> 16),
            0x038 => self.gccfg,
            CID => CORE_ID,
            HPTXFSIZ => self.hptxfsiz,
            HCFG => self.hcfg,
            HFIR => self.hfir,
            // FTREM left at the frame's end
            HFNUM => u32::from(self.frame),
            HPTXSTS => self.fifo_status(true, self.hptxfsiz >> 16),
            HAINT => self.haint(),
            HAINTMSK => self.haintmsk,
            HPRT => self.hprt,
            0xE00 => self.pcgcctl,
            HC_BASE..HC_END => {
                let c = &self.channels[((offset - HC_BASE) / 0x20) as usize];
                match offset & 0x1F {
                    0x00 => c.hcchar,
                    0x04 => c.hcsplt,
                    0x08 => c.hcint,
                    0x0C => c.hcintmsk,
                    0x10 => c.hctsiz,
                    _ => 0,
                }
            }
            FIFO_BASE..FIFO_END => self.rx_data.pop_front().unwrap_or(0),
            _ => self.other.get(&offset).copied().unwrap_or(0),
        }
    }

    /// GRXSTSP: the first entry leaves the RX FIFO, its data waits for the
    /// FIFO reads, its event reaches the channel.
    fn pop_rx(&mut self) -> u32 {
        let Some(entry) = self.rx.pop_front() else {
            return 0;
        };
        self.rx_data = entry.data.into();
        let ch = (entry.status & 0xF) as usize;
        if let Some(c) = self.channels.get_mut(ch) {
            match (entry.status >> 17) & 0xF {
                PKT_IN_DONE => c.hcint |= HCINT_XFRC,
                PKT_HALTED => {
                    c.halting = false;
                    c.hcint |= HCINT_CHH;
                }
                _ => {}
            }
        }
        entry.status
    }

    pub fn write(&mut self, offset: u32, _size: u32, value: u32, now: u64) {
        match offset {
            GAHBCFG => self.gahbcfg = value,
            GUSBCFG => self.gusbcfg = value,
            GRSTCTL => {
                if value & GRSTCTL_CSRST != 0 {
                    self.core_reset();
                }
                if value & GRSTCTL_RXFFLSH != 0 {
                    self.rx.clear();
                    self.rx_data.clear();
                }
                if value & GRSTCTL_TXFFLSH != 0 {
                    // TXFNUM 0x10: every FIFO
                    self.channels.iter_mut().for_each(|c| c.tx.clear());
                }
            }
            GINTSTS => self.gintsts &= !(value & GINT_LATCHED),
            GINTMSK => self.gintmsk = value,
            GRXFSIZ => self.grxfsiz = value,
            HNPTXFSIZ => self.hnptxfsiz = value,
            0x038 => self.gccfg = value,
            HPTXFSIZ => self.hptxfsiz = value,
            HCFG => self.hcfg = value,
            HFIR => self.hfir = value,
            HAINTMSK => self.haintmsk = value,
            HPRT => self.write_hprt(value, now),
            0xE00 => self.pcgcctl = value,
            HC_BASE..HC_END => {
                let n = ((offset - HC_BASE) / 0x20) as usize;
                match offset & 0x1F {
                    0x00 => self.write_hcchar(n, value, now),
                    0x04 => self.channels[n].hcsplt = value,
                    0x08 => self.channels[n].hcint &= !value,
                    0x0C => self.channels[n].hcintmsk = value,
                    0x10 => {
                        let c = &mut self.channels[n];
                        c.hctsiz = value;
                        c.done = false;
                        c.paused = false;
                    }
                    _ => {}
                }
            }
            FIFO_BASE..FIFO_END => {
                let n = ((offset - FIFO_BASE) / 0x1000) as usize;
                self.channels[n].tx.extend(value.to_le_bytes());
            }
            _ => {
                self.other.insert(offset, value);
            }
        }
    }

    fn write_hprt(&mut self, value: u32, now: u64) {
        let before = self.hprt;
        // the change bits clear by writing 1, PENA disables by writing 1
        let mut hprt = before & !(value & HPRT_W1C);
        if value & HPRT_PENA != 0 {
            hprt &= !HPRT_PENA;
            self.next_sof = None;
        }
        hprt = (hprt & !(HPRT_PRST | HPRT_PPWR)) | (value & (HPRT_PRST | HPRT_PPWR));
        self.hprt = hprt;
        if value & HPRT_PRST != 0 && before & HPRT_PRST == 0 {
            if let Some(bus) = self.bus.as_mut() {
                bus.reset();
            }
            self.hprt &= !HPRT_PENA;
            self.next_sof = None;
        }
        // the end of the reset enables the port of a device
        if value & HPRT_PRST == 0 && before & HPRT_PRST != 0 && self.hprt & HPRT_PCSTS != 0 {
            self.hprt |= HPRT_PENA | HPRT_PENCHNG | HPRT_FULL_SPEED;
            self.next_sof = Some(now + FRAME_PS);
            self.notes.push("USB host: port enabled, full speed".into());
        }
        if value & HPRT_PPWR != 0 && before & HPRT_PPWR == 0 {
            self.next_attach_check = now;
        }
    }

    fn write_hcchar(&mut self, n: usize, value: u32, now: u64) {
        let c = &mut self.channels[n];
        let was = c.enabled();
        if value & HCCHAR_CHDIS != 0 {
            c.hcchar = (value & !(HCCHAR_CHDIS | HCCHAR_CHENA)) | (c.hcchar & HCCHAR_CHENA);
            if was {
                self.halt(n);
            }
            return;
        }
        c.hcchar = value;
        if value & HCCHAR_CHENA != 0 {
            if !was {
                c.next_at = c.next_at.max(now);
                c.last_frame = None;
            }
            if !c.done {
                c.paused = false;
            }
        }
    }

    /// Stops a channel: an IN channel through the RX FIFO, an OUT channel at
    /// once, dropping what its FIFO holds.
    fn halt(&mut self, n: usize) {
        let c = &mut self.channels[n];
        if c.halting {
            return;
        }
        if c.is_in() {
            c.halting = true;
            c.hcchar &= !(HCCHAR_CHENA | HCCHAR_CHDIS);
            self.rx.push_back(RxEntry {
                status: n as u32 | (PKT_HALTED << 17),
                data: Vec::new(),
            });
        } else {
            c.hcchar &= !(HCCHAR_CHENA | HCCHAR_CHDIS);
            c.tx.clear();
            c.hcint |= HCINT_CHH;
        }
    }

    fn port_check(&mut self, now: u64) {
        if self.hprt & HPRT_PPWR == 0 || now < self.next_attach_check {
            return;
        }
        self.next_attach_check = now + ATTACH_POLL_PS;
        let attached = self.bus.as_mut().is_some_and(|b| b.attached());
        let connected = self.hprt & HPRT_PCSTS != 0;
        if attached && !connected {
            self.hprt |= HPRT_PCSTS | HPRT_PCDET;
            self.notes.push("USB host: a device on the port".into());
        } else if !attached && connected {
            if self.hprt & HPRT_PENA != 0 {
                self.hprt |= HPRT_PENCHNG;
            }
            self.hprt &= !(HPRT_PCSTS | HPRT_PENA);
            self.gintsts |= GINT_DISCINT;
            self.next_sof = None;
            self.notes.push("USB host: the device left the port".into());
        }
    }

    /// Advances the port, the frames and the channels to `now`; returns the
    /// time of the next event.
    pub fn update(&mut self, now: u64) -> Option<u64> {
        if !self.host_mode() {
            return None;
        }
        self.port_check(now);
        while let Some(sof) = self.next_sof.filter(|&t| now >= t) {
            self.frame = self.frame.wrapping_add(1) & 0x3FFF;
            self.gintsts |= GINT_SOF;
            self.next_sof = Some(sof + FRAME_PS);
            let frame = self.frame;
            if let Some(bus) = self.bus.as_mut() {
                bus.frame(frame);
            }
        }
        if self.hprt & HPRT_PENA != 0 {
            let mut t = self.bus_free.max(now);
            // a channel at a time, in turn, while the bus is free
            for k in 0..CHANNELS {
                let n = (self.turn + k) % CHANNELS;
                if t > now {
                    break;
                }
                if let Some(end) = self.transact(n, t) {
                    t = end;
                }
            }
            self.turn = (self.turn + 1) % CHANNELS;
            self.bus_free = t;
        }
        let mut next = [self.next_sof, None, None];
        if self.hprt & HPRT_PPWR != 0 {
            next[1] = Some(self.next_attach_check.max(now + 1));
        }
        if self.hprt & HPRT_PENA != 0 {
            next[2] = self
                .channels
                .iter()
                .filter(|c| self.ready(c))
                .map(|c| c.next_at.max(self.bus_free).max(now + 1))
                .min();
        }
        next.into_iter().flatten().min()
    }

    fn ready(&self, c: &Channel) -> bool {
        c.enabled() && !c.paused && !c.done && !c.halting
    }

    /// One transaction of channel `n` at `t`, if it is due; when the bus is
    /// free again.
    fn transact(&mut self, n: usize, t: u64) -> Option<u64> {
        let frame = self.frame;
        let next_frame = self.next_sof.unwrap_or(t + FRAME_PS);
        let c = &self.channels[n];
        if !self.ready(c) || t < c.next_at {
            return None;
        }
        if c.periodic() {
            // once a frame, on the frame parity asked
            let odd = c.hcchar & HCCHAR_ODDFRM != 0;
            if c.last_frame == Some(frame) || (frame & 1 == 1) != odd {
                return None;
            }
        }
        let (address, ep, mps, is_in, periodic, dpid) = (
            c.address(),
            c.ep(),
            c.mps(),
            c.is_in(),
            c.periodic(),
            c.dpid(),
        );
        if is_in {
            let answer = self.bus.as_mut()?.transact_in(address, ep);
            self.channels[n].last_frame = Some(frame);
            let bytes = match answer {
                Handshake::Data(data, data1) => {
                    let len = data.len();
                    self.in_data(n, data, data1, dpid, mps);
                    len
                }
                other => {
                    self.failed(n, other, periodic, next_frame);
                    0
                }
            };
            return Some(t + duration(bytes));
        }
        // OUT: a packet of what the FIFO holds
        let c = &mut self.channels[n];
        let len = (c.xfrsiz() as usize).min(mps);
        if c.tx.len() < len {
            c.next_at = t + FIFO_WAIT_PS;
            return None;
        }
        let data: Vec<u8> = c.tx[..len].to_vec();
        let bus = self.bus.as_mut()?;
        let answer = if dpid == DPID_SETUP {
            let mut packet = [0u8; 8];
            let k = data.len().min(8);
            packet[..k].copy_from_slice(&data[..k]);
            bus.setup(address, ep, packet)
        } else {
            bus.transact_out(address, ep, &data, dpid == DPID_DATA1)
        };
        self.channels[n].last_frame = Some(frame);
        match answer {
            Handshake::Ack => {
                let c = &mut self.channels[n];
                c.tx.drain(..len);
                c.hcint |= HCINT_ACK;
                c.packet_done(len as u32);
                if c.pktcnt() == 0 {
                    c.hcint |= HCINT_XFRC;
                    c.hcchar &= !HCCHAR_CHENA;
                    c.tx.clear();
                }
            }
            Handshake::Data(..) => self.failed(n, Handshake::Timeout, periodic, next_frame),
            other => self.failed(n, other, periodic, next_frame),
        }
        Some(t + duration(len))
    }

    /// An IN data packet for channel `n`: into the RX FIFO, and the end of
    /// the transfer after a short packet or the last one.
    fn in_data(&mut self, n: usize, data: Vec<u8>, data1: bool, dpid: u32, mps: usize) {
        if data1 != (dpid == DPID_DATA1) {
            self.channels[n].hcint |= HCINT_DTERR;
            self.notes.push(format!(
                "USB host: channel {n} got DATA{} where DATA{} was due",
                u8::from(data1),
                u8::from(!data1)
            ));
        }
        let words = data
            .chunks(4)
            .map(|w| {
                let mut b = [0u8; 4];
                b[..w.len()].copy_from_slice(w);
                u32::from_le_bytes(b)
            })
            .collect();
        let pid = if data1 { DPID_DATA1 } else { DPID_DATA0 };
        self.rx.push_back(RxEntry {
            status: n as u32 | ((data.len() as u32) << 4) | (pid << 15) | (PKT_IN_DATA << 17),
            data: words,
        });
        let c = &mut self.channels[n];
        c.hcint |= HCINT_ACK;
        c.packet_done(data.len() as u32);
        // software re-enables it for the next packet
        c.paused = true;
        if data.len() < mps || c.pktcnt() == 0 {
            c.done = true;
            self.rx.push_back(RxEntry {
                status: n as u32 | (PKT_IN_DONE << 17),
                data: Vec::new(),
            });
        }
    }

    /// A transaction of channel `n` NAKed, stalled or unanswered.
    fn failed(&mut self, n: usize, answer: Handshake, periodic: bool, next_frame: u64) {
        let c = &mut self.channels[n];
        match answer {
            Handshake::Nak => {
                c.hcint |= HCINT_NAK;
                c.next_at = next_frame;
                if !periodic {
                    c.paused = true;
                    return;
                }
            }
            Handshake::Stall => c.hcint |= HCINT_STALL,
            _ => c.hcint |= HCINT_TXERR,
        }
        self.halt(n);
    }
}

/// A transaction of `bytes` of data at 12 Mbit/s, with its token, PIDs and
/// CRC.
fn duration(bytes: usize) -> u64 {
    ((bytes as u64 + 10) * 8 * PS_PER_US / 12).max(MIN_TRANSACTION_PS)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A device with one control endpoint: GET_DESCRIPTOR answers 18 bytes
    /// in packets of 8, and a bulk IN endpoint 1 that NAKs until given data.
    struct Fake {
        attached: bool,
        resets: u32,
        reply: Vec<u8>,
        toggle: bool,
        bulk: Option<Vec<u8>>,
    }

    impl UsbBus for Fake {
        fn attached(&mut self) -> bool {
            self.attached
        }
        fn reset(&mut self) {
            self.resets += 1;
        }
        fn setup(&mut self, _address: u8, _ep: u8, packet: [u8; 8]) -> Handshake {
            if packet[1] == 6 {
                self.reply = (0..18).collect();
                self.toggle = true;
            }
            Handshake::Ack
        }
        fn transact_out(&mut self, _address: u8, _ep: u8, _data: &[u8], _data1: bool) -> Handshake {
            Handshake::Ack
        }
        fn transact_in(&mut self, _address: u8, ep: u8) -> Handshake {
            if ep == 1 {
                return match self.bulk.take() {
                    Some(d) => Handshake::Data(d, false),
                    None => Handshake::Nak,
                };
            }
            let n = self.reply.len().min(8);
            let d: Vec<u8> = self.reply.drain(..n).collect();
            let t = self.toggle;
            self.toggle = !self.toggle;
            Handshake::Data(d, t)
        }
    }

    fn host() -> Otg {
        let mut otg = Otg::new();
        otg.bus = Some(Box::new(Fake {
            attached: true,
            resets: 0,
            reply: Vec::new(),
            toggle: false,
            bulk: None,
        }));
        otg.write(GUSBCFG, 4, GUSBCFG_FHMOD, 0);
        otg.write(GINTMSK, 4, GINT_HPRTINT | GINT_HCINT | GINT_RXFLVL, 0);
        otg.write(GAHBCFG, 4, GAHBCFG_GINT, 0);
        otg.write(HPRT, 4, HPRT_PPWR, 0);
        otg
    }

    /// Runs to `until`, as the machine would.
    fn run(otg: &mut Otg, from: u64, until: u64) {
        let mut t = from;
        while t < until {
            let next = otg.update(t).unwrap_or(until);
            t = next.max(t + 1).min(until);
        }
    }

    fn hc(n: u32, reg: u32) -> u32 {
        HC_BASE + 0x20 * n + reg
    }

    #[test]
    fn a_device_is_found_reset_and_enabled() {
        let mut otg = host();
        run(&mut otg, 0, FRAME_PS);
        assert_eq!(
            otg.read(HPRT, 4) & (HPRT_PCSTS | HPRT_PCDET),
            HPRT_PCSTS | HPRT_PCDET
        );
        assert!(otg.irq());
        otg.write(HPRT, 4, HPRT_PPWR | HPRT_PCDET, FRAME_PS);
        assert!(!otg.irq());
        otg.write(HPRT, 4, HPRT_PPWR | HPRT_PRST, FRAME_PS);
        otg.write(HPRT, 4, HPRT_PPWR, 60 * FRAME_PS);
        let hprt = otg.read(HPRT, 4);
        assert_eq!(hprt & (HPRT_PENA | HPRT_PENCHNG), HPRT_PENA | HPRT_PENCHNG);
        assert_eq!((hprt >> 17) & 3, 1, "full speed");
        run(&mut otg, 60 * FRAME_PS, 63 * FRAME_PS);
        assert!(otg.read(HFNUM, 4) >= 2, "frames count");
    }

    #[test]
    fn a_control_read_goes_through_the_rx_fifo() {
        let mut otg = host();
        run(&mut otg, 0, FRAME_PS);
        otg.write(HPRT, 4, HPRT_PPWR | HPRT_PRST, FRAME_PS);
        otg.write(HPRT, 4, HPRT_PPWR, 2 * FRAME_PS);
        let t = 3 * FRAME_PS;
        // SETUP: one packet of 8 bytes on channel 0, MPS 8, control
        otg.write(hc(0, 0x0C), 4, 0x7FF, t);
        otg.write(hc(0, 0x10), 4, (DPID_SETUP << 29) | (1 << 19) | 8, t);
        otg.write(hc(0, 0x00), 4, 8 | HCCHAR_CHENA, t);
        otg.write(FIFO_BASE, 4, u32::from_le_bytes([0x80, 6, 0, 1]), t);
        otg.write(FIFO_BASE, 4, u32::from_le_bytes([0, 0, 18, 0]), t);
        run(&mut otg, t, t + FRAME_PS);
        assert_ne!(otg.read(hc(0, 0x08), 4) & HCINT_XFRC, 0);
        assert_eq!(
            otg.read(hc(0, 0x00), 4) & HCCHAR_CHENA,
            0,
            "OUT done: disabled"
        );
        // DATA IN: 18 bytes, 3 packets, re-armed after each one
        let t = t + FRAME_PS;
        otg.write(hc(0, 0x08), 4, 0xFFFF_FFFF, t);
        otg.write(hc(0, 0x10), 4, (DPID_DATA1 << 29) | (3 << 19) | 18, t);
        otg.write(hc(0, 0x00), 4, 8 | HCCHAR_EPDIR | HCCHAR_CHENA, t);
        let mut got: Vec<u8> = Vec::new();
        let mut t = t;
        for _ in 0..10 {
            run(&mut otg, t, t + 100 * PS_PER_US);
            t += 100 * PS_PER_US;
            while otg.read(GINTSTS, 4) & GINT_RXFLVL != 0 {
                let status = otg.read(GRXSTSP, 4);
                if (status >> 17) & 0xF == PKT_IN_DATA {
                    let len = ((status >> 4) & 0x7FF) as usize;
                    let mut bytes = Vec::new();
                    for _ in 0..len.div_ceil(4) {
                        bytes.extend(otg.read(FIFO_BASE, 4).to_le_bytes());
                    }
                    got.extend(&bytes[..len]);
                    if (otg.read(hc(0, 0x10), 4) >> 19) & 0x3FF > 0 {
                        otg.write(hc(0, 0x00), 4, 8 | HCCHAR_EPDIR | HCCHAR_CHENA, t);
                    }
                }
            }
        }
        assert_eq!(got, (0..18).collect::<Vec<u8>>());
        assert_ne!(otg.read(hc(0, 0x08), 4) & HCINT_XFRC, 0, "XFRC once popped");
        // the halt of an IN channel comes back through the RX FIFO
        otg.write(
            hc(0, 0x00),
            4,
            8 | HCCHAR_EPDIR | HCCHAR_CHENA | HCCHAR_CHDIS,
            t,
        );
        assert_eq!(otg.read(hc(0, 0x08), 4) & HCINT_CHH, 0);
        let status = otg.read(GRXSTSP, 4);
        assert_eq!((status >> 17) & 0xF, PKT_HALTED);
        assert_ne!(otg.read(hc(0, 0x08), 4) & HCINT_CHH, 0);
        assert_eq!(otg.read(hc(0, 0x00), 4) & HCCHAR_CHENA, 0);
    }

    #[test]
    fn a_bulk_in_nak_waits_for_the_next_frame() {
        let mut otg = host();
        run(&mut otg, 0, FRAME_PS);
        otg.write(HPRT, 4, HPRT_PPWR | HPRT_PRST, FRAME_PS);
        otg.write(HPRT, 4, HPRT_PPWR, 2 * FRAME_PS);
        let t = 2 * FRAME_PS + 10 * PS_PER_US;
        otg.write(hc(1, 0x0C), 4, 0x7FF, t);
        otg.write(hc(1, 0x10), 4, (1 << 19) | 64, t);
        // bulk IN, endpoint 1, MPS 64
        otg.write(
            hc(1, 0x00),
            4,
            64 | (1 << 11) | HCCHAR_EPDIR | (2 << 18) | HCCHAR_CHENA,
            t,
        );
        run(&mut otg, t, t + 50 * PS_PER_US);
        assert_ne!(otg.read(hc(1, 0x08), 4) & HCINT_NAK, 0);
        // re-armed at once: no new token before the next frame
        otg.write(hc(1, 0x08), 4, 0xFFFF_FFFF, t);
        otg.write(
            hc(1, 0x00),
            4,
            64 | (1 << 11) | HCCHAR_EPDIR | (2 << 18) | HCCHAR_CHENA,
            t,
        );
        run(&mut otg, t, t + 500 * PS_PER_US);
        assert_eq!(otg.read(hc(1, 0x08), 4) & HCINT_NAK, 0);
        run(&mut otg, t + 500 * PS_PER_US, t + 2 * FRAME_PS);
        assert_ne!(otg.read(hc(1, 0x08), 4) & HCINT_NAK, 0);
    }
}
