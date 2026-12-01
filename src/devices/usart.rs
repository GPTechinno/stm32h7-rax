//! USART and UART (RM0399 section 48), in virtual time: a frame takes its
//! start bit, data bits (7, 8 or 9 by M1 M0, parity included) and stop bits
//! at the baud rate of the kernel clock through PRESC and BRR (OVER8 0 or
//! 1).
//!
//! Transmission: TDR (or the 16-frame TX FIFO with FIFOEN) feeds the shift
//! register while TE and UE are set; each frame reaches the board's
//! [`UartDevice`] at the end of its stop bit, then TC is set once nothing is
//! left to send. In half-duplex (HDSEL) the frames sent are received too,
//! the line being one wire.
//!
//! Reception: the frames the board queues ([`Usart::receive`], or a
//! device's [`Answer`]) arrive back to back, each in RDR (or the 16-frame RX
//! FIFO) at the end of its stop bit while RE and UE are set; a frame with
//! RDR full is lost and sets ORE (unless OVRDIS). IDLE is set once the line
//! stays idle for a frame time after the last frame, RTOF (RTOEN) for RTOR
//! bit times: a start bit before then clears their count. RQR's
//! RXFRQ drops the received data, TXFRQ the TX FIFO; ICR clears the flags;
//! clearing UE stops everything and resets the flags. TEACK and REACK follow
//! TE and RE. DMAT and DMAR ask the DMA for the frames to send (TXE) and
//! for those received (RXNE).
//!
//! Not modelled: synchronous, smartcard, IrDA, LIN and RS-485 modes,
//! hardware flow control, the FIFO thresholds, auto baud rate, wakeup from
//! Stop, framing and noise errors (frames arrive whole).

use std::collections::VecDeque;

use super::regfile::{sub_read, sub_write};

const PS_PER_S: u64 = 1_000_000_000_000;
const FIFO: usize = 16;

const CR1: u32 = 0x00;
const CR2: u32 = 0x04;
const CR3: u32 = 0x08;
const BRR: u32 = 0x0C;
const GTPR: u32 = 0x10;
const RTOR: u32 = 0x14;
const RQR: u32 = 0x18;
const ISR: u32 = 0x1C;
const ICR: u32 = 0x20;
const RDR: u32 = 0x24;
const TDR: u32 = 0x28;
const PRESC: u32 = 0x2C;

// CR1
const UE: u32 = 1 << 0;
const RE: u32 = 1 << 2;
const TE: u32 = 1 << 3;
const IDLEIE: u32 = 1 << 4;
const RXNEIE: u32 = 1 << 5;
const TCIE: u32 = 1 << 6;
const TXEIE: u32 = 1 << 7;
const PEIE: u32 = 1 << 8;
const M0: u32 = 1 << 12;
const OVER8: u32 = 1 << 15;
const RTOIE: u32 = 1 << 26;
const M1: u32 = 1 << 28;
const FIFOEN: u32 = 1 << 29;
const TXFEIE: u32 = 1 << 30;
// CR2
const RTOEN: u32 = 1 << 23;
// CR3
const EIE: u32 = 1 << 0;
const DMAR: u32 = 1 << 6;
const DMAT: u32 = 1 << 7;
const HDSEL: u32 = 1 << 3;
const OVRDIS: u32 = 1 << 12;
// ISR
const PE: u32 = 1 << 0;
const FE: u32 = 1 << 1;
const NE: u32 = 1 << 2;
const ORE: u32 = 1 << 3;
const IDLE: u32 = 1 << 4;
const RXNE: u32 = 1 << 5;
const TC: u32 = 1 << 6;
const TXE: u32 = 1 << 7;
const RTOF: u32 = 1 << 11;
const BUSY: u32 = 1 << 16;
const TEACK: u32 = 1 << 21;
const REACK: u32 = 1 << 22;
const TXFE: u32 = 1 << 23;
const RXFF: u32 = 1 << 24;
/// The ISR flags ICR clears: PE, FE, NE, ORE, IDLE, TC, TCBGT, LBDF, CTSIF,
/// RTOF, EOBF, UDR, CMF, WUF.
const CLEARABLE: u32 = 0x0012_3BDF;
// RQR
const RXFRQ: u32 = 1 << 3;
const TXFRQ: u32 = 1 << 4;

/// What a device answers to a frame: frames sent back on the receive line,
/// the first starting `delay` picoseconds after the end of the frame
/// answered.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Answer {
    pub delay: u64,
    pub frames: Vec<u16>,
}

/// The device on a USART's lines.
pub trait UartDevice: Send {
    /// A frame the USART sent: its data bits (parity included, as on the
    /// line), at `baud`, its stop bit ending at `now` picoseconds. The device
    /// may answer.
    fn transmit(&mut self, data: u16, baud: u32, now: u64) -> Option<Answer>;
}

pub struct Usart {
    cr1: u32,
    cr2: u32,
    cr3: u32,
    brr: u32,
    gtpr: u32,
    rtor: u32,
    presc: u32,
    /// The sticky ISR flags.
    flags: u32,
    /// TDR, or the TX FIFO.
    tx: VecDeque<u16>,
    /// The frame in the shift register, and the end of its stop bit.
    shifting: Option<(u16, u64)>,
    /// RDR, or the RX FIFO.
    rx: VecDeque<u16>,
    /// Frames from the board, and when the first starts.
    incoming: VecDeque<u16>,
    incoming_start: u64,
    /// The frame arriving from the board: its start and its end.
    arriving: Option<(u64, u64)>,
    /// When IDLE and RTOF are due, after the last frame received.
    idle_at: Option<u64>,
    rto_at: Option<u64>,
    /// The kernel clock, Hz.
    clock_hz: u64,
    /// The last time seen, picoseconds.
    now: u64,
    /// Until then `update` has nothing to do: its next event is ahead and
    /// no frame waits to start; 0 once a register, the input or the clock
    /// changes.
    quiet_until: u64,
    pub device: Option<Box<dyn UartDevice>>,
}

impl Default for Usart {
    fn default() -> Self {
        Self::new()
    }
}

impl Usart {
    pub fn new() -> Self {
        Self {
            cr1: 0,
            cr2: 0,
            cr3: 0,
            brr: 0,
            gtpr: 0,
            rtor: 0,
            presc: 0,
            flags: TC,
            tx: VecDeque::new(),
            shifting: None,
            rx: VecDeque::new(),
            incoming: VecDeque::new(),
            incoming_start: 0,
            arriving: None,
            idle_at: None,
            rto_at: None,
            clock_hz: 0,
            now: 0,
            quiet_until: 0,
            device: None,
        }
    }

    /// The kernel clock, Hz, from the RCC.
    pub fn set_clock(&mut self, hz: u64) {
        if hz != self.clock_hz {
            self.clock_hz = hz;
            self.quiet_until = 0;
        }
    }

    /// The baud rate, 0 without a clock or with BRR below 16.
    pub fn baud(&self) -> u32 {
        const PRESCALERS: [u64; 12] = [1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256];
        let prescaler = PRESCALERS[(self.presc as usize & 0xF).min(11)];
        let clock = self.clock_hz / prescaler;
        if self.brr < 16 {
            return 0;
        }
        let baud = if self.cr1 & OVER8 != 0 {
            let div = u64::from((self.brr & !0xF) | ((self.brr & 7) << 1));
            2 * clock / div
        } else {
            clock / u64::from(self.brr & 0xFFFF)
        };
        baud as u32
    }

    /// Data bits per frame, parity included: 7, 8 or 9.
    pub fn data_bits(&self) -> u32 {
        match (self.cr1 & M1 != 0, self.cr1 & M0 != 0) {
            (true, _) => 7,
            (false, true) => 9,
            (false, false) => 8,
        }
    }

    fn mask(&self) -> u16 {
        ((1u32 << self.data_bits()) - 1) as u16
    }

    /// The length of a frame, picoseconds; `None` without a baud rate.
    fn frame_time(&self) -> Option<u64> {
        let baud = u64::from(self.baud());
        if baud == 0 {
            return None;
        }
        // half bits: start and data bits, then STOP's 1, 0.5, 2 or 1.5
        let stop = [2, 1, 4, 3][((self.cr2 >> 12) & 3) as usize];
        let half_bits = 2 * (1 + u64::from(self.data_bits())) + stop;
        Some(half_bits * PS_PER_S / (2 * baud))
    }

    fn bit_time(&self) -> Option<u64> {
        let baud = u64::from(self.baud());
        (baud != 0).then(|| PS_PER_S / baud)
    }

    fn depth(&self) -> usize {
        if self.cr1 & FIFOEN != 0 { FIFO } else { 1 }
    }

    /// Whether the DMA is asked for a frame to transmit (DMAT, TXE), or to
    /// read one (DMAR, RXNE).
    pub fn tx_request(&self) -> bool {
        self.cr3 & DMAT != 0 && self.enabled(TE) && self.tx.len() < self.depth()
    }

    pub fn rx_request(&self) -> bool {
        self.cr3 & DMAR != 0 && !self.rx.is_empty()
    }

    fn enabled(&self, bit: u32) -> bool {
        self.cr1 & UE != 0 && self.cr1 & bit != 0
    }

    /// Frames from the board, arriving back to back from now (or once the
    /// frames queued before have arrived).
    pub fn receive(&mut self, frames: &[u16]) {
        self.receive_at(self.now, frames);
    }

    /// Frames from the board, the first starting at `start` picoseconds (or
    /// once the frames queued before have arrived).
    pub fn receive_at(&mut self, start: u64, frames: &[u16]) {
        if self.incoming.is_empty() {
            self.incoming_start = start;
        }
        self.incoming.extend(frames);
        self.quiet_until = 0;
    }

    /// Frames from the board still to arrive.
    pub fn pending_input(&self) -> usize {
        self.incoming.len()
    }

    /// Puts the next frame from the board on the line.
    fn schedule_arrival(&mut self) {
        if self.arriving.is_none()
            && !self.incoming.is_empty()
            && let Some(frame_time) = self.frame_time()
        {
            self.arriving = Some((self.incoming_start, self.incoming_start + frame_time));
        }
    }

    /// The next time something happens.
    fn next_event(&self) -> Option<u64> {
        [
            self.shifting.map(|(_, end)| end),
            self.arriving.map(|(_, end)| end),
            self.idle_at,
            self.rto_at,
        ]
        .into_iter()
        .flatten()
        .min()
    }

    /// Advances to `now`; returns the time of the next event.
    /// Nothing to send, to receive or to time.
    pub fn is_idle(&self) -> bool {
        self.tx.is_empty()
            && self.shifting.is_none()
            && self.incoming.is_empty()
            && self.idle_at.is_none()
            && self.rto_at.is_none()
    }

    pub fn update(&mut self, now: u64) -> Option<u64> {
        self.now = self.now.max(now);
        if self.is_idle() {
            return None;
        }
        if now < self.quiet_until {
            return self.next_event();
        }
        self.start_shifting(self.now);
        loop {
            self.schedule_arrival();
            let Some(at) = self.next_event().filter(|&t| t <= now) else {
                break;
            };
            if self.shifting.is_some_and(|(_, end)| end == at) {
                self.sent(at);
            } else if self.arriving.is_some_and(|(_, end)| end == at) {
                self.arrived(at);
            } else if self.idle_at == Some(at) {
                self.idle_at = None;
                if !self.line_busy(at) {
                    self.flags |= IDLE;
                }
            } else {
                self.rto_at = None;
                if self.cr2 & RTOEN != 0 && !self.line_busy(at) {
                    self.flags |= RTOF;
                }
            }
        }
        let next = self.next_event();
        let frame_waits = self.shifting.is_none()
            && !self.tx.is_empty()
            && self.enabled(TE)
            && self.frame_time().is_some();
        self.quiet_until = if frame_waits {
            0
        } else {
            next.unwrap_or(u64::MAX)
        };
        next
    }

    /// Whether a frame's start bit is on the receive line at `at`: one from
    /// the board, or one sent in half-duplex.
    fn line_busy(&self, at: u64) -> bool {
        let sending = self.cr3 & HDSEL != 0
            && self
                .shifting
                .is_some_and(|(_, end)| end.saturating_sub(self.frame_time().unwrap_or(0)) <= at);
        sending || self.arriving.is_some_and(|(start, _)| start <= at)
    }

    /// Moves the next frame to the shift register.
    fn start_shifting(&mut self, at: u64) {
        if self.shifting.is_some() || !self.enabled(TE) {
            return;
        }
        let Some(frame_time) = self.frame_time() else {
            return;
        };
        if let Some(data) = self.tx.pop_front() {
            self.shifting = Some((data, at + frame_time));
        }
    }

    /// The frame in the shift register is out.
    fn sent(&mut self, at: u64) {
        let Some((data, _)) = self.shifting.take() else {
            return;
        };
        let baud = self.baud();
        let answer = self
            .device
            .as_mut()
            .and_then(|d| d.transmit(data, baud, at));
        if self.cr3 & HDSEL != 0 {
            self.store(data, at);
        }
        if let Some(answer) = answer {
            self.receive_at(at + answer.delay, &answer.frames);
        }
        self.start_shifting(at);
        if self.shifting.is_none() && self.tx.is_empty() {
            self.flags |= TC;
        }
    }

    /// The frame arriving from the board is in; the next one follows.
    fn arrived(&mut self, at: u64) {
        self.arriving = None;
        if let Some(data) = self.incoming.pop_front() {
            self.store(data, at);
        }
        self.incoming_start = at;
    }

    /// A frame received at `at`: in RDR, or lost.
    fn store(&mut self, data: u16, at: u64) {
        if !self.enabled(RE) {
            return;
        }
        if self.rx.len() >= self.depth() {
            if self.cr3 & OVRDIS == 0 {
                self.flags |= ORE;
            }
        } else {
            self.rx.push_back(data & self.mask());
        }
        self.idle_at = self.frame_time().map(|t| at + t);
        self.rto_at = self
            .bit_time()
            .map(|t| at + t * u64::from(self.rtor & 0xFF_FFFF));
        self.flags &= !IDLE;
    }

    fn isr(&self) -> u32 {
        let mut isr = self.flags;
        if self.tx.len() < self.depth() {
            isr |= TXE;
        }
        if self.tx.is_empty() {
            isr |= TXFE;
        }
        if !self.rx.is_empty() {
            isr |= RXNE;
        }
        if self.rx.len() >= FIFO {
            isr |= RXFF;
        }
        if self.arriving.is_some_and(|(start, _)| start <= self.now) {
            isr |= BUSY;
        }
        if self.enabled(TE) {
            isr |= TEACK;
        }
        if self.enabled(RE) {
            isr |= REACK;
        }
        isr
    }

    /// The interrupt line.
    pub fn irq(&self) -> bool {
        let isr = self.isr();
        let cr1 = self.cr1;
        let on = |enable: u32, flags: u32| cr1 & enable != 0 && isr & flags != 0;
        on(TXEIE, TXE)
            || on(TCIE, TC)
            || on(RXNEIE, RXNE | ORE)
            || on(IDLEIE, IDLE)
            || on(PEIE, PE)
            || on(RTOIE, RTOF)
            || on(TXFEIE, TXFE)
            || (self.cr3 & EIE != 0 && isr & (FE | NE | ORE) != 0)
    }

    pub fn read(&mut self, offset: u32, size: u32, now: u64) -> u32 {
        self.update(now);
        let word = match offset & !3 {
            CR1 => self.cr1,
            CR2 => self.cr2,
            CR3 => self.cr3,
            BRR => self.brr,
            GTPR => self.gtpr,
            RTOR => self.rtor,
            ISR => self.isr(),
            RDR => u32::from(self.rx.pop_front().unwrap_or(0)),
            PRESC => self.presc,
            _ => 0,
        };
        sub_read(word, offset, size)
    }

    pub fn write(&mut self, offset: u32, size: u32, value: u32, now: u64) {
        self.update(now);
        let word = |old: u32| sub_write(old, offset, size, value);
        match offset & !3 {
            CR1 => {
                let was_enabled = self.cr1 & UE != 0;
                self.cr1 = word(self.cr1);
                if was_enabled && self.cr1 & UE == 0 {
                    self.disable();
                }
            }
            CR2 => self.cr2 = word(self.cr2),
            CR3 => self.cr3 = word(self.cr3),
            BRR => self.brr = word(self.brr) & 0xFFFF,
            GTPR => self.gtpr = word(self.gtpr) & 0xFFFF,
            RTOR => self.rtor = word(self.rtor),
            RQR => {
                let request = word(0);
                if request & RXFRQ != 0 {
                    self.rx.clear();
                }
                if request & TXFRQ != 0 {
                    self.tx.clear();
                }
            }
            ICR => self.flags &= !(word(0) & CLEARABLE),
            TDR => {
                if self.tx.len() < self.depth() {
                    self.tx.push_back(word(0) as u16 & self.mask());
                    self.flags &= !TC;
                }
            }
            PRESC => self.presc = word(self.presc) & 0xF,
            _ => {}
        }
        self.start_shifting(self.now);
        self.quiet_until = 0;
    }

    /// UE cleared: what was under way is dropped and the flags reset.
    fn disable(&mut self) {
        self.tx.clear();
        self.shifting = None;
        self.rx.clear();
        self.idle_at = None;
        self.rto_at = None;
        self.flags = TC;
    }
}

#[cfg(test)]
mod tests {
    use std::sync::{Arc, Mutex};

    use super::*;

    const US: u64 = 1_000_000;

    /// Records the frames sent; answers `answer` to the frame `trigger`.
    struct Device {
        sent: Arc<Mutex<Vec<(u16, u32, u64)>>>,
        trigger: u16,
        answer: Answer,
    }

    impl UartDevice for Device {
        fn transmit(&mut self, data: u16, baud: u32, now: u64) -> Option<Answer> {
            self.sent.lock().unwrap().push((data, baud, now));
            (data == self.trigger).then(|| self.answer.clone())
        }
    }

    /// 115200 baud 8N1 from a 120 MHz kernel clock.
    fn usart(cr1: u32) -> Usart {
        let mut usart = Usart::new();
        usart.set_clock(120_000_000);
        usart.write(BRR, 4, 1042, 0);
        usart.write(CR1, 4, cr1, 0);
        usart
    }

    #[test]
    fn frames_go_out_at_the_baud_rate() {
        let sent = Arc::new(Mutex::new(Vec::new()));
        let mut usart = usart(UE | TE);
        usart.device = Some(Box::new(Device {
            sent: sent.clone(),
            trigger: 0x100,
            answer: Answer::default(),
        }));
        assert_eq!(usart.read(ISR, 4, 0) & (TEACK | TXE | TC), TEACK | TXE | TC);
        usart.write(TDR, 4, 0x41, 0);
        // into the shift register at once: TDR is empty again
        assert_eq!(usart.read(ISR, 4, 0) & (TXE | TC), TXE);
        usart.write(TDR, 4, 0x42, 0);
        assert_eq!(usart.read(ISR, 4, 0) & TXE, 0);
        // 10 bits at 115163 baud (120 MHz / 1042): 86.83 us a frame
        let frame = 10 * PS_PER_S / 115_163;
        assert_eq!(usart.update(0), Some(frame));
        assert_eq!(usart.read(ISR, 4, 2 * frame) & (TXE | TC), TXE | TC);
        assert_eq!(
            *sent.lock().unwrap(),
            [(0x41, 115_163, frame), (0x42, 115_163, 2 * frame)]
        );
    }

    #[test]
    fn frames_from_the_board_arrive_one_frame_time_apart() {
        let mut usart = usart(UE | RE);
        usart.write(CR2, 4, RTOEN, 0);
        usart.write(RTOR, 4, 24, 0);
        usart.receive(&[1, 2, 3]);
        let frame = 10 * PS_PER_S / 115_163;
        assert_eq!(usart.read(ISR, 4, frame - 1) & RXNE, 0);
        assert_eq!(usart.read(ISR, 4, frame) & RXNE, RXNE);
        assert_eq!(usart.read(RDR, 4, frame), 1);
        assert_eq!(usart.read(RDR, 4, 2 * frame), 2);
        // the third overruns the unread second... not here: read in time
        assert_eq!(usart.read(RDR, 4, 3 * frame), 3);
        assert_eq!(usart.read(ISR, 4, 3 * frame) & (IDLE | RTOF), 0);
        assert_eq!(usart.read(ISR, 4, 4 * frame) & IDLE, IDLE);
        let bit = PS_PER_S / 115_163;
        assert_eq!(usart.read(ISR, 4, 3 * frame + 24 * bit) & RTOF, RTOF);
        usart.write(ICR, 4, IDLE | RTOF, 0);
        assert_eq!(usart.read(ISR, 4, 5 * frame) & (IDLE | RTOF), 0);
    }

    #[test]
    fn a_start_bit_before_the_timeout_clears_it() {
        let mut usart = usart(UE | RE);
        usart.write(CR2, 4, RTOEN, 0);
        usart.write(RTOR, 4, 24, 0);
        let (frame, bit) = (10 * PS_PER_S / 115_163, PS_PER_S / 115_163);
        // a frame, then another starting 20 bit times after its end: idle for
        // two frame times, not for the 24 bit times of the timeout
        usart.receive_at(0, &[1]);
        assert_eq!(usart.read(RDR, 4, frame), 1);
        usart.receive_at(frame + 20 * bit, &[2]);
        let second = 2 * frame + 20 * bit;
        assert_eq!(usart.read(ISR, 4, second - 1) & (RTOF | IDLE), IDLE);
        assert_eq!(usart.read(RDR, 4, second), 2);
        // then silence: the timeout after 24 bit times
        assert_eq!(usart.read(ISR, 4, second + 24 * bit) & RTOF, RTOF);
    }

    #[test]
    fn an_unread_frame_is_overrun() {
        let mut usart = usart(UE | RE);
        usart.receive(&[1, 2]);
        let frame = 10 * PS_PER_S / 115_163;
        assert_eq!(usart.read(ISR, 4, 2 * frame) & (RXNE | ORE), RXNE | ORE);
        assert_eq!(usart.read(RDR, 4, 2 * frame), 1);
        usart.write(CR3, 4, OVRDIS, 0);
        usart.write(ICR, 4, ORE, 0);
        usart.receive(&[3, 4]);
        assert_eq!(usart.read(ISR, 4, 4 * frame) & ORE, 0);
        assert_eq!(usart.read(RDR, 4, 4 * frame), 3);
    }

    #[test]
    fn half_duplex_echoes_and_the_device_answers_on_the_wire() {
        let sent = Arc::new(Mutex::new(Vec::new()));
        // 7 data bits, half-duplex: one wire
        let mut usart = usart(UE | TE | RE | M1 | FIFOEN);
        usart.write(CR3, 4, HDSEL, 0);
        usart.device = Some(Box::new(Device {
            sent: sent.clone(),
            trigger: 0x08,
            answer: Answer {
                delay: 100 * US,
                frames: vec![0x7F, 0x7D],
            },
        }));
        usart.write(TDR, 4, 0x88, 0);
        // 9 bits a frame with 7 data bits
        let frame = 9 * PS_PER_S / 115_163;
        assert_eq!(usart.read(ISR, 4, frame) & (TC | RXNE), TC | RXNE);
        assert_eq!(usart.read(RDR, 4, frame), 0x08, "the echo, 7 bits");
        // the host drops what it received, then reads the answer
        usart.write(RQR, 4, RXFRQ, frame);
        assert_eq!(usart.read(ISR, 4, frame + 100 * US) & RXNE, 0);
        let answered = frame + 100 * US + 2 * frame;
        assert_eq!(usart.read(RDR, 4, answered), 0x7F);
        assert_eq!(usart.read(RDR, 4, answered), 0x7D);
    }

    #[test]
    fn updates_between_events_change_nothing() {
        // the same traffic on two USARTs updated every microsecond, the
        // second one never skipping an update
        let traffic = |usart: &mut Usart, t: u64| match t {
            0 => {
                usart.write(CR2, 4, RTOEN, 0);
                usart.write(RTOR, 4, 50, 0);
                usart.write(CR1, 4, UE | TE | RE | IDLEIE, 0);
                usart.write(TDR, 4, 0x31, 0);
                usart.write(TDR, 4, 0x32, 0);
                usart.receive_at(10 * US, &[0x55, 0x66]);
            }
            700 => usart.write(TDR, 4, 0x33, 700 * US),
            900 => usart.receive(&[0x77]),
            1300 => {
                usart.write(ICR, 4, IDLE | RTOF, 1300 * US);
                usart.set_clock(60_000_000);
            }
            1310 => usart.write(TDR, 4, 0x34, 1310 * US),
            _ => {}
        };
        let (mut quick, mut full) = (usart(0), usart(0));
        for t in 0..3000 {
            traffic(&mut quick, t);
            traffic(&mut full, t);
            let a = quick.update(t * US);
            full.quiet_until = 0;
            let b = full.update(t * US);
            assert_eq!(a, b, "next event at {t} µs");
            assert_eq!(quick.isr(), full.isr(), "ISR at {t} µs");
            if t % 400 == 399 {
                let rdr = quick.read(RDR, 4, t * US);
                full.quiet_until = 0;
                assert_eq!(rdr, full.read(RDR, 4, t * US), "RDR at {t} µs");
            }
        }
    }

    #[test]
    fn clearing_ue_drops_everything() {
        let mut usart = usart(UE | TE | RE);
        usart.write(TDR, 4, 1, 0);
        usart.write(TDR, 4, 2, 0);
        usart.write(CR1, 4, 0, 0);
        assert_eq!(usart.read(ISR, 4, 0), TXE | TXFE | TC);
        assert_eq!(usart.update(10_000 * US), None);
    }
}
