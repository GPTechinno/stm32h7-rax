//! Ethernet MAC: the registers, MDIO to the board's PHY, and the state of
//! the DMA channel; the machine moves the frames between the descriptor
//! rings in memory and the queues here ([`Eth::dma_job`],
//! [`Eth::dma_done`]).
//!
//! Descriptors are the 16-byte normal descriptors (RM0399 section 58.10):
//! TX read format TDES0 buffer 1, TDES2 buffer 1 length and IOC, TDES3 OWN,
//! FD, LD, CIC (the checksums the MAC inserts: IPv4 header, TCP, UDP and
//! ICMP over IPv4 and IPv6); RX read format RDES0 buffer 1, RDES3 OWN, IOC, BUF1V; RX
//! write-back RDES3 FD, LD and the packet length, which counts the 4-byte
//! FCS the MAC keeps on type frames (CST clear). Not modelled: buffer 2,
//! context descriptors, the RX checksum checks, the MTL queues, the MMC counters
//! (they keep what is written), descriptor skip lengths.

use std::collections::VecDeque;

use super::regfile::{RegFile, sub_read};

const MACCR: u32 = 0x0000;
const MACMDIOAR: u32 = 0x0200;
const MACMDIODR: u32 = 0x0204;
const DMAMR: u32 = 0x1000;
const DMACTXCR: u32 = 0x1104;
const DMACRXCR: u32 = 0x1108;
const DMACTXDLAR: u32 = 0x1114;
const DMACRXDLAR: u32 = 0x111C;
const DMACTXDTPR: u32 = 0x1120;
const DMACRXDTPR: u32 = 0x1128;
const DMACTXRLR: u32 = 0x112C;
const DMACRXRLR: u32 = 0x1130;
const DMACIER: u32 = 0x1134;
const DMACCATXDR: u32 = 0x1144;
const DMACCARXDR: u32 = 0x114C;
const DMACSR: u32 = 0x1160;

const MACCR_RE: u32 = 1 << 0;
const MACCR_TE: u32 = 1 << 1;
const DMA_START: u32 = 1;
const MDIO_BUSY: u32 = 1 << 0;
/// DMACSR / DMACIER bits: TI, RI, RBU (receive buffer unavailable), NIS,
/// AIS.
pub const TI: u32 = 1 << 0;
pub const RI: u32 = 1 << 6;
pub const RBU: u32 = 1 << 7;
const AIS: u32 = 1 << 14;
const NIS: u32 = 1 << 15;

/// Clause 22 MDIO to the PHYs on the board.
pub trait Mdio: Send {
    /// Register `reg` of the PHY at `phy`; all ones without one there.
    fn read(&mut self, phy: u8, reg: u8) -> u16;
    fn write(&mut self, phy: u8, reg: u8, value: u16);
}

/// What the machine does with memory for the DMA.
pub struct DmaJob {
    /// TX ring (list address, entries) and the next descriptor, while
    /// transmission runs.
    pub tx: Option<(u32, u32, u32)>,
    /// RX ring (list address, entries), next descriptor, buffer size, and the
    /// frames to receive, while reception runs.
    pub rx: Option<(u32, u32, u32, u32)>,
    pub frames: Vec<Vec<u8>>,
}

/// What the DMA did.
#[derive(Default)]
pub struct DmaDone {
    pub tx_next: Option<u32>,
    pub rx_next: Option<u32>,
    /// Frames transmitted.
    pub sent: Vec<Vec<u8>>,
    /// Frames not written, their buffer outside memory.
    pub dropped: usize,
    /// Frames received.
    pub received: usize,
    /// Frames waiting for a free descriptor: reception is suspended.
    pub waiting: Vec<Vec<u8>>,
    /// DMACSR bits to set.
    pub status: u32,
    /// The buffers written with frames received: address, bytes.
    pub written: Vec<(u32, u32)>,
}

pub struct Eth {
    regs: RegFile,
    pub phy: Option<Box<dyn Mdio>>,
    tx_next: u32,
    rx_next: u32,
    status: u32,
    /// Transmission to look at: the tail pointer was written.
    tx_kick: bool,
    /// Frames from the board, waiting for reception. With no free descriptor
    /// reception suspends and they wait: none is lost (the link partner keeps
    /// them, as a switch port does).
    pub incoming: VecDeque<Vec<u8>>,
    /// Reception suspended for lack of a free descriptor (RBU was raised).
    rx_suspended: bool,
    /// Frames from the chip, for the board.
    pub outgoing: VecDeque<Vec<u8>>,
    pub dropped: u64,
}

impl Default for Eth {
    fn default() -> Self {
        Self::new()
    }
}

impl Eth {
    pub fn new() -> Self {
        Self {
            // MACCR reset: 0x8000; MACVR: 0x4142 (Synopsys version 4.2)
            regs: RegFile::with(&[(MACCR, 0x0000_8000), (0x0110, 0x0000_4142)]),
            phy: None,
            tx_next: 0,
            rx_next: 0,
            status: 0,
            tx_kick: false,
            incoming: VecDeque::new(),
            rx_suspended: false,
            outgoing: VecDeque::new(),
            dropped: 0,
        }
    }

    pub fn irq(&self) -> bool {
        let enabled = self.regs.get(DMACIER);
        let normal = self.status & enabled & (TI | RI) != 0 && enabled & NIS != 0;
        let abnormal = self.status & enabled & RBU != 0 && enabled & AIS != 0;
        normal || abnormal
    }

    fn summary(status: u32) -> u32 {
        let mut status = status;
        if status & (TI | RI) != 0 {
            status |= NIS;
        }
        if status & RBU != 0 {
            status |= AIS;
        }
        status
    }

    fn transmitting(&self) -> bool {
        self.regs.get(MACCR) & MACCR_TE != 0 && self.regs.get(DMACTXCR) & DMA_START != 0
    }

    fn receiving(&self) -> bool {
        self.regs.get(MACCR) & MACCR_RE != 0 && self.regs.get(DMACRXCR) & DMA_START != 0
    }

    /// Work for the DMA, if any.
    pub fn dma_job(&mut self) -> Option<DmaJob> {
        let tx = (self.transmitting() && self.tx_kick).then(|| {
            (
                self.regs.get(DMACTXDLAR),
                (self.regs.get(DMACTXRLR) & 0x3FF) + 1,
                self.tx_next,
            )
        });
        let rx = (self.receiving() && !self.incoming.is_empty()).then(|| {
            (
                self.regs.get(DMACRXDLAR),
                (self.regs.get(DMACRXRLR) & 0x3FF) + 1,
                self.rx_next,
                (self.regs.get(DMACRXCR) >> 1) & 0x3FFF,
            )
        });
        if tx.is_none() && rx.is_none() {
            return None;
        }
        self.tx_kick = false;
        let frames = if rx.is_some() {
            self.incoming.drain(..).collect()
        } else {
            Vec::new()
        };
        Some(DmaJob { tx, rx, frames })
    }

    pub fn dma_done(&mut self, done: DmaDone) {
        if let Some(next) = done.tx_next {
            self.tx_next = next;
        }
        if let Some(next) = done.rx_next {
            self.rx_next = next;
        }
        self.outgoing.extend(done.sent);
        self.dropped += done.dropped as u64;
        self.status |= Self::summary(done.status);
        if done.rx_next.is_some() {
            let suspended = !done.waiting.is_empty();
            // RBU on entering the suspended state only
            if suspended && (!self.rx_suspended || done.received > 0) {
                self.status |= Self::summary(RBU);
            }
            self.rx_suspended = suspended;
            for frame in done.waiting.into_iter().rev() {
                self.incoming.push_front(frame);
            }
        }
    }

    fn reset(&mut self) {
        let phy = self.phy.take();
        let incoming = std::mem::take(&mut self.incoming);
        *self = Self::new();
        self.phy = phy;
        self.incoming = incoming;
    }

    pub fn read(&mut self, offset: u32, size: u32) -> u32 {
        let word = match offset & !3 {
            // SWR clears once the reset is done, at once
            DMAMR => self.regs.get(DMAMR) & !1,
            DMACSR => self.status,
            DMACCATXDR => self.regs.get(DMACTXDLAR) + 16 * self.tx_next,
            DMACCARXDR => self.regs.get(DMACRXDLAR) + 16 * self.rx_next,
            o => self.regs.get(o),
        };
        sub_read(word, offset, size)
    }

    pub fn write(&mut self, offset: u32, size: u32, value: u32) {
        match offset & !3 {
            DMAMR if value & 1 != 0 => self.reset(),
            DMACSR => self.status &= !value,
            MACMDIOAR => {
                self.regs.write(offset, size, value);
                let ar = self.regs.get(MACMDIOAR);
                if ar & MDIO_BUSY != 0 {
                    let phy = ((ar >> 21) & 0x1F) as u8;
                    let reg = ((ar >> 16) & 0x1F) as u8;
                    match ((ar >> 2) & 3, &mut self.phy) {
                        (0b01, Some(p)) => p.write(phy, reg, self.regs.get(MACMDIODR) as u16),
                        (0b11, Some(p)) => {
                            let v = p.read(phy, reg);
                            self.regs.set(MACMDIODR, u32::from(v));
                        }
                        (0b11, None) => self.regs.set(MACMDIODR, 0xFFFF),
                        _ => {}
                    }
                    self.regs.set(MACMDIOAR, ar & !MDIO_BUSY);
                }
            }
            DMACTXDLAR => {
                self.regs.write(offset, size, value);
                self.tx_next = 0;
            }
            DMACRXDLAR => {
                self.regs.write(offset, size, value);
                self.rx_next = 0;
            }
            DMACTXDTPR => {
                self.regs.write(offset, size, value);
                self.tx_kick = true;
            }
            DMACRXDTPR => self.regs.write(offset, size, value),
            DMACTXCR => {
                self.regs.write(offset, size, value);
                self.tx_kick = true;
            }
            _ => self.regs.write(offset, size, value),
        }
    }
}

/// The Ethernet FCS (CRC-32, IEEE) of `frame`, as the MAC appends it.
pub fn fcs(frame: &[u8]) -> [u8; 4] {
    let mut crc = !0u32;
    for &byte in frame {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            crc = (crc >> 1) ^ (0xEDB8_8320 & (crc & 1).wrapping_neg());
        }
    }
    (!crc).to_le_bytes()
}

/// The one's complement sum of `data` as 16-bit big-endian words, added to
/// `sum`.
fn ones_sum(data: &[u8], mut sum: u32) -> u32 {
    let (words, rest) = data.as_chunks::<2>();
    for w in words {
        sum += u32::from(u16::from_be_bytes(*w));
    }
    if let [last] = rest {
        sum += u32::from(*last) << 8;
    }
    sum
}

fn fold(mut sum: u32) -> u16 {
    while sum > 0xFFFF {
        sum = (sum & 0xFFFF) + (sum >> 16);
    }
    !(sum as u16)
}

/// Inserts the checksums of an Ethernet frame as the MAC does for a TX
/// descriptor's CIC: 1 the IPv4 header's, 2 that and the TCP, UDP or ICMP
/// one over the payload with the pseudo-header's sum already in its field,
/// 3 those with the pseudo-header summed by the MAC.
pub fn insert_checksums(frame: &mut [u8], cic: u32) {
    if cic == 0 || frame.len() < 14 {
        return;
    }
    let ethertype = u16::from_be_bytes([frame[12], frame[13]]);
    let ip = 14;
    let (protocol, header_len, payload_len, pseudo) = match ethertype {
        0x0800 if frame.len() >= ip + 20 => {
            let header_len = usize::from(frame[ip] & 0xF) * 4;
            let total = usize::from(u16::from_be_bytes([frame[ip + 2], frame[ip + 3]]));
            if header_len < 20 || frame.len() < ip + total.max(header_len) {
                return;
            }
            frame[ip + 10..ip + 12].fill(0);
            let sum = fold(ones_sum(&frame[ip..ip + header_len], 0));
            frame[ip + 10..ip + 12].copy_from_slice(&sum.to_be_bytes());
            let protocol = frame[ip + 9];
            let payload = total - header_len;
            let mut pseudo = ones_sum(&frame[ip + 12..ip + 20], 0);
            pseudo += u32::from(protocol) + payload as u32;
            (protocol, header_len, payload, pseudo)
        }
        0x86DD if frame.len() >= ip + 40 => {
            let payload = usize::from(u16::from_be_bytes([frame[ip + 4], frame[ip + 5]]));
            if frame.len() < ip + 40 + payload {
                return;
            }
            let protocol = frame[ip + 6];
            let mut pseudo = ones_sum(&frame[ip + 8..ip + 40], 0);
            pseudo += u32::from(protocol) + payload as u32;
            (protocol, 40, payload, pseudo)
        }
        _ => return,
    };
    if cic < 2 {
        return;
    }
    // where the checksum sits in the transport header, and whether the
    // pseudo-header counts
    let (at, with_pseudo) = match protocol {
        6 => (16, true),
        17 => (6, true),
        1 => (2, false),
        58 => (2, true),
        _ => return,
    };
    let start = ip + header_len;
    let segment = &mut frame[start..start + payload_len];
    if segment.len() < at + 2 {
        return;
    }
    let initial = if cic == 3 {
        segment[at..at + 2].fill(0);
        if with_pseudo { pseudo } else { 0 }
    } else {
        0
    };
    let mut sum = fold(ones_sum(segment, initial));
    // UDP sends a checksum of 0 as all ones
    if protocol == 17 && sum == 0 {
        sum = 0xFFFF;
    }
    segment[at..at + 2].copy_from_slice(&sum.to_be_bytes());
}

#[cfg(test)]
mod checksum_tests {
    use super::*;

    /// A TCP SYN from 10.0.2.15:52234 to 10.0.2.2:3333, its checksums left at
    /// zero.
    fn syn() -> Vec<u8> {
        let mut f = vec![0u8; 14 + 20 + 20];
        f[12..14].copy_from_slice(&[0x08, 0x00]);
        f[14] = 0x45;
        f[16..18].copy_from_slice(&40u16.to_be_bytes());
        f[22] = 64;
        f[23] = 6;
        f[26..30].copy_from_slice(&[10, 0, 2, 15]);
        f[30..34].copy_from_slice(&[10, 0, 2, 2]);
        let t = 34;
        f[t..t + 2].copy_from_slice(&52234u16.to_be_bytes());
        f[t + 2..t + 4].copy_from_slice(&3333u16.to_be_bytes());
        f[t + 12] = 5 << 4;
        f[t + 13] = 0x02;
        f[t + 14..t + 16].copy_from_slice(&1024u16.to_be_bytes());
        f
    }

    /// The sum of a header or segment with its checksum is all ones.
    fn verifies(data: &[u8], initial: u32) -> bool {
        fold(ones_sum(data, initial)) == 0
    }

    #[test]
    fn the_mac_inserts_the_ipv4_and_tcp_checksums() {
        let mut f = syn();
        insert_checksums(&mut f, 3);
        assert!(verifies(&f[14..34], 0), "IPv4 header");
        let pseudo = ones_sum(&f[26..34], 0) + 6 + 20;
        assert!(verifies(&f[34..54], pseudo), "TCP with its pseudo-header");
        let mut header_only = syn();
        insert_checksums(&mut header_only, 1);
        assert!(verifies(&header_only[14..34], 0));
        assert_eq!(header_only[50..52], [0, 0], "TCP left alone");
    }
}
