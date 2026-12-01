//! SDMMC1 and SDMMC2 (RM0399 section 55), the host of the board's card
//! ([`SdCard`]), its commands and data at once.
//!
//! A command (CMDR with CPSMEN) goes to the card with its argument: no
//! response wanted sets CMDSENT; a card that does not answer sets CTIMEOUT;
//! a short response sets RESP1 and RESPCMDR to the command's index, a long
//! one RESP1-4 and RESPCMDR 0x3F, with CMDREND, or CCRCFAIL for a response
//! without a valid CRC (R3) unless WAITRESP asks for no CRC check.
//!
//! The data path runs after the command with CMDTRANS, or after the next
//! command once DTEN is set: DATALENGTH bytes in blocks of 2^DBLOCKSIZE.
//! With IDMAEN they go between the card and memory at IDMABASE0 (the
//! machine moving them before DBCKEND and DATAEND are set); otherwise
//! through the FIFO of 64 bytes, the card's blocks filling it as the
//! firmware reads FIFOR (RXFIFOE, RXFIFOHF, RXFIFOF), or the firmware's
//! words in it going to the card by blocks (TXFIFOHE, TXFIFOE). DBCKEND is
//! set as each block is done (read out of the FIFO, when receiving),
//! DATAEND once all are, DPSMACT until then. A block the card refuses sets
//! DCRCFAIL and ends the transfer. ICR clears the flags, MASKR enables the
//! interrupt line.
//!
//! Not modelled: the bus timing (CLKCR is kept), the IDMA's double buffer,
//! SDIO, boot mode, voltage switching, read wait, busy signalling on D0.

use std::collections::VecDeque;

use super::regfile::{RegFile, sub_read, sub_write};

const ARGR: u32 = 0x08;
const CMDR: u32 = 0x0C;
const RESPCMDR: u32 = 0x10;
const RESP1: u32 = 0x14;
const RESP4: u32 = 0x20;
const DLENR: u32 = 0x28;
const DCTRL: u32 = 0x2C;
const DCNTR: u32 = 0x30;
const STAR: u32 = 0x34;
const ICR: u32 = 0x38;
const MASKR: u32 = 0x3C;
const IDMACTRLR: u32 = 0x50;
const IDMABASE0R: u32 = 0x58;
const FIFOR: u32 = 0x80;
const FIFO_END: u32 = 0xC0;

// CMDR
const CMDTRANS: u32 = 1 << 6;
const CPSMEN: u32 = 1 << 12;
// DCTRL
const DTEN: u32 = 1 << 0;
const DTDIR: u32 = 1 << 1;
const FIFORST: u32 = 1 << 13;
// IDMACTRLR
const IDMAEN: u32 = 1 << 0;
// STAR
const CCRCFAIL: u32 = 1 << 0;
const DCRCFAIL: u32 = 1 << 1;
const CTIMEOUT: u32 = 1 << 2;
const CMDREND: u32 = 1 << 6;
const CMDSENT: u32 = 1 << 7;
const DATAEND: u32 = 1 << 8;
const DBCKEND: u32 = 1 << 10;
const DPSMACT: u32 = 1 << 12;
const TXFIFOHE: u32 = 1 << 14;
const RXFIFOHF: u32 = 1 << 15;
const RXFIFOF: u32 = 1 << 17;
const TXFIFOE: u32 = 1 << 18;
const RXFIFOE: u32 = 1 << 19;
/// The flags ICR clears.
const CLEARABLE: u32 = 0x1FE0_0FFF;
const FIFO_BYTES: usize = 64;

/// A card's response to a command.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SdResponse {
    /// No response: the host times out if it waits for one.
    None,
    /// 32 bits (R1, R1b, R6, R7).
    Short(u32),
    /// 32 bits without a valid CRC (R3).
    ShortNoCrc(u32),
    /// 128 bits, RESP1 first (R2: CID, CSD).
    Long([u32; 4]),
}

/// The card on an SDMMC.
pub trait SdCard: Send {
    /// A command with its argument.
    fn command(&mut self, index: u8, argument: u32) -> SdResponse;
    /// The next block of a transfer from the card (of the size the host
    /// asks: 512, 64 or 8 bytes ...): whether the card sends it.
    fn read_block(&mut self, buf: &mut [u8]) -> bool;
    /// The next block of a transfer to the card: whether it takes it.
    fn write_block(&mut self, data: &[u8]) -> bool;
}

/// Data the IDMA moves, for the machine.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum IdmaJob {
    /// Received data to write to memory at `address`.
    ToMemory { address: u32, data: Vec<u8> },
    /// `len` bytes to read from memory at `address`, for the card.
    FromMemory { address: u32, len: usize },
}

/// A data transfer under way.
struct Transfer {
    receiving: bool,
    block: usize,
    /// Bytes not yet moved to or from the card.
    left: usize,
    /// Blocks done, and those to signal (DBCKEND) once read out.
    pending_blocks: VecDeque<usize>,
    /// Waiting for a command before starting (DTEN written first).
    armed: bool,
    /// Bytes gathered for the card (transmit through the FIFO).
    gathered: Vec<u8>,
}

pub struct Sdmmc {
    regs: RegFile,
    argr: u32,
    cmdr: u32,
    respcmd: u32,
    resp: [u32; 4],
    dlen: u32,
    dctrl: u32,
    flags: u32,
    mask: u32,
    idmactrl: u32,
    idmabase0: u32,
    fifo: VecDeque<u8>,
    transfer: Option<Transfer>,
    /// The IDMA's work for the machine.
    idma: Option<IdmaJob>,
    pub card: Option<Box<dyn SdCard>>,
}

impl Default for Sdmmc {
    fn default() -> Self {
        Self::new()
    }
}

impl Sdmmc {
    pub fn new() -> Self {
        Self {
            regs: RegFile::default(),
            argr: 0,
            cmdr: 0,
            respcmd: 0,
            resp: [0; 4],
            dlen: 0,
            dctrl: 0,
            flags: 0,
            mask: 0,
            idmactrl: 0,
            idmabase0: 0,
            fifo: VecDeque::new(),
            transfer: None,
            idma: None,
            card: None,
        }
    }

    fn block_size(&self) -> usize {
        1 << ((self.dctrl >> 4) & 0xF).min(14)
    }

    /// The interrupt line.
    pub fn irq(&self) -> bool {
        self.star() & self.mask != 0
    }

    fn star(&self) -> u32 {
        let mut star = self.flags;
        let level = self.fifo.len();
        match &self.transfer {
            Some(t) if !t.armed => {
                star |= DPSMACT;
                if !t.receiving && t.left > 0 {
                    star |= TXFIFOHE | TXFIFOE;
                }
            }
            Some(_) => star |= DPSMACT,
            None => {}
        }
        if level == 0 {
            star |= RXFIFOE;
        }
        if level >= FIFO_BYTES / 2 {
            star |= RXFIFOHF;
        }
        if level >= FIFO_BYTES {
            star |= RXFIFOF;
        }
        star
    }

    /// CMDR with CPSMEN: the command, then the data path it starts.
    fn command(&mut self) {
        let index = (self.cmdr & 0x3F) as u8;
        let wait = (self.cmdr >> 8) & 3;
        self.flags &= !(CMDREND | CMDSENT | CTIMEOUT | CCRCFAIL);
        let response = self
            .card
            .as_mut()
            .map_or(SdResponse::None, |c| c.command(index, self.argr));
        match (wait, response) {
            (0, _) => self.flags |= CMDSENT,
            (_, SdResponse::None) => self.flags |= CTIMEOUT,
            (_, SdResponse::Short(r)) => {
                self.respcmd = u32::from(index);
                self.resp = [r, 0, 0, 0];
                self.flags |= CMDREND;
            }
            (_, SdResponse::ShortNoCrc(r)) => {
                self.respcmd = 0x3F;
                self.resp = [r, 0, 0, 0];
                self.flags |= if wait == 2 { CMDREND } else { CCRCFAIL };
            }
            (_, SdResponse::Long(r)) => {
                self.respcmd = 0x3F;
                self.resp = r;
                self.flags |= CMDREND;
            }
        }
        if self.flags & CTIMEOUT != 0 {
            return;
        }
        if self.cmdr & CMDTRANS != 0 && self.transfer.is_none() {
            self.arm();
        }
        if let Some(t) = &mut self.transfer
            && t.armed
        {
            t.armed = false;
            self.start();
        }
    }

    /// The data path configured by DLENR and DCTRL, waiting for its command.
    fn arm(&mut self) {
        self.flags &= !(DATAEND | DBCKEND | DCRCFAIL);
        self.transfer = Some(Transfer {
            receiving: self.dctrl & DTDIR != 0,
            block: self.block_size(),
            left: (self.dlen & 0x01FF_FFFF) as usize,
            pending_blocks: VecDeque::new(),
            armed: true,
            gathered: Vec::new(),
        });
    }

    /// The data path starts: through the IDMA, or the FIFO.
    fn start(&mut self) {
        let Some(t) = &self.transfer else {
            return;
        };
        if self.idmactrl & IDMAEN != 0 {
            self.idma = Some(if t.receiving {
                let mut data = vec![0; t.left];
                let mut ok = true;
                for block in data.chunks_mut(t.block) {
                    ok = self.card.as_mut().is_some_and(|c| c.read_block(block));
                    if !ok {
                        break;
                    }
                }
                if !ok {
                    self.fail();
                    return;
                }
                IdmaJob::ToMemory {
                    address: self.idmabase0,
                    data,
                }
            } else {
                IdmaJob::FromMemory {
                    address: self.idmabase0,
                    len: t.left,
                }
            });
        } else if t.receiving {
            self.fill();
        }
    }

    /// The IDMA's work, for the machine.
    pub(crate) fn idma_job(&mut self) -> Option<IdmaJob> {
        self.idma.take()
    }

    /// The machine did the IDMA's work: for a transfer to the card, the data
    /// read from memory (`None`: the memory could not be read).
    pub(crate) fn idma_done(&mut self, read: Option<Vec<u8>>) {
        let Some(t) = &self.transfer else {
            return;
        };
        let block = t.block;
        if !t.receiving {
            let Some(data) = read else {
                self.fail();
                return;
            };
            for chunk in data.chunks(block) {
                if !self.card.as_mut().is_some_and(|c| c.write_block(chunk)) {
                    self.fail();
                    return;
                }
            }
        }
        self.flags |= DBCKEND | DATAEND;
        self.transfer = None;
    }

    fn fail(&mut self) {
        self.flags |= DCRCFAIL;
        self.transfer = None;
        self.idma = None;
    }

    /// Receiving through the FIFO: the card's blocks fill it.
    fn fill(&mut self) {
        loop {
            let Some(t) = &mut self.transfer else {
                return;
            };
            if t.armed || !t.receiving {
                return;
            }
            if t.left == 0 {
                if self.fifo.is_empty() {
                    self.flags |= DBCKEND | DATAEND;
                    self.transfer = None;
                }
                return;
            }
            let size = t.block.min(t.left);
            if FIFO_BYTES.saturating_sub(self.fifo.len()) < size.min(FIFO_BYTES) {
                return;
            }
            let mut block = vec![0; size];
            if !self.card.as_mut().is_some_and(|c| c.read_block(&mut block)) {
                self.fail();
                return;
            }
            let t = self.transfer.as_mut().unwrap();
            t.left -= size;
            t.pending_blocks.push_back(self.fifo.len() + size);
            self.fifo.extend(block);
            if size > FIFO_BYTES {
                // a block larger than the FIFO: it waits in it whole
                return;
            }
        }
    }

    fn read_fifo(&mut self) -> u32 {
        let mut word = [0u8; 4];
        for byte in &mut word {
            *byte = self.fifo.pop_front().unwrap_or(0);
        }
        if let Some(t) = &mut self.transfer {
            for left in &mut t.pending_blocks {
                *left = left.saturating_sub(4);
            }
            while t.pending_blocks.front() == Some(&0) {
                t.pending_blocks.pop_front();
                self.flags |= DBCKEND;
            }
        }
        self.fill();
        u32::from_le_bytes(word)
    }

    fn write_fifo(&mut self, value: u32) {
        let Some(t) = &mut self.transfer else {
            return;
        };
        if t.receiving || t.armed || t.left == 0 {
            return;
        }
        t.gathered.extend(value.to_le_bytes());
        let size = t.block.min(t.left);
        if t.gathered.len() >= size {
            let block: Vec<u8> = t.gathered.drain(..size).collect();
            t.left -= size;
            let done = t.left == 0;
            if !self.card.as_mut().is_some_and(|c| c.write_block(&block)) {
                self.fail();
                return;
            }
            self.flags |= DBCKEND;
            if done {
                self.flags |= DATAEND;
                self.transfer = None;
            }
        }
    }

    pub fn read(&mut self, offset: u32, size: u32) -> u32 {
        let word = match offset & !3 {
            ARGR => self.argr,
            CMDR => self.cmdr,
            RESPCMDR => self.respcmd,
            o @ RESP1..=RESP4 => self.resp[((o - RESP1) / 4) as usize],
            DLENR => self.dlen,
            DCTRL => self.dctrl,
            DCNTR => self.transfer.as_ref().map_or(0, |t| t.left as u32),
            STAR => self.star(),
            MASKR => self.mask,
            IDMACTRLR => self.idmactrl,
            IDMABASE0R => self.idmabase0,
            FIFOR..FIFO_END => self.read_fifo(),
            _ => return self.regs.read(offset, size),
        };
        sub_read(word, offset, size)
    }

    pub fn write(&mut self, offset: u32, size: u32, value: u32) {
        let word = |old: u32| sub_write(old, offset, size, value);
        match offset & !3 {
            ARGR => self.argr = word(self.argr),
            CMDR => {
                self.cmdr = word(self.cmdr);
                if self.cmdr & CPSMEN != 0 {
                    self.cmdr &= !CPSMEN;
                    self.command();
                }
            }
            DLENR => self.dlen = word(self.dlen) & 0x01FF_FFFF,
            DCTRL => {
                self.dctrl = word(self.dctrl);
                if self.dctrl & FIFORST != 0 {
                    self.fifo.clear();
                }
                if self.dctrl & DTEN != 0 {
                    self.dctrl &= !DTEN;
                    self.arm();
                }
            }
            ICR => self.flags &= !(word(0) & CLEARABLE),
            MASKR => self.mask = word(self.mask),
            IDMACTRLR => self.idmactrl = word(self.idmactrl),
            IDMABASE0R => self.idmabase0 = word(self.idmabase0),
            FIFOR..FIFO_END => self.write_fifo(value),
            _ => self.regs.write(offset, size, value),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A card answering R1 to everything but ACMD41 (R3) and CMD2 (R2),
    /// its blocks counting up, keeping what it is written.
    struct Card {
        next: u8,
        written: Vec<u8>,
    }

    impl SdCard for Card {
        fn command(&mut self, index: u8, argument: u32) -> SdResponse {
            match index {
                0 => SdResponse::None,
                2 => SdResponse::Long([1, 2, 3, 4]),
                41 => SdResponse::ShortNoCrc(0xC0FF_8000),
                _ => SdResponse::Short(argument),
            }
        }
        fn read_block(&mut self, buf: &mut [u8]) -> bool {
            for byte in buf {
                *byte = self.next;
                self.next = self.next.wrapping_add(1);
            }
            true
        }
        fn write_block(&mut self, data: &[u8]) -> bool {
            self.written.extend_from_slice(data);
            true
        }
    }

    fn host() -> Sdmmc {
        let mut sdmmc = Sdmmc::new();
        sdmmc.card = Some(Box::new(Card {
            next: 0,
            written: Vec::new(),
        }));
        sdmmc
    }

    /// CMDR: `index`, a short response (`wait` 1), CPSMEN.
    fn send(sdmmc: &mut Sdmmc, index: u32, argument: u32, extra: u32) {
        sdmmc.write(ARGR, 4, argument);
        sdmmc.write(CMDR, 4, index | (1 << 8) | CPSMEN | extra);
    }

    #[test]
    fn commands_and_their_responses() {
        let mut sdmmc = host();
        sdmmc.write(CMDR, 4, CPSMEN); // CMD0, no response
        assert_eq!(sdmmc.read(STAR, 4) & 0xFF, CMDSENT);
        sdmmc.write(ICR, 4, CMDSENT);
        send(&mut sdmmc, 8, 0x1AA, 0);
        assert_eq!(sdmmc.read(STAR, 4) & 0xFF, CMDREND);
        assert_eq!((sdmmc.read(RESPCMDR, 4), sdmmc.read(RESP1, 4)), (8, 0x1AA));
        sdmmc.write(ICR, 4, CMDREND);
        send(&mut sdmmc, 41, 0, 0);
        assert_eq!(sdmmc.read(STAR, 4) & 0xFF, CCRCFAIL, "R3 has no CRC");
        sdmmc.write(ICR, 4, CCRCFAIL);
        sdmmc.write(CMDR, 4, 2 | (3 << 8) | CPSMEN);
        assert_eq!(sdmmc.read(RESP4, 4), 4);
        sdmmc.card = None;
        send(&mut sdmmc, 13, 0, 0);
        assert_eq!(sdmmc.read(STAR, 4) & CTIMEOUT, CTIMEOUT);
    }

    #[test]
    fn a_block_read_through_the_fifo() {
        let mut sdmmc = host();
        sdmmc.write(DLENR, 4, 1024);
        sdmmc.write(DCTRL, 4, DTDIR | (9 << 4)); // to the host, 512 bytes
        send(&mut sdmmc, 18, 0, CMDTRANS);
        let mut bytes = Vec::new();
        while sdmmc.read(STAR, 4) & DATAEND == 0 {
            assert_ne!(sdmmc.read(STAR, 4) & RXFIFOHF, 0);
            for _ in 0..8 {
                bytes.extend(sdmmc.read(FIFOR, 4).to_le_bytes());
            }
        }
        assert_eq!(bytes.len(), 1024);
        assert!(bytes.iter().enumerate().all(|(i, &b)| b == i as u8));
        assert_eq!(
            sdmmc.read(STAR, 4) & (DBCKEND | DPSMACT | RXFIFOE),
            DBCKEND | RXFIFOE
        );
    }

    #[test]
    fn a_small_block_waits_in_the_fifo_until_read() {
        // ACMD51: the 8 bytes of the SCR, DTEN set before the command
        let mut sdmmc = host();
        sdmmc.write(DLENR, 4, 8);
        sdmmc.write(DCTRL, 4, DTDIR | (3 << 4) | DTEN);
        send(&mut sdmmc, 51, 0, 0);
        let star = sdmmc.read(STAR, 4);
        assert_eq!(star & (DBCKEND | DATAEND | RXFIFOE), 0);
        assert_eq!(sdmmc.read(FIFOR, 4), 0x0302_0100);
        assert_eq!(sdmmc.read(FIFOR, 4), 0x0706_0504);
        assert_eq!(sdmmc.read(STAR, 4) & (DBCKEND | DATAEND), DBCKEND | DATAEND);
    }

    #[test]
    fn the_idma_moves_the_blocks() {
        let mut sdmmc = host();
        sdmmc.write(IDMABASE0R, 4, 0x2400_0000);
        sdmmc.write(IDMACTRLR, 4, IDMAEN);
        sdmmc.write(DLENR, 4, 512);
        sdmmc.write(DCTRL, 4, DTDIR | (9 << 4));
        send(&mut sdmmc, 17, 0, CMDTRANS);
        assert_eq!(
            sdmmc.read(STAR, 4) & DATAEND,
            0,
            "not before the memory has it"
        );
        let Some(IdmaJob::ToMemory { address, data }) = sdmmc.idma_job() else {
            panic!("no job");
        };
        assert_eq!((address, data.len(), data[511]), (0x2400_0000, 512, 255));
        sdmmc.idma_done(None);
        assert_eq!(sdmmc.read(STAR, 4) & DATAEND, DATAEND);
        // a write: the machine reads the memory
        sdmmc.write(ICR, 4, DATAEND | DBCKEND);
        sdmmc.write(DCTRL, 4, 9 << 4);
        send(&mut sdmmc, 24, 0, CMDTRANS);
        assert_eq!(
            sdmmc.idma_job(),
            Some(IdmaJob::FromMemory {
                address: 0x2400_0000,
                len: 512
            })
        );
        sdmmc.idma_done(Some(vec![7; 512]));
        assert_eq!(sdmmc.read(STAR, 4) & DATAEND, DATAEND);
    }
}
