//! I2C (RM0399 section 50), as a master, its bytes on the bus at once: the
//! board's [`I2cDevice`] at the address of the START answers each of them
//! when the firmware asks for it.
//!
//! START (CR2) sends the 7-bit address SADD to read or write (RD_WRN); a
//! NACK sets NACKF and a STOP follows (STOPF). Then NBYTES bytes: written
//! from TXDR (TXIS asks for each, a NACK ends the transfer as above), or
//! read into RXDR (RXNE, the next one read when RXDR is; the last one
//! before a STOP or a repeated START not acknowledged). After NBYTES,
//! RELOAD sets TCR for a new NBYTES, AUTOEND sends a STOP, else TC waits for
//! a repeated START or a STOP from CR2. BUSY lasts from the START to the
//! STOP; ICR clears the flags; clearing PE resets the transfer and the
//! flags. TXDMAEN and RXDMAEN ask the DMA for the bytes to write (TXIS) and
//! for those read (RXNE). The interrupt lines: events (TXIS, RXNE, NACKF,
//! STOPF, TC, TCR) and errors (none raised).
//!
//! Not modelled: the bus timing (TIMINGR is kept), slave mode, 10-bit
//! addresses, SMBus, arbitration and bus errors.

use std::collections::BTreeMap;

use super::regfile::{sub_read, sub_write};

const CR1: u32 = 0x00;
const CR2: u32 = 0x04;
const OAR1: u32 = 0x08;
const OAR2: u32 = 0x0C;
const TIMINGR: u32 = 0x10;
const TIMEOUTR: u32 = 0x14;
const ISR: u32 = 0x18;
const ICR: u32 = 0x1C;
const RXDR: u32 = 0x24;
const TXDR: u32 = 0x28;

// CR1
const PE: u32 = 1 << 0;
const TXIE: u32 = 1 << 1;
const RXIE: u32 = 1 << 2;
const NACKIE: u32 = 1 << 4;
const STOPIE: u32 = 1 << 5;
const TCIE: u32 = 1 << 6;
const TXDMAEN: u32 = 1 << 14;
const RXDMAEN: u32 = 1 << 15;
// CR2
const RD_WRN: u32 = 1 << 10;
const START: u32 = 1 << 13;
const STOP: u32 = 1 << 14;
const RELOAD: u32 = 1 << 24;
const AUTOEND: u32 = 1 << 25;
// ISR
const TXE: u32 = 1 << 0;
const TXIS: u32 = 1 << 1;
const RXNE: u32 = 1 << 2;
const NACKF: u32 = 1 << 4;
const STOPF: u32 = 1 << 5;
const TC: u32 = 1 << 6;
const TCR: u32 = 1 << 7;
const BUSY: u32 = 1 << 15;
const DIR: u32 = 1 << 16;
/// The flags ICR clears: ADDR, NACKF, STOPF, BERR, ARLO, OVR, PECERR,
/// TIMEOUT, ALERT.
const CLEARABLE: u32 = 0x3F38;

/// A device on an I2C bus, seen from the master: the trait of the
/// `i2c-target` crate, which the device models of driver crates implement.
pub use i2c_target::I2cTarget as I2cDevice;

pub struct I2c {
    cr1: u32,
    cr2: u32,
    oar1: u32,
    oar2: u32,
    timingr: u32,
    timeoutr: u32,
    /// TXIS, RXNE, NACKF, STOPF, TC, TCR, BUSY.
    flags: u32,
    rxdr: u8,
    /// A transfer under way: reading, and the bytes left.
    transfer: Option<(bool, u32)>,
    /// The devices on the bus, by 7-bit address.
    pub devices: BTreeMap<u8, Box<dyn I2cDevice>>,
    /// The address of the last START, until the STOP.
    addressed: Option<u8>,
}

impl Default for I2c {
    fn default() -> Self {
        Self::new()
    }
}

impl I2c {
    pub fn new() -> Self {
        Self {
            cr1: 0,
            cr2: 0,
            oar1: 0,
            oar2: 0,
            timingr: 0,
            timeoutr: 0,
            flags: 0,
            rxdr: 0,
            transfer: None,
            devices: BTreeMap::new(),
            addressed: None,
        }
    }

    /// Puts a device on the bus at a 7-bit address.
    pub fn attach(&mut self, address: u8, device: Box<dyn I2cDevice>) {
        self.devices.insert(address, device);
    }

    /// The device of the last START, if there is one at its address.
    fn device(&mut self) -> Option<&mut Box<dyn I2cDevice>> {
        let address = self.addressed?;
        self.devices.get_mut(&address)
    }

    fn nbytes(&self) -> u32 {
        (self.cr2 >> 16) & 0xFF
    }

    /// Whether the DMA is asked for a byte to transmit (TXDMAEN, TXIS), or
    /// to read one (RXDMAEN, RXNE).
    pub fn tx_request(&self) -> bool {
        self.cr1 & TXDMAEN != 0 && self.flags & TXIS != 0
    }

    pub fn rx_request(&self) -> bool {
        self.cr1 & RXDMAEN != 0 && self.flags & RXNE != 0
    }

    /// The event interrupt line.
    pub fn irq_event(&self) -> bool {
        let on = |enable: u32, flags: u32| self.cr1 & enable != 0 && self.flags & flags != 0;
        on(TXIE, TXIS)
            || on(RXIE, RXNE)
            || on(NACKIE, NACKF)
            || on(STOPIE, STOPF)
            || on(TCIE, TC | TCR)
    }

    /// The error interrupt line: no error is raised.
    pub fn irq_error(&self) -> bool {
        false
    }

    /// START: the address, then the transfer's first byte.
    fn start(&mut self) {
        let address = ((self.cr2 >> 1) & 0x7F) as u8;
        let read = self.cr2 & RD_WRN != 0;
        self.flags &= !(TC | TCR | TXIS | NACKF | STOPF);
        self.flags |= BUSY;
        self.addressed = Some(address);
        let ack = self.device().is_some_and(|d| d.start(read));
        if !ack {
            self.flags |= NACKF;
            self.stop();
            return;
        }
        self.transfer = Some((read, self.nbytes()));
        self.next();
    }

    /// The next byte of the transfer, or its end after NBYTES.
    fn next(&mut self) {
        let Some((read, left)) = self.transfer else {
            return;
        };
        if left == 0 {
            if self.cr2 & RELOAD != 0 {
                self.flags |= TCR;
            } else if self.cr2 & AUTOEND != 0 {
                self.stop();
            } else {
                self.flags |= TC;
            }
            return;
        }
        if read {
            if self.flags & RXNE == 0 {
                // The last byte before a STOP or a repeated START is not
                // acknowledged; with RELOAD more follow.
                let ack = left > 1 || self.cr2 & RELOAD != 0;
                self.rxdr = self.device().map_or(0xFF, |d| d.read(ack));
                self.flags |= RXNE;
                self.transfer = Some((true, left - 1));
                if left == 1 {
                    self.next();
                }
            }
        } else {
            self.flags |= TXIS;
        }
    }

    fn stop(&mut self) {
        if let Some(device) = self.device() {
            device.stop();
        }
        self.addressed = None;
        self.transfer = None;
        self.flags &= !(BUSY | TXIS | TC | TCR);
        self.flags |= STOPF;
    }

    fn isr(&self) -> u32 {
        let mut isr = self.flags | TXE;
        if self.transfer.is_some_and(|(read, _)| read) {
            isr |= DIR;
        }
        isr
    }

    pub fn read(&mut self, offset: u32, size: u32) -> u32 {
        let word = match offset & !3 {
            CR1 => self.cr1,
            CR2 => self.cr2,
            OAR1 => self.oar1,
            OAR2 => self.oar2,
            TIMINGR => self.timingr,
            TIMEOUTR => self.timeoutr,
            ISR => self.isr(),
            RXDR => {
                let byte = u32::from(self.rxdr);
                if self.flags & RXNE != 0 {
                    self.flags &= !RXNE;
                    if self.transfer.is_some_and(|(_, left)| left > 0) {
                        self.next();
                    }
                }
                byte
            }
            _ => 0,
        };
        sub_read(word, offset, size)
    }

    pub fn write(&mut self, offset: u32, size: u32, value: u32) {
        let word = |old: u32| sub_write(old, offset, size, value);
        match offset & !3 {
            CR1 => {
                self.cr1 = word(self.cr1);
                if self.cr1 & PE == 0 {
                    // software reset
                    self.transfer = None;
                    self.flags = 0;
                }
            }
            CR2 => {
                let value = word(self.cr2);
                self.cr2 = value & !(START | STOP);
                if self.cr1 & PE == 0 {
                    return;
                }
                if value & START != 0 {
                    self.start();
                } else if value & STOP != 0 && self.flags & BUSY != 0 {
                    self.stop();
                } else if self.flags & TCR != 0 {
                    // NBYTES reloaded
                    self.flags &= !TCR;
                    if let Some((read, _)) = self.transfer {
                        self.transfer = Some((read, self.nbytes()));
                        self.next();
                    }
                }
            }
            OAR1 => self.oar1 = word(self.oar1),
            OAR2 => self.oar2 = word(self.oar2),
            TIMINGR => self.timingr = word(self.timingr),
            TIMEOUTR => self.timeoutr = word(self.timeoutr),
            ICR => self.flags &= !(word(0) & CLEARABLE),
            TXDR => {
                let Some((false, left)) = self.transfer else {
                    return;
                };
                if self.flags & TXIS == 0 || left == 0 {
                    return;
                }
                self.flags &= !TXIS;
                let byte = word(0) as u8;
                let ack = self.device().is_some_and(|d| d.write(byte));
                if ack {
                    self.transfer = Some((false, left - 1));
                    self.next();
                } else {
                    self.flags |= NACKF;
                    self.stop();
                }
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::{Arc, Mutex};

    use super::*;

    /// An EEPROM: a register address, then bytes from there.
    struct Eeprom {
        log: Arc<Mutex<Vec<String>>>,
        memory: [u8; 256],
        pointer: u8,
        addressed: bool,
    }

    impl I2cDevice for Eeprom {
        fn start(&mut self, read: bool) -> bool {
            self.log.lock().unwrap().push(format!("start {read}"));
            self.addressed = false;
            true
        }
        fn write(&mut self, byte: u8) -> bool {
            if self.addressed {
                self.memory[self.pointer as usize] = byte;
                self.pointer = self.pointer.wrapping_add(1);
            } else {
                self.pointer = byte;
                self.addressed = true;
            }
            true
        }
        fn read(&mut self, ack: bool) -> u8 {
            if !ack {
                self.log.lock().unwrap().push("nack".into());
            }
            let byte = self.memory[self.pointer as usize];
            self.pointer = self.pointer.wrapping_add(1);
            byte
        }
        fn stop(&mut self) {
            self.log.lock().unwrap().push("stop".into());
        }
    }

    fn bus() -> (I2c, Arc<Mutex<Vec<String>>>) {
        let log = Arc::new(Mutex::new(Vec::new()));
        let mut memory = [0; 256];
        memory[0x10..0x13].copy_from_slice(&[0xA, 0xB, 0xC]);
        let mut i2c = I2c::new();
        let eeprom = Eeprom {
            log: log.clone(),
            memory,
            pointer: 0,
            addressed: false,
        };
        i2c.attach(0x50, Box::new(eeprom));
        i2c.write(CR1, 4, PE);
        (i2c, log)
    }

    fn cr2(address: u8, read: bool, nbytes: u32, autoend: bool) -> u32 {
        (u32::from(address) << 1)
            | if read { RD_WRN } else { 0 }
            | (nbytes << 16)
            | if autoend { AUTOEND } else { 0 }
            | START
    }

    #[test]
    fn an_absent_device_is_nacked_then_stopped() {
        let (mut i2c, log) = bus();
        // HAL_I2C_IsDeviceReady: an address alone
        i2c.write(CR2, 4, cr2(0x51, false, 0, true));
        assert_eq!(i2c.read(ISR, 4) & (NACKF | STOPF | BUSY), NACKF | STOPF);
        i2c.write(ICR, 4, NACKF | STOPF);
        i2c.write(CR2, 4, cr2(0x50, false, 0, true));
        assert_eq!(i2c.read(ISR, 4) & (NACKF | STOPF), STOPF);
        // nothing at 0x51
        assert_eq!(*log.lock().unwrap(), ["start false", "stop"]);
    }

    #[test]
    fn a_memory_read_with_a_repeated_start() {
        let (mut i2c, log) = bus();
        // the register address, ended by TC
        i2c.write(CR2, 4, cr2(0x50, false, 1, false));
        assert_eq!(i2c.read(ISR, 4) & (TXIS | BUSY), TXIS | BUSY);
        i2c.write(TXDR, 4, 0x10);
        assert_eq!(i2c.read(ISR, 4) & (TXIS | TC), TC);
        // three bytes, then the STOP
        i2c.write(CR2, 4, cr2(0x50, true, 3, true));
        let mut bytes = Vec::new();
        for _ in 0..3 {
            assert_ne!(i2c.read(ISR, 4) & RXNE, 0);
            bytes.push(i2c.read(RXDR, 4));
        }
        assert_eq!(bytes, [0xA, 0xB, 0xC]);
        assert_eq!(i2c.read(ISR, 4) & (RXNE | STOPF | BUSY), STOPF);
        // the last byte not acknowledged
        assert_eq!(
            *log.lock().unwrap(),
            ["start false", "start true", "nack", "stop"]
        );
    }

    #[test]
    fn reload_waits_for_new_nbytes() {
        let (mut i2c, _) = bus();
        i2c.write(CR2, 4, cr2(0x50, false, 1, false) | RELOAD);
        i2c.write(TXDR, 4, 0x20);
        assert_eq!(i2c.read(ISR, 4) & (TCR | TXIS), TCR);
        i2c.write(CR2, 4, (0x50 << 1) | (2 << 16) | AUTOEND);
        assert_eq!(i2c.read(ISR, 4) & (TCR | TXIS), TXIS);
        i2c.write(TXDR, 4, 1);
        i2c.write(TXDR, 4, 2);
        assert_eq!(i2c.read(ISR, 4) & (STOPF | BUSY), STOPF);
    }
}
