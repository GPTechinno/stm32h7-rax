//! ADC1, ADC2 and ADC3 (RM0399 section 26), their regular conversions in
//! virtual time.
//!
//! DEEPPWD cleared and ADVREGEN set make LDORDY; ADCAL (with ADCALLIN)
//! calibrates for 16384 (163840) ADC clock cycles; ADEN sets ADRDY, ADDIS
//! clears ADEN. ADSTART converts the regular sequence of SQR1-4 (L + 1
//! channels), each conversion taking its channel's sampling time (SMPR1/2)
//! and the successive approximations of the resolution (RES) at the ADC
//! clock (CKMODE and PRESC of the common CCR: the kernel clock of D3CCIPR,
//! or HCLK), times the oversampling ratio. The board's [`AdcInput`] gives
//! each conversion's raw value; oversampling (ROVSE, OVSR, OVSS) and LSHIFT
//! make DR from it. EOC is set at each conversion, EOS at the end of the
//! sequence; a conversion with DR unread sets OVR (and replaces DR with
//! OVRMOD). The sequence restarts in continuous mode (CONT), until ADSTP.
//! DMNGT asks the DMA to read DR.
//!
//! Without interrupt or DMA, conversions are counted when the firmware looks
//! (a continuous ADC costs nothing meanwhile); the board's input is asked
//! only for the one DR keeps.
//!
//! Not modelled: injected conversions, external triggers, discontinuous
//! mode, the analog watchdogs, offsets, differential inputs, multimode.

use super::regfile::{RegFile, sub_read, sub_write};

const PS_PER_S: u64 = 1_000_000_000_000;

const ISR: u32 = 0x00;
const IER: u32 = 0x04;
const CR: u32 = 0x08;
const CFGR: u32 = 0x0C;
const CFGR2: u32 = 0x10;
const SMPR1: u32 = 0x14;
const SMPR2: u32 = 0x18;
const PCSEL: u32 = 0x1C;
const SQR1: u32 = 0x30;
const SQR4: u32 = 0x3C;
const DR: u32 = 0x40;

// ISR
const ADRDY: u32 = 1 << 0;
const EOSMP: u32 = 1 << 1;
const EOC: u32 = 1 << 2;
const EOS: u32 = 1 << 3;
const OVR: u32 = 1 << 4;
const LDORDY: u32 = 1 << 12;
// CR
const ADEN: u32 = 1 << 0;
const ADDIS: u32 = 1 << 1;
const ADSTART: u32 = 1 << 2;
const ADSTP: u32 = 1 << 4;
const ADCALLIN: u32 = 1 << 16;
const ADVREGEN: u32 = 1 << 28;
const DEEPPWD: u32 = 1 << 29;
const ADCAL: u32 = 1 << 31;
/// The CR bits software only sets, the ADC clearing them.
const ACTIONS: u32 = ADCAL | ADSTP | ADSTART | ADDIS | ADEN | (1 << 3) | (1 << 5);
// CFGR
const OVRMOD: u32 = 1 << 12;
const CONT: u32 = 1 << 13;
// CFGR2
const ROVSE: u32 = 1 << 0;

/// The analog inputs of an ADC.
pub trait AdcInput: Send {
    /// A conversion of channel `channel` (0 to 19) at `bits` bits of
    /// resolution: its raw value, below `1 << bits`.
    fn sample(&mut self, channel: u8, bits: u8) -> u32;
}

/// Regular conversions under way.
struct Run {
    start: u64,
    /// One conversion, oversampling included, picoseconds.
    period: u64,
    /// Conversions done.
    done: u64,
}

pub struct Adc {
    flags: u32,
    ier: u32,
    cr: u32,
    cfgr: u32,
    cfgr2: u32,
    smpr: [u32; 2],
    pcsel: u32,
    sqr: [u32; 4],
    dr: u32,
    other: RegFile,
    calibrated_at: Option<u64>,
    run: Option<Run>,
    /// The ADC clock, Hz.
    clock_hz: u64,
    now: u64,
    pub input: Option<Box<dyn AdcInput>>,
}

impl Default for Adc {
    fn default() -> Self {
        Self::new()
    }
}

impl Adc {
    pub fn new() -> Self {
        Self {
            flags: 0,
            ier: 0,
            cr: DEEPPWD,
            cfgr: 0x8000_0000,
            cfgr2: 0,
            smpr: [0; 2],
            pcsel: 0,
            sqr: [0; 4],
            dr: 0,
            other: RegFile::default(),
            calibrated_at: None,
            run: None,
            clock_hz: 0,
            now: 0,
            input: None,
        }
    }

    /// The ADC clock, Hz, from the RCC and the common CCR.
    pub fn set_clock(&mut self, hz: u64) {
        self.clock_hz = hz;
    }

    /// Bits of resolution (RES).
    pub fn bits(&self) -> u8 {
        match (self.cfgr >> 2) & 7 {
            0 => 16,
            1 | 5 => 14,
            2 | 6 => 12,
            3 => 10,
            _ => 8,
        }
    }

    /// The channels of the regular sequence.
    fn sequence(&self) -> Vec<u8> {
        let length = (self.sqr[0] & 0xF) as usize + 1;
        (0..length)
            .map(|i| {
                // SQ1-4 in SQR1 after L, then five a register
                let (reg, slot) = if i < 4 {
                    (0, i + 1)
                } else {
                    ((i + 1) / 5, (i + 1) % 5)
                };
                ((self.sqr[reg] >> (6 * slot)) & 0x1F) as u8
            })
            .collect()
    }

    fn ratio(&self) -> u64 {
        if self.cfgr2 & ROVSE != 0 {
            u64::from((self.cfgr2 >> 16) & 0x3FF) + 1
        } else {
            1
        }
    }

    /// A conversion of the sequence's first channel, picoseconds (the
    /// channels of one sequence taken as alike).
    fn conversion_time(&self) -> u64 {
        // sampling times in half cycles: 1.5, 2.5, 8.5 ... 810.5 cycles
        const SAMPLING: [u64; 8] = [3, 5, 17, 33, 65, 129, 775, 1621];
        let channel = u32::from(self.sequence()[0]);
        let smp = (self.smpr[(channel / 10) as usize % 2] >> (3 * (channel % 10))) & 7;
        let half_cycles = SAMPLING[smp as usize] + u64::from(self.bits()) + 1;
        let hz = if self.clock_hz == 0 {
            1_000_000
        } else {
            self.clock_hz
        };
        (half_cycles * self.ratio() * PS_PER_S / (2 * hz)).max(1)
    }

    fn calibration_time(&self) -> u64 {
        let cycles = if self.cr & ADCALLIN != 0 {
            163_840
        } else {
            16_384
        };
        let hz = if self.clock_hz == 0 {
            1_000_000
        } else {
            self.clock_hz
        };
        cycles * PS_PER_S / hz
    }

    /// Whether the conversions are followed one by one: an interrupt or the
    /// DMA waits for them.
    fn timed(&self) -> bool {
        self.ier & (EOSMP | EOC | EOS | OVR) != 0 || self.cfgr & 3 != 0
    }

    /// Whether the DMA is asked to read DR.
    pub fn dma_request(&self) -> bool {
        self.cfgr & 3 != 0 && self.flags & EOC != 0
    }

    /// Advances to `now`; returns the time of the next event the firmware
    /// may wait for.
    pub fn update(&mut self, now: u64) -> Option<u64> {
        self.now = self.now.max(now);
        if let Some(at) = self.calibrated_at
            && now >= at
        {
            self.calibrated_at = None;
            self.cr &= !ADCAL;
        }
        self.convert(now);
        let next = self
            .run
            .as_ref()
            .filter(|_| self.timed())
            .map(|r| r.start + (r.done + 1) * r.period);
        next.into_iter().chain(self.calibrated_at).min()
    }

    fn convert(&mut self, now: u64) {
        let Some(run) = &self.run else {
            return;
        };
        let sequence = self.sequence();
        let length = sequence.len() as u64;
        let continuous = self.cfgr & CONT != 0;
        let mut target = now.saturating_sub(run.start) / run.period;
        if !continuous {
            target = target.min(length);
        }
        let done = run.done;
        if target <= done {
            return;
        }
        let channel = |n: u64| sequence[(n % length) as usize];
        if self.timed() {
            for n in done..target {
                if self.flags & EOC != 0 {
                    self.flags |= OVR;
                    if self.cfgr & OVRMOD != 0 {
                        self.dr = self.sample(channel(n));
                    }
                } else {
                    self.dr = self.sample(channel(n));
                }
                self.flags |= EOSMP | EOC;
                if n % length == length - 1 {
                    self.flags |= EOS;
                }
            }
        } else {
            // DR keeps the first conversion unread, or takes the last with
            // OVRMOD; the others overrun
            let kept = if self.cfgr & OVRMOD != 0 {
                Some(target - 1)
            } else if self.flags & EOC == 0 {
                Some(done)
            } else {
                None
            };
            if let Some(n) = kept {
                self.dr = self.sample(channel(n));
            }
            if target - done > 1 || self.flags & EOC != 0 {
                self.flags |= OVR;
            }
            self.flags |= EOSMP | EOC;
            if done + (length - 1 - done % length) < target {
                self.flags |= EOS;
            }
        }
        if !continuous && target >= length {
            self.run = None;
        } else if let Some(run) = &mut self.run {
            run.done = target;
        }
    }

    /// DR for a conversion of `channel`.
    fn sample(&mut self, channel: u8) -> u32 {
        let bits = self.bits();
        let raw = self.input.as_mut().map_or(0, |i| i.sample(channel, bits)) & ((1 << bits) - 1);
        let mut value = u64::from(raw);
        if self.cfgr2 & ROVSE != 0 {
            value = (value * self.ratio()) >> ((self.cfgr2 >> 5) & 0xF);
        }
        ((value as u32) << (self.cfgr2 >> 28)) & 0x03FF_FFFF
    }

    fn start(&mut self) {
        self.run = Some(Run {
            start: self.now,
            period: self.conversion_time(),
            done: 0,
        });
    }

    fn cr(&self) -> u32 {
        let mut cr = self.cr;
        if self.run.is_some() {
            cr |= ADSTART;
        }
        cr
    }

    fn isr(&self) -> u32 {
        let mut isr = self.flags;
        if self.cr & (ADVREGEN | DEEPPWD) == ADVREGEN {
            isr |= LDORDY;
        }
        isr
    }

    /// The interrupt line.
    pub fn irq(&self) -> bool {
        self.isr() & self.ier & 0x7FF != 0
    }

    pub fn read(&mut self, offset: u32, size: u32, now: u64) -> u32 {
        self.update(now);
        let word = match offset & !3 {
            ISR => self.isr(),
            IER => self.ier,
            CR => self.cr(),
            CFGR => self.cfgr,
            CFGR2 => self.cfgr2,
            SMPR1 => self.smpr[0],
            SMPR2 => self.smpr[1],
            PCSEL => self.pcsel,
            o @ SQR1..=SQR4 => self.sqr[((o - SQR1) / 4) as usize],
            DR => {
                self.flags &= !EOC;
                self.dr
            }
            _ => return self.other.read(offset, size),
        };
        sub_read(word, offset, size)
    }

    pub fn write(&mut self, offset: u32, size: u32, value: u32, now: u64) {
        self.update(now);
        let word = |old: u32| sub_write(old, offset, size, value);
        match offset & !3 {
            ISR => self.flags &= !(word(0) & 0x7FF),
            IER => self.ier = word(self.ier),
            CR => self.write_cr(word(self.cr)),
            CFGR => self.cfgr = word(self.cfgr),
            CFGR2 => self.cfgr2 = word(self.cfgr2),
            SMPR1 => self.smpr[0] = word(self.smpr[0]),
            SMPR2 => self.smpr[1] = word(self.smpr[1]),
            PCSEL => self.pcsel = word(self.pcsel),
            o @ SQR1..=SQR4 => {
                let i = ((o - SQR1) / 4) as usize;
                self.sqr[i] = word(self.sqr[i]);
            }
            DR => {}
            _ => self.other.write(offset, size, value),
        }
    }

    fn write_cr(&mut self, value: u32) {
        let actions = value & ACTIONS;
        self.cr = (self.cr & ACTIONS) | (value & !ACTIONS);
        if actions & ADCAL != 0 && self.cr & ADEN == 0 {
            self.cr |= ADCAL;
            self.calibrated_at = Some(self.now + self.calibration_time());
        }
        if actions & ADEN != 0 {
            self.cr |= ADEN;
            self.flags |= ADRDY;
        }
        if actions & ADDIS != 0 {
            self.cr &= !ADEN;
            self.run = None;
        }
        if actions & ADSTP != 0 {
            self.run = None;
        } else if actions & ADSTART != 0 && self.cr & ADEN != 0 && self.run.is_none() {
            self.start();
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::{Arc, Mutex};

    use super::*;

    const US: u64 = 1_000_000;

    /// Channel `c` reads `1000 + c`; counts the samples.
    struct Inputs(Arc<Mutex<u32>>);

    impl AdcInput for Inputs {
        fn sample(&mut self, channel: u8, _bits: u8) -> u32 {
            *self.0.lock().unwrap() += 1;
            1000 + u32::from(channel)
        }
    }

    /// An ADC powered, calibrated and enabled at 25 MHz, converting
    /// channel 4 alone.
    fn adc() -> (Adc, Arc<Mutex<u32>>) {
        let samples = Arc::new(Mutex::new(0));
        let mut adc = Adc::new();
        adc.input = Some(Box::new(Inputs(samples.clone())));
        adc.set_clock(25_000_000);
        adc.write(CR, 4, ADVREGEN, 0);
        assert_eq!(adc.read(ISR, 4, 0) & LDORDY, LDORDY);
        adc.write(CR, 4, ADVREGEN | ADCAL | ADCALLIN, 0);
        assert_eq!(adc.read(CR, 4, 0) & ADCAL, ADCAL);
        let calibrated = 163_840 * PS_PER_S / 25_000_000;
        assert_eq!(adc.read(CR, 4, calibrated) & ADCAL, 0);
        adc.write(CR, 4, ADVREGEN | ADEN, calibrated);
        assert_eq!(adc.read(ISR, 4, calibrated) & ADRDY, ADRDY);
        adc.write(SQR1, 4, 4 << 6, calibrated);
        (adc, samples)
    }

    #[test]
    fn a_single_conversion_sets_eoc_and_eos() {
        let (mut adc, _) = adc();
        let t = 10_000 * US;
        adc.write(CR, 4, ADVREGEN | ADEN | ADSTART, t);
        assert_eq!(adc.read(CR, 4, t) & ADSTART, ADSTART);
        // 1.5 sampling + 8.5 cycles at 25 MHz: 400 ns
        assert_eq!(adc.read(ISR, 4, t + 399_999) & EOC, 0);
        assert_eq!(adc.read(ISR, 4, t + 400_000) & (EOC | EOS), EOC | EOS);
        assert_eq!(adc.read(CR, 4, t + 400_000) & ADSTART, 0, "done");
        assert_eq!(adc.read(DR, 4, t + 400_000), 1004);
        assert_eq!(adc.read(ISR, 4, t + 400_000) & EOC, 0);
    }

    #[test]
    fn continuous_oversampled_conversions_are_counted_lazily() {
        let (mut adc, samples) = adc();
        // 16 bits, x32 oversampling shifted right by 5, continuous
        adc.write(CFGR2, 4, ROVSE | (5 << 5) | (31 << 16), 0);
        adc.write(CFGR, 4, CONT, 0);
        let t = 10_000 * US;
        adc.write(CR, 4, ADVREGEN | ADEN | ADSTART, t);
        assert_eq!(adc.update(t), None, "nothing to wake for");
        // 32 x 400 ns a conversion: a thousand of them in 12.8 ms
        assert_eq!(adc.read(DR, 4, t + 12_800 * US), 1004);
        assert_eq!(*samples.lock().unwrap(), 1, "the one DR keeps only");
        assert_eq!(adc.read(ISR, 4, t + 12_800 * US) & OVR, OVR);
        adc.write(CR, 4, ADVREGEN | ADEN | ADSTP, t + 12_800 * US);
        assert_eq!(adc.read(CR, 4, t + 20_000 * US) & ADSTART, 0);
    }

    #[test]
    fn the_dma_follows_each_conversion() {
        let (mut adc, _) = adc();
        adc.write(CFGR, 4, CONT | 1, 0); // DMNGT: one-shot DMA
        let t = 10_000 * US;
        adc.write(CR, 4, ADVREGEN | ADEN | ADSTART, t);
        assert_eq!(adc.update(t), Some(t + 400_000));
        adc.update(t + 400_000);
        assert!(adc.dma_request());
        adc.read(DR, 4, t + 400_000);
        assert!(!adc.dma_request());
        assert_eq!(adc.update(t + 400_000), Some(t + 800_000));
    }
}
