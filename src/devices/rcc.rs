//! RCC and PWR: registers that keep what is written, with the ready flags
//! following their enables at once, up and down (oscillators, PLLs, voltage
//! scaling; a read-modify-write does not keep them), and
//! the clock tree computed from them (RM0399 section 8). The PLL source and
//! dividers keep their value while their PLL runs, as the RCC ignores those
//! writes. The reset flags (RSR, and C1_RSR for the Cortex-M7) are those of a
//! power-on until the board sets others; RMVF clears them.

use std::cell::Cell;

use super::regfile::RegFile;

const CR: u32 = 0x00;
const CFGR: u32 = 0x10;
const D1CFGR: u32 = 0x18;
const D2CFGR: u32 = 0x1C;
const D3CFGR: u32 = 0x20;
const PLLCKSELR: u32 = 0x28;
const PLLCFGR: u32 = 0x2C;
const PLL1DIVR: u32 = 0x30;
const PLL2DIVR: u32 = 0x38;
const PLL3DIVR: u32 = 0x40;
const D1CCIPR: u32 = 0x4C;
const D2CCIP1R: u32 = 0x50;
const D2CCIP2R: u32 = 0x54;
const D3CCIPR: u32 = 0x58;
const BDCR: u32 = 0x70;
const CSR: u32 = 0x74;
const RSR: u32 = 0xD0;
const C1_RSR: u32 = 0x130;
const RMVF: u32 = 1 << 16;
/// CR's flags computed when read: HSIRDY, HSIDIVF, CSIRDY, HSI48RDY,
/// D1CKRDY, D2CKRDY, HSERDY, PLL1RDY, PLL2RDY, PLL3RDY.
const CR_READY: u32 = (1 << 2)
    | (1 << 5)
    | (1 << 8)
    | (1 << 13)
    | (1 << 14)
    | (1 << 15)
    | (1 << 17)
    | (1 << 25)
    | (1 << 27)
    | (1 << 29);
const CPURSTF: u32 = 1 << 17;
const D1RSTF: u32 = 1 << 19;
const D2RSTF: u32 = 1 << 20;
const BORRSTF: u32 = 1 << 21;
const PINRSTF: u32 = 1 << 22;
const PORRSTF: u32 = 1 << 23;
const SFT1RSTF: u32 = 1 << 24;
const IWDG1RSTF: u32 = 1 << 26;

/// The reset flags of a power-on.
pub const RESET_POWER_ON: u32 = CPURSTF | D1RSTF | D2RSTF | BORRSTF | PINRSTF | PORRSTF;
/// Those of a reset by the NRST pin (the board's RESET button).
pub const RESET_PIN: u32 = CPURSTF | PINRSTF;
/// Those of a reset by IWDG1, which also pulls NRST.
pub const RESET_IWDG1: u32 = CPURSTF | PINRSTF | IWDG1RSTF;
/// Those of a system reset requested by the Cortex-M7 (AIRCR.SYSRESETREQ),
/// which also pulls NRST.
pub const RESET_SOFTWARE: u32 = CPURSTF | PINRSTF | SFT1RSTF;

const HSI_HZ: u64 = 64_000_000;
const CSI_HZ: u64 = 4_000_000;
const LSE_HZ: u64 = 32_768;

pub struct Rcc {
    regs: RegFile,
    hse_hz: u64,
    reset_flags: u32,
    /// SYSCLK, kept until a register changes.
    sysclk: Cell<Option<u64>>,
    /// The kernel clocks of the USARTs (APB1's, APB2's), kept so too.
    usart_clocks: Cell<[Option<u64>; 2]>,
}

impl Rcc {
    pub fn new(hse_hz: u32) -> Self {
        Self {
            regs: RegFile::with(&[
                // HSION, HSIRDY, HSIDIVF
                (CR, 0x0000_0025),
                // DIVM1..3 = 32
                (PLLCKSELR, 0x0202_0200),
                (PLLCFGR, 0x01FF_0000),
                // DIVN = 129, DIVP = DIVQ = DIVR = 2
                (PLL1DIVR, 0x0101_0280),
                (PLL2DIVR, 0x0101_0280),
                (PLL3DIVR, 0x0101_0280),
            ]),
            hse_hz: u64::from(hse_hz),
            reset_flags: RESET_POWER_ON,
            sysclk: Cell::new(None),
            usart_clocks: Cell::new([None; 2]),
        }
    }

    /// The clocks kept, forgotten as a register changes.
    fn forget_clocks(&self) {
        self.sysclk.set(None);
        self.usart_clocks.set([None; 2]);
    }

    /// The HSE crystal or oscillator, Hz.
    pub fn hse_hz(&self) -> u32 {
        self.hse_hz as u32
    }

    /// Takes the backup domain's control (BDCR: the LSE, the RTC clock) from
    /// `before`, the RCC before a system reset, which leaves it alone.
    pub fn keep_backup_domain(&mut self, before: &Rcc) {
        self.regs.set(BDCR, before.regs.get(BDCR));
    }

    /// The reset flags RSR reads.
    pub fn reset_flags(&self) -> u32 {
        self.reset_flags
    }

    /// Sets the reset flags, for a chip the board has just reset: those of
    /// the reset, with those the firmware had not cleared.
    pub fn set_reset_flags(&mut self, flags: u32) {
        self.reset_flags = flags;
    }

    pub fn read(&mut self, offset: u32, size: u32) -> u32 {
        let word = match offset & !3 {
            CR => {
                let cr = self.regs.get(CR);
                // HSIRDY, CSIRDY, HSI48RDY, HSERDY, PLL1-3RDY follow their
                // enables; D1CKRDY, D2CKRDY, HSIDIVF are set.
                let ready = ((cr & 1) << 2)
                    | ((cr >> 7 & 1) << 8)
                    | ((cr >> 12 & 1) << 13)
                    | ((cr >> 16 & 1) << 17)
                    | ((cr >> 24 & 1) << 25)
                    | ((cr >> 26 & 1) << 27)
                    | ((cr >> 28 & 1) << 29);
                cr | ready | (1 << 14) | (1 << 15) | (1 << 5)
            }
            CFGR => {
                // SWS follows SW
                let cfgr = self.regs.get(CFGR);
                (cfgr & !0x38) | ((cfgr & 7) << 3)
            }
            BDCR => {
                let bdcr = self.regs.get(BDCR);
                bdcr | ((bdcr & 1) << 1)
            }
            CSR => {
                let csr = self.regs.get(CSR);
                csr | ((csr & 1) << 1)
            }
            RSR | C1_RSR => self.reset_flags,
            _ => return self.regs.read(offset, size),
        };
        super::regfile::sub_read(word, offset, size)
    }

    pub fn write(&mut self, offset: u32, size: u32, value: u32) {
        if matches!(offset & !3, RSR | C1_RSR) {
            if super::regfile::sub_write(0, offset, size, value) & RMVF != 0 {
                self.reset_flags = 0;
            }
            return;
        }
        let old = self.regs.get(offset);
        // the flags computed when read are not kept from a write, which a
        // read-modify-write would otherwise freeze
        let computed = match offset & !3 {
            CR => CR_READY,
            CFGR => 0x38,
            BDCR | CSR => 1 << 1,
            _ => 0,
        };
        let new = super::regfile::sub_write(old, offset, size, value) & !computed;
        let on = |n: u32| self.regs.get(CR) & (1 << (22 + 2 * n)) != 0;
        let kept = match offset & !3 {
            // PLLSRC with any PLL on, DIVMx with PLLx on
            PLLCKSELR => {
                let mut kept = 0;
                if (1..=3).any(on) {
                    kept |= 3;
                }
                for n in 1..=3 {
                    if on(n) {
                        kept |= 0x3F << (4 + 8 * (n - 1));
                    }
                }
                kept
            }
            o @ (PLL1DIVR | PLL2DIVR | PLL3DIVR) if on((o - PLL1DIVR) / 8 + 1) => u32::MAX,
            _ => 0,
        };
        self.regs.set(offset, (old & kept) | (new & !kept));
        self.forget_clocks();
    }

    pub fn regs(&mut self) -> &mut RegFile {
        self.forget_clocks();
        &mut self.regs
    }

    fn hsi(&self) -> u64 {
        HSI_HZ >> ((self.regs.get(CR) >> 3) & 3)
    }

    /// The VCO of PLL `n` (1 to 3) divided by its output divider at `shift`
    /// in PLLxDIVR (9: P, 16: Q, 24: R); 0 when off.
    fn pll_output(&self, n: u32, shift: u32) -> u64 {
        let cr = self.regs.get(CR);
        if cr & (1 << (22 + 2 * n)) == 0 {
            return 0;
        }
        let sel = self.regs.get(PLLCKSELR);
        let source = match sel & 3 {
            0 => self.hsi(),
            1 => CSI_HZ,
            2 => self.hse_hz,
            _ => 0,
        };
        let m = u64::from((sel >> (4 + 8 * (n - 1))) & 0x3F);
        let divr = self.regs.get(PLL1DIVR + 8 * (n - 1));
        let multiplier = u64::from((divr & 0x1FF) + 1);
        let divider = u64::from(((divr >> shift) & 0x7F) + 1);
        if m == 0 {
            return 0;
        }
        source * multiplier / m / divider
    }

    /// The output P of PLL `n` (1 to 3), 0 when off.
    fn pll_p(&self, n: u32) -> u64 {
        self.pll_output(n, 9)
    }

    /// The LTDC's pixel clock, `pll3_r_ck`: 0 while PLL3 or its output R
    /// (PLLCFGR.DIVR3EN) is off.
    pub fn ltdc_clock(&self) -> u64 {
        if self.regs.get(PLLCFGR) & (1 << 24) == 0 {
            return 0;
        }
        self.pll_output(3, 24)
    }

    /// SYSCLK, from SW.
    pub fn sysclk(&self) -> u64 {
        if let Some(hz) = self.sysclk.get() {
            return hz;
        }
        let hz = match self.regs.get(CFGR) & 7 {
            0 => self.hsi(),
            1 => CSI_HZ,
            2 => self.hse_hz,
            3 => self.pll_p(1),
            _ => self.hsi(),
        };
        self.sysclk.set(Some(hz));
        hz
    }

    /// The divisor of a D1CPRE or HPRE field: 0xxx /1, then /2, /4 ... /512
    /// skipping /32.
    fn ahb_divisor(field: u32) -> u64 {
        match field & 0xF {
            f if f < 8 => 1,
            f if f < 12 => 2 << (f - 8),
            f => 64 << (f - 12),
        }
    }

    /// The divisor of a D1PPRE, D2PPRE1/2 or D3PPRE field: 0xx /1, then /2
    /// to /16.
    fn apb_divisor(field: u32) -> u64 {
        match field & 7 {
            f if f < 4 => 1,
            f => 2 << (f - 4),
        }
    }

    /// The Cortex-M7 clock, `sys_d1cpre_ck`.
    pub fn cpu_clock(&self) -> u64 {
        self.sysclk() / Self::ahb_divisor(self.regs.get(D1CFGR) >> 8)
    }

    /// The AXI and AHB clock, `rcc_hclk`.
    pub fn hclk(&self) -> u64 {
        self.cpu_clock() / Self::ahb_divisor(self.regs.get(D1CFGR))
    }

    /// The clock of APB1 (`apb2`: of APB2) in D2, `rcc_pclk1` or `rcc_pclk2`.
    pub fn pclk(&self, apb2: bool) -> u64 {
        let field = self.regs.get(D2CFGR) >> if apb2 { 8 } else { 4 };
        self.hclk() / Self::apb_divisor(field)
    }

    /// The output Q of PLL `n` (1 to 3), 0 when off or not enabled in
    /// PLLCFGR (DIVQxEN).
    pub fn pll_q(&self, n: u32) -> u64 {
        if self.regs.get(PLLCFGR) & (1 << (17 + 3 * (n - 1))) == 0 {
            return 0;
        }
        self.pll_output(n, 16)
    }

    /// The kernel clock of USART2/3 and UART4/5/7/8 (`apb2`: of USART1/6),
    /// from D2CCIP2R: its APB clock, PLL2 Q, PLL3 Q, HSI, CSI or LSE.
    pub fn usart_clock(&self, apb2: bool) -> u64 {
        let mut kept = self.usart_clocks.get();
        if let Some(hz) = kept[usize::from(apb2)] {
            return hz;
        }
        let hz = self.usart_clock_now(apb2);
        kept[usize::from(apb2)] = Some(hz);
        self.usart_clocks.set(kept);
        hz
    }

    fn usart_clock_now(&self, apb2: bool) -> u64 {
        let sel = (self.regs.get(D2CCIP2R) >> if apb2 { 3 } else { 0 }) & 7;
        match sel {
            0 => self.pclk(apb2),
            1 => self.pll_q(2),
            2 => self.pll_q(3),
            3 => self.hsi(),
            4 => CSI_HZ,
            5 => LSE_HZ,
            _ => 0,
        }
    }

    /// The output R of PLL `n` (1 to 3), 0 when off or not enabled in
    /// PLLCFGR (DIVRxEN).
    pub fn pll_r(&self, n: u32) -> u64 {
        if self.regs.get(PLLCFGR) & (1 << (18 + 3 * (n - 1))) == 0 {
            return 0;
        }
        self.pll_output(n, 24)
    }

    /// `per_ck`, from D1CCIPR's CKPERSEL: HSI, CSI or HSE.
    pub fn per_clock(&self) -> u64 {
        match (self.regs.get(D1CCIPR) >> 28) & 3 {
            0 => self.hsi(),
            1 => CSI_HZ,
            2 => self.hse_hz,
            _ => 0,
        }
    }

    /// The kernel clock of SPI `n` (1 to 6). SPI1-3: D2CCIP1R's SPI123SEL,
    /// PLL1 Q, PLL2 P, PLL3 P, the I2S_CKIN pin (0 here) or `per_ck`.
    /// SPI4/5: its SPI45SEL, and SPI6: D3CCIPR's SPI6SEL, each their APB
    /// clock (APB2, APB4), PLL2 Q, PLL3 Q, HSI, CSI or HSE.
    pub fn spi_clock(&self, n: usize) -> u64 {
        let p_enabled = |n: u32| self.regs.get(PLLCFGR) & (1 << (16 + 3 * (n - 1))) != 0;
        let (sel, apb) = match n {
            1..=3 => {
                return match (self.regs.get(D2CCIP1R) >> 12) & 7 {
                    0 => self.pll_q(1),
                    1 if p_enabled(2) => self.pll_p(2),
                    2 if p_enabled(3) => self.pll_p(3),
                    4 => self.per_clock(),
                    _ => 0,
                };
            }
            4 | 5 => ((self.regs.get(D2CCIP1R) >> 16) & 7, self.pclk(true)),
            _ => (
                (self.regs.get(D3CCIPR) >> 28) & 7,
                self.hclk() / Self::apb_divisor(self.regs.get(D3CFGR) >> 4),
            ),
        };
        match sel {
            0 => apb,
            1 => self.pll_q(2),
            2 => self.pll_q(3),
            3 => self.hsi(),
            4 => CSI_HZ,
            5 => self.hse_hz,
            _ => 0,
        }
    }

    /// The ADCs' kernel clock, from D3CCIPR: PLL2 P, PLL3 R or `per_ck`.
    pub fn adc_kernel_clock(&self) -> u64 {
        match (self.regs.get(D3CCIPR) >> 16) & 3 {
            0 if self.regs.get(PLLCFGR) & (1 << 19) != 0 => self.pll_p(2),
            1 => self.pll_r(3),
            2 => self.per_clock(),
            _ => 0,
        }
    }

    /// The timer clock of APB1 (`apb2`: of APB2): the APB clock, doubled
    /// when its prescaler divides (TIMPRE clear) or up to HCLK (TIMPRE set).
    pub fn timer_clock(&self, apb2: bool) -> u64 {
        let field = self.regs.get(D2CFGR) >> if apb2 { 8 } else { 4 };
        let divisor = Self::apb_divisor(field);
        let timpre = self.regs.get(CFGR) & (1 << 15) != 0;
        let hclk = self.hclk();
        match (divisor, timpre) {
            (1, _) => hclk,
            (d, false) => 2 * hclk / d,
            (d, true) if d <= 4 => hclk,
            (d, true) => 4 * hclk / d,
        }
    }
}

const PWR_CSR1: u32 = 0x04;
const PWR_CR3: u32 = 0x0C;
const PWR_D3CR: u32 = 0x18;

/// PWR: the voltage scaling is ready at once, as is the USB regulator.
pub struct Pwr {
    regs: RegFile,
}

impl Pwr {
    pub fn new() -> Self {
        Self {
            // CR3: SDEN, LDOEN, SMPSLEVEL as at reset; D3CR: VOS3
            regs: RegFile::with(&[
                (0x00, 0xF000_C000),
                (PWR_CR3, 0x0000_0046),
                (PWR_D3CR, 0x4000),
            ]),
        }
    }

    pub fn read(&mut self, offset: u32, size: u32) -> u32 {
        let word = match offset & !3 {
            // ACTVOSRDY, ACTVOS = D3CR.VOS
            PWR_CSR1 => {
                (self.regs.get(PWR_CSR1) & !0xC000) | (1 << 13) | (self.regs.get(PWR_D3CR) & 0xC000)
            }
            // USB33RDY follows USB33DEN; SMPSEXTRDY
            PWR_CR3 => {
                let cr3 = self.regs.get(PWR_CR3);
                cr3 | ((cr3 >> 24 & 1) << 26) | (1 << 16)
            }
            // VOSRDY
            PWR_D3CR => self.regs.get(PWR_D3CR) | (1 << 13),
            _ => return self.regs.read(offset, size),
        };
        super::regfile::sub_read(word, offset, size)
    }

    pub fn write(&mut self, offset: u32, size: u32, value: u32) {
        // CSR1 is read-only; the ready flags computed when read are not kept
        let computed = match offset & !3 {
            PWR_CSR1 => return,
            PWR_CR3 => (1 << 16) | (1 << 26),
            PWR_D3CR => 1 << 13,
            _ => 0,
        };
        let word = super::regfile::sub_write(self.regs.get(offset), offset, size, value);
        self.regs.set(offset, word & !computed);
    }

    pub fn regs(&mut self) -> &mut RegFile {
        &mut self.regs
    }
}

impl Default for Pwr {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A read-modify-write of the register at `offset`: `f` of what it reads.
    fn modify(rcc: &mut Rcc, offset: u32, f: impl Fn(u32) -> u32) {
        let value = f(rcc.read(offset, 4));
        rcc.write(offset, 4, value);
    }

    #[test]
    fn the_ready_flags_follow_their_enables_down_through_a_read_modify_write() {
        let mut rcc = Rcc::new(8_000_000);
        // a first program runs on PLL1 from the HSE
        modify(&mut rcc, CR, |cr| cr | (1 << 16));
        rcc.write(PLLCKSELR, 4, (1 << 4) | 2);
        rcc.write(PLL1DIVR, 4, (1 << 9) | 119);
        modify(&mut rcc, CR, |cr| cr | (1 << 24));
        rcc.write(CFGR, 4, 3);
        assert_eq!(
            rcc.read(CR, 4) & ((1 << 25) | (1 << 17)),
            (1 << 25) | (1 << 17)
        );
        assert_eq!(rcc.cpu_clock(), 480_000_000);
        // the next one starts again from the HSI, the PLLs and the HSE off
        rcc.write(CFGR, 4, 0);
        modify(&mut rcc, CR, |cr| cr & 0xEAF6_ED7F);
        assert_eq!(
            rcc.read(CR, 4) & ((1 << 25) | (1 << 17)),
            0,
            "PLL1RDY, HSERDY"
        );
        assert_eq!(rcc.read(CFGR, 4) & 0x38, 0, "SWS: HSI");
        // and programs PLL1 again
        rcc.write(PLLCKSELR, 4, (4 << 4) | 2);
        assert_eq!(rcc.read(PLLCKSELR, 4), (4 << 4) | 2);
        modify(&mut rcc, CR, |cr| cr | (1 << 24));
        assert_eq!(rcc.read(CR, 4) & (1 << 25), 1 << 25);
        let mut pwr = Pwr::new();
        let modify_pwr = |pwr: &mut Pwr, offset: u32, f: &dyn Fn(u32) -> u32| {
            let value = f(pwr.read(offset, 4));
            pwr.write(offset, 4, value);
        };
        modify_pwr(&mut pwr, PWR_CR3, &|cr3| cr3 | (1 << 24));
        assert_ne!(pwr.read(PWR_CR3, 4) & (1 << 26), 0, "USB33RDY");
        modify_pwr(&mut pwr, PWR_CR3, &|cr3| cr3 & !(1 << 24));
        assert_eq!(pwr.read(PWR_CR3, 4) & (1 << 26), 0);
    }

    #[test]
    fn the_spis_kernel_clocks_follow_their_selection() {
        let mut rcc = Rcc::new(8_000_000);
        // PLL1 at 480 MHz from the HSE, HCLK 240 MHz, APB2 and APB4 120 MHz
        modify(&mut rcc, CR, |cr| cr | (1 << 16));
        rcc.write(PLLCKSELR, 4, (1 << 4) | 2);
        rcc.write(PLL1DIVR, 4, (1 << 9) | 119);
        modify(&mut rcc, CR, |cr| cr | (1 << 24));
        rcc.write(CFGR, 4, 3);
        rcc.write(D1CFGR, 4, 8);
        rcc.write(D2CFGR, 4, 4 << 8);
        rcc.write(D3CFGR, 4, 4 << 4);
        assert_eq!(rcc.spi_clock(4), 120_000_000, "SPI45SEL 0: APB2");
        assert_eq!(rcc.spi_clock(6), 120_000_000, "SPI6SEL 0: APB4");
        rcc.write(PLLCFGR, 4, 0);
        assert_eq!(rcc.spi_clock(1), 0, "SPI123SEL 0: PLL1 Q, DIVQ1EN clear");
        rcc.write(PLLCFGR, 4, 1 << 17);
        assert_eq!(rcc.spi_clock(1), 960_000_000, "DIVQ1 /1");
        rcc.write(D2CCIP1R, 4, (4 << 12) | (5 << 16));
        assert_eq!(rcc.spi_clock(2), 64_000_000, "per_ck: HSI");
        assert_eq!(rcc.spi_clock(5), 8_000_000, "HSE");
    }

    #[test]
    fn the_reset_flags_read_at_both_addresses_until_rmvf_clears_them() {
        let mut rcc = Rcc::new(25_000_000);
        assert_eq!(rcc.read(RSR, 4), RESET_POWER_ON);
        assert_eq!(rcc.read(C1_RSR, 4), RESET_POWER_ON);
        rcc.write(C1_RSR, 4, RMVF);
        assert_eq!(rcc.read(RSR, 4), 0);
        rcc.set_reset_flags(RESET_IWDG1);
        assert_ne!(rcc.read(RSR, 4) & IWDG1RSTF, 0);
    }
}
