//! The peripherals and their place in the memory map (RM0399 section 2.3),
//! their interrupt lines, and the virtual time they run on.
//!
//! The peripherals not modelled are registers that keep what is written; the
//! first access to each is reported in [`Peripherals::log`], with the PC
//! that made it.

pub mod adc;
pub mod dcmi;
pub mod dma;
pub mod dsi;
pub mod eth;
pub mod exti;
pub mod flash;
pub mod fmc;
pub mod gpio;
pub mod i2c;
pub mod iwdg;
pub mod ltdc;
pub mod otg;
pub mod quadspi;
pub mod rcc;
pub mod regfile;
pub mod rng;
pub mod sdmmc;
pub mod spi;
pub mod tim;
pub mod usart;

use std::collections::BTreeMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};

use adc::Adc;
use dcmi::Dcmi;
use dma::{Dma, DmaItem, DmaMux};
use dsi::Dsi;
use eth::Eth;
use exti::Exti;
use flash::Flash;
use fmc::Fmc;
use gpio::{Gpio, GpioWatcher};
use i2c::I2c;
use iwdg::Iwdg;
use ltdc::Ltdc;
use otg::Otg;
use quadspi::{NorFlash, Quadspi};
use rcc::{Pwr, Rcc};
use regfile::RegFile;
use rng::Rng;
use sdmmc::Sdmmc;
use spi::Spi;
use tim::Timer;
use usart::Usart;

/// The virtual time in picoseconds, and the PC of the instruction running,
/// shared by the machine with the peripherals; and the bus's counts of
/// writes and of peripheral reads, by which the machine knows a loop that
/// only waits.
#[derive(Default)]
pub struct Clock {
    pub now: AtomicU64,
    pub pc: AtomicU32,
    pub writes: AtomicU64,
    pub peripheral_reads: AtomicU64,
}

impl Clock {
    pub fn now(&self) -> u64 {
        self.now.load(Ordering::Relaxed)
    }

    pub fn pc(&self) -> u32 {
        self.pc.load(Ordering::Relaxed)
    }

    /// Counts one more on `counter`, which only the machine's thread
    /// changes.
    pub fn count(counter: &AtomicU64) {
        counter.store(counter.load(Ordering::Relaxed) + 1, Ordering::Relaxed);
    }
}

/// The timers: base address, 32-bit counter, on APB2, interrupt line (the
/// update and compare interrupts of one timer share it here).
const TIMERS: [(u32, bool, bool, Option<u16>); 14] = [
    (0x4000_0000, true, false, Some(28)),  // TIM2
    (0x4000_0400, false, false, Some(29)), // TIM3
    (0x4000_0800, false, false, Some(30)), // TIM4
    (0x4000_0C00, true, false, Some(50)),  // TIM5
    (0x4000_1000, false, false, Some(54)), // TIM6
    (0x4000_1400, false, false, Some(55)), // TIM7
    (0x4000_1800, false, false, Some(43)), // TIM12 (TIM8_BRK_TIM12)
    (0x4000_1C00, false, false, Some(44)), // TIM13 (TIM8_UP_TIM13)
    (0x4000_2000, false, false, Some(45)), // TIM14 (TIM8_TRG_COM_TIM14)
    (0x4001_0000, false, true, None),      // TIM1
    (0x4001_0400, false, true, None),      // TIM8
    (0x4001_4000, false, true, Some(116)), // TIM15
    (0x4001_4400, false, true, Some(117)), // TIM16
    (0x4001_4800, false, true, Some(118)), // TIM17
];

/// The USARTs and UARTs 1 to 8: base address, on APB2, interrupt line.
const USARTS: [(u32, bool, u16); 8] = [
    (0x4001_1000, true, 37),  // USART1
    (0x4000_4400, false, 38), // USART2
    (0x4000_4800, false, 39), // USART3
    (0x4000_4C00, false, 52), // UART4
    (0x4000_5000, false, 53), // UART5
    (0x4001_1400, true, 71),  // USART6
    (0x4000_7800, false, 82), // UART7
    (0x4000_7C00, false, 83), // UART8
];

/// I2C1 to I2C4: base address, event and error interrupt lines.
const I2CS: [(u32, u16, u16); 4] = [
    (0x4000_5400, 31, 32), // I2C1
    (0x4000_5800, 33, 34), // I2C2
    (0x4000_5C00, 72, 73), // I2C3
    (0x5800_1C00, 95, 96), // I2C4
];

/// SPI1 to SPI6: base address, FIFO bytes, interrupt line.
const SPIS: [(u32, usize, u16); 6] = [
    (0x4001_3000, 16, 35), // SPI1
    (0x4000_3800, 16, 36), // SPI2
    (0x4000_3C00, 16, 51), // SPI3
    (0x4001_3400, 8, 84),  // SPI4
    (0x4001_5000, 8, 85),  // SPI5
    (0x5800_1400, 8, 86),  // SPI6
];

/// ADC1, ADC2 and ADC3, then the common registers of ADC1 and ADC2, and of
/// ADC3.
const ADCS: [u32; 3] = [0x4002_2000, 0x4002_2100, 0x5802_6000];
const ADC_COMMONS: [u32; 2] = [0x4002_2300, 0x5802_6300];
pub const IRQ_ADC1_2: u16 = 18;
pub const IRQ_ADC3: u16 = 127;
/// SDMMC1 and SDMMC2: base address, interrupt line.
const SDMMCS: [(u32, u16); 2] = [(0x5200_7000, 49), (0x4802_2400, 124)];
const DCMI_BASE: u32 = 0x4802_0000;
pub const IRQ_DCMI: u16 = 78;
const DMA1_BASE: u32 = 0x4002_0000;
const DMA2_BASE: u32 = 0x4002_0400;
const DMAMUX1_BASE: u32 = 0x4002_0800;
const DSI_BASE: u32 = 0x5000_0000;
const LTDC_BASE: u32 = 0x5000_1000;
/// USB2 OTG FS (the controller with the full-speed PHY).
const OTG_FS_BASE: u32 = 0x4008_0000;
const OTG_SIZE: u32 = 0x4_0000;
pub const IRQ_OTG_FS: u16 = 101;
const ETH_BASE: u32 = 0x4002_8000;
const ETH_SIZE: u32 = 0x1400;
const RNG_BASE: u32 = 0x4802_1800;
const FLASH_BASE: u32 = 0x5200_2000;
const FMC_BASE: u32 = 0x5200_4000;
const QUADSPI_BASE: u32 = 0x5200_5000;
const EXTI_BASE: u32 = 0x5800_0000;
const SYSCFG_BASE: u32 = 0x5800_0400;
const RTC_BASE: u32 = 0x5800_4000;
const IWDG1_BASE: u32 = 0x5800_4800;
const GPIO_BASE: u32 = 0x5802_0000;
const GPIO_PORTS: usize = 11;
const RCC_BASE: u32 = 0x5802_4400;
const PWR_BASE: u32 = 0x5802_4800;
const HSEM_BASE: u32 = 0x5802_6400;
const DBGMCU_BASE: u32 = 0x5C00_1000;
/// DBGMCU_IDCODE of the STM32H745/H747/H755/H757: DEV_ID 0x450, revision V.
const IDCODE: u32 = 0x2003_6450;

pub const IRQ_FLASH: u16 = 4;
pub const IRQ_ETH: u16 = 61;
pub const IRQ_RNG: u16 = 80;
pub const IRQ_LTDC: u16 = 88;

/// SYSCFG_CCCSR: READY (bit 8) follows EN (bit 0).
const SYSCFG_CCCSR: u32 = 0x20;
/// SYSCFG_EXTICR1-4: the port of each EXTI line, 4 bits each.
const SYSCFG_EXTICR: u32 = 0x08;

pub struct Peripherals {
    pub clock: Arc<Clock>,
    pub rcc: Rcc,
    pub pwr: Pwr,
    pub flash: Flash,
    pub syscfg: RegFile,
    pub exti: Exti,
    pub hsem: RegFile,
    pub dbgmcu: RegFile,
    pub gpio: Vec<Gpio>,
    /// Told of each change of an output pin's level, at the write making it.
    pub gpio_watcher: Option<Box<dyn GpioWatcher>>,
    /// Indexed like `TIMERS`.
    pub timers: Vec<Timer>,
    pub rng: Rng,
    pub iwdg: Iwdg,
    pub fmc: Fmc,
    pub quadspi: Quadspi,
    pub eth: Eth,
    /// USB2 OTG FS, in host mode.
    pub otg_fs: Otg,
    pub ltdc: Ltdc,
    pub dsi: Dsi,
    /// USART1 to UART8, indexed from 0: see [`Peripherals::usart`].
    pub usarts: Vec<Usart>,
    /// I2C1 to I2C4, indexed from 0: see [`Peripherals::i2c`].
    pub i2cs: Vec<I2c>,
    /// SPI1 to SPI6, indexed from 0: see [`Peripherals::spi`].
    pub spis: Vec<Spi>,
    /// DMA1 and DMA2.
    pub dma: [Dma; 2],
    pub dmamux: DmaMux,
    /// ADC1 to ADC3, indexed from 0: see [`Peripherals::adc`].
    pub adcs: [Adc; 3],
    /// The common registers of ADC1 and ADC2, and of ADC3.
    pub adc_common: [RegFile; 2],
    /// SDMMC1 and SDMMC2, indexed from 0: see [`Peripherals::sdmmc`].
    pub sdmmcs: [Sdmmc; 2],
    pub dcmi: Dcmi,
    /// The DMA stream served last.
    dma_turn: usize,
    /// The other blocks of 1 KB, by base address.
    pub other: BTreeMap<u32, RegFile>,
    /// First accesses to registers not modelled, and the traced accesses.
    pub log: Vec<String>,
    /// Accesses in this range of addresses (start, end) are all logged.
    pub trace: Option<(u32, u32)>,
    /// The board is loading memory: writes reach the flash and the system
    /// memory directly, not the peripherals.
    pub(crate) loading: bool,
}

impl Peripherals {
    pub fn new(clock: Arc<Clock>, hse_hz: u32, qspi_flash: NorFlash, seed: u64) -> Self {
        Self {
            clock,
            rcc: Rcc::new(hse_hz),
            pwr: Pwr::new(),
            flash: Flash::default(),
            syscfg: RegFile::default(),
            exti: Exti::new(),
            hsem: RegFile::default(),
            dbgmcu: RegFile::with(&[(0, IDCODE)]),
            gpio: (0..GPIO_PORTS).map(Gpio::new).collect(),
            gpio_watcher: None,
            timers: TIMERS
                .iter()
                .map(|&(_, wide, apb2, _)| Timer::new(wide, apb2))
                .collect(),
            rng: Rng::new(seed),
            iwdg: Iwdg::new(),
            fmc: Fmc::new(),
            quadspi: Quadspi::new(qspi_flash),
            eth: Eth::new(),
            otg_fs: Otg::new(),
            ltdc: Ltdc::new(),
            dsi: Dsi::new(),
            usarts: USARTS.iter().map(|_| Usart::new()).collect(),
            i2cs: I2CS.iter().map(|_| I2c::new()).collect(),
            spis: SPIS.iter().map(|&(_, fifo, _)| Spi::new(fifo)).collect(),
            dma: [Dma::new(), Dma::new()],
            dmamux: DmaMux::new(),
            adcs: [Adc::new(), Adc::new(), Adc::new()],
            adc_common: [RegFile::default(), RegFile::default()],
            sdmmcs: [Sdmmc::new(), Sdmmc::new()],
            dcmi: Dcmi::new(),
            dma_turn: 15,
            other: BTreeMap::new(),
            log: Vec::new(),
            trace: None,
            loading: false,
        }
    }

    /// A system reset: every peripheral back to its reset state but the
    /// backup domain (BDCR, the RTC and its backup registers), with what the
    /// board attached kept (the QSPI flash, the PHY and the frames the chip
    /// sent, the device on the DSI link, the GPIO watcher and the input
    /// levels, the devices of the USARTs, I2Cs and SPIs, the ADCs' inputs,
    /// the SDMMCs' cards, the DCMI's sensor), the internal flash's option
    /// bytes, and the reset flags `flags` added to those the firmware did not
    /// clear.
    pub fn reset(&mut self, flags: u32) {
        let empty = NorFlash::new(Vec::new(), false);
        let mut fresh = Peripherals::new(self.clock.clone(), self.rcc.hse_hz(), empty, 1);
        std::mem::swap(&mut fresh.quadspi.flash, &mut self.quadspi.flash);
        std::mem::swap(&mut fresh.rng, &mut self.rng);
        fresh.eth.phy = self.eth.phy.take();
        fresh.eth.outgoing = std::mem::take(&mut self.eth.outgoing);
        fresh.dsi.device = self.dsi.device.take();
        fresh.gpio_watcher = self.gpio_watcher.take();
        for (new, old) in fresh.usarts.iter_mut().zip(&mut self.usarts) {
            new.device = old.device.take();
        }
        for (new, old) in fresh.i2cs.iter_mut().zip(&mut self.i2cs) {
            new.devices = std::mem::take(&mut old.devices);
        }
        for (new, old) in fresh.spis.iter_mut().zip(&mut self.spis) {
            new.device = old.device.take();
        }
        for (new, old) in fresh.adcs.iter_mut().zip(&mut self.adcs) {
            new.input = old.input.take();
        }
        for (new, old) in fresh.sdmmcs.iter_mut().zip(&mut self.sdmmcs) {
            new.card = old.card.take();
        }
        fresh.dcmi.sensor = self.dcmi.sensor.take();
        fresh.otg_fs.bus = self.otg_fs.bus.take();
        fresh.dcmi.frame_time = self.dcmi.frame_time;
        for (new, old) in fresh.gpio.iter_mut().zip(&self.gpio) {
            new.input = old.input;
        }
        fresh.flash = self.flash.after_reset();
        fresh.rcc.keep_backup_domain(&self.rcc);
        fresh.rcc.set_reset_flags(self.rcc.reset_flags() | flags);
        if let Some(rtc) = self.other.remove(&RTC_BASE) {
            fresh.other.insert(RTC_BASE, rtc);
        }
        fresh.log = std::mem::take(&mut self.log);
        fresh.trace = self.trace;
        *self = fresh;
    }

    /// Advances the timers, the LTDC, the watchdog and the flash to `now`;
    /// returns the time of their next event.
    pub fn update(&mut self, now: u64) -> Option<u64> {
        let apb1 = self.rcc.timer_clock(false);
        let apb2 = self.rcc.timer_clock(true);
        let ltdc = self.ltdc.update(now, self.rcc.ltdc_clock());
        let iwdg = self.iwdg.update(now);
        let flash = self.flash.update(now);
        let dcmi = self.dcmi.update(now);
        let otg = self.otg_fs.update(now);
        let mut adcs = Vec::new();
        for index in 0..3 {
            let clock = self.adc_clock(index);
            self.adcs[index].set_clock(clock);
            adcs.extend(self.adcs[index].update(now));
        }
        let mut usarts = Vec::new();
        for (usart, &(_, apb2, _)) in self.usarts.iter_mut().zip(USARTS.iter()) {
            if !usart.is_idle() {
                usart.set_clock(self.rcc.usart_clock(apb2));
            }
            usarts.extend(usart.update(now));
        }
        let mut spis = Vec::new();
        for (index, spi) in self.spis.iter_mut().enumerate() {
            if !spi.is_idle() {
                spi.set_clock(self.rcc.spi_clock(index + 1));
                spis.extend(spi.update(now));
            }
        }
        self.timers
            .iter_mut()
            .filter_map(|t| {
                t.update(now, if t.apb2 { apb2 } else { apb1 });
                t.next_event()
            })
            .chain(ltdc)
            .chain(iwdg)
            .chain(flash)
            .chain(usarts)
            .chain(spis)
            .chain(adcs)
            .chain(dcmi)
            .chain(otg)
            .min()
    }

    /// The interrupt lines that are high.
    pub fn irq_lines(&self) -> Vec<u16> {
        let mut lines = Vec::new();
        self.irq_lines_into(&mut lines);
        lines
    }

    /// [`Peripherals::irq_lines`] into `lines`, emptied first.
    pub fn irq_lines_into(&self, lines: &mut Vec<u16>) {
        lines.clear();
        lines.extend(
            self.timers
                .iter()
                .zip(TIMERS.iter())
                .filter_map(|(t, &(_, _, _, line))| line.filter(|_| t.irq())),
        );
        if self.flash.irq() {
            lines.push(IRQ_FLASH);
        }
        if self.eth.irq() {
            lines.push(IRQ_ETH);
        }
        if self.rng.irq() {
            lines.push(IRQ_RNG);
        }
        if self.ltdc.irq() {
            lines.push(IRQ_LTDC);
        }
        lines.extend(self.exti.irq_lines());
        lines.extend(
            self.usarts
                .iter()
                .zip(USARTS.iter())
                .filter(|(u, _)| u.irq())
                .map(|(_, &(_, _, irq))| irq),
        );
        if self.adcs[0].irq() || self.adcs[1].irq() {
            lines.push(IRQ_ADC1_2);
        }
        if self.adcs[2].irq() {
            lines.push(IRQ_ADC3);
        }
        if self.otg_fs.irq() {
            lines.push(IRQ_OTG_FS);
        }
        if self.dcmi.irq() {
            lines.push(IRQ_DCMI);
        }
        for (sdmmc, &(_, irq)) in self.sdmmcs.iter().zip(SDMMCS.iter()) {
            if sdmmc.irq() {
                lines.push(irq);
            }
        }
        for (controller, dma) in self.dma.iter().enumerate() {
            for (stream, high) in dma.irqs().into_iter().enumerate() {
                if high {
                    lines.push(dma::IRQS[controller][stream]);
                }
            }
        }
        lines.extend(
            self.spis
                .iter()
                .zip(SPIS.iter())
                .filter(|(s, _)| s.irq())
                .map(|(_, &(_, _, irq))| irq),
        );
        for (i2c, &(_, event, error)) in self.i2cs.iter().zip(I2CS.iter()) {
            if i2c.irq_event() {
                lines.push(event);
            }
            if i2c.irq_error() {
                lines.push(error);
            }
        }
    }

    /// Drives input pin `pin` of port `port` (A = 0) at `level`, as the board
    /// does: its edge reaches EXTI. (Writing `gpio[port].input` sets the
    /// levels without edges.)
    pub fn set_input(&mut self, port: usize, pin: u32, level: bool) {
        let gpio = &mut self.gpio[port];
        let before = (gpio.levels(), gpio.driven());
        if level {
            gpio.input |= 1 << pin;
        } else {
            gpio.input &= !(1 << pin);
        }
        self.pins_changed(port, before.0, before.1);
    }

    /// The port SYSCFG_EXTICR gives EXTI line `line`.
    fn exti_port(&self, line: u32) -> usize {
        let exticr = self.syscfg.get(SYSCFG_EXTICR + 4 * (line / 4));
        ((exticr >> (4 * (line % 4))) & 0xF) as usize
    }

    /// After a change of port `port`, whose pins were at `levels` and drove
    /// `driven` (outputs, levels): the edges reach EXTI, and the outputs
    /// changed the GPIO watcher.
    fn pins_changed(&mut self, port: usize, levels: u32, driven: (u32, u32)) {
        let now_levels = self.gpio[port].levels();
        let (outputs, out) = self.gpio[port].driven();
        for line in (0..16).filter(|l| (levels ^ now_levels) & (1 << l) != 0) {
            if self.exti_port(line) == port {
                self.exti.edge(line, now_levels & (1 << line) != 0);
            }
        }
        let changed = (outputs & !driven.0) | (outputs & driven.0 & (out ^ driven.1));
        if changed != 0
            && let Some(watcher) = self.gpio_watcher.as_mut()
        {
            let now = self.clock.now();
            for pin in (0..16u8).filter(|p| changed & (1 << p) != 0) {
                watcher.output(port as u8, pin, out & (1 << pin) != 0, now);
            }
        }
    }

    /// The Cortex-M7 clock, Hz.
    pub fn cpu_clock(&self) -> u64 {
        self.rcc.cpu_clock()
    }

    fn note(&mut self, kind: &str, address: u32) {
        let pc = self.clock.pc();
        self.log.push(format!(
            "{kind} {address:#010x} (pc {pc:#010x}): not modelled"
        ));
    }

    /// Timer TIM`n` (1-8, 12-17).
    pub fn timer(&mut self, n: usize) -> &mut Timer {
        const NUMBERS: [usize; 14] = [2, 3, 4, 5, 6, 7, 12, 13, 14, 1, 8, 15, 16, 17];
        let index = NUMBERS
            .iter()
            .position(|&t| t == n)
            .unwrap_or_else(|| panic!("no TIM{n}"));
        &mut self.timers[index]
    }

    /// USART or UART `n` (1 to 8).
    pub fn usart(&mut self, n: usize) -> &mut Usart {
        &mut self.usarts[n - 1]
    }

    /// Whether DMAMUX1 request `id` is up.
    fn dma_request(&self, id: u32) -> bool {
        let usart = |n: usize, tx: bool| {
            let u = &self.usarts[n - 1];
            if tx { u.tx_request() } else { u.rx_request() }
        };
        let spi = |n: usize, tx: bool| {
            let s = &self.spis[n - 1];
            if tx { s.tx_request() } else { s.rx_request() }
        };
        let i2c = |n: usize, tx: bool| {
            let i = &self.i2cs[n - 1];
            if tx { i.tx_request() } else { i.rx_request() }
        };
        let tx = id.is_multiple_of(2);
        match id {
            9 | 10 => self.adcs[id as usize - 9].dma_request(),
            75 => self.dcmi.dma_request(),
            115 => self.adcs[2].dma_request(),
            33..=36 => i2c(1 + (id as usize - 33) / 2, tx),
            37..=40 => spi(1 + (id as usize - 37) / 2, tx),
            41..=46 => usart(1 + (id as usize - 41) / 2, tx),
            61 | 62 => spi(3, tx),
            63..=66 => usart(4 + (id as usize - 63) / 2, tx),
            71 | 72 => usart(6, tx),
            73 | 74 => i2c(3, tx),
            79..=82 => usart(7 + (id as usize - 79) / 2, tx),
            83..=86 => spi(4 + (id as usize - 83) / 2, tx),
            _ => false,
        }
    }

    /// The next data item a DMA stream can move: enabled, with items left
    /// and its request up (memory to memory needs none). Streams take turns.
    pub(crate) fn dma_next(&mut self) -> Option<DmaItem> {
        if self.dma.iter().all(|dma| dma.active().next().is_none()) {
            return None;
        }
        for turn in 1..=16 {
            let stream = (self.dma_turn + turn) % 16;
            let (controller, index) = (stream / 8, stream % 8);
            let Some((_, needs_request)) = self.dma[controller].active().find(|&(i, _)| i == index)
            else {
                continue;
            };
            if needs_request && !self.dma_request(self.dmamux.request(stream)) {
                continue;
            }
            self.dma_turn = stream;
            let item = self.dma[controller].item(index, controller);
            // DMA1 and DMA2 do not reach the TCMs
            let tcm = |a: u32| a < 0x0001_0000 || (0x2000_0000..0x2002_0000).contains(&a);
            if tcm(item.source) || tcm(item.destination) {
                self.dma[controller].moved(index, false);
                continue;
            }
            return Some(item);
        }
        None
    }

    /// The item a DMA stream moved, or failed to.
    pub(crate) fn dma_moved(&mut self, item: DmaItem, ok: bool) {
        self.dma[item.stream / 8].moved(item.stream % 8, ok);
    }

    /// ADC `n` (1 to 3).
    pub fn adc(&mut self, n: usize) -> &mut Adc {
        &mut self.adcs[n - 1]
    }

    /// The clock of ADC `index` (0 to 2): CKMODE and PRESC of its common
    /// CCR, from the kernel clock or HCLK.
    fn adc_clock(&self, index: usize) -> u64 {
        const PRESCALERS: [u64; 12] = [1, 2, 4, 6, 8, 10, 12, 16, 32, 64, 128, 256];
        let ccr = self.adc_common[usize::from(index == 2)].get(0x08);
        match (ccr >> 16) & 3 {
            0 => {
                let presc = PRESCALERS[(((ccr >> 18) & 0xF) as usize).min(11)];
                self.rcc.adc_kernel_clock() / presc
            }
            mode => self.rcc.hclk() >> (mode - 1),
        }
    }

    /// The ADC at `address` (0 to 2), its clock set.
    fn adc_at(&mut self, address: u32) -> Option<&mut Adc> {
        let index = ADCS
            .iter()
            .position(|&base| (base..base + 0x100).contains(&address))?;
        let clock = self.adc_clock(index);
        let adc = &mut self.adcs[index];
        adc.set_clock(clock);
        Some(adc)
    }

    /// SDMMC `n` (1 or 2).
    pub fn sdmmc(&mut self, n: usize) -> &mut Sdmmc {
        &mut self.sdmmcs[n - 1]
    }

    fn sdmmc_index(address: u32) -> Option<usize> {
        SDMMCS
            .iter()
            .position(|&(base, _)| (base..base + 0x400).contains(&address))
    }

    /// SPI `n` (1 to 6).
    pub fn spi(&mut self, n: usize) -> &mut Spi {
        &mut self.spis[n - 1]
    }

    /// The SPI at `address`, its kernel clock set.
    fn spi_at(&mut self, address: u32) -> Option<&mut Spi> {
        let i = SPIS
            .iter()
            .position(|&(base, ..)| (base..base + 0x400).contains(&address))?;
        let clock = self.rcc.spi_clock(i + 1);
        let spi = &mut self.spis[i];
        spi.set_clock(clock);
        Some(spi)
    }

    /// I2C `n` (1 to 4).
    pub fn i2c(&mut self, n: usize) -> &mut I2c {
        &mut self.i2cs[n - 1]
    }

    fn i2c_index(address: u32) -> Option<usize> {
        I2CS.iter()
            .position(|&(base, ..)| (base..base + 0x400).contains(&address))
    }

    /// The USART at `address`, its kernel clock set.
    fn usart_at(&mut self, address: u32) -> Option<&mut Usart> {
        let i = USARTS
            .iter()
            .position(|&(base, ..)| (base..base + 0x400).contains(&address))?;
        let clock = self.rcc.usart_clock(USARTS[i].1);
        let usart = &mut self.usarts[i];
        usart.set_clock(clock);
        Some(usart)
    }

    fn timer_index(address: u32) -> Option<usize> {
        TIMERS
            .iter()
            .position(|&(base, ..)| (base..base + 0x400).contains(&address))
    }

    fn traced(&self, address: u32) -> bool {
        self.trace
            .is_some_and(|(start, end)| (start..end).contains(&address))
    }

    /// A read of `size` bytes at `address`; `None` outside the peripherals.
    pub fn read(&mut self, address: u32, size: u32) -> Option<u32> {
        let value = self.read_inner(address, size);
        if self.traced(address) {
            let pc = self.clock.pc();
            self.log.push(format!(
                "read{} {address:#010x} = {:#x} (pc {pc:#010x})",
                8 * size,
                value.unwrap_or(0)
            ));
        }
        value
    }

    /// A write of `size` bytes at `address`; `false` outside the
    /// peripherals.
    pub fn write(&mut self, address: u32, size: u32, value: u32) -> bool {
        if self.traced(address) {
            let pc = self.clock.pc();
            self.log.push(format!(
                "write{} {address:#010x} = {value:#x} (pc {pc:#010x})",
                8 * size
            ));
        }
        self.write_inner(address, size, value)
    }

    fn read_inner(&mut self, address: u32, size: u32) -> Option<u32> {
        let now = self.clock.now();
        if let Some(i) = Self::timer_index(address) {
            return Some(self.timers[i].read(address & 0x3FF, size, now));
        }
        if let Some(usart) = self.usart_at(address) {
            return Some(usart.read(address & 0x3FF, size, now));
        }
        if let Some(adc) = self.adc_at(address) {
            return Some(adc.read(address & 0xFF, size, now));
        }
        if let Some(i) = ADC_COMMONS
            .iter()
            .position(|&base| (base..base + 0x100).contains(&address))
        {
            return Some(self.adc_common[i].read(address & 0xFF, size));
        }
        if let Some(i) = Self::i2c_index(address) {
            return Some(self.i2cs[i].read(address & 0x3FF, size));
        }
        if let Some(spi) = self.spi_at(address) {
            return Some(spi.read(address & 0x3FF, size, now));
        }
        if let Some(i) = Self::sdmmc_index(address) {
            return Some(self.sdmmcs[i].read(address & 0x3FF, size));
        }
        Some(match address {
            a if (OTG_FS_BASE..OTG_FS_BASE + OTG_SIZE).contains(&a) => {
                self.otg_fs.read(a - OTG_FS_BASE, size)
            }
            a if (DCMI_BASE..DCMI_BASE + 0x400).contains(&a) => {
                self.dcmi.read(a - DCMI_BASE, size, now)
            }
            a if (DMA1_BASE..DMA2_BASE).contains(&a) => self.dma[0].read(a - DMA1_BASE, size),
            a if (DMA2_BASE..DMAMUX1_BASE).contains(&a) => self.dma[1].read(a - DMA2_BASE, size),
            a if (DMAMUX1_BASE..DMAMUX1_BASE + 0x400).contains(&a) => {
                self.dmamux.read(a - DMAMUX1_BASE, size)
            }
            a if (DSI_BASE..DSI_BASE + 0x1000).contains(&a) => self.dsi.read(a - DSI_BASE, size),
            a if (LTDC_BASE..LTDC_BASE + 0x1000).contains(&a) => {
                self.ltdc.read(a - LTDC_BASE, size, now)
            }
            a if (ETH_BASE..ETH_BASE + ETH_SIZE).contains(&a) => self.eth.read(a - ETH_BASE, size),
            a if (RNG_BASE..RNG_BASE + 0x400).contains(&a) => self.rng.read(a - RNG_BASE, size),
            a if (IWDG1_BASE..IWDG1_BASE + 0x400).contains(&a) => {
                self.iwdg.read(a - IWDG1_BASE, size)
            }
            a if (FLASH_BASE..FLASH_BASE + 0x1000).contains(&a) => {
                self.flash.read(a - FLASH_BASE, size, now)
            }
            a if (FMC_BASE..FMC_BASE + 0x1000).contains(&a) => self.fmc.read(a - FMC_BASE, size),
            a if (QUADSPI_BASE..QUADSPI_BASE + 0x1000).contains(&a) => {
                self.quadspi.read(a - QUADSPI_BASE, size)
            }
            a if (EXTI_BASE..EXTI_BASE + 0x400).contains(&a) => self.exti.read(a - EXTI_BASE, size),
            a if (SYSCFG_BASE..SYSCFG_BASE + 0x400).contains(&a) => {
                let offset = a - SYSCFG_BASE;
                if offset & !3 == SYSCFG_CCCSR {
                    let cccsr = self.syscfg.get(SYSCFG_CCCSR);
                    regfile::sub_read(cccsr | ((cccsr & 1) << 8), offset, size)
                } else {
                    self.syscfg.read(offset, size)
                }
            }
            a if (GPIO_BASE..GPIO_BASE + 0x400 * GPIO_PORTS as u32).contains(&a) => {
                let port = ((a - GPIO_BASE) / 0x400) as usize;
                self.gpio[port].read(a & 0x3FF, size)
            }
            a if (RCC_BASE..RCC_BASE + 0x400).contains(&a) => self.rcc.read(a - RCC_BASE, size),
            a if (PWR_BASE..PWR_BASE + 0x400).contains(&a) => self.pwr.read(a - PWR_BASE, size),
            a if (HSEM_BASE..HSEM_BASE + 0x400).contains(&a) => {
                if self.hsem.first(a - HSEM_BASE) {
                    self.note("HSEM read", a);
                }
                self.hsem.read(a - HSEM_BASE, size)
            }
            a if (DBGMCU_BASE..DBGMCU_BASE + 0x400).contains(&a) => {
                self.dbgmcu.read(a - DBGMCU_BASE, size)
            }
            a if (0x4000_0000..0x6000_0000).contains(&a) => {
                let base = a & !0x3FF;
                let first = self.other.entry(base).or_default().first(a & 0x3FF);
                if first {
                    self.note("read", a);
                }
                self.other[&base].read(a & 0x3FF, size)
            }
            _ => return None,
        })
    }

    fn write_inner(&mut self, address: u32, size: u32, value: u32) -> bool {
        let now = self.clock.now();
        if let Some(i) = Self::timer_index(address) {
            self.timers[i].write(address & 0x3FF, size, value, now);
            return true;
        }
        if let Some(usart) = self.usart_at(address) {
            usart.write(address & 0x3FF, size, value, now);
            return true;
        }
        if let Some(adc) = self.adc_at(address) {
            adc.write(address & 0xFF, size, value, now);
            return true;
        }
        if let Some(i) = ADC_COMMONS
            .iter()
            .position(|&base| (base..base + 0x100).contains(&address))
        {
            self.adc_common[i].write(address & 0xFF, size, value);
            return true;
        }
        if let Some(i) = Self::i2c_index(address) {
            self.i2cs[i].write(address & 0x3FF, size, value);
            return true;
        }
        if let Some(spi) = self.spi_at(address) {
            spi.write(address & 0x3FF, size, value, now);
            return true;
        }
        if let Some(i) = Self::sdmmc_index(address) {
            self.sdmmcs[i].write(address & 0x3FF, size, value);
            return true;
        }
        match address {
            a if (OTG_FS_BASE..OTG_FS_BASE + OTG_SIZE).contains(&a) => {
                self.otg_fs.write(a - OTG_FS_BASE, size, value, now)
            }
            a if (DCMI_BASE..DCMI_BASE + 0x400).contains(&a) => {
                self.dcmi.write(a - DCMI_BASE, size, value, now)
            }
            a if (DMA1_BASE..DMA2_BASE).contains(&a) => {
                self.dma[0].write(a - DMA1_BASE, size, value)
            }
            a if (DMA2_BASE..DMAMUX1_BASE).contains(&a) => {
                self.dma[1].write(a - DMA2_BASE, size, value)
            }
            a if (DMAMUX1_BASE..DMAMUX1_BASE + 0x400).contains(&a) => {
                self.dmamux.write(a - DMAMUX1_BASE, size, value)
            }
            a if (DSI_BASE..DSI_BASE + 0x1000).contains(&a) => {
                self.dsi.write(a - DSI_BASE, size, value)
            }
            a if (LTDC_BASE..LTDC_BASE + 0x1000).contains(&a) => {
                self.ltdc.write(a - LTDC_BASE, size, value, now)
            }
            a if (ETH_BASE..ETH_BASE + ETH_SIZE).contains(&a) => {
                self.eth.write(a - ETH_BASE, size, value)
            }
            a if (RNG_BASE..RNG_BASE + 0x400).contains(&a) => {
                self.rng.write(a - RNG_BASE, size, value)
            }
            a if (IWDG1_BASE..IWDG1_BASE + 0x400).contains(&a) => {
                self.iwdg.write(a - IWDG1_BASE, value, now)
            }
            a if (FLASH_BASE..FLASH_BASE + 0x1000).contains(&a) => {
                self.flash.write(a - FLASH_BASE, size, value, now)
            }
            a if (FMC_BASE..FMC_BASE + 0x1000).contains(&a) => {
                self.fmc.write(a - FMC_BASE, size, value)
            }
            a if (QUADSPI_BASE..QUADSPI_BASE + 0x1000).contains(&a) => {
                self.quadspi.write(a - QUADSPI_BASE, size, value)
            }
            a if (EXTI_BASE..EXTI_BASE + 0x400).contains(&a) => {
                self.exti.write(a - EXTI_BASE, size, value)
            }
            a if (SYSCFG_BASE..SYSCFG_BASE + 0x400).contains(&a) => {
                self.syscfg.write(a - SYSCFG_BASE, size, value)
            }
            a if (GPIO_BASE..GPIO_BASE + 0x400 * GPIO_PORTS as u32).contains(&a) => {
                let port = ((a - GPIO_BASE) / 0x400) as usize;
                let gpio = &mut self.gpio[port];
                let before = (gpio.levels(), gpio.driven());
                gpio.write(a & 0x3FF, size, value);
                self.pins_changed(port, before.0, before.1);
            }
            a if (RCC_BASE..RCC_BASE + 0x400).contains(&a) => {
                self.rcc.write(a - RCC_BASE, size, value)
            }
            a if (PWR_BASE..PWR_BASE + 0x400).contains(&a) => {
                self.pwr.write(a - PWR_BASE, size, value)
            }
            a if (HSEM_BASE..HSEM_BASE + 0x400).contains(&a) => {
                if self.hsem.first(a - HSEM_BASE) {
                    self.note("HSEM write", a);
                }
                self.hsem.write(a - HSEM_BASE, size, value)
            }
            a if (DBGMCU_BASE..DBGMCU_BASE + 0x400).contains(&a) => {
                if a & 0x3FF != 0 {
                    self.dbgmcu.write(a - DBGMCU_BASE, size, value)
                }
            }
            a if (0x4000_0000..0x6000_0000).contains(&a) => {
                let base = a & !0x3FF;
                let first = self.other.entry(base).or_default().first(a & 0x3FF);
                if first {
                    self.note("write", a);
                }
                if let Some(regs) = self.other.get_mut(&base) {
                    regs.write(a & 0x3FF, size, value);
                }
            }
            _ => return false,
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Mutex;

    use super::*;

    struct Recorder(Arc<Mutex<Vec<(u8, u8, bool)>>>);

    impl GpioWatcher for Recorder {
        fn output(&mut self, port: u8, pin: u8, level: bool, _now: u64) {
            self.0.lock().unwrap().push((port, pin, level));
        }
    }

    fn peripherals() -> Peripherals {
        let flash = NorFlash::new(Vec::new(), false);
        Peripherals::new(Arc::new(Clock::default()), 8_000_000, flash, 1)
    }

    #[test]
    fn input_edges_reach_exti_on_the_port_exticr_selects() {
        let mut p = peripherals();
        p.write(SYSCFG_BASE + 0x08, 4, 0x1); // EXTICR1: line 0 on port B
        p.write(SYSCFG_BASE + 0x10, 4, 0x4 << 8); // EXTICR3: line 10 on port E
        p.write(EXTI_BASE, 4, 1 << 10); // RTSR1
        p.write(EXTI_BASE + 0x04, 4, (1 << 0) | (1 << 10)); // FTSR1
        p.write(EXTI_BASE + 0x80, 4, 0xFFC0_0000 | (1 << 0) | (1 << 10)); // C1IMR1
        p.set_input(1, 0, true);
        assert!(p.irq_lines().is_empty(), "a rising edge, not selected");
        p.set_input(0, 0, false);
        p.set_input(1, 0, false);
        assert_eq!(p.irq_lines(), [exti::IRQ_EXTI0]);
        p.write(EXTI_BASE + 0x88, 4, 1); // C1PR1
        p.set_input(0, 0, true);
        p.set_input(0, 0, false);
        assert!(p.irq_lines().is_empty(), "port A is not line 0's");
        p.set_input(4, 10, true);
        assert_eq!(p.irq_lines(), [exti::IRQ_EXTI15_10]);
        assert_eq!(
            p.read(GPIO_BASE + 0x1000 + 0x10, 4),
            Some(1 << 10),
            "GPIOE IDR"
        );
    }

    #[test]
    fn the_watcher_sees_each_change_of_an_output() {
        let mut p = peripherals();
        let seen = Arc::new(Mutex::new(Vec::new()));
        p.gpio_watcher = Some(Box::new(Recorder(seen.clone())));
        const GPIOC: u32 = GPIO_BASE + 0x800;
        p.write(GPIOC + 0x18, 4, 1 << 3); // BSRR: PC3 set while analog
        p.write(GPIOC, 4, 0xFFFF_FF7F); // MODER: PC3 an output
        p.write(GPIOC + 0x18, 4, 1 << (16 + 3));
        p.write(GPIOC + 0x18, 4, 1 << (16 + 3));
        p.write(GPIOC + 0x14, 4, 1 << 3); // ODR
        assert_eq!(
            *seen.lock().unwrap(),
            [(2, 3, true), (2, 3, false), (2, 3, true)]
        );
    }
}
