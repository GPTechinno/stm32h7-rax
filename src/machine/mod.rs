//! The chip: the Cortex-M7 on the bus, booted from ELF or raw images, run in
//! virtual time.
//!
//! Time advances by one cycle of the core clock (from the RCC) per
//! instruction. While the core sleeps (WFI, WFE), time jumps to the next
//! peripheral event, the next SysTick interrupt or the end of the run, and
//! SysTick counts the cycles slept. An interrupt pending while PRIMASK masks
//! it wakes the core, which takes it once PRIMASK is cleared. Between slices
//! of instructions the timers advance, their interrupt lines reach the NVIC
//! (as levels: an interrupt is pended while its line is high and it is
//! neither pending nor active), and the Ethernet DMA moves its frames.
//!
//! SysTick counts the CPU clock (CLKSOURCE = 1) or the CPU clock divided by
//! 8 (CLKSOURCE = 0); SYST_CALIB reads 0x3E8.
//!
//! A function of the firmware can run on the host instead
//! ([`Stm32h7::host_function`]): its first calls run on the core, which
//! measures their cycles and checks the host's results against its own; then
//! the host does its work, the core returns to its caller, and the time
//! charged is the cycles measured, so virtual time is what the core would
//! have taken.

mod bus;

use std::sync::{Arc, Mutex, MutexGuard};

use goblin::elf::{Elf, program_header::PT_LOAD};
use rax::isa::arm::common::cpu::{ArmCpu, CpuExit};
use rax::isa::arm::common::memory::ArmMemory;
use rax::isa::arm::cortex_m::ppb::CacheIdentification;
use rax::isa::arm::cortex_m::{CortexMCpu, CortexMVariant, SysTick};

use bus::Bus;
pub use bus::{FLASH_BASE, FLASH_SIZE};

use crate::devices::eth::{DmaDone, DmaJob, RI, TI, fcs};
use crate::devices::ltdc::Frame;
use crate::devices::quadspi::NorFlash;
use crate::devices::sdmmc::IdmaJob;
use crate::devices::{Clock, Peripherals};

/// Instructions between two looks at the peripherals.
const SLICE: u32 = 256;
/// Data items the DMA moves at most between two slices of instructions.
const DMA_ITEMS: usize = 1 << 20;
/// CPU cycles per count of SysTick's external clock (CLKSOURCE = 0).
const SYSTICK_DIVIDER: u64 = 8;
/// Calls of a host function the core runs first, to measure its cycles (the
/// fewest of them, an interrupt in one lengthening it) and check the host.
const MEASURED: usize = 3;

/// A function of the firmware the host can run in the core's place, reading
/// its arguments from the core's registers and memory and writing its results
/// there.
pub trait HostFunction: Send {
    /// Does the function's work on the host, at its entry.
    fn run(&mut self, cpu: &mut CortexMCpu);
    /// At the entry of a call the core is about to run: keeps what the host
    /// makes of it, for [`HostFunction::matches`].
    fn expect(&mut self, cpu: &CortexMCpu);
    /// Once that call has returned: whether the core's results are the ones
    /// kept by [`HostFunction::expect`].
    fn matches(&mut self, cpu: &CortexMCpu) -> bool;
}

struct Hosted {
    entry: u32,
    name: String,
    function: Box<dyn HostFunction>,
    /// The cycles of the calls the core ran to measure it.
    measured: Vec<u64>,
    /// The cycles charged for a call, once measured.
    cost: Option<u64>,
    /// The core runs it: the host's results differed.
    off: bool,
    /// Calls the host ran.
    calls: u64,
}

/// A call of a host function the core is running, to measure it.
struct Measuring {
    index: usize,
    /// Where it returns, and the stack pointer then.
    ret: u32,
    sp: u32,
    instructions: u64,
}
const PS_PER_S: u64 = 1_000_000_000_000;

/// The STM32H7's caches: 16 KB 2-way for instructions, 16 KB 4-way for
/// data, 32-byte lines. CCSIDR: write-through, write-back, read- and
/// write-allocate (bits 31:28), sets - 1 (27:13), ways - 1 (12:3),
/// log2(words per line) - 2 (2:0).
const CACHES: CacheIdentification = CacheIdentification {
    clidr: 0x0900_0003,
    ctr: 0x8303_C003,
    ccsidr_data: 0xF000_0000 | (127 << 13) | (3 << 3) | 1,
    ccsidr_instruction: 0xF000_0000 | (255 << 13) | (1 << 3) | 1,
};

pub struct Config {
    /// The HSE crystal or oscillator, Hz.
    pub hse_hz: u32,
    pub uid: [u8; 12],
    /// RAM on the FMC: (base address, bytes), the board's SDRAM.
    pub external_ram: Vec<(u32, usize)>,
    /// The flash on the QUADSPI, and whether it is two chips side by side
    /// (dual-flash mode).
    pub qspi_flash: Vec<u8>,
    pub qspi_dual: bool,
    /// Where the Cortex-M7 boots: its vector table.
    pub boot_address: u32,
    /// Seed of the RNG.
    pub seed: u64,
}

/// An image to load: an ELF (its loadable segments, at their physical
/// addresses), or raw bytes at an address.
#[derive(Debug, Clone, Copy)]
pub enum Image<'a> {
    Elf(&'a [u8]),
    Raw { address: u32, bytes: &'a [u8] },
}

/// Why a run stopped early.
#[derive(Debug, Clone)]
pub enum Event {
    /// A BKPT instruction, with its immediate.
    Breakpoint { pc: u32, imm: u32 },
    /// An instruction the core reports instead of taking a fault: undefined
    /// or unimplemented, a bus error, a lockup.
    Fault { pc: u32, message: String },
    /// IWDG1 resets the system: its counter reached zero, or it was reloaded
    /// outside its window. The board restarts the chip, keeping what its
    /// memories keep, with the flags of [`RESET_IWDG1`](crate::devices::rcc::RESET_IWDG1).
    WatchdogReset { pc: u32 },
    /// The firmware requested a system reset (AIRCR.SYSRESETREQ). The board
    /// resets the chip, [`Stm32h7::system_reset`] with
    /// [`RESET_SOFTWARE`](crate::devices::rcc::RESET_SOFTWARE).
    SystemReset { pc: u32 },
}

pub struct Stm32h7 {
    cpu: CortexMCpu,
    periph: Arc<Mutex<Peripherals>>,
    clock: Arc<Clock>,
    boot_address: u32,
    /// Picoseconds.
    now: u64,
    ps_per_cycle: u64,
    next_event: Option<u64>,
    pub instructions: u64,
    /// Time spent asleep, picoseconds.
    pub asleep: u64,
    /// Time skipped in busy waits, picoseconds.
    pub waited: u64,
    hosted: Vec<Hosted>,
    measuring: Option<Measuring>,
    /// CPU cycles not yet counted by SysTick's external clock.
    systick_cycles: u64,
    skip_busy_waits: bool,
    /// The last look at the core, its PC apart for a quick test, and the
    /// instructions run then.
    look: Option<Look>,
    look_pc: u32,
    look_instructions: u64,
    /// Instructions run in the core's fast loop where it can.
    fast: bool,
    /// The flash's count of programs and erases last seen.
    flash_generation_seen: u64,
    /// The interrupt lines high, kept between slices for its allocation.
    irq_lines: Vec<u16>,
}

/// The core's state and the bus's counts, to know a loop that only waits:
/// back at the same PC with the same registers, nothing written and no
/// peripheral read meanwhile, only an interrupt can change its course. The
/// registers are taken only once the counts stayed the same.
struct Look {
    pc: u32,
    writes: u64,
    peripheral_reads: u64,
    /// R0-R12, MSP, PSP, LR, xPSR, CONTROL, PRIMASK, FAULTMASK, BASEPRI,
    /// FPSCR.
    registers: Option<[u32; 22]>,
}

/// Loads the loadable segments of `elf` at their physical addresses.
fn load_elf(bus: &mut Bus, elf: &[u8]) -> Result<(), String> {
    let image = Elf::parse(elf).map_err(|e| format!("ELF: {e}"))?;
    for ph in image
        .program_headers
        .iter()
        .filter(|ph| ph.p_type == PT_LOAD)
    {
        if ph.p_filesz == 0 {
            continue;
        }
        let start = ph.p_offset as usize;
        let bytes = elf
            .get(start..start + ph.p_filesz as usize)
            .ok_or("ELF: segment beyond the file")?;
        if !bus.load(ph.p_paddr as u32, bytes) {
            return Err(format!(
                "ELF: segment of {} bytes at {:#010x} outside the memories",
                bytes.len(),
                ph.p_paddr
            ));
        }
    }
    Ok(())
}

impl Stm32h7 {
    /// The chip with `elf` loaded (its loadable segments, at their physical
    /// addresses), reset.
    pub fn new(cfg: Config, elf: &[u8]) -> Result<Self, String> {
        Self::with_images(cfg, &[Image::Elf(elf)])
    }

    /// The chip with `images` loaded in order (a later one over an earlier
    /// one), reset.
    pub fn with_images(cfg: Config, images: &[Image]) -> Result<Self, String> {
        let clock = Arc::new(Clock::default());
        let flash = NorFlash::new(cfg.qspi_flash, cfg.qspi_dual);
        let periph = Arc::new(Mutex::new(Peripherals::new(
            clock.clone(),
            cfg.hse_hz,
            flash,
            cfg.seed,
        )));
        let mut bus = Bus::new(periph.clone(), clock.clone(), &cfg.external_ram, cfg.uid);
        for image in images {
            match *image {
                Image::Elf(elf) => load_elf(&mut bus, elf)?,
                Image::Raw { address, bytes } => {
                    if !bus.load(address, bytes) {
                        return Err(format!(
                            "image of {} bytes at {address:#010x} outside the memories",
                            bytes.len()
                        ));
                    }
                }
            }
        }
        let mut cpu = CortexMCpu::new(CortexMVariant::CortexM7, Box::new(bus));
        cpu.set_floating_point(true);
        cpu.map_private_peripheral_bus(true);
        cpu.set_cache_identification(CACHES);
        // only the ratio of the two clocks matters, the core counting cycles
        *cpu.systick_mut() = SysTick::new(SYSTICK_DIVIDER, 1, 0x3E8);
        let mut machine = Self {
            cpu,
            periph,
            clock,
            boot_address: cfg.boot_address,
            now: 0,
            ps_per_cycle: 1,
            next_event: None,
            instructions: 0,
            asleep: 0,
            hosted: Vec::new(),
            measuring: None,
            systick_cycles: 0,
            waited: 0,
            skip_busy_waits: false,
            look: None,
            look_pc: u32::MAX,
            look_instructions: 0,
            fast: false,
            flash_generation_seen: 0,
            irq_lines: Vec::new(),
        };
        machine.reset();
        Ok(machine)
    }

    /// Resets the core, which boots from the vector table at the boot
    /// address (the reset value of VTOR). The peripherals keep their state:
    /// [`Stm32h7::system_reset`] resets them too.
    pub fn reset(&mut self) {
        self.cpu.set_initial_vtor(self.boot_address);
        self.cpu.reset();
        self.systick_cycles = 0;
        self.measuring = None;
        self.look = None;
        self.look_pc = u32::MAX;
        self.service();
    }

    /// A system reset, as by AIRCR.SYSRESETREQ, IWDG1 or the NRST pin: the
    /// peripherals back to their reset state ([`Peripherals::reset`], adding
    /// the reset flags `flags`, such as
    /// [`RESET_SOFTWARE`](crate::devices::rcc::RESET_SOFTWARE)), then the
    /// core. Every memory keeps its content, and virtual time goes on.
    pub fn system_reset(&mut self, flags: u32) {
        self.periph().reset(flags);
        self.reset();
    }

    /// Writes `bytes` at `address` in any memory, the flash and the system
    /// memory included, as loading an image does (the flash interface is not
    /// involved); `false` if they do not fit in one memory. The core runs
    /// what was placed after a reset.
    pub fn load(&mut self, address: u32, bytes: &[u8]) -> bool {
        self.periph().loading = true;
        let loaded = self
            .cpu
            .memory_mut()
            .write(u64::from(address), bytes)
            .is_ok();
        self.periph().loading = false;
        self.cpu.note_write(address, bytes.len() as u32);
        loaded
    }

    /// The content of the internal flash (2 MB at [`FLASH_BASE`]).
    pub fn flash(&self) -> Vec<u8> {
        self.read_bytes(FLASH_BASE, FLASH_SIZE).unwrap_or_default()
    }

    /// Goes up with each program and erase of the internal flash by the
    /// firmware, for the board to know when to save [`Stm32h7::flash`].
    pub fn flash_generation(&self) -> u64 {
        self.periph().flash.generation
    }

    pub fn periph(&self) -> MutexGuard<'_, Peripherals> {
        self.periph.lock().unwrap_or_else(|e| e.into_inner())
    }

    pub fn cpu(&self) -> &CortexMCpu {
        &self.cpu
    }

    /// Virtual time, picoseconds.
    pub fn now(&self) -> u64 {
        self.now
    }

    pub fn pc(&self) -> u32 {
        self.cpu.get_pc() as u32
    }

    /// R0-R12, SP, LR, PC.
    pub fn registers(&self) -> [u32; 16] {
        let mut regs = [0; 16];
        for (i, r) in regs.iter_mut().enumerate().take(13) {
            *r = self.cpu.get_gpr(i as u8) as u32;
        }
        regs[13] = self.cpu.get_sp() as u32;
        regs[14] = self.cpu.get_lr() as u32;
        regs[15] = self.pc();
        regs
    }

    pub fn read_bytes(&self, address: u32, len: usize) -> Option<Vec<u8>> {
        let mut buf = vec![0; len];
        self.cpu
            .memory()
            .read(u64::from(address), &mut buf)
            .ok()
            .map(|()| buf)
    }

    pub fn read_u32(&self, address: u32) -> Option<u32> {
        let bytes = self.read_bytes(address, 4)?;
        Some(u32::from_le_bytes(bytes.try_into().ok()?))
    }

    pub fn write_u32(&mut self, address: u32, value: u32) -> bool {
        self.cpu
            .memory_mut()
            .write(u64::from(address), &value.to_le_bytes())
            .is_ok()
    }

    /// Runs the firmware's function at `entry` (the Thumb bit ignored) on the
    /// host, as `function` does it, once the core has run it [`MEASURED`]
    /// times to measure its cycles and check the host's results; `name` is for
    /// the notes in [`Peripherals::log`](crate::devices::Peripherals).
    pub fn host_function(&mut self, entry: u32, name: &str, function: Box<dyn HostFunction>) {
        self.hosted.push(Hosted {
            entry: entry & !1,
            name: name.into(),
            function,
            measured: Vec::new(),
            cost: None,
            off: false,
            calls: 0,
        });
    }

    /// The host functions: their names, the calls the host ran, and the cycles
    /// charged for each (`None` until measured, or while the core runs it).
    pub fn host_functions(&self) -> Vec<(String, u64, Option<u64>)> {
        self.hosted
            .iter()
            .map(|h| (h.name.clone(), h.calls, h.cost.filter(|_| !h.off)))
            .collect()
    }

    /// At `pc`, before the core steps: ends a measured call returning there,
    /// starts measuring a host function's call, or runs one on the host (then
    /// `true`, the core having returned and its cycles counted).
    fn hosted_call(&mut self, pc: u32) -> bool {
        let sp = self.cpu.get_sp() as u32;
        if let Some(m) = &self.measuring
            && pc == m.ret
            && sp == m.sp
        {
            let m = self.measuring.take().unwrap();
            let h = &mut self.hosted[m.index];
            h.measured.push(self.instructions - m.instructions);
            if !h.function.matches(&self.cpu) {
                h.off = true;
                let note = format!(
                    "host function {}: results differ from the core's, the core runs it",
                    h.name
                );
                self.periph().log.push(note);
            } else if h.measured.len() == MEASURED {
                let cost = h.measured.iter().copied().min().unwrap_or(0);
                h.cost = Some(cost);
                let note = format!(
                    "host function {}: runs on the host, {cost} cycles a call",
                    h.name
                );
                self.periph().log.push(note);
            }
        }
        let Some(index) = self.hosted.iter().position(|h| h.entry == pc && !h.off) else {
            return false;
        };
        let h = &mut self.hosted[index];
        match h.cost {
            Some(cost) => {
                h.function.run(&mut self.cpu);
                h.calls += 1;
                let lr = self.cpu.get_lr();
                self.cpu.set_pc(lr);
                self.now += cost * self.ps_per_cycle;
                self.instructions += cost;
                self.count_systick(cost, true);
                true
            }
            None => {
                if self.measuring.is_none() {
                    h.function.expect(&self.cpu);
                    self.measuring = Some(Measuring {
                        index,
                        ret: self.cpu.get_lr() as u32 & !1,
                        sp,
                        instructions: self.instructions,
                    });
                }
                false
            }
        }
    }

    /// Runs for `duration` picoseconds of virtual time, or until an event.
    pub fn run_for(&mut self, duration: u64) -> Option<Event> {
        let end = self.now.saturating_add(duration);
        while self.now < end {
            let target = self.next_event.map_or(end, |t| t.clamp(self.now + 1, end));
            // the core counts SysTick's CPU clock itself, not its external one
            let systick_external = {
                let systick = self.cpu.systick();
                systick.is_enabled() && !systick.uses_processor_clock()
            };
            let mut slice = 0;
            while self.now < target && slice < SLICE {
                let pc = self.pc();
                self.clock
                    .pc
                    .store(pc, std::sync::atomic::Ordering::Relaxed);
                if pc == self.look_pc && self.busy_waiting() {
                    let waited = self.wait(target);
                    self.waited += waited;
                    break;
                }
                if !self.hosted.is_empty() && self.hosted_call(pc) {
                    slice += 1;
                    continue;
                }
                if self.fast {
                    let ran = self.run_fast(target, SLICE - slice, systick_external);
                    if ran > 0 {
                        slice += ran as u32;
                        continue;
                    }
                }
                match self.cpu.step() {
                    Ok(CpuExit::Wfi | CpuExit::Wfe) => {
                        if self.masked_interrupt_pending() {
                            self.cpu.wake();
                        } else {
                            self.sleep(target);
                            break;
                        }
                    }
                    Ok(CpuExit::Breakpoint(imm)) => return Some(Event::Breakpoint { pc, imm }),
                    Ok(_) => {}
                    Err(e) => {
                        return Some(Event::Fault {
                            pc,
                            message: e.to_string(),
                        });
                    }
                }
                self.now += self.ps_per_cycle;
                self.instructions += 1;
                slice += 1;
                if systick_external {
                    self.count_systick(1, false);
                }
                self.clock
                    .now
                    .store(self.now, std::sync::atomic::Ordering::Relaxed);
            }
            self.clock
                .now
                .store(self.now, std::sync::atomic::Ordering::Relaxed);
            self.service();
            if self.skip_busy_waits {
                self.take_look();
            }
            if self.cpu.scb_mut().take_reset_request() {
                return Some(Event::SystemReset { pc: self.pc() });
            }
            if self.periph().iwdg.expired {
                return Some(Event::WatchdogReset { pc: self.pc() });
            }
        }
        None
    }

    /// Runs the instructions the core's fast loop can run (see
    /// [`Stm32h7::set_fast`]) until `target` or `slice` instructions, or
    /// SysTick's interrupt; returns how many ran.
    fn run_fast(&mut self, target: u64, slice: u32, systick_external: bool) -> u64 {
        let mut budget = target
            .saturating_sub(self.now)
            .div_ceil(self.ps_per_cycle)
            .min(u64::from(slice));
        if systick_external && let Some(systick) = self.systick_interrupt_in() {
            budget = budget.min(systick.max(1));
        }
        // the places the loop looks at: a busy wait's, the host functions'
        let mut stops = [0u32; 8];
        let mut count = 0;
        let places = (self.look_pc != u32::MAX)
            .then_some(self.look_pc)
            .into_iter()
            .chain(self.measuring.as_ref().map(|m| m.ret))
            .chain(self.hosted.iter().filter(|h| !h.off).map(|h| h.entry));
        for place in places.take(stops.len()) {
            stops[count] = place;
            count += 1;
        }
        self.cpu.set_fast_stops(&stops[..count]);
        let ran = self.cpu.run_fast(budget);
        if ran > 0 {
            self.now += ran * self.ps_per_cycle;
            self.instructions += ran;
            if systick_external {
                self.count_systick(ran, false);
            }
            self.clock
                .now
                .store(self.now, std::sync::atomic::Ordering::Relaxed);
        }
        ran
    }

    /// Runs the instructions in the core's fast loop where it can (`on`):
    /// the same instructions in the same virtual time as one by one, with
    /// less work for each; an instruction reaching a peripheral, faulting,
    /// or changing what interrupts the core runs one by one. Off by default.
    pub fn set_fast(&mut self, on: bool) {
        self.fast = on;
    }

    /// Counts `cycles` of the CPU clock on SysTick: on its external clock,
    /// and on the CPU clock with `cpu_clock` (the core counts those of the
    /// instructions it runs).
    fn count_systick(&mut self, cycles: u64, cpu_clock: bool) {
        let systick = self.cpu.systick_mut();
        if !systick.is_enabled() {
            return;
        }
        if systick.uses_processor_clock() {
            if cpu_clock {
                systick.tick(cycles);
            }
        } else {
            self.systick_cycles += cycles;
            let counted = self.systick_cycles - self.systick_cycles % SYSTICK_DIVIDER;
            if counted > 0 {
                systick.tick(counted);
                self.systick_cycles -= counted;
            }
        }
    }

    /// CPU cycles until SysTick raises its interrupt, if it is to.
    fn systick_interrupt_in(&self) -> Option<u64> {
        let systick = self.cpu.systick();
        if !systick.is_interrupt_enabled() {
            return None;
        }
        let cycles = systick.cycles_until_tick()?;
        Some(if systick.uses_processor_clock() {
            cycles
        } else {
            cycles.saturating_sub(self.systick_cycles)
        })
    }

    /// The core sleeps until `target` (at least a cycle), or until SysTick's
    /// interrupt if sooner; SysTick counts the cycles slept.
    fn sleep(&mut self, target: u64) {
        let slept = self.wait(target);
        self.asleep += slept;
    }

    /// Time goes to `target` (at least a cycle), or to SysTick's interrupt
    /// if sooner, SysTick counting the cycles; returns the time waited.
    fn wait(&mut self, target: u64) -> u64 {
        let mut cycles = target
            .saturating_sub(self.now)
            .div_ceil(self.ps_per_cycle)
            .max(1);
        if let Some(systick) = self.systick_interrupt_in() {
            cycles = cycles.min(systick.max(1));
        }
        let waited = cycles * self.ps_per_cycle;
        self.now += waited;
        self.count_systick(cycles, true);
        waited
    }

    /// Skips the loops that only wait for an interrupt (`on`): a loop back
    /// at the same PC with the same registers, having written nothing and
    /// read no peripheral, lets time go to the next peripheral event or
    /// SysTick interrupt at once, as WFI does (a `HAL_Delay` polling its
    /// tick count in memory). Off by default.
    pub fn set_skip_busy_waits(&mut self, on: bool) {
        self.skip_busy_waits = on;
        self.look = None;
        self.look_pc = u32::MAX;
    }

    fn registers_now(&self) -> [u32; 22] {
        let r = self.cpu.export_regs();
        let mut registers = [0; 22];
        registers[..13].copy_from_slice(&r.r);
        registers[13..].copy_from_slice(&[
            r.msp,
            r.psp,
            r.lr,
            r.xpsr,
            r.control,
            r.primask,
            r.faultmask,
            r.basepri,
            r.fpscr,
        ]);
        registers
    }

    /// The bus's counts of writes and of peripheral reads.
    fn counts(&self) -> (u64, u64) {
        let count = |c: &std::sync::atomic::AtomicU64| c.load(std::sync::atomic::Ordering::Relaxed);
        (
            count(&self.clock.writes),
            count(&self.clock.peripheral_reads),
        )
    }

    fn take_look(&mut self) {
        let (writes, peripheral_reads) = self.counts();
        let pc = self.pc();
        self.look_pc = pc;
        self.look = Some(Look {
            pc,
            writes,
            peripheral_reads,
            registers: None,
        });
        self.look_instructions = self.instructions;
    }

    /// Back at the PC of the last look: whether the core is in a loop that
    /// only waits; else the look is taken again here.
    fn busy_waiting(&mut self) -> bool {
        let (writes, peripheral_reads) = self.counts();
        let pc = self.pc();
        let quiet = self.instructions > self.look_instructions
            && self.look.as_ref().is_some_and(|look| {
                (look.pc, look.writes, look.peripheral_reads) == (pc, writes, peripheral_reads)
            });
        if !quiet {
            self.take_look();
            return false;
        }
        // nothing written nor read since: the registers decide, taken now if
        // not yet (the next pass compares them)
        let registers = self.registers_now();
        let instructions = self.instructions;
        let look = self.look.as_mut().expect("a look");
        if look.registers == Some(registers) {
            return true;
        }
        look.registers = Some(registers);
        self.look_instructions = instructions;
        false
    }

    /// Whether an interrupt waits that would preempt but for PRIMASK, which
    /// wakes the core from WFI or WFE without being taken (the core wakes
    /// by itself for those it takes).
    fn masked_interrupt_pending(&self) -> bool {
        let (nvic, scb) = (self.cpu.nvic(), self.cpu.scb());
        let systick = self.cpu.systick().is_pending() || scb.is_systick_pending();
        let pendsv = scb.is_pendsv_pending();
        if !systick && !pendsv && !nvic.any_pending_enabled() {
            return false;
        }
        let regs = self.cpu.export_regs();
        if regs.primask & 1 == 0 {
            return false;
        }
        let group = |priority: i32| {
            if priority < 0 {
                priority
            } else {
                priority - priority % (2 << scb.priority_group())
            }
        };
        // the execution priority without PRIMASK: the running handler's (the
        // highest of the active exceptions), BASEPRI, FAULTMASK
        let mut current = 256;
        let handler = (regs.xpsr & 0x1FF) as u16;
        if handler != 0 {
            current = group(i32::from(nvic.get_exception_priority(handler)));
        }
        if regs.basepri & 0xFF != 0 {
            current = current.min(group((regs.basepri & 0xFF) as i32));
        }
        if regs.faultmask & 1 != 0 {
            current = current.min(-1);
        }
        let preempts =
            |exception: u16| group(i32::from(nvic.get_exception_priority(exception))) < current;
        (systick && preempts(15))
            || (pendsv && preempts(14))
            || nvic.pending_enabled().any(|irq| preempts(irq + 16))
    }

    /// Advances the peripherals, runs the DMA, raises the interrupts.
    fn service(&mut self) {
        let periph = self.periph.clone();
        let (cpu_hz, job) = {
            let mut p = periph.lock().unwrap_or_else(|e| e.into_inner());
            self.next_event = p.update(self.now);
            (p.cpu_clock(), p.eth.dma_job())
        };
        self.ps_per_cycle = (PS_PER_S / cpu_hz.max(1)).max(1);
        if let Some(job) = job {
            let done = eth_dma(self.cpu.memory_mut(), job);
            for &(address, len) in &done.written {
                self.cpu.note_write(address, len);
            }
            self.periph().eth.dma_done(done);
        }
        let generation = self.periph().flash.generation;
        if generation != self.flash_generation_seen {
            // erased or programmed: what the core decoded there is old
            self.flash_generation_seen = generation;
            self.cpu.forget_decoded();
        }
        self.run_idma();
        if self.run_dma() {
            // what the DMA wrote may have started something
            let next = self.periph().update(self.now);
            self.next_event = next;
        }
        let mut lines = std::mem::take(&mut self.irq_lines);
        self.periph().irq_lines_into(&mut lines);
        let nvic = self.cpu.nvic_mut();
        for &irq in &lines {
            if !nvic.is_pending(irq) && !nvic.is_active(irq) {
                nvic.set_pending(irq);
            }
        }
        self.irq_lines = lines;
    }

    /// Moves the data of the SDMMCs' IDMA between their cards and memory.
    fn run_idma(&mut self) {
        for index in 0..2 {
            let Some(job) = self.periph().sdmmcs[index].idma_job() else {
                continue;
            };
            let read = match job {
                IdmaJob::ToMemory { address, data } => {
                    let _ = self.cpu.memory_mut().write(u64::from(address), &data);
                    self.cpu.note_write(address, data.len() as u32);
                    None
                }
                IdmaJob::FromMemory { address, len } => {
                    let mut data = vec![0; len];
                    self.cpu
                        .memory()
                        .read(u64::from(address), &mut data)
                        .ok()
                        .map(|()| data)
                }
            };
            self.periph().sdmmcs[index].idma_done(read);
        }
    }

    /// Moves the data items the DMA streams can move now, through the bus;
    /// whether any moved.
    fn run_dma(&mut self) -> bool {
        let mut moved = false;
        for _ in 0..DMA_ITEMS {
            let Some(item) = self.periph().dma_next() else {
                break;
            };
            let mut buf = [0u8; 4];
            let data = &mut buf[..item.size];
            let ok = self.cpu.memory().read(u64::from(item.source), data).is_ok()
                && self
                    .cpu
                    .memory_mut()
                    .write(u64::from(item.destination), data)
                    .is_ok();
            self.cpu.note_write(item.destination, item.size as u32);
            self.periph().dma_moved(item, ok);
            moved = true;
        }
        moved
    }

    /// The LTDC's picture, composed from the frame buffers in memory; `None`
    /// while the LTDC is off.
    pub fn ltdc_frame(&self) -> Option<Frame> {
        let composition = self.periph().ltdc.composition()?;
        let memory = self.cpu.memory();
        Some(composition.compose(&mut |address, buf| memory.read(u64::from(address), buf).is_ok()))
    }

    /// The bytes waiting in RTT up buffer `channel` of the control block at
    /// `control_block`, which are then consumed.
    pub fn rtt_read(&mut self, control_block: u32, channel: u32) -> Vec<u8> {
        // Control block: id[16], max_up, max_down, then up buffers of 24
        // bytes: name, buffer, size, write offset, read offset, flags.
        let Some(max_up) = self.read_u32(control_block + 16) else {
            return Vec::new();
        };
        if channel >= max_up {
            return Vec::new();
        }
        let desc = control_block + 24 + 24 * channel;
        let field = |m: &Self, i: u32| m.read_u32(desc + 4 * i).unwrap_or(0);
        let (buf, size, wr, rd) = (
            field(self, 1),
            field(self, 2),
            field(self, 3),
            field(self, 4),
        );
        if size == 0 || wr >= size || rd >= size || wr == rd {
            return Vec::new();
        }
        let out = if wr > rd {
            self.read_bytes(buf + rd, (wr - rd) as usize)
                .unwrap_or_default()
        } else {
            let mut out = self
                .read_bytes(buf + rd, (size - rd) as usize)
                .unwrap_or_default();
            out.extend(self.read_bytes(buf, wr as usize).unwrap_or_default());
            out
        };
        self.write_u32(desc + 16, wr);
        out
    }
}

/// Moves frames between the descriptor rings in memory and the MAC.
fn eth_dma(memory: &mut dyn ArmMemory, job: DmaJob) -> DmaDone {
    const OWN: u32 = 1 << 31;
    const FD: u32 = 1 << 29;
    const LD: u32 = 1 << 28;
    const TDES2_IOC: u32 = 1 << 31;
    const RDES3_IOC: u32 = 1 << 30;
    let word = |m: &dyn ArmMemory, a: u32| {
        let mut b = [0u8; 4];
        m.read(u64::from(a), &mut b)
            .ok()
            .map(|()| u32::from_le_bytes(b))
    };
    let mut done = DmaDone::default();

    if let Some((list, entries, mut next)) = job.tx {
        let mut frame = Vec::new();
        // the checksum insertion the frame's first descriptor asks
        let mut cic = 0;
        for _ in 0..entries {
            let desc = list + 16 * next;
            let Some(tdes3) = word(memory, desc + 12) else {
                break;
            };
            if tdes3 & OWN == 0 {
                break;
            }
            let (buf, tdes2) = (
                word(memory, desc).unwrap_or(0),
                word(memory, desc + 8).unwrap_or(0),
            );
            let mut bytes = vec![0; (tdes2 & 0x3FFF) as usize];
            if memory.read(u64::from(buf), &mut bytes).is_err() {
                break;
            }
            if tdes3 & FD != 0 {
                frame.clear();
                cic = (tdes3 >> 16) & 3;
            }
            frame.extend_from_slice(&bytes);
            if tdes3 & LD != 0 {
                crate::devices::eth::insert_checksums(&mut frame, cic);
                done.sent.push(std::mem::take(&mut frame));
            }
            let _ = memory.write(u64::from(desc + 12), &(tdes3 & (FD | LD)).to_le_bytes());
            if tdes2 & TDES2_IOC != 0 {
                done.status |= TI;
            }
            next = (next + 1) % entries;
        }
        done.tx_next = Some(next);
    }

    if let Some((list, entries, mut next, buffer_size)) = job.rx {
        let mut frames = job.frames.into_iter();
        while let Some(frame) = frames.next() {
            let desc = list + 16 * next;
            let rdes3 = word(memory, desc + 12).unwrap_or(0);
            if rdes3 & OWN == 0 {
                // suspended until the firmware gives a descriptor back
                done.waiting.push(frame);
                done.waiting.extend(frames);
                break;
            }
            let mut bytes = frame;
            let check = fcs(&bytes);
            bytes.extend_from_slice(&check);
            bytes.truncate(buffer_size as usize);
            let buf = word(memory, desc).unwrap_or(0);
            if memory.write(u64::from(buf), &bytes).is_err() {
                done.dropped += 1;
                continue;
            }
            done.written.push((buf, bytes.len() as u32));
            let _ = memory.write(u64::from(desc + 4), &0u32.to_le_bytes());
            let _ = memory.write(u64::from(desc + 8), &0u32.to_le_bytes());
            let status = FD | LD | (bytes.len() as u32 & 0x7FFF);
            let _ = memory.write(u64::from(desc + 12), &status.to_le_bytes());
            if rdes3 & RDES3_IOC != 0 {
                done.status |= RI;
            }
            done.received += 1;
            next = (next + 1) % entries;
        }
        done.rx_next = Some(next);
    }
    done
}

#[cfg(test)]
mod tests {
    use rax::isa::arm::common::memory::FlatMemory;

    use super::*;
    use crate::devices::eth::{Eth, RBU, RI};

    const RAM: u32 = 0x2400_0000;
    const RING: u32 = RAM;
    const BUFFERS: u32 = RAM + 0x1000;
    /// RDES3 of a descriptor given to the DMA: OWN, IOC, BUF1V.
    const READY: u32 = (1 << 31) | (1 << 30) | (1 << 24);

    fn give(memory: &mut FlatMemory, i: u32) {
        let desc = u64::from(RING + 16 * i);
        memory
            .write(desc, &(BUFFERS + 0x800 * i).to_le_bytes())
            .unwrap();
        memory.write(desc + 12, &READY.to_le_bytes()).unwrap();
    }

    fn owned_by_dma(memory: &FlatMemory, i: u32) -> bool {
        let mut b = [0; 4];
        memory.read(u64::from(RING + 16 * i + 12), &mut b).unwrap();
        u32::from_le_bytes(b) & (1 << 31) != 0
    }

    /// A MAC receiving into a ring of `n` descriptors, its interrupts enabled.
    fn receiving(n: u32) -> Eth {
        let mut eth = Eth::new();
        eth.write(0x0000, 4, 1); // MACCR.RE
        eth.write(0x111C, 4, RING); // DMACRXDLAR
        eth.write(0x1130, 4, n - 1); // DMACRXRLR
        eth.write(0x1134, 4, (1 << 15) | (1 << 14) | RBU | RI); // DMACIER
        eth.write(0x1108, 4, (1536 << 1) | 1); // DMACRXCR: buffer size, start
        eth
    }

    fn service(eth: &mut Eth, memory: &mut FlatMemory) {
        if let Some(job) = eth.dma_job() {
            let done = eth_dma(memory, job);
            eth.dma_done(done);
        }
    }

    /// An ELF with `image` loaded at `at`.
    fn elf(at: u32, image: &[u8]) -> Vec<u8> {
        let mut f = vec![0u8; 84];
        f[..7].copy_from_slice(b"\x7fELF\x01\x01\x01");
        let put16 =
            |f: &mut Vec<u8>, o: usize, v: u16| f[o..o + 2].copy_from_slice(&v.to_le_bytes());
        let put32 =
            |f: &mut Vec<u8>, o: usize, v: u32| f[o..o + 4].copy_from_slice(&v.to_le_bytes());
        put16(&mut f, 16, 2); // ET_EXEC
        put16(&mut f, 18, 40); // EM_ARM
        put32(&mut f, 20, 1);
        put32(&mut f, 24, at + 9);
        put32(&mut f, 28, 52); // the program headers
        put16(&mut f, 40, 52);
        put16(&mut f, 42, 32);
        put16(&mut f, 44, 1);
        put16(&mut f, 46, 40);
        put32(&mut f, 52, 1); // PT_LOAD
        put32(&mut f, 56, 84);
        put32(&mut f, 60, at);
        put32(&mut f, 64, at);
        put32(&mut f, 68, image.len() as u32);
        put32(&mut f, 72, image.len() as u32);
        put32(&mut f, 76, 5);
        put32(&mut f, 80, 4);
        f.extend_from_slice(image);
        f
    }

    const COUNTER: u32 = 0x2400_0000;
    /// The function the program calls: `ldr r2, [r0]; adds r2, #1; str r2, [r0]; bx lr`.
    const INCREMENT: u32 = 0x0800_0020;

    /// A chip whose program calls [`INCREMENT`] on the word at [`COUNTER`]
    /// five times, then stops at a BKPT.
    fn counting_chip() -> Stm32h7 {
        let mut image = Vec::new();
        image.extend_from_slice(&0x2402_0000u32.to_le_bytes()); // initial SP
        image.extend_from_slice(&0x0800_0009u32.to_le_bytes()); // reset
        let code: [u16; 16] = [
            0x2024, 0x0600, // movs r0, #0x24; lsls r0, r0, #24: COUNTER
            0x2308, 0x061B,
            0x3321, // movs r3, #8; lsls r3, r3, #24; adds r3, #0x21: INCREMENT | 1
            0x4798, 0x4798, 0x4798, 0x4798, 0x4798, // blx r3, five times
            0xBE00, 0xBF00, // bkpt #0; nop
            0x6802, 0x3201, 0x6002, 0x4770, // INCREMENT
        ];
        for half in code {
            image.extend_from_slice(&half.to_le_bytes());
        }
        let config = Config {
            hse_hz: 25_000_000,
            uid: [0; 12],
            external_ram: Vec::new(),
            qspi_flash: Vec::new(),
            qspi_dual: false,
            boot_address: 0x0800_0000,
            seed: 1,
        };
        Stm32h7::new(config, &elf(0x0800_0000, &image)).unwrap()
    }

    fn config() -> Config {
        Config {
            hse_hz: 25_000_000,
            uid: [0; 12],
            external_ram: Vec::new(),
            qspi_flash: Vec::new(),
            qspi_dual: false,
            boot_address: 0x0800_0000,
            seed: 1,
        }
    }

    /// MOVW and MOVT of `value` into `rd`.
    fn mov32(code: &mut Vec<u16>, rd: u16, value: u32) {
        for (op, imm) in [(0xF240u16, value as u16), (0xF2C0, (value >> 16) as u16)] {
            code.push(op | ((imm >> 1) & 0x400) | (imm >> 12));
            code.push((((imm >> 8) & 7) << 12) | (rd << 8) | (imm & 0xFF));
        }
    }

    const WFI: u16 = 0xBF30;
    const CPSID_I: u16 = 0xB672;
    const CPSIE_I: u16 = 0xB662;
    const SPIN: u16 = 0xE7FE; // b .
    const BX_LR: u16 = 0x4770;
    const MARK: u32 = 0x2400_0004;
    /// The breakpoint of the faults' handler.
    const FAULTED: u32 = 0xEE;

    /// A flash image: the vector table (the initial SP, `main` at reset,
    /// `systick` for SysTick, a BKPT for the others), then the code.
    fn program(main: &[u16], systick: &[u16]) -> Vec<u8> {
        let base = 0x0800_0040u32;
        let handler = base + 2 * main.len() as u32;
        let fault = handler + 2 * systick.len() as u32;
        let mut vectors = [fault | 1; 16];
        vectors[0] = 0x2402_0000;
        vectors[1] = base | 1;
        vectors[15] = handler | 1;
        let mut image: Vec<u8> = vectors.iter().flat_map(|v| v.to_le_bytes()).collect();
        let fault_handler = [0xBE00 | FAULTED as u16, SPIN];
        for half in main.iter().chain(systick).chain(&fault_handler) {
            image.extend_from_slice(&half.to_le_bytes());
        }
        image
    }

    /// SysTick's handler: counts its interrupts at [`COUNTER`].
    fn count_ticks() -> Vec<u16> {
        let mut code = Vec::new();
        mov32(&mut code, 0, COUNTER);
        code.extend([0x6801, 0x3101, 0x6001, BX_LR]); // ldr r1, [r0]; adds r1, #1; str r1, [r0]
        code
    }

    /// Starts SysTick: its interrupt every `period` counts, with `csr`.
    fn start_systick(code: &mut Vec<u16>, period: u32, csr: u16) {
        mov32(code, 0, 0xE000_E010);
        mov32(code, 1, period - 1);
        code.extend([0x6041, 0x2100, 0x6081]); // str r1, [r0, #4]; movs r1, #0; str r1, [r0, #8]
        code.extend([0x2100 | csr, 0x6001]); // movs r1, #csr; str r1, [r0]
    }

    fn chip_running(image: &[u8]) -> Stm32h7 {
        Stm32h7::with_images(
            config(),
            &[Image::Raw {
                address: FLASH_BASE,
                bytes: image,
            }],
        )
        .unwrap()
    }

    /// The SysTick interrupts in 1 ms of a program waiting for them, asleep
    /// (WFI) or not, on the CPU clock (64 MHz from the HSI after reset) or
    /// on an eighth of it.
    fn ticks_in_a_millisecond(csr: u16, asleep: bool) -> u32 {
        let mut main = Vec::new();
        start_systick(&mut main, 1000, csr);
        main.extend(if asleep { [WFI, 0xE7FD] } else { [SPIN, SPIN] });
        let mut chip = chip_running(&program(&main, &count_ticks()));
        assert!(chip.run_for(PS_PER_S / 1000).is_none());
        counter(&chip)
    }

    #[test]
    fn systick_counts_while_the_core_sleeps() {
        assert!((63..=64).contains(&ticks_in_a_millisecond(7, true)));
        assert!((63..=64).contains(&ticks_in_a_millisecond(7, false)));
        // the external clock: the CPU clock divided by 8
        assert!((7..=8).contains(&ticks_in_a_millisecond(3, true)));
        assert!((7..=8).contains(&ticks_in_a_millisecond(3, false)));
    }

    /// A program waiting for 50 SysTick interrupts of 1 ms by polling their
    /// count in memory, then stopping at a BKPT: (virtual time, instructions
    /// run).
    fn delay_50_ms(skip: bool) -> (u64, u64) {
        let mut main = Vec::new();
        start_systick(&mut main, 64_000, 7);
        mov32(&mut main, 0, COUNTER);
        // ldr r1, [r0]; cmp r1, #50; bne .-4; bkpt #2
        main.extend([0x6801, 0x2932, 0xD1FC, 0xBE02]);
        let mut chip = chip_running(&program(&main, &count_ticks()));
        chip.set_skip_busy_waits(skip);
        let event = chip.run_for(PS_PER_S);
        assert!(
            matches!(event, Some(Event::Breakpoint { imm: 2, .. })),
            "{event:?}"
        );
        assert_eq!(counter(&chip), 50);
        (chip.now(), chip.instructions)
    }

    /// The time, instructions and registers after `run` drives `chip`.
    fn outcome(mut chip: Stm32h7, run: impl Fn(&mut Stm32h7)) -> (u64, u64, [u32; 16], u32) {
        run(&mut chip);
        (
            chip.now(),
            chip.instructions,
            chip.registers(),
            counter(&chip),
        )
    }

    #[test]
    fn the_fast_loop_gives_the_same_runs() {
        let both = |make: &dyn Fn() -> Stm32h7, run: &dyn Fn(&mut Stm32h7)| {
            let reference = outcome(make(), run);
            let mut fast = make();
            fast.set_fast(true);
            assert_eq!(outcome(fast, run), reference);
        };
        // SysTick's interrupts while the core runs, on both of its clocks
        for csr in [7, 3] {
            let make = || {
                let mut main = Vec::new();
                start_systick(&mut main, 1000, csr);
                main.extend([SPIN, SPIN]);
                chip_running(&program(&main, &count_ticks()))
            };
            both(&make, &|chip| {
                chip.run_for(PS_PER_S / 1000);
            });
        }
        // a busy wait, skipped or not
        for skip in [false, true] {
            let make = move || {
                let mut main = Vec::new();
                start_systick(&mut main, 64_000, 7);
                mov32(&mut main, 0, COUNTER);
                main.extend([0x6801, 0x2932, 0xD1FC, 0xBE02]);
                let mut chip = chip_running(&program(&main, &count_ticks()));
                chip.set_skip_busy_waits(skip);
                chip
            };
            both(&make, &|chip| {
                chip.run_for(PS_PER_S);
            });
        }
        // a host function measured, then run on the host
        let make = || {
            let mut chip = counting_chip();
            chip.host_function(
                INCREMENT | 1,
                "increment",
                Box::new(Increment {
                    step: 1,
                    expected: 0,
                }),
            );
            chip
        };
        both(&make, &|chip| {
            chip.run_for(PS_PER_S);
        });
    }

    #[test]
    fn a_busy_wait_is_skipped_to_the_next_interrupt() {
        let (time, instructions) = delay_50_ms(false);
        let (skipped_time, skipped_instructions) = delay_50_ms(true);
        let ms = PS_PER_S / 1000;
        assert!((50 * ms..51 * ms).contains(&time));
        assert!(
            time.abs_diff(skipped_time) < ms / 100,
            "{time} {skipped_time}"
        );
        assert!(instructions > 1_000_000);
        assert!(skipped_instructions < 2_000, "{skipped_instructions}");
    }

    #[test]
    fn an_interrupt_masked_by_primask_wakes_the_core_without_being_taken() {
        let mut main = vec![CPSID_I];
        start_systick(&mut main, 1000, 7);
        main.push(WFI);
        // MARK = the interrupts taken at the wake + 100
        mov32(&mut main, 0, COUNTER);
        mov32(&mut main, 2, MARK);
        main.extend([0x6801, 0x3164, 0x6011]); // ldr r1, [r0]; adds r1, #100; str r1, [r2]
        main.extend([CPSIE_I, SPIN]);
        let mut chip = chip_running(&program(&main, &count_ticks()));
        assert!(chip.run_for(PS_PER_S / 1000).is_none());
        assert_eq!(chip.read_u32(MARK), Some(100));
        assert!(counter(&chip) > 0, "taken once PRIMASK is cleared");
    }

    #[test]
    fn a_system_reset_keeps_the_memories() {
        // counts its boots at COUNTER, then requests a system reset
        let mut main = Vec::new();
        mov32(&mut main, 0, COUNTER);
        main.extend([0x6801, 0x3101, 0x6001]);
        mov32(&mut main, 0, 0xE000_ED0C);
        mov32(&mut main, 1, 0x05FA_0004);
        main.extend([0x6001, SPIN]);
        let mut chip = chip_running(&program(&main, &[]));
        chip.write_u32(0x5802_0014, 0x00FF); // GPIOA ODR
        assert!(matches!(
            chip.run_for(PS_PER_S),
            Some(Event::SystemReset { .. })
        ));
        assert_eq!(counter(&chip), 1);
        chip.periph().gpio[0].input = 0x8000;
        chip.system_reset(crate::devices::rcc::RESET_SOFTWARE);
        {
            let p = chip.periph();
            assert_eq!(p.gpio[0].odr, 0, "the peripherals are reset");
            assert_eq!(p.gpio[0].input, 0x8000, "the board's levels are kept");
            let flags = crate::devices::rcc::RESET_POWER_ON | crate::devices::rcc::RESET_SOFTWARE;
            assert_eq!(p.rcc.reset_flags(), flags);
        }
        assert!(matches!(
            chip.run_for(PS_PER_S),
            Some(Event::SystemReset { .. })
        ));
        assert_eq!(counter(&chip), 2);
    }

    #[test]
    fn images_are_loaded_in_the_flash() {
        let image = program(&[SPIN], &[]);
        let mut chip = chip_running(&image);
        assert_eq!(chip.flash()[..image.len()], image[..]);
        assert!(chip.load(FLASH_BASE + 0x4_0000, b"firmware"));
        assert_eq!(&chip.flash()[0x4_0000..0x4_0008], b"firmware");
        assert!(chip.load(0x2400_1000, b"ram"));
        assert!(
            !chip.load(0x5802_0014, &[1, 0, 0, 0]),
            "not the peripherals"
        );
        assert_eq!(chip.periph().gpio[0].odr, 0);
        // the firmware's writes do not program the flash
        chip.write_u32(FLASH_BASE + 0x4_0000, 0);
        assert_eq!(&chip.flash()[0x4_0000..0x4_0008], b"firmware");
    }

    #[test]
    fn the_firmware_programs_and_erases_the_flash() {
        const FLASH: u32 = 0x5200_2000;
        const SECTOR: u32 = 0x081E_0000; // bank 2, sector 7
        let mut chip = chip_running(&program(&[SPIN], &[]));
        chip.write_u32(FLASH + 0x104, 0x4567_0123); // KEYR2
        chip.write_u32(FLASH + 0x104, 0xCDEF_89AB);
        chip.write_u32(FLASH + 0x10C, 0x32); // CR2: PG, PSIZE 64 bits
        for i in 0..8 {
            chip.write_u32(SECTOR + 4 * i, 0x100 + i);
        }
        assert_eq!(chip.read_u32(SECTOR + 4), Some(0x101));
        assert_eq!(chip.flash_generation(), 1);
        let sr2 = |chip: &Stm32h7| chip.read_u32(FLASH + 0x110).unwrap();
        assert_eq!(sr2(&chip), 0b101, "QW and BSY");
        assert!(chip.run_for(PS_PER_S / 10_000).is_none()); // 100 us
        assert_eq!(sr2(&chip), 1 << 16, "EOP");
        // sector 7 erased
        chip.write_u32(FLASH + 0x10C, (7 << 8) | 0x34);
        chip.write_u32(FLASH + 0x10C, (7 << 8) | 0x34 | 0x80);
        assert_eq!(chip.read_u32(SECTOR + 4), Some(u32::MAX));
        assert_eq!(chip.flash_generation(), 2);
        assert_eq!(chip.flash()[0x1E_0000..0x1E_0004], [0xFF; 4]);
    }

    /// Keeps the bytes an SPI sends.
    struct Display(Arc<Mutex<Vec<u8>>>);

    impl crate::devices::spi::SpiDevice for Display {
        fn transfer(&mut self, word: u32, _bits: u8) -> u32 {
            self.0.lock().unwrap().push(word as u8);
            0
        }
    }

    #[test]
    fn the_dma_feeds_an_spi() {
        const SPI1: u32 = 0x4001_3000;
        const STREAM5: u32 = 0x4002_0400 + 0x10 + 5 * 0x18; // DMA2
        const DATA: u32 = 0x2400_1000;
        let mut chip = chip_running(&program(&[SPIN], &[]));
        let seen = Arc::new(Mutex::new(Vec::new()));
        chip.periph().spi(1).device = Some(Box::new(Display(seen.clone())));
        let data: Vec<u8> = (0..64).collect();
        assert!(chip.load(DATA, &data));
        chip.write_u32(0x4002_0800 + 4 * 13, 38); // DMAMUX1 channel 13: SPI1 TX
        chip.write_u32(STREAM5 + 0x04, 64);
        chip.write_u32(STREAM5 + 0x08, SPI1 + 0x20);
        chip.write_u32(STREAM5 + 0x0C, DATA);
        chip.write_u32(STREAM5, (1 << 6) | (1 << 10) | (1 << 4) | 1); // M2P, MINC, TCIE, EN
        chip.write_u32(SPI1 + 0x08, (1 << 15) | 7); // CFG1: TXDMAEN, 8 bits
        chip.write_u32(SPI1 + 0x0C, (1 << 22) | (1 << 17)); // CFG2: master, simplex TX
        chip.write_u32(SPI1 + 0x04, 64); // TSIZE
        chip.write_u32(SPI1, 1);
        chip.write_u32(SPI1, 1 | (1 << 9)); // CSTART
        assert!(chip.run_for(PS_PER_S / 1_000_000).is_none());
        assert_eq!(*seen.lock().unwrap(), data);
        assert_eq!(
            chip.read_u32(SPI1 + 0x14).unwrap() & (1 << 3),
            1 << 3,
            "EOT"
        );
        assert_eq!(
            chip.read_u32(0x4002_0404).unwrap() >> 6,
            0b11_0000,
            "TCIF5, HTIF5"
        );
        assert!(chip.cpu().nvic().is_pending(68), "DMA2_Stream5");
    }

    fn counter(chip: &Stm32h7) -> u32 {
        chip.read_u32(COUNTER).unwrap()
    }

    /// [`INCREMENT`] on the host, adding `step`.
    struct Increment {
        step: u32,
        expected: u32,
    }

    impl HostFunction for Increment {
        fn run(&mut self, cpu: &mut CortexMCpu) {
            let at = u64::from(cpu.get_gpr(0) as u32);
            let mut word = [0; 4];
            cpu.memory().read(at, &mut word).unwrap();
            let value = u32::from_le_bytes(word) + self.step;
            cpu.memory_mut().write(at, &value.to_le_bytes()).unwrap();
        }

        fn expect(&mut self, cpu: &CortexMCpu) {
            let mut word = [0; 4];
            cpu.memory()
                .read(u64::from(cpu.get_gpr(0) as u32), &mut word)
                .unwrap();
            self.expected = u32::from_le_bytes(word) + self.step;
        }

        fn matches(&mut self, cpu: &CortexMCpu) -> bool {
            let mut word = [0; 4];
            cpu.memory()
                .read(u64::from(cpu.get_gpr(0) as u32), &mut word)
                .unwrap();
            u32::from_le_bytes(word) == self.expected
        }
    }

    fn run_to_breakpoint(chip: &mut Stm32h7) {
        assert!(matches!(
            chip.run_for(PS_PER_S),
            Some(Event::Breakpoint { .. })
        ));
    }

    #[test]
    fn a_host_function_takes_the_cycles_the_core_took() {
        let mut core = counting_chip();
        run_to_breakpoint(&mut core);
        let mut hosted = counting_chip();
        hosted.host_function(
            INCREMENT | 1,
            "increment",
            Box::new(Increment {
                step: 1,
                expected: 0,
            }),
        );
        run_to_breakpoint(&mut hosted);
        assert_eq!((counter(&core), counter(&hosted)), (5, 5));
        // the last two calls on the host, four cycles each as measured
        assert_eq!(
            hosted.host_functions(),
            vec![("increment".to_string(), 2, Some(4))]
        );
        assert_eq!(hosted.instructions, core.instructions);
        assert_eq!(hosted.now(), core.now());
    }

    #[test]
    fn a_host_function_with_other_results_is_left_to_the_core() {
        let mut chip = counting_chip();
        chip.host_function(
            INCREMENT,
            "wrong",
            Box::new(Increment {
                step: 2,
                expected: 0,
            }),
        );
        run_to_breakpoint(&mut chip);
        assert_eq!(counter(&chip), 5);
        assert_eq!(chip.host_functions(), vec![("wrong".to_string(), 0, None)]);
        assert!(
            chip.periph()
                .log
                .iter()
                .any(|l| l.contains("results differ"))
        );
    }

    #[test]
    fn frames_wait_for_a_free_descriptor() {
        let mut memory = FlatMemory::new(u64::from(RAM), 0x4000);
        let mut eth = receiving(2);
        give(&mut memory, 0);
        give(&mut memory, 1);
        eth.incoming.extend((0..5u8).map(|i| vec![i; 60]));

        service(&mut eth, &mut memory);
        assert!(!owned_by_dma(&memory, 0) && !owned_by_dma(&memory, 1));
        assert_eq!(
            eth.incoming.len(),
            3,
            "the frames without a descriptor wait"
        );
        assert_eq!(eth.incoming[0][0], 2, "in order");
        assert_eq!(eth.read(0x1160, 4) & (RI | RBU), RI | RBU);
        assert_eq!(eth.dropped, 0);

        // RBU is raised once per suspension
        eth.write(0x1160, 4, RI | RBU | (1 << 15) | (1 << 14));
        service(&mut eth, &mut memory);
        assert_eq!(eth.read(0x1160, 4), 0);
        assert!(!eth.irq());

        // the firmware gives descriptor 0 back: the next frame goes there
        give(&mut memory, 0);
        service(&mut eth, &mut memory);
        assert!(!owned_by_dma(&memory, 0));
        assert_eq!(eth.incoming.len(), 2);
        let mut first = [0; 1];
        memory.read(u64::from(BUFFERS), &mut first).unwrap();
        assert_eq!(first[0], 2);
        assert_eq!(eth.read(0x1160, 4) & (RI | RBU), RI | RBU);
        assert_eq!(eth.dropped, 0);
    }
}
