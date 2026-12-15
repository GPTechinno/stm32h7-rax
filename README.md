# stm32h7-rax

STM32H7 SoC emulator in Rust. The Cortex-M7 is [rax](https://github.com/Georges760/rax)'s Cortex-M
core (its `feat/cortex-m-blocks` branch, our additions not upstream yet: the Private Peripheral Bus as
memory, the Floating-point Extension (FPv5-D16), the reset value of VTOR, the fast loop), around it the memory map and the peripheral models of the
STM32H747's Cortex-M7 (RM0399). Board emulators build on it: they give it the external memories, the
QSPI flash bytes, the PHY behind MDIO, the panel on the DSI link, the USB devices on the OTG FS port,
the input pin levels, and see the GPIO outputs (told of each change), the internal flash, the
Ethernet frames and the LTDC's picture.

## Building

rax is not on crates.io yet, so this crate takes it from git: a commit of the `feat/cortex-m-blocks`
branch of [Georges760/rax](https://github.com/Georges760/rax), named by its `rev` in `Cargo.toml`,
so that a crate taking this one builds the rax it was tested with. Cargo checks out the whole
repository, its research documents included: about 3.5 GB in `~/.cargo/git`. devenv (stable Rust).

## Use

```rust
let config = stm32h7_rax::Config {
    hse_hz: 25_000_000,
    uid: *b"ECSN-DISCO-1",
    external_ram: vec![(0xD000_0000, 32 << 20)], // SDRAM on FMC bank 2
    qspi_flash: vec![0xFF; 128 << 20],
    qspi_dual: true,
    boot_address: 0x0800_0000,
    seed: 1,
};
let mut chip = stm32h7_rax::Stm32h7::new(config, &elf)?;
let event = chip.run_for(1_000_000_000); // picoseconds: 1 ms
```

`Stm32h7::new` loads the loadable segments of an ELF at their physical addresses (the flash, the
RAMs) and resets the core, which boots from the vector table at the boot address;
`Stm32h7::with_images` loads ELF and raw images (`Image::Elf`, `Image::Raw`) in order. `load` writes
bytes in any memory, the internal flash included, before a reset; `flash` returns the internal flash
and `flash_generation` counts the firmware's programs and erases, for the board to save it. `run_for`
runs in virtual time: one cycle of the core clock, computed from the RCC registers, per instruction;
while the core sleeps (WFI, WFE) time jumps to the next peripheral event or SysTick interrupt. It
stops early with an `Event`: a breakpoint, a fault, a watchdog reset or a system reset requested by
the firmware (AIRCR.SYSRESETREQ), after which the board calls `system_reset` with the reset's flags
(`devices::rcc::RESET_SOFTWARE`, `RESET_IWDG1`, `RESET_PIN`): the peripherals and the core reset, the
memories kept. `periph()` gives the peripherals (GPIO inputs, `set_input` for an input with its EXTI
edge, a `GpioWatcher` told of each output change, the QSPI flash bytes, the Ethernet frames, the
device on the DSI link, `log` and `trace` for the accesses); `ltdc_frame` composes the LTDC's
picture from its frame buffers in memory; `rtt_read` reads a SEGGER RTT up buffer (defmt).

## Model

| Part | Status |
|---|---|
| Memories | flash (2 MB, programmed through its interface or by loading), ITCM, DTCM, AXI SRAM, SRAM1-4, backup SRAM, system memory with the unique ID and the flash size, external RAMs |
| RCC, PWR | registers kept, ready flags following their enables up and down (not kept by a read-modify-write), PLL source and dividers protected while their PLL runs, the clock tree (SYSCLK, CPU, AHB, APB timer clocks, the LTDC's PLL3 R) computed from them; the reset flags (RSR, C1_RSR) of a power-on until the board sets those of another reset, cleared by RMVF |
| GPIO A-K | modes, outputs (ODR, BSRR), alternate functions; inputs from the board (`set_input` for an edge); each change of an output, or a pin becoming one, told to the board's `GpioWatcher` at the write |
| EXTI, SYSCFG | lines 0-15 on the pin of the port SYSCFG_EXTICR selects: rising and falling edges (RTSR1, FTSR1), SWIER1, pending in C1PR1 while unmasked in C1IMR1, the interrupt lines of EXTI0-4, EXTI9_5 and EXTI15_10 |
| FLASH | two banks of 1 MB, eight sectors of 128 KB: the CR1/2 and OPTCR keys (a wrong or second key locks until reset), 256-bit flash words gathered in the write buffer while PG is set (FW pads with ones), sector and bank erases, QW and BSY held for the typical durations by PSIZE (`flash.timing`), EOP and its interrupt, WRPERR, PGSERR, STRBERR, INCERR and CCR; option bytes (`flash.option_bytes`, RDP level 0 by default, kept across resets) changed by OPTSTART from the `_PRG` registers, which ignore writes while OPTCR is locked, and MER |
| USART1-3, UART4/5, USART6, UART7/8 | frames in virtual time at the baud rate of their kernel clock (D2CCIP2R) through PRESC and BRR (OVER8), 7, 8 or 9 data bits; TDR and RDR or the 16-frame FIFOs; each frame sent reaches the board's `UartDevice` at the end of its stop bit, which may answer; frames from the board (`receive`, `receive_at`) arrive one frame time apart; half-duplex (HDSEL) receives what is sent; ORE (OVRDIS), IDLE, the receiver timeout (RTOEN, RTOF), RQR, ICR, TEACK and REACK, the interrupt lines |
| I2C1-4 | master transfers, their bytes at once to the board's `I2cDevice` at SADD (`I2c::attach`; the `i2c-target` crate's `I2cTarget`, so the device models of driver crates attach as they are): START with SADD and RD_WRN (a NACK, or no device there, sets NACKF and a STOP follows), NBYTES from TXDR (TXIS) or into RXDR (RXNE, the last byte before a STOP or a repeated START not acknowledged), then TCR (RELOAD), a STOP (AUTOEND) or TC for a repeated START or a STOP; BUSY, STOPF, ICR, PE's reset, the event interrupt lines |
| SPI1-6 | master transfers, their frames in virtual time at SCK, the kernel clock (D2CCIP1R, D3CCIPR) through MBR, with MSSI idle cycles before a transfer's first frame and MIDI after each, to the board's `SpiDevice` (`transfer_at`: each frame's start and SCK) as they start: CSTART with TSIZE frames of DSIZE + 1 bits in full duplex, simplex or half-duplex (COMM, HDDIR), TXDR and RXDR packing several frames in a wide access, the FIFOs (16 or 8 bytes), a full RX FIFO losing frames with OVR in full duplex (holding the transfer with MASRX, an RX DMA, or when only receiving), TXP, RXP, DXP by FTHLV packets, RXWNE, RXPLVL, TXTF, EOT, TXC, CSUSP and SUSP, IFCR; NSS driven by the SPI (SSOE, SSOM) told to the device; the interrupt lines |
| ADC1-3 | LDORDY (ADVREGEN without DEEPPWD), calibration (ADCAL, ADCALLIN) taking its ADC clock cycles, ADEN and ADRDY, regular sequences (SQR1-4) converted in virtual time at the ADC clock (common CCR: kernel clock of D3CCIPR or HCLK) by sampling time and resolution, single or continuous, ADSTP; the board's `AdcInput` gives each raw value, oversampling (ROVSE, OVSR, OVSS) and LSHIFT make DR; EOC, EOS, OVR (OVRMOD), the DMA request (DMNGT), the interrupt lines; without interrupt or DMA, conversions are counted when the firmware looks |
| SDMMC1, SDMMC2 | the host of the board's `SdCard`: commands with their short, long or CRC-less (R3) responses, CMDSENT, CMDREND, CCRCFAIL, CTIMEOUT; the data path after a command with CMDTRANS or once DTEN is set, by blocks of DBLOCKSIZE, through the IDMA (IDMABASE0, the machine moving the data before DATAEND) or the FIFO (filled by the card's blocks as the firmware reads it, or gathered into blocks for the card), DBCKEND, DATAEND, DPSMACT, DCRCFAIL for a block the card refuses, ICR, MASKR and the interrupt lines |
| DCMI | with ENABLE, CAPTURE takes a frame from the board's `CameraSensor` after a frame time (`dcmi.frame_time`), its bytes packed four to a word in DR for the DMA (FNE), FRAME_RIS and VSYNC_RIS, snapshot (CM) or continuous, ICR, IER and the interrupt line |
| DMA1, DMA2, DMAMUX1 | eight streams each, their request chosen by DMAMUX1 (the SPIs, USARTs and I2Cs ask): NDTR items of PSIZE peripheral to memory, memory to peripheral or memory to memory, PINC, MINC, HTIF, TCIF, circular and double-buffered streams, TEIF for the TCMs, a stream disabled by software setting TCIF, the interrupt lines; the items move between slices of instructions, in no time |
| SysTick | the CPU clock (CLKSOURCE = 1) or the CPU clock divided by 8, counting the cycles the core sleeps; SYST_CALIB 0x3E8 |
| Sleep | WFI and WFE wake on a pending interrupt PRIMASK masks, which is taken once PRIMASK is cleared; with `set_skip_busy_waits`, a loop back at the same PC with the same registers, having written nothing and read no peripheral (a `HAL_Delay` polling its tick count), lets time go to the next event or SysTick interrupt as WFI does (`waited` counts that time) |
| TIM1-8, 12-17 | up-counting from the kernel clock and prescaler, update and compare flags, one interrupt line each (TIM1 and TIM8 without); `Peripherals::timer` with PSC, ARR, the CCRs, CEN, the outputs' enables (CCER) and a PWM duty cycle for the board |
| RNG | always ready, xorshift words |
| IWDG1 | the watchdog's counter on the 32 kHz LSI through its prescaler, reloads, window, unlock key; when it runs out (or a reload comes outside the window) `run_for` stops with `Event::WatchdogReset`, for the board to restart the chip |
| FMC | registers kept, SDRAM controller never busy, commands recorded |
| QUADSPI | indirect, memory-mapped and auto-polling modes; a serial NOR flash with the MT25Q commands (single or two chips in dual-flash mode), reporting programs without write enable, bits set back to 1, page wraps |
| ETH | MAC registers, MDIO to the board's PHY, DMA with the normal descriptors (buffer 1), the checksums a TX descriptor asks the MAC to insert (CIC: the IPv4 header, TCP, UDP and ICMP over IPv4 and IPv6), the FCS appended to received frames |
| USB2 OTG FS | host mode at full speed, as software drives it in slave mode, with the board's `UsbBus` on the root port (a device, or a hub and its devices): port connection, reset and enable (HPRT), frames and SOF, sixteen channels (control, bulk, interrupt) with HCCHAR, HCTSIZ, HCINT and HAINT; OUT packets from what software writes to a channel's FIFO, IN packets, the end of an IN transfer and an IN channel's halt as entries of the RX FIFO (GRXSTSR/GRXSTSP and the FIFO reads), raising XFRC or CHH once popped; NAKs (a non-periodic channel waits to be re-enabled, a periodic one halts; tried again at the next frame), STALL, no answer (TXERR), the data toggle (DTERR), the interrupt line; a transaction takes the time of its bytes at 12 Mbit/s |
| LTDC | timings, two layers behind their shadow registers (reloaded at once or at the first line after the active area, from the PLL3 R pixel clock), the reload interrupt, the current position; the picture composed from the frame buffers (every pixel format, CLUT, constant and pixel alpha blending over the background) |
| DSI host | wrapper regulator and PLL ready once enabled, the D-PHY in its stop state, generic packets to the board's device on the link (long packets from the payload FIFO, read answers to the payload read FIFO), whether video mode streams the LTDC |
| Others | registers that keep what is written; the first access to each is logged with its PC |
| Fast loop | with `set_fast(true)`, the instructions run in rax's fast loop (`CortexMCpu::run_fast`) where it can: decoded once into a cache, without the work `step` does for each, the same instructions in the same virtual time; an instruction reaching a peripheral or the Private Peripheral Bus, faulting, returning from an exception or changing what interrupts the core runs one by one, as do all while an exception is pending; the DMAs', Ethernet's and the flash's writes and `load` are reported to the core, whose cache forgets the code they change |
| Host functions | a function of the firmware run by the host (`Stm32h7::host_function`, a `HostFunction`): its first three calls run on the core, which measures their cycles and checks the host's results; then the host does its work and the core returns to its caller, charged the cycles measured, so virtual time stays the core's |

Not modelled: the Cortex-M4 core, the flash's bank swapping, CRC unit and ECC, caches (identified,
maintenance has no effect), the MPU (stored, not enforced), the MDMA, BDMA and DMA2D, the DMA
priorities, bursts and FIFO errors, the bus timing of the I2Cs, the LTDC's line interrupt
and color keying, the DSI host's adapted command mode and link timings, the other peripherals'
behaviour, the OTG's DMA, high speed, split transactions, isochronous transfers and device mode.
