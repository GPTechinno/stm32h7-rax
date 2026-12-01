//! DCMI (RM0399 section 34), the camera interface: with ENABLE, CAPTURE
//! takes a frame from the board's [`CameraSensor`] at the end of a frame
//! time (`frame_time`, from the sensor's timing): its bytes, as they come
//! on the 8-bit bus, packed four to a word into DR, the first in the low
//! byte; the DMA's request is up while words wait (or the firmware reads
//! DR). FRAME_RIS and VSYNC_RIS are then set; in snapshot mode (CM)
//! CAPTURE clears, in continuous mode the next frame follows. ICR clears
//! the flags, IER enables them on the interrupt line (MIS).
//!
//! Not modelled: cropping, JPEG, the frame capture rate, the embedded
//! synchronisation codes, the data widths above 8 bits, line interrupts and
//! overruns.

use std::collections::VecDeque;

use super::regfile::{RegFile, sub_read, sub_write};

const CR: u32 = 0x00;
const SR: u32 = 0x04;
const RIS: u32 = 0x08;
const IER: u32 = 0x0C;
const MIS: u32 = 0x10;
const ICR: u32 = 0x14;
const DR: u32 = 0x28;

const CAPTURE: u32 = 1 << 0;
const CM: u32 = 1 << 1;
const ENABLE: u32 = 1 << 14;
const FRAME: u32 = 1 << 0;
const VSYNC: u32 = 1 << 3;
/// SR's FIFO not empty.
const FNE: u32 = 1 << 2;

/// The image sensor on the DCMI.
pub trait CameraSensor: Send {
    /// A frame: its bytes as they come on the data bus.
    fn frame(&mut self) -> Vec<u8>;
}

pub struct Dcmi {
    cr: u32,
    ier: u32,
    ris: u32,
    other: RegFile,
    words: VecDeque<u32>,
    /// When the frame being captured ends.
    frame_end: Option<u64>,
    now: u64,
    /// A frame's duration, picoseconds (33.3 ms by default).
    pub frame_time: u64,
    pub sensor: Option<Box<dyn CameraSensor>>,
}

impl Default for Dcmi {
    fn default() -> Self {
        Self::new()
    }
}

impl Dcmi {
    pub fn new() -> Self {
        Self {
            cr: 0,
            ier: 0,
            ris: 0,
            other: RegFile::default(),
            words: VecDeque::new(),
            frame_end: None,
            now: 0,
            frame_time: 33_333_333_333,
            sensor: None,
        }
    }

    /// Whether the DMA is asked to read DR.
    pub fn dma_request(&self) -> bool {
        !self.words.is_empty()
    }

    /// The interrupt line.
    pub fn irq(&self) -> bool {
        self.ris & self.ier != 0
    }

    /// Advances to `now`; returns when the frame being captured ends.
    pub fn update(&mut self, now: u64) -> Option<u64> {
        self.now = self.now.max(now);
        while let Some(end) = self.frame_end.filter(|&end| end <= now) {
            let bytes = self.sensor.as_mut().map(|s| s.frame()).unwrap_or_default();
            self.words.extend(bytes.chunks(4).map(|chunk| {
                let mut word = [0; 4];
                word[..chunk.len()].copy_from_slice(chunk);
                u32::from_le_bytes(word)
            }));
            self.ris |= FRAME | VSYNC;
            if self.cr & CM != 0 {
                self.cr &= !CAPTURE;
                self.frame_end = None;
            } else {
                self.frame_end = Some(end + self.frame_time);
            }
        }
        self.frame_end
    }

    pub fn read(&mut self, offset: u32, size: u32, now: u64) -> u32 {
        self.update(now);
        let word = match offset & !3 {
            CR => self.cr,
            SR => {
                if self.words.is_empty() {
                    0
                } else {
                    FNE
                }
            }
            RIS => self.ris,
            IER => self.ier,
            MIS => self.ris & self.ier,
            ICR => 0,
            DR => self.words.pop_front().unwrap_or(0),
            _ => return self.other.read(offset, size),
        };
        sub_read(word, offset, size)
    }

    pub fn write(&mut self, offset: u32, size: u32, value: u32, now: u64) {
        self.update(now);
        let word = |old: u32| sub_write(old, offset, size, value);
        match offset & !3 {
            CR => {
                let was_capturing = self.cr & CAPTURE != 0;
                self.cr = word(self.cr);
                if self.cr & ENABLE == 0 {
                    self.frame_end = None;
                    self.words.clear();
                } else if self.cr & CAPTURE == 0 {
                    self.frame_end = None;
                } else if !was_capturing {
                    self.frame_end = Some(self.now + self.frame_time);
                }
            }
            IER => self.ier = word(self.ier) & 0x1F,
            ICR => self.ris &= !(word(0) & 0x1F),
            SR | RIS | MIS | DR => {}
            _ => self.other.write(offset, size, value),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Sensor;

    impl CameraSensor for Sensor {
        fn frame(&mut self) -> Vec<u8> {
            (1..=10).collect()
        }
    }

    #[test]
    fn a_snapshot_after_a_frame_time() {
        let mut dcmi = Dcmi::new();
        dcmi.sensor = Some(Box::new(Sensor));
        dcmi.frame_time = 1000;
        dcmi.write(CR, 4, ENABLE | CM | CAPTURE, 0);
        assert_eq!(dcmi.update(0), Some(1000));
        assert_eq!(dcmi.read(RIS, 4, 999), 0);
        assert_eq!(dcmi.read(RIS, 4, 1000), FRAME | VSYNC);
        assert_eq!(dcmi.read(CR, 4, 1000) & CAPTURE, 0, "snapshot done");
        assert!(dcmi.dma_request());
        let words: Vec<u32> = (0..3).map(|_| dcmi.read(DR, 4, 1000)).collect();
        assert_eq!(words, [0x0403_0201, 0x0807_0605, 0x0000_0A09]);
        assert_eq!(dcmi.read(SR, 4, 1000) & FNE, 0);
        dcmi.write(ICR, 4, FRAME, 1000);
        assert_eq!(dcmi.read(RIS, 4, 1000), VSYNC);
        assert_eq!(dcmi.update(5000), None);
    }
}
