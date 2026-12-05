//! # STMicroelectronics LSM6DSV / LSM6DSV16X behavioral model
//!
//! A register-level model of the LSM6DSV IMU, used as a fake I²C bus ([`FakeI2c`]) or SPI
//! device ([`FakeSpi`]) in host tests of the `lsm6dsv` driver, with a delay ([`FakeDelay`])
//! that advances the model's time. The fakes come from [`fake_bus`], so the model can also
//! share an I²C bus with other models.
//!
//! The model implements:
//!
//! - the I²C and SPI protocols (register address, then auto-incrementing data while
//!   `CTRL3.IF_INC` is set),
//! - the main, embedded functions and sensor hub banks, selected via `FUNC_CFG_ACCESS`,
//! - the indirectly addressed embedded advanced feature pages (`PAGE_SEL`, `PAGE_ADDRESS`,
//!   `PAGE_VALUE`, `PAGE_RW`),
//! - accelerometer, gyroscope, temperature and Qvar outputs with their data-ready flags,
//!   set by the test via [`Lsm6dsvModel::set_accel`] and friends,
//! - the timestamp counter while `FUNCTIONS_ENABLE.TIMESTAMP_EN` is set,
//! - a FIFO of tagged words filled via [`Lsm6dsvModel::push_fifo`], with `DIFF_FIFO`,
//!   the watermark flag and popping on reads of `FIFO_DATA_OUT_TAG`,
//! - the step counter and its reset (`EMB_FUNC_SRC.PEDO_RST_STEP`),
//! - a new sample (data-ready flag) on every [`Lsm6dsvModel::tick_ns`] while the
//!   accelerometer or gyroscope ODR is not power-down,
//! - self-test, which adds [`MODEL_SELF_TEST_LSB`] to every axis (subtracts it for
//!   negative self-test),
//! - software reset (`CTRL3.SW_RESET`) and software power-on reset (`FUNC_CFG_ACCESS.SW_POR`).
//!
//! ## Not modelled
//!
//! Sensor physics: output data rates, filters, full-scale changes, the embedded functions
//! and interrupts. Their configuration bits can be written and read back, but do not
//! change the output. Read-only registers ignore writes.

#![no_std]
#![forbid(unsafe_code)]
#![deny(missing_docs)]

mod bus;

pub use bus::{FakeDelay, FakeI2c, FakeSpi};

use lsm6dsv_registers::{
    DEFAULT_DEVICE_ADDRESS, EmbeddedRegisterAddress as Emb, LSM6DSV_WHO_AM_I,
    RegisterAddress as Reg,
};

/// The FIFO capacity of the model, in words (tag plus six data bytes).
pub const FIFO_CAPACITY: usize = 512;

/// The output change the model applies to every axis during self-test, in LSB.
///
/// 4096 LSB are 500 mg at ±4 g and 287 dps at ±2000 dps, within the datasheet limits.
pub const MODEL_SELF_TEST_LSB: i16 = 4096;

/// The SPI read bit.
const SPI_READ: u8 = 0x80;

/// The phase of an SPI transfer.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
enum SpiState {
    /// The next byte holds the read bit and the register address.
    Command,
    /// The transfer reads registers.
    Read,
    /// The transfer writes registers.
    Write,
}

/// The selected register bank.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
enum Bank {
    /// The main (user interface) bank.
    Main,
    /// The embedded functions bank.
    Embedded,
    /// The sensor hub bank.
    SensorHub,
}

/// A register file of `N` bytes, addressed by an 8-bit address.
///
/// A read outside the file returns 0, and a write outside the file is ignored. The model
/// therefore never panics on an address that a test or a driver chooses.
#[derive(Debug, Copy, Clone)]
struct Bytes<const N: usize>([u8; N]);

impl<const N: usize> Bytes<N> {
    /// Creates a register file with every byte 0.
    const fn new() -> Self {
        Self([0; N])
    }

    /// Returns the byte at `addr`.
    fn get(&self, addr: u8) -> u8 {
        self.0.get(usize::from(addr)).copied().unwrap_or(0)
    }

    /// Sets the byte at `addr`.
    fn set(&mut self, addr: u8, value: u8) {
        if let Some(byte) = self.0.get_mut(usize::from(addr)) {
            *byte = value;
        }
    }

    /// Sets the bits of `mask` in the byte at `addr`.
    fn set_bits(&mut self, addr: u8, mask: u8) {
        self.set(addr, self.get(addr) | mask);
    }

    /// Clears the bits of `mask` in the byte at `addr`.
    fn clear_bits(&mut self, addr: u8, mask: u8) {
        self.set(addr, self.get(addr) & !mask);
    }

    /// Writes consecutive bytes from `start` on. Bytes beyond the last address are dropped.
    fn write_bytes(&mut self, start: u8, data: &[u8]) {
        for (addr, &byte) in (start..=u8::MAX).zip(data) {
            self.set(addr, byte);
        }
    }

    /// Reads `L` consecutive bytes from `start` on. Bytes beyond the last address read 0.
    fn read_bytes<const L: usize>(&self, start: u8) -> [u8; L] {
        let mut bytes = [0_u8; L];
        for (addr, byte) in (start..=u8::MAX).zip(bytes.iter_mut()) {
            *byte = self.get(addr);
        }

        bytes
    }
}

/// A register-level model of the LSM6DSV.
#[derive(Debug, Clone)]
pub struct Lsm6dsvModel {
    /// The 7-bit I²C address.
    address: u8,
    /// The main bank.
    main: Bytes<128>,
    /// The embedded functions bank.
    embedded: Bytes<128>,
    /// The sensor hub bank.
    sensor_hub: Bytes<128>,
    /// The advanced feature pages, reached through `PAGE_VALUE`.
    pages: [Bytes<256>; 3],
    /// The FIFO words, as a ring buffer.
    fifo: [[u8; 7]; FIFO_CAPACITY],
    /// The index of the oldest FIFO word.
    fifo_head: usize,
    /// The number of FIFO words.
    fifo_len: usize,
    /// The register address of the next data byte.
    pointer: u8,
    /// The next I²C write byte is the register address.
    expect_address: bool,
    /// The phase of the current SPI transfer.
    spi: SpiState,
    /// Microseconds not yet counted by the timestamp.
    timestamp_remainder_ns: u64,
    /// The step counter.
    steps: u16,
    /// The raw accelerometer output, before the self-test change.
    accel: [i16; 3],
    /// The raw gyroscope output, before the self-test change.
    gyro: [i16; 3],
}

impl Default for Lsm6dsvModel {
    fn default() -> Self {
        Self::new()
    }
}

impl Lsm6dsvModel {
    /// Creates a model in its power-on state at [`DEFAULT_DEVICE_ADDRESS`].
    #[must_use]
    pub fn new() -> Self {
        let mut model = Self {
            address: DEFAULT_DEVICE_ADDRESS,
            main: Bytes::new(),
            embedded: Bytes::new(),
            sensor_hub: Bytes::new(),
            pages: [Bytes::new(); 3],
            fifo: [[0; 7]; FIFO_CAPACITY],
            fifo_head: 0,
            fifo_len: 0,
            pointer: 0,
            expect_address: true,
            spi: SpiState::Command,
            timestamp_remainder_ns: 0,
            steps: 0,
            accel: [0; 3],
            gyro: [0; 3],
        };
        model.power_on_reset();
        model
    }

    /// Creates a model at the specified 7-bit I²C address.
    #[must_use]
    pub fn with_address(address: u8) -> Self {
        Self {
            address,
            ..Self::new()
        }
    }

    /// The 7-bit I²C address.
    #[must_use]
    pub fn address(&self) -> u8 {
        self.address
    }

    /// Resets every register as a power cycle does, then applies the software reset values.
    fn power_on_reset(&mut self) {
        self.main = Bytes::new();
        self.embedded = Bytes::new();
        self.sensor_hub = Bytes::new();
        self.pages = [Bytes::new(); 3];
        self.fifo_len = 0;
        self.fifo_head = 0;
        self.steps = 0;
        self.main.set(Reg::PIN_CTRL.addr(), 0x23);
        self.embedded.set(Emb::PAGE_SEL.addr(), 0x01);
        self.embedded.set(Emb::SFLP_ODR.addr(), 0x5B);
        self.embedded.set(Emb::FSM_ODR.addr(), 0x4B);
        self.software_reset();
    }

    /// Resets the control registers, as `CTRL3.SW_RESET` does.
    fn software_reset(&mut self) {
        for addr in 0x02_u8..=0x19 {
            if addr != Reg::PIN_CTRL.addr() && addr != Reg::IF_CFG.addr() {
                self.main.set(addr, 0);
            }
        }

        for addr in 0x50_u8..=0x75 {
            self.main.set(addr, 0);
        }

        self.main.set(Reg::WHO_AM_I.addr(), LSM6DSV_WHO_AM_I);
        self.main.set(Reg::CTRL3.addr(), 0x44);
        self.main.set(Reg::DEN.addr(), 0x0E);
        self.main.set(Reg::INACTIVITY_DUR.addr(), 0x04);
        self.fifo_len = 0;
        self.update_fifo_status();
    }

    /// Sets the raw accelerometer output and the `XLDA` flag.
    pub fn set_accel(&mut self, raw: [i16; 3]) {
        self.accel = raw;
        self.refresh_outputs();
        self.main.set_bits(Reg::STATUS_REG.addr(), 0b001);
    }

    /// Sets the raw gyroscope output and the `GDA` flag.
    pub fn set_gyro(&mut self, raw: [i16; 3]) {
        self.gyro = raw;
        self.refresh_outputs();
        self.main.set_bits(Reg::STATUS_REG.addr(), 0b010);
    }

    /// Writes the accelerometer and gyroscope outputs, including the self-test change.
    fn refresh_outputs(&mut self) {
        let ctrl10 = self.main.get(Reg::CTRL10.addr());
        let shift = |raw: [i16; 3], mode: u8| {
            let change = match mode {
                0b01 => MODEL_SELF_TEST_LSB,
                0b10 => -MODEL_SELF_TEST_LSB,
                _ => 0,
            };
            raw.map(|v| v.saturating_add(change))
        };
        let accel = shift(self.accel, ctrl10 & 0b11);
        let gyro = shift(self.gyro, (ctrl10 >> 2_u32) & 0b11);
        self.set_words(Reg::OUTX_L_A.addr(), &accel);
        self.set_words(Reg::OUTX_L_G.addr(), &gyro);
    }

    /// Sets the raw temperature output and the `TDA` flag.
    pub fn set_temperature(&mut self, raw: i16) {
        self.set_words(Reg::OUT_TEMP_L.addr(), &[raw]);
        self.main.set_bits(Reg::STATUS_REG.addr(), 0b100);
    }

    /// Sets the raw Qvar output (LSM6DSV16X) and the `AH_QVARDA` flag.
    pub fn set_qvar(&mut self, raw: i16) {
        self.set_words(0x3A, &[raw]);
        self.main.set_bits(Reg::STATUS_REG.addr(), 0b1000);
    }

    /// Sets the step counter.
    pub fn set_steps(&mut self, steps: u16) {
        self.steps = steps;
        let [l, h] = steps.to_le_bytes();
        self.embedded.set(Emb::STEP_COUNTER_L.addr(), l);
        self.embedded.set(Emb::STEP_COUNTER_H.addr(), h);
    }

    /// Sets the raw contents of a sensor hub output register (`SENSOR_HUB_1` is index 0).
    ///
    /// Bytes beyond the last register of the bank are dropped.
    pub fn set_sensor_hub_data(&mut self, index: usize, data: &[u8]) {
        let first = u8::try_from(index)
            .ok()
            .and_then(|index| index.checked_add(0x02));
        if let Some(start) = first {
            self.sensor_hub.write_bytes(start, data);
        }
    }

    /// Appends a word to the FIFO. Returns `false` if the FIFO is full.
    pub fn push_fifo(&mut self, tag: u8, count: u8, data: [u8; 6]) -> bool {
        if self.fifo_len == FIFO_CAPACITY {
            return false;
        }

        let index = self.fifo_head.saturating_add(self.fifo_len) % FIFO_CAPACITY;
        if let Some([header, payload @ ..]) = self.fifo.get_mut(index) {
            *header = (tag & 0x1F) << 3_u32 | (count & 0b11) << 1_u32;
            *payload = data;
        }

        self.fifo_len = self.fifo_len.saturating_add(1);
        self.update_fifo_status();
        true
    }

    /// The number of words in the FIFO.
    #[must_use]
    pub fn fifo_len(&self) -> usize {
        self.fifo_len
    }

    /// Reads a main bank register directly, without bus traffic.
    #[must_use]
    pub fn main_register(&self, addr: u8) -> u8 {
        self.main.get(addr & 0x7F)
    }

    /// Reads an embedded functions bank register directly, without bus traffic.
    #[must_use]
    pub fn embedded_register(&self, addr: u8) -> u8 {
        self.embedded.get(addr & 0x7F)
    }

    /// Reads a sensor hub bank register directly, without bus traffic.
    #[must_use]
    pub fn sensor_hub_register(&self, addr: u8) -> u8 {
        self.sensor_hub.get(addr & 0x7F)
    }

    /// Reads an advanced features page register directly, without bus traffic.
    #[must_use]
    pub fn page_register(&self, page: u8, addr: u8) -> u8 {
        self.pages
            .get(usize::from(page) % 3)
            .map_or(0, |page| page.get(addr))
    }

    /// Advances the model's time.
    pub fn tick_ns(&mut self, ns: u64) {
        let status = Reg::STATUS_REG.addr();
        // A new sample arrives while the ODR (bits 3:0 of CTRL1/CTRL2) is not power-down.
        if self.main.get(Reg::CTRL1.addr()) & 0x0F != 0 {
            self.main.set_bits(status, 0b001);
        }

        if self.main.get(Reg::CTRL2.addr()) & 0x0F != 0 {
            self.main.set_bits(status, 0b010);
        }

        // FUNCTIONS_ENABLE.TIMESTAMP_EN is bit 6.
        if self.main.get(Reg::FUNCTIONS_ENABLE.addr()) & 0x40 == 0 {
            return;
        }

        // 1 LSB = 21.75 µs.
        let total = self.timestamp_remainder_ns.saturating_add(ns);
        let lsb = total / 21_750;
        self.timestamp_remainder_ns = total % 21_750;
        let start = Reg::TIMESTAMP0.addr();
        // The counter has 32 bits and wraps, so only the low 32 bits of the advance count.
        let [b0, b1, b2, b3, ..] = lsb.to_le_bytes();
        let advance = u32::from_le_bytes([b0, b1, b2, b3]);
        let value = u32::from_le_bytes(self.main.read_bytes(start)).wrapping_add(advance);
        self.main.write_bytes(start, &value.to_le_bytes());
    }

    /// Starts an I²C transfer. Returns whether the device acknowledges.
    pub fn i2c_start(&mut self, read: bool) -> bool {
        if !read {
            self.expect_address = true;
        }

        true
    }

    /// Receives a byte in an I²C write transfer. Returns whether the device acknowledges.
    pub fn i2c_write(&mut self, byte: u8) -> bool {
        if self.expect_address {
            self.pointer = byte & 0x7F;
            self.expect_address = false;
        } else {
            self.write(byte);
        }

        true
    }

    /// Sends a byte in an I²C read transfer.
    pub fn i2c_read(&mut self) -> u8 {
        self.read()
    }

    /// Starts an SPI transfer (chip select asserted).
    pub fn spi_select(&mut self) {
        self.spi = SpiState::Command;
    }

    /// Exchanges a byte on SPI.
    pub fn spi_transfer(&mut self, mosi: u8) -> u8 {
        match self.spi {
            SpiState::Command => {
                self.pointer = mosi & 0x7F;
                self.spi = if mosi & SPI_READ != 0 {
                    SpiState::Read
                } else {
                    SpiState::Write
                };
                0
            }

            SpiState::Read => self.read(),
            SpiState::Write => {
                self.write(mosi);
                0
            }
        }
    }

    /// Writes 16-bit values, little-endian, to the main bank from `start` on.
    fn set_words(&mut self, start: u8, values: &[i16]) {
        let bytes = values.iter().flat_map(|value| value.to_le_bytes());
        for (addr, byte) in (start..=u8::MAX).zip(bytes) {
            self.main.set(addr, byte);
        }
    }

    /// Returns the bank that `FUNC_CFG_ACCESS` selects.
    fn bank(&self) -> Bank {
        let access = self.main.get(Reg::FUNC_CFG_ACCESS.addr());
        if access & 0x80 != 0 {
            Bank::Embedded
        } else if access & 0x40 != 0 {
            Bank::SensorHub
        } else {
            Bank::Main
        }
    }

    /// Moves the register pointer on, if `CTRL3.IF_INC` is set.
    fn advance(&mut self) {
        if self.main.get(Reg::CTRL3.addr()) & 0b100 != 0 {
            self.pointer = self.pointer.wrapping_add(1) & 0x7F;
        }
    }

    /// Reads the byte at the register pointer, and advances the pointer.
    fn read(&mut self) -> u8 {
        let addr = self.pointer;
        let value = if addr == Reg::FUNC_CFG_ACCESS.addr() {
            self.main.get(addr)
        } else {
            match self.bank() {
                Bank::Main => self.read_main(addr),
                Bank::Embedded => self.read_embedded(addr),
                Bank::SensorHub => self.sensor_hub.get(addr),
            }
        };
        self.advance();
        value
    }

    /// Reads a main bank register, with the side effects of the read.
    fn read_main(&mut self, addr: u8) -> u8 {
        if addr == Reg::FIFO_DATA_OUT_TAG.addr() {
            self.pop_fifo();
        }

        let value = self.main.get(addr);
        // Reading the high byte of an output clears its data-ready flag.
        let status = Reg::STATUS_REG.addr();
        match addr {
            0x21 => self.main.clear_bits(status, 0b100),
            0x27 => self.main.clear_bits(status, 0b010),
            0x2D => self.main.clear_bits(status, 0b001),
            0x3B => self.main.clear_bits(status, 0b1000),
            _ => {}
        }

        value
    }

    /// Reads an embedded functions bank register, with the side effects of the read.
    fn read_embedded(&mut self, addr: u8) -> u8 {
        if addr == Emb::PAGE_VALUE.addr() && self.embedded.get(Emb::PAGE_RW.addr()) & 0x20 != 0 {
            let (page, offset) = self.page_cursor();
            let value = self.pages.get(page).map_or(0, |page| page.get(offset));
            self.advance_page_cursor();
            return value;
        }

        self.embedded.get(addr)
    }

    /// Writes the byte at the register pointer, and advances the pointer.
    fn write(&mut self, value: u8) {
        let addr = self.pointer;
        if addr == Reg::FUNC_CFG_ACCESS.addr() {
            self.write_func_cfg_access(value);
        } else {
            match self.bank() {
                Bank::Main => self.write_main(addr, value),
                Bank::Embedded => self.write_embedded(addr, value),
                Bank::SensorHub => {
                    // SENSOR_HUB_1..18 and STATUS_MASTER are read-only.
                    if !(0x02..=0x13).contains(&addr) && addr != 0x22 {
                        self.sensor_hub.set(addr, value);
                    }
                }
            }
        }

        self.advance();
    }

    /// Writes `FUNC_CFG_ACCESS`: selects a bank, or runs the software power-on reset.
    fn write_func_cfg_access(&mut self, value: u8) {
        // SW_POR is bit 2.
        if value & 0b100 != 0 {
            self.power_on_reset();
            return;
        }

        self.main.set(Reg::FUNC_CFG_ACCESS.addr(), value);
    }

    /// Writes a main bank register, with the side effects of the write.
    fn write_main(&mut self, addr: u8, value: u8) {
        let read_only = addr == Reg::WHO_AM_I.addr()
            || (0x1A..=0x4F).contains(&addr)
            || (0x78..=0x7E).contains(&addr);
        if read_only {
            return;
        }

        if addr == Reg::CTRL3.addr() && value & 0b1 != 0 {
            self.software_reset();
            return;
        }

        // BOOT (bit 7) completes instantly.
        let value = if addr == Reg::CTRL3.addr() {
            value & 0x7F
        } else {
            value
        };
        self.main.set(addr, value);
        if addr == Reg::FIFO_CTRL1.addr() {
            self.update_fifo_status();
        }

        if addr == Reg::CTRL10.addr() {
            self.refresh_outputs();
        }
    }

    /// Writes an embedded functions bank register, with the side effects of the write.
    fn write_embedded(&mut self, addr: u8, value: u8) {
        if addr == Emb::PAGE_VALUE.addr() && self.embedded.get(Emb::PAGE_RW.addr()) & 0x40 != 0 {
            let (page, offset) = self.page_cursor();
            if let Some(page) = self.pages.get_mut(page) {
                page.set(offset, value);
            }

            self.advance_page_cursor();
            return;
        }

        if addr == Emb::EMB_FUNC_SRC.addr() && value & 0x80 != 0 {
            // PEDO_RST_STEP (bit 7) resets the step counter.
            self.set_steps(0);
            self.embedded.set(addr, value & 0x7F);
            return;
        }

        let read_only = [
            Emb::EMB_FUNC_EXEC_STATUS.addr(),
            Emb::EMB_FUNC_STATUS.addr(),
            Emb::FSM_STATUS.addr(),
            Emb::STEP_COUNTER_L.addr(),
            Emb::STEP_COUNTER_H.addr(),
        ];
        if !read_only.contains(&addr) {
            self.embedded.set(addr, value);
        }
    }

    /// Returns the page and the address within the page that `PAGE_VALUE` accesses.
    fn page_cursor(&self) -> (usize, u8) {
        let page = usize::from(self.embedded.get(Emb::PAGE_SEL.addr()) >> 4_u32) % 3;
        (page, self.embedded.get(Emb::PAGE_ADDRESS.addr()))
    }

    /// Moves the address within the page on.
    fn advance_page_cursor(&mut self) {
        // The address wraps within the page; the host selects the next page itself.
        let address = Emb::PAGE_ADDRESS.addr();
        self.embedded
            .set(address, self.embedded.get(address).wrapping_add(1));
    }

    /// Moves the oldest FIFO word into the output registers, or clears them if the FIFO is empty.
    fn pop_fifo(&mut self) {
        let start = Reg::FIFO_DATA_OUT_TAG.addr();
        if self.fifo_len == 0 {
            self.main.write_bytes(start, &[0; 7]);
            return;
        }

        let word = self.fifo.get(self.fifo_head).copied().unwrap_or([0; 7]);
        self.main.write_bytes(start, &word);
        self.fifo_head = self.fifo_head.saturating_add(1) % FIFO_CAPACITY;
        self.fifo_len = self.fifo_len.saturating_sub(1);
        self.update_fifo_status();
    }

    /// Updates `FIFO_STATUS1` and `FIFO_STATUS2` from the FIFO level.
    fn update_fifo_status(&mut self) {
        let level = u16::try_from(self.fifo_len).unwrap_or(u16::MAX);
        let watermark = u16::from(self.main.get(Reg::FIFO_CTRL1.addr()));
        let [low, high] = level.to_le_bytes();
        self.main.set(Reg::FIFO_STATUS1.addr(), low);
        let mut status2 = high & 0b1;
        if watermark != 0 && level >= watermark {
            status2 |= 0x80;
        }

        if self.fifo_len == FIFO_CAPACITY {
            status2 |= 0x40;
        }

        self.main.set(Reg::FIFO_STATUS2.addr(), status2);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use fake_bus::embedded_hal::delay::DelayNs;
    use fake_bus::embedded_hal::i2c::I2c;
    use fake_bus::embedded_hal::spi::{Operation, SpiDevice};

    #[test]
    fn i2c_who_am_i() {
        let model = core::cell::RefCell::new(Lsm6dsvModel::new());
        let mut bus = FakeI2c::new(&model);
        let mut id = [0];
        bus.write_read(0x6A, &[0x0F], &mut id).unwrap();
        assert_eq!(id, [0x70]);
        assert!(bus.write_read(0x6B, &[0x0F], &mut id).is_err());
    }

    #[test]
    fn spi_burst() {
        let model = core::cell::RefCell::new(Lsm6dsvModel::new());
        model.borrow_mut().set_accel([1, -2, 3]);
        let mut spi = FakeSpi::new(&model);
        let mut buf = [0; 6];
        spi.transaction(&mut [Operation::Write(&[0x80 | 0x28]), Operation::Read(&mut buf)])
            .unwrap();
        assert_eq!(buf, [1, 0, 0xFE, 0xFF, 3, 0]);
    }

    #[test]
    fn banks_and_pages() {
        let model = core::cell::RefCell::new(Lsm6dsvModel::new());
        let mut bus = FakeI2c::new(&model);
        // Embedded bank: write page 1, address 0x83 via PAGE_RW/PAGE_SEL/PAGE_ADDRESS/PAGE_VALUE.
        bus.write(0x6A, &[0x01, 0x80]).unwrap();
        bus.write(0x6A, &[0x17, 0x40]).unwrap();
        bus.write(0x6A, &[0x02, 0x11]).unwrap();
        bus.write(0x6A, &[0x08, 0x83]).unwrap();
        bus.write(0x6A, &[0x09, 0x5A]).unwrap();
        bus.write(0x6A, &[0x01, 0x00]).unwrap();
        assert_eq!(model.borrow().page_register(1, 0x83), 0x5A);
        // Main bank again.
        let mut id = [0];
        bus.write_read(0x6A, &[0x0F], &mut id).unwrap();
        assert_eq!(id, [0x70]);
    }

    #[test]
    fn fifo_pops_on_tag_read() {
        let model = core::cell::RefCell::new(Lsm6dsvModel::new());
        model.borrow_mut().push_fifo(0x02, 1, [1, 2, 3, 4, 5, 6]);
        let mut bus = FakeI2c::new(&model);
        let mut status = [0; 2];
        bus.write_read(0x6A, &[0x1B], &mut status).unwrap();
        assert_eq!(status, [1, 0]);
        let mut word = [0; 7];
        bus.write_read(0x6A, &[0x78], &mut word).unwrap();
        assert_eq!(word, [0x02_u8 << 3_u32 | 1_u8 << 1_u32, 1, 2, 3, 4, 5, 6]);
        assert_eq!(model.borrow().fifo_len(), 0);
    }

    #[test]
    fn software_reset_restores_defaults() {
        let model = core::cell::RefCell::new(Lsm6dsvModel::new());
        let mut bus = FakeI2c::new(&model);
        bus.write(0x6A, &[0x10, 0x56]).unwrap();
        bus.write(0x6A, &[0x12, 0x01]).unwrap();
        assert_eq!(model.borrow().main_register(0x10), 0);
        assert_eq!(model.borrow().main_register(0x12), 0x44);
    }

    #[test]
    fn async_bus() {
        let model = core::cell::RefCell::new(Lsm6dsvModel::new());
        let mut bus = FakeI2c::new(&model);
        let mut id = [0];
        embassy_futures::block_on(fake_bus::embedded_hal_async::i2c::I2c::write_read(
            &mut bus,
            0x6A,
            &[0x0F],
            &mut id,
        ))
        .unwrap();
        assert_eq!(id, [0x70]);
    }

    #[test]
    fn delay_advances_the_timestamp_without_losing_time() {
        let model = core::cell::RefCell::new(Lsm6dsvModel::new());
        let mut bus = FakeI2c::new(&model);
        // FUNCTIONS_ENABLE.TIMESTAMP_EN
        bus.write(0x6A, &[0x50, 0x40]).unwrap();
        let mut delay = FakeDelay::new(&model);

        // 10 LSB of 21.75 µs in steps of 999 ns plus a remainder: no time may get lost.
        for _ in 0_u32..217 {
            delay.delay_ns(999);
        }
        delay.delay_ns(21_750 * 10 - 217 * 999);

        let mut timestamp = [0; 4];
        bus.write_read(0x6A, &[0x40], &mut timestamp).unwrap();
        assert_eq!(u32::from_le_bytes(timestamp), 10);
    }
}
