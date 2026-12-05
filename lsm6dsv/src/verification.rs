//! Kani proof harnesses. Built only under `cargo kani`.
//!
//! The bus harnesses run the driver against [`ModelBus`], a bus whose answers are free
//! (`kani::any()`): every register value, and a bus error on any transfer. A proof therefore
//! covers every device behavior, not one scripted run.

use crate::fifo::differences_3x;
use crate::{AccelFullScale, Acceleration, FifoStatus, FifoWord, Interface, Lsm6dsv};

/// A bus that answers every read with free bytes and may fail any transfer.
struct ModelBus;

impl Interface for ModelBus {
    type Error = ();

    fn read(&mut self, _start: u8, buffer: &mut [u8]) -> Result<(), ()> {
        if kani::any() {
            return Err(());
        }

        for byte in buffer.iter_mut() {
            *byte = kani::any();
        }

        Ok(())
    }

    fn write(&mut self, _start: u8, _data: &[u8]) -> Result<(), ()> {
        if kani::any() { Err(()) } else { Ok(()) }
    }
}

/// Every burst decodes into the little-endian words in register order.
#[kani::proof]
fn acceleration_decodes_words() {
    let bytes: [u8; 6] = kani::any();
    let [x0, x1, y0, y1, z0, z1] = bytes;

    let sample = Acceleration::from_bytes(&bytes, AccelFullScale::G2);

    assert_eq!(
        sample.raw,
        [
            i16::from_le_bytes([x0, x1]),
            i16::from_le_bytes([y0, y1]),
            i16::from_le_bytes([z0, z1]),
        ]
    );
}

/// The FIFO level is the low byte plus the lowest bit of the second status byte.
#[kani::proof]
fn fifo_level_has_nine_bits() {
    let bytes: [u8; 2] = kani::any();

    let status = FifoStatus::from_bytes(bytes);

    assert!(status.level <= 0x1FF);
    assert_eq!(status.level & 0xFF, u16::from(bytes[0]));
}

/// A word keeps its six data bytes, for any tag byte.
#[kani::proof]
fn fifo_word_keeps_its_data() {
    let bytes: [u8; 7] = kani::any();

    let word = FifoWord::from_bytes(&bytes);

    assert_eq!(
        word.data,
        [bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6]]
    );
}

/// The five-bit differences of a 3x compressed word stay within -16 to 15.
#[kani::proof]
#[kani::unwind(10)]
fn differences_fit_five_bits() {
    let differences = differences_3x(kani::any());

    for difference in differences {
        assert!((-16..=15).contains(&difference));
    }
}

/// Reading the outputs never panics on any device answer.
#[kani::proof]
fn reads_never_panic() {
    let mut imu = Lsm6dsv::from_interface(ModelBus);

    let _ = imu.read_acceleration();
    let _ = imu.read_angular_rate();
    let _ = imu.read_temperature();
    let _ = imu.fifo_status();
    let _ = imu.read_fifo_word();
}

/// `identify` never panics on any device answer.
#[kani::proof]
fn identity_never_panics() {
    let mut imu = Lsm6dsv::from_interface(ModelBus);

    let _ = imu.identify();
}
