//! Fuzzes the driver against a device with arbitrary outputs and an arbitrary FIFO.
//!
//! The input sets the raw accelerometer, gyroscope and temperature outputs and up to eight FIFO
//! words with any tag byte. The driver must never panic. It must read back the outputs, return
//! the FIFO words in order, and decode every word.

#![no_main]

use core::cell::RefCell;
use libfuzzer_sys::fuzz_target;
use lsm6dsv::registers::{AccelFullScale, GyroFullScale};
use lsm6dsv::{FifoDecoder, FifoWord, Lsm6dsv};
use lsm6dsv_sim::{FakeI2c, Lsm6dsvModel};

/// One FIFO word of the input.
#[derive(Debug, arbitrary::Arbitrary)]
struct Word {
    /// The tag of the sensor, in bits 4:0.
    tag: u8,
    /// The time slot counter, in bits 1:0.
    count: u8,
    /// The data bytes.
    data: [u8; 6],
}

/// The decoded input of one run.
#[derive(Debug, arbitrary::Arbitrary)]
struct Input {
    /// The raw accelerometer output.
    accel: [i16; 3],
    /// The raw gyroscope output.
    gyro: [i16; 3],
    /// The raw temperature output.
    temperature: i16,
    /// The FIFO words, oldest first. Words beyond the eighth are dropped.
    words: Vec<Word>,
}

/// The number of FIFO words that the run reads back.
const MAX_WORDS: usize = 8;

fuzz_target!(|input: Input| {
    let model = RefCell::new(Lsm6dsvModel::new());
    {
        let mut model = model.borrow_mut();
        model.set_accel(input.accel);
        model.set_gyro(input.gyro);
        model.set_temperature(input.temperature);
        for word in input.words.iter().take(MAX_WORDS) {
            assert!(model.push_fifo(word.tag, word.count, word.data));
        }
    }

    let mut imu = Lsm6dsv::new(FakeI2c::new(&model));
    assert_eq!(imu.read_acceleration().unwrap().raw, input.accel);
    assert_eq!(imu.read_angular_rate().unwrap().raw, input.gyro);
    imu.read_temperature().unwrap();

    let expected = input.words.len().min(MAX_WORDS);
    let mut words = [FifoWord::from_bytes(&[0; 7]); MAX_WORDS];
    let read = imu.read_fifo(&mut words).unwrap();
    assert_eq!(read, expected);

    let mut decoder = FifoDecoder::new(AccelFullScale::G2, GyroFullScale::Dps125);
    for (word, sent) in words.iter().zip(&input.words).take(read) {
        assert_eq!(word.data, sent.data);
        decoder.decode(word).for_each(drop);
    }
});
