//! Property tests of the sample path: the output decoding, the half-precision conversion, the
//! compressed FIFO words and the FIFO status.

use core::cell::RefCell;
use lsm6dsv::registers::{AccelFullScale, GyroFullScale};
use lsm6dsv::{
    Acceleration, FifoDecoder, FifoSample, FifoStatus, FifoWord, Lsm6dsv, Temperature, f16_to_f32,
};
use lsm6dsv_sim::{FakeI2c, Lsm6dsvModel};
use proptest::prelude::*;

/// Returns the accelerometer sample of a decoded FIFO word, if it is one.
fn accel_raw(sample: FifoSample) -> Option<[i16; 3]> {
    match sample {
        FifoSample::Acceleration(acceleration) => Some(acceleration.raw),
        _ => None,
    }
}

/// Returns the value of a half-precision number, computed in `f64` from its fields.
fn reference_f16(half: u16) -> f64 {
    let sign = if half & 0x8000 == 0 {
        1.0_f64
    } else {
        -1.0_f64
    };
    let exponent = i32::from((half >> 10_u32) & 0x1F);
    let mantissa = f64::from(half & 0x3FF);
    match exponent {
        0 => sign * mantissa * 2.0_f64.powi(-24),
        _ => sign * (1.0 + mantissa / 1024.0) * 2.0_f64.powi(exponent.saturating_sub(15)),
    }
}

proptest! {
    /// Every burst decodes into the little-endian words in register order.
    #[test]
    fn acceleration_decodes_words(bytes in any::<[u8; 6]>()) {
        let [x0, x1, y0, y1, z0, z1] = bytes;
        let sample = Acceleration::from_bytes(&bytes, AccelFullScale::G2);
        prop_assert_eq!(
            sample.raw,
            [
                i16::from_le_bytes([x0, x1]),
                i16::from_le_bytes([y0, y1]),
                i16::from_le_bytes([z0, z1]),
            ]
        );
    }

    /// The driver reads back the raw sample that the model holds.
    #[test]
    fn driver_reads_the_model_output(raw in any::<[i16; 3]>()) {
        let model = RefCell::new(Lsm6dsvModel::new());
        model.borrow_mut().set_accel(raw);
        let mut imu = Lsm6dsv::new(FakeI2c::new(&model));

        prop_assert_eq!(imu.read_acceleration().unwrap().raw, raw);
    }

    /// The temperature is finite for every raw value.
    #[test]
    fn temperature_is_finite(bytes in any::<[u8; 2]>()) {
        prop_assert!(Temperature::from_bytes(bytes).celsius().is_finite());
    }

    /// Every finite half-precision number converts exactly.
    #[test]
    fn half_precision_matches_the_reference(half in any::<u16>()) {
        prop_assume!((half >> 10_u32) & 0x1F != 0x1F);
        prop_assert_eq!(f64::from(f16_to_f32(half)).to_bits(), reference_f16(half).to_bits());
    }

    /// A 2x compressed word adds its differences to the last sample, in order.
    #[test]
    fn two_times_compression_restores_the_samples(
        last in any::<[i16; 3]>(),
        differences in any::<[u8; 6]>(),
    ) {
        let mut decoder = FifoDecoder::new(AccelFullScale::G2, GyroFullScale::Dps125);
        let [x, y, z] = last.map(i16::to_le_bytes);
        let uncompressed = FifoWord::from_bytes(&[0x02_u8 << 3_u32, x[0], x[1], y[0], y[1], z[0], z[1]]);
        decoder.decode(&uncompressed).for_each(drop);

        let [a, b, c, d, e, f] = differences;
        let compressed = FifoWord::from_bytes(&[0x08_u8 << 3_u32, a, b, c, d, e, f]);
        let samples: Vec<[i16; 3]> = decoder.decode(&compressed).filter_map(accel_raw).collect();

        let mut expected = last;
        let signed = |byte: u8| i16::from(i8::from_le_bytes([byte]));
        let mut restored = Vec::new();
        for step in [[a, b, c], [d, e, f]] {
            for (value, difference) in expected.iter_mut().zip(step) {
                *value = value.wrapping_add(signed(difference));
            }

            restored.push(expected);
        }

        prop_assert_eq!(samples, restored);
    }

    /// The FIFO level combines the low byte with the lowest bit of the second status byte.
    #[test]
    fn fifo_status_level(bytes in any::<[u8; 2]>()) {
        let status = FifoStatus::from_bytes(bytes);
        prop_assert_eq!(status.level, u16::from(bytes[0]) | u16::from(bytes[1] & 1) << 8_u32);
    }

    /// Every word decodes without a panic, and keeps its data bytes.
    #[test]
    fn fifo_word_keeps_its_data(bytes in any::<[u8; 7]>()) {
        let word = FifoWord::from_bytes(&bytes);
        prop_assert_eq!(word.data, [bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6]]);
    }
}
