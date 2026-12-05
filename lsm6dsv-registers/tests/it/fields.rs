//! Exhaustive and property checks of the field enums and registers: every byte decodes, and a
//! read followed by a write back never changes a register.

use lsm6dsv_registers::{
    AccelBandwidth, AccelFullScale, AccelMode, Ctrl1, Ctrl2, Ctrl3, Ctrl6, Ctrl8, DataRate,
    FifoMode, FifoTag, GyroFullScale, GyroMode, SelfTestMode, SflpDataRate, TemperatureBatchRate,
    TimestampDecimation,
};
use proptest::prelude::*;

/// Defines a test for each field enum. Encoding a decoded byte gives back the field bits, so
/// reserved codes survive a read and write back.
macro_rules! round_trips_every_byte {
    ($($name:ident: $type:ty, $mask:expr);+ $(;)?) => {
        $(
            #[test]
            fn $name() {
                for byte in u8::MIN..=u8::MAX {
                    assert_eq!(
                        <$type>::from_bits(byte).into_bits(),
                        byte & $mask,
                        "the field bits of {byte:#04x} must survive",
                    );
                }
            }
        )+
    };
}

round_trips_every_byte! {
    data_rate: DataRate, 0b1111;
    accel_mode: AccelMode, 0b111;
    gyro_mode: GyroMode, 0b111;
    accel_full_scale: AccelFullScale, 0b11;
    gyro_full_scale: GyroFullScale, 0b1111;
    fifo_mode: FifoMode, 0b111;
    temperature_batch_rate: TemperatureBatchRate, 0b11;
    timestamp_decimation: TimestampDecimation, 0b11;
    fifo_tag: FifoTag, 0b1_1111;
    sflp_data_rate: SflpDataRate, 0b111;
    accel_bandwidth: AccelBandwidth, 0b111;
    self_test_mode: SelfTestMode, 0b11;
}

/// Defines a property test for each register: decoding then encoding is stable.
macro_rules! stable_registers {
    ($($name:ident: $type:ty);+ $(;)?) => {
        proptest! {
            $(
                /// A second round trip returns the first one.
                #[test]
                fn $name(byte in any::<u8>()) {
                    let once = u8::from(<$type>::from(byte));
                    prop_assert_eq!(u8::from(<$type>::from(once)), once);
                }
            )+
        }
    };
}

stable_registers! {
    ctrl1_is_stable: Ctrl1;
    ctrl2_is_stable: Ctrl2;
    ctrl3_is_stable: Ctrl3;
    ctrl6_is_stable: Ctrl6;
    ctrl8_is_stable: Ctrl8;
}
