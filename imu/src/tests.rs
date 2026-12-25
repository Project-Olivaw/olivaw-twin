use embassy_futures::block_on;
use embedded_hal_mock::eh1::delay::NoopDelay;
use embedded_hal_mock::eh1::i2c::{Mock, Transaction};

use crate::driver::regs;
use crate::{ACCEL_1G, Axes, Axis, Error, FIELDS, Mpu6500, Sample, Zero};

const AT: u8 = Mpu6500::<Mock>::ADDRESS;

#[test]
fn sets_up_and_reads() {
    let mut burst = vec![0u8; 14];
    burst[4..6].copy_from_slice(&8192i16.to_be_bytes());
    burst[6..8].copy_from_slice(&1234i16.to_be_bytes()); // temperature, not read
    burst[10..12].copy_from_slice(&(-655i16).to_be_bytes());
    let mut bus = Mock::new(&[
        Transaction::write_read(AT, vec![0x75], vec![0x70]),
        Transaction::write(AT, vec![0x6B, 0x80]),
        Transaction::write(AT, vec![0x6B, 0x01]),
        Transaction::write(AT, vec![0x19, 0x00]),
        Transaction::write(AT, vec![0x1A, 0x03]),
        Transaction::write(AT, vec![0x1B, 0x10]),
        Transaction::write(AT, vec![0x1C, 0x08]),
        Transaction::write(AT, vec![0x1D, 0x03]),
        Transaction::write_read(AT, vec![0x3B], burst),
    ]);
    let mut imu = Mpu6500::new(bus.clone(), AT);
    block_on(imu.init(&mut NoopDelay)).unwrap();
    let s = block_on(imu.read()).unwrap();
    assert_eq!((s.accel, s.gyro), ([0, 0, 8192], [0, -655, 0]));
    bus.done();
}

#[test]
fn another_chip_is_refused() {
    let mut bus = Mock::new(&[Transaction::write_read(AT, vec![regs::WHO_AM_I], vec![0x12])]);
    let mut imu = Mpu6500::new(bus.clone(), AT);
    assert_eq!(block_on(imu.init(&mut NoopDelay)), Err(Error::UnknownChip(0x12)));
    bus.done();
}

#[test]
fn the_scales_are_the_ranges() {
    let full = |i: usize| f64::from(FIELDS[i].num) * 10f64.powi(FIELDS[i].exp.into()) * 32768.0;
    assert!((full(0) / (4.0 * 9.80665) - 1.0).abs() < 1e-5);
    assert!((full(3) / 1000f64.to_radians() - 1.0).abs() < 1e-5);
    assert_eq!(ACCEL_1G * 4, 32768);
}

#[test]
fn mounting_turns_the_board_into_the_robot() {
    // on its back, the X arrow still to the front: gravity comes in on the board's -z
    let upside_down = Axes::new(Axis::X, Axis::NegY, Axis::NegZ).unwrap();
    let s = Sample {
        accel: [10, 20, -8192],
        gyro: [1, 2, i16::MIN],
    };
    assert_eq!(upside_down.apply(&s), [10, -20, 8192, 1, -2, 32768]);
    assert_eq!(Axes::FLAT.apply(&s), [10, 20, -8192, 1, 2, -32768]);
}

#[test]
fn a_mirrored_mounting_does_not_exist() {
    assert!(Axes::new(Axis::X, Axis::Y, Axis::NegZ).is_none());
    assert!(Axes::new(Axis::X, Axis::X, Axis::Z).is_none());
    assert!(Axes::new(Axis::NegY, Axis::X, Axis::Z).is_some());
}

#[test]
fn the_offset_is_found_only_when_still() {
    let mut z = Zero::new();
    let reading = |n: i32, turning: i32| [0, 0, 8192, 100 + n % 5 + turning, -60 - n % 3, 7];
    for n in 0..500 {
        let mut v = reading(n, (n % 40) * 20); // being carried around
        assert!(!z.apply(&mut v));
    }
    let when = (0..200).find(|&n| z.apply(&mut reading(n, 0))).unwrap();
    assert!((127..=170).contains(&when), "found after {when}");
    let mut v = reading(2, 0);
    z.apply(&mut v);
    assert_eq!(v, [0, 0, 8192, 0, -1, 0]);
    let mut v = reading(2, 3000); // turning again: the offset stays
    z.apply(&mut v);
    assert_eq!(v[3], 3000);
}
