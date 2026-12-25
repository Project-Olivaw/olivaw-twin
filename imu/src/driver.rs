//! Find it, set it up, read it.

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::i2c::I2c;
use olivaw_wire::{Field, Ty};

/// Registers of the MPU-6500 register map, and what is written to them.
pub(crate) mod regs {
    pub const SMPLRT_DIV: u8 = 0x19;
    pub const CONFIG: u8 = 0x1A;
    pub const GYRO_CONFIG: u8 = 0x1B;
    pub const ACCEL_CONFIG: u8 = 0x1C;
    pub const ACCEL_CONFIG2: u8 = 0x1D;
    pub const ACCEL_XOUT_H: u8 = 0x3B;
    pub const PWR_MGMT_1: u8 = 0x6B;
    pub const WHO_AM_I: u8 = 0x75;

    pub const RESET: u8 = 0x80;
    pub const CLOCK_PLL: u8 = 0x01;
    pub const LOWPASS_41_HZ: u8 = 3;
    pub const GYRO_1000_DPS: u8 = 2 << 3;
    pub const ACCEL_4_G: u8 = 1 << 3;
    /// MPU-6500, MPU-9250 and MPU-9255: the same registers for what is used here.
    pub const KNOWN: [u8; 3] = [0x70, 0x71, 0x73];
}

/// Counts of the accelerometer for one g.
pub const ACCEL_1G: i32 = 8192;

/// The group `imu` of the telemetry, for the values [`Axes::apply`](crate::Axes::apply) returns.
pub const FIELDS: [Field; 6] = {
    // full scale over 32768: 4 g of 9.80665 m/s2, and 1000 deg/s
    const fn a(name: &'static str) -> Field {
        Field::new(name, "m/s2", Ty::I16, 119_710, -8)
    }
    const fn g(name: &'static str) -> Field {
        Field::new(name, "rad/s", Ty::I16, 532_632, -9)
    }
    [a("ax"), a("ay"), a("az"), g("gx"), g("gy"), g("gz")]
};

/// Why there is no reading.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error<E> {
    /// The bus failed: nothing answered at the address, a loose wire, no pull-ups.
    Bus(E),
    /// Something answered, with an identity that is not a known chip.
    UnknownChip(u8),
}

/// Raw counts, board axes.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Sample {
    /// Accelerometer.
    pub accel: [i16; 3],
    /// Gyro.
    pub gyro: [i16; 3],
}

/// The sensor on its bus.
pub struct Mpu6500<I> {
    i2c: I,
    addr: u8,
}

impl<I: I2c> Mpu6500<I> {
    /// Address with the AD0 pin low or free, as on a GY-6500 board.
    pub const ADDRESS: u8 = 0x68;

    /// Nothing is sent yet.
    #[must_use]
    pub const fn new(i2c: I, addr: u8) -> Self {
        Self { i2c, addr }
    }

    /// Check the chip and set it up. Takes about 120 ms. May be called again after an error.
    ///
    /// # Errors
    /// [`Error::Bus`] or [`Error::UnknownChip`].
    pub async fn init(&mut self, delay: &mut impl DelayNs) -> Result<(), Error<I::Error>> {
        let mut who = [0u8];
        self.i2c
            .write_read(self.addr, &[regs::WHO_AM_I], &mut who)
            .await
            .map_err(Error::Bus)?;
        if !regs::KNOWN.contains(&who[0]) {
            return Err(Error::UnknownChip(who[0]));
        }
        self.write(regs::PWR_MGMT_1, regs::RESET).await?;
        delay.delay_ms(100).await;
        for (reg, value) in [
            (regs::PWR_MGMT_1, regs::CLOCK_PLL),
            (regs::SMPLRT_DIV, 0),
            (regs::CONFIG, regs::LOWPASS_41_HZ),
            (regs::GYRO_CONFIG, regs::GYRO_1000_DPS),
            (regs::ACCEL_CONFIG, regs::ACCEL_4_G),
            (regs::ACCEL_CONFIG2, regs::LOWPASS_41_HZ),
        ] {
            self.write(reg, value).await?;
        }
        delay.delay_ms(20).await;
        Ok(())
    }

    /// Accelerometer and gyro of the same moment, in one transfer of 14 bytes (0.4 ms at 400 kHz).
    ///
    /// # Errors
    /// [`Error::Bus`].
    pub async fn read(&mut self) -> Result<Sample, Error<I::Error>> {
        let mut b = [0u8; 14];
        self.i2c
            .write_read(self.addr, &[regs::ACCEL_XOUT_H], &mut b)
            .await
            .map_err(Error::Bus)?;
        let w = |i: usize| i16::from_be_bytes([b[i], b[i + 1]]);
        // bytes 6 and 7 are the temperature
        Ok(Sample {
            accel: [w(0), w(2), w(4)],
            gyro: [w(8), w(10), w(12)],
        })
    }

    async fn write(&mut self, reg: u8, value: u8) -> Result<(), Error<I::Error>> {
        self.i2c.write(self.addr, &[reg, value]).await.map_err(Error::Bus)
    }
}
