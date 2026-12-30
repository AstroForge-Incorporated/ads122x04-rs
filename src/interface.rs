//! I2C/UART interfaces

use embedded_hal::i2c;
use embedded_hal_nb::serial;
use nb::block;

use crate::registers::*;
use crate::{private, Error};

/// I2C interface
#[derive(Debug)]
pub struct I2cInterface<I2C> {
    pub(crate) i2c: I2C,
    pub(crate) address: u8,
    pub(crate) crc: Crc,
}

/// UART interface
#[derive(Debug)]
pub struct SerialInterface<UART> {
    pub(crate) serial: UART,
    pub(crate) crc: Crc,
}

/// Compute the CRC-16/CCITT-FALSE checksum used by the ADS1x2x04 data integrity mode
/// (polynomial 0x1021, initial value 0xFFFF, no reflection, no final XOR).
pub fn crc16_ccitt(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &byte in data {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// Verify that the last two bytes of `frame` are the big-endian CRC16 of the preceding bytes
fn check_crc16<E>(frame: &[u8]) -> Result<(), Error<E>> {
    let (payload, crc) = frame.split_at(frame.len() - 2);
    if crc16_ccitt(payload) == u16::from_be_bytes([crc[0], crc[1]]) {
        Ok(())
    } else {
        Err(Error::Crc)
    }
}

/// Write data
pub trait WriteData: private::Sealed {
    /// Error type
    type Error;
    /// Write to an u8 register
    fn write_register(&mut self, register: u8, data: u8) -> Result<(), Self::Error>;
    /// Write data. The first element corresponds to the starting address.
    fn write_data(&mut self, payload: u8) -> Result<(), Self::Error>;
}

impl<I2C, E> WriteData for I2cInterface<I2C>
where
    I2C: i2c::I2c<Error = E>,
{
    type Error = Error<E>;
    fn write_register(&mut self, register: u8, data: u8) -> Result<(), Self::Error> {
        let register = Commands::WReg as u8 | (register << 2); // write command
        self.i2c
            .write(self.address, &[register, data])
            .map_err(Error::CommError)
    }

    fn write_data(&mut self, payload: u8) -> Result<(), Self::Error> {
        self.i2c
            .write(self.address, &[payload])
            .map_err(Error::CommError)
    }
}

impl<UART, E> WriteData for SerialInterface<UART>
where
    UART: serial::Write<u8, Error = E> + serial::Read<u8, Error = E>,
{
    type Error = Error<E>;
    fn write_register(&mut self, register: u8, data: u8) -> Result<(), Self::Error> {
        let register = Commands::WReg as u8 | (register << 2); // write command
        for byte in [0x55, register, data] {
            block!(self.serial.write(byte)).map_err(Error::CommError)?;
        }
        block!(self.serial.flush()).map_err(Error::CommError)
    }

    fn write_data(&mut self, payload: u8) -> Result<(), Self::Error> {
        for byte in [0x55, payload] {
            block!(self.serial.write(byte)).map_err(Error::CommError)?;
        }
        block!(self.serial.flush()).map_err(Error::CommError)
    }
}

/// Read data
pub trait ReadData: private::Sealed {
    /// Error type
    type Error;
    /// Read an u8 register
    fn read_register(&mut self, register: u8) -> Result<u8, Self::Error>;
    /// Read some data. The first element corresponds to the starting address.
    fn read_data(&mut self) -> Result<u32, Self::Error>;
    /// Set the data integrity mode the interface expects when reading
    fn set_crc_mode(&mut self, crc: Crc);
}

impl<I2C, E> ReadData for I2cInterface<I2C>
where
    I2C: i2c::I2c<Error = E>,
{
    type Error = Error<E>;
    fn set_crc_mode(&mut self, crc: Crc) {
        self.crc = crc;
    }

    fn read_register(&mut self, register: u8) -> Result<u8, Self::Error> {
        let register = Commands::RReg as u8 | (register << 2); // read command
        let mut buffer = [0u8; 3];
        let len = match self.crc {
            Crc::Crc16 => 3,
            _ => 1,
        };
        self.i2c
            .write_read(self.address, &[register], &mut buffer[..len])
            .map_err(Error::CommError)?;
        if let Crc::Crc16 = self.crc {
            check_crc16(&buffer)?;
        }
        Ok(buffer[0])
    }

    fn read_data(&mut self) -> Result<u32, Self::Error> {
        let mut buffer = [0u8; 5];
        let len = match self.crc {
            Crc::Crc16 => 5,
            _ => 3,
        };
        self.i2c
            .write_read(self.address, &[Commands::RData as u8], &mut buffer[..len])
            .map_err(Error::CommError)?;
        if let Crc::Crc16 = self.crc {
            check_crc16(&buffer)?;
        }
        let msb = buffer[0];
        let csb = buffer[1];
        let lsb = buffer[2];
        Ok((msb as u32) << 16 | (csb as u32) << 8 | (lsb as u32))
    }
}

impl<UART, E> ReadData for SerialInterface<UART>
where
    UART: serial::Write<u8, Error = E> + serial::Read<u8, Error = E>,
{
    type Error = Error<E>;
    fn set_crc_mode(&mut self, crc: Crc) {
        self.crc = crc;
    }

    fn read_register(&mut self, register: u8) -> Result<u8, Self::Error> {
        let register = Commands::RReg as u8 | (register << 2); // read command
        for byte in [0x55, register] {
            block!(self.serial.write(byte)).map_err(Error::CommError)?;
        }
        block!(self.serial.flush()).map_err(Error::CommError)?;
        let mut buffer = [0u8; 3];
        let len = match self.crc {
            Crc::Crc16 => 3,
            _ => 1,
        };
        for byte in buffer[..len].iter_mut() {
            *byte = block!(self.serial.read()).map_err(Error::CommError)?;
        }
        if let Crc::Crc16 = self.crc {
            check_crc16(&buffer)?;
        }
        Ok(buffer[0])
    }

    fn read_data(&mut self) -> Result<u32, Self::Error> {
        for byte in [0x55, Commands::RData as u8] {
            block!(self.serial.write(byte)).map_err(Error::CommError)?;
        }
        block!(self.serial.flush()).map_err(Error::CommError)?;
        let mut buffer = [0u8; 5];
        let len = match self.crc {
            Crc::Crc16 => 5,
            _ => 3,
        };
        for byte in buffer[..len].iter_mut() {
            *byte = block!(self.serial.read()).map_err(Error::CommError)?;
        }
        if let Crc::Crc16 = self.crc {
            check_crc16(&buffer)?;
        }
        let msb = buffer[0];
        let csb = buffer[1];
        let lsb = buffer[2];
        Ok((msb as u32) << 16 | (csb as u32) << 8 | (lsb as u32))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc16_ccitt_check_value() {
        // Standard CRC-16/CCITT-FALSE check value
        assert_eq!(crc16_ccitt(b"123456789"), 0x29B1);
    }

    #[test]
    fn check_crc16_accepts_valid_and_rejects_corrupt_frames() {
        let data = [0x12, 0x34, 0x56];
        let crc = crc16_ccitt(&data).to_be_bytes();
        let mut frame = [data[0], data[1], data[2], crc[0], crc[1]];
        assert_eq!(check_crc16::<()>(&frame), Ok(()));
        frame[1] ^= 0x01;
        assert_eq!(check_crc16::<()>(&frame), Err(Error::Crc));
    }
}
