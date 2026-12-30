//! I2C/UART interfaces

use embedded_hal::i2c;
use embedded_hal_nb::serial;
use nb::block;

use crate::registers::*;
use crate::{private, Error};

const CRC_BYTES: usize = 2;
const REGISTER_BYTES: usize = 1;
const MAX_FRAME_BYTES: usize = Resolution::Bits24.data_bytes() + CRC_BYTES;

/// Worst-case frame: data bytes first, then the CRC when enabled
type FrameBuffer = [u8; MAX_FRAME_BYTES];

/// Byte layout of frames read from the device, which must track the device's resolution and
/// data integrity settings or reads are misframed.
#[derive(Debug, Copy, Clone)]
pub struct FrameFormat {
    pub(crate) resolution: Resolution,
    pub(crate) crc: Crc,
}

impl FrameFormat {
    pub(crate) fn new(resolution: Resolution) -> Self {
        FrameFormat {
            resolution,
            crc: Crc::Disabled,
        }
    }

    fn crc_bytes(self) -> usize {
        match self.crc {
            Crc::Crc16 => CRC_BYTES,
            _ => 0,
        }
    }

    /// Verify a conversion frame and return its data left-aligned to 24 bits, so 16-bit
    /// results share the 24-bit full-scale and sign conventions.
    fn parse_data<E>(self, buffer: &FrameBuffer) -> Result<u32, Error<E>> {
        let data = self.verify(buffer, self.resolution.data_bytes())?;
        Ok(match self.resolution {
            Resolution::Bits16 => (data[0] as u32) << 16 | (data[1] as u32) << 8,
            Resolution::Bits24 => (data[0] as u32) << 16 | (data[1] as u32) << 8 | data[2] as u32,
        })
    }

    /// Check the CRC that follows the first `data_bytes`, if enabled, and return the data bytes
    fn verify<E>(self, buffer: &FrameBuffer, data_bytes: usize) -> Result<&[u8], Error<E>> {
        let data = &buffer[..data_bytes];
        if let Crc::Crc16 = self.crc {
            let crc = u16::from_be_bytes([buffer[data_bytes], buffer[data_bytes + 1]]);
            if crc16_ccitt(data) != crc {
                return Err(Error::Crc);
            }
        }
        Ok(data)
    }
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

/// I2C interface
#[derive(Debug)]
pub struct I2cInterface<I2C> {
    pub(crate) i2c: I2C,
    pub(crate) address: u8,
    pub(crate) format: FrameFormat,
}

/// UART interface
#[derive(Debug)]
pub struct SerialInterface<UART> {
    pub(crate) serial: UART,
    pub(crate) format: FrameFormat,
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
    /// Read the latest conversion, left-aligned to 24 bits
    fn read_data(&mut self) -> Result<u32, Self::Error>;
    /// Frame layout the interface expects when reading
    fn format(&mut self) -> &mut FrameFormat;
}

impl<I2C, E> ReadData for I2cInterface<I2C>
where
    I2C: i2c::I2c<Error = E>,
{
    type Error = Error<E>;
    fn format(&mut self) -> &mut FrameFormat {
        &mut self.format
    }

    fn read_register(&mut self, register: u8) -> Result<u8, Self::Error> {
        let register = Commands::RReg as u8 | (register << 2); // read command
        let mut buffer: FrameBuffer = [0; MAX_FRAME_BYTES];
        let frame_len = REGISTER_BYTES + self.format.crc_bytes();
        self.i2c
            .write_read(self.address, &[register], &mut buffer[..frame_len])
            .map_err(Error::CommError)?;
        self.format
            .verify(&buffer, REGISTER_BYTES)
            .map(|data| data[0])
    }

    fn read_data(&mut self) -> Result<u32, Self::Error> {
        let mut buffer: FrameBuffer = [0; MAX_FRAME_BYTES];
        let frame_len = self.format.resolution.data_bytes() + self.format.crc_bytes();
        self.i2c
            .write_read(
                self.address,
                &[Commands::RData as u8],
                &mut buffer[..frame_len],
            )
            .map_err(Error::CommError)?;
        self.format.parse_data(&buffer)
    }
}

impl<UART, E> SerialInterface<UART>
where
    UART: serial::Write<u8, Error = E> + serial::Read<u8, Error = E>,
{
    fn command_and_read(&mut self, command: u8, frame: &mut [u8]) -> Result<(), Error<E>> {
        for byte in [0x55, command] {
            block!(self.serial.write(byte)).map_err(Error::CommError)?;
        }
        block!(self.serial.flush()).map_err(Error::CommError)?;
        for byte in frame.iter_mut() {
            *byte = block!(self.serial.read()).map_err(Error::CommError)?;
        }
        Ok(())
    }
}

impl<UART, E> ReadData for SerialInterface<UART>
where
    UART: serial::Write<u8, Error = E> + serial::Read<u8, Error = E>,
{
    type Error = Error<E>;
    fn format(&mut self) -> &mut FrameFormat {
        &mut self.format
    }

    fn read_register(&mut self, register: u8) -> Result<u8, Self::Error> {
        let register = Commands::RReg as u8 | (register << 2); // read command
        let mut buffer: FrameBuffer = [0; MAX_FRAME_BYTES];
        let frame_len = REGISTER_BYTES + self.format.crc_bytes();
        self.command_and_read(register, &mut buffer[..frame_len])?;
        self.format
            .verify(&buffer, REGISTER_BYTES)
            .map(|data| data[0])
    }

    fn read_data(&mut self) -> Result<u32, Self::Error> {
        let mut buffer: FrameBuffer = [0; MAX_FRAME_BYTES];
        let frame_len = self.format.resolution.data_bytes() + self.format.crc_bytes();
        self.command_and_read(Commands::RData as u8, &mut buffer[..frame_len])?;
        self.format.parse_data(&buffer)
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
    fn crc16_accepts_valid_and_rejects_corrupt_frames() {
        let format = FrameFormat {
            resolution: Resolution::Bits24,
            crc: Crc::Crc16,
        };
        let data = [0x12, 0x34, 0x56];
        let crc = crc16_ccitt(&data).to_be_bytes();
        let mut buffer: FrameBuffer = [data[0], data[1], data[2], crc[0], crc[1]];
        assert_eq!(format.verify::<()>(&buffer, data.len()), Ok(&data[..]));
        buffer[1] ^= 0x01;
        assert_eq!(format.verify::<()>(&buffer, data.len()), Err(Error::Crc));
    }
}
