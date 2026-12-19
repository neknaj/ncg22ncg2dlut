//! NCG2DLUT binary format 0.1.0, circuit specification 0.1.0.

use alloc::{collections::TryReserveError, vec::Vec};

#[derive(Debug)]
pub enum WriteError<E> {
    InvalidDimensions,
    WrongLutCount,
    Sink(E),
}

const CRC_TABLE: [u64; 256] = {
    let mut table = [0; 256];
    let mut i = 0;
    while i < 256 {
        let mut crc = (i as u64) << 56;
        let mut bit = 0;
        while bit < 8 {
            let carry = crc >> 63;
            crc = (crc << 1) ^ (carry * 0x42f0_e1eb_a9ea_3693);
            bit += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
};

fn update_crc(mut crc: u64, bytes: &[u8]) -> u64 {
    for &byte in bytes {
        crc = (crc << 8) ^ CRC_TABLE[((crc >> 56) as u8 ^ byte) as usize];
    }
    crc
}

/// Write a circuit with bounded scratch space and no heap allocation.
/// The callback receives zero-based (x, y) coordinates in row-major order
/// twice, first for CRC calculation and again for output. It must be stable.
pub fn write_with<E>(
    width: u32,
    height: u32,
    lut: impl Fn(u32, u32) -> u64,
    mut sink: impl FnMut(&[u8]) -> Result<(), E>,
) -> Result<(), WriteError<E>> {
    if width == 0 || height == 0 {
        return Err(WriteError::InvalidDimensions);
    }
    let mut header = [0u8; 64];
    header[..8].copy_from_slice(b"NCG2DLUT");
    header[8..12].copy_from_slice(&0x1000u32.to_le_bytes());
    header[12..16].copy_from_slice(&0x1000u32.to_le_bytes());
    header[16..24].copy_from_slice(&u64::from(width).to_le_bytes());
    header[24..32].copy_from_slice(&u64::from(height).to_le_bytes());
    header[40..44].copy_from_slice(&64u32.to_le_bytes());

    let cells = || (0..height).flat_map(|y| (0..width).map(move |x| (x, y)));
    let mut crc = update_crc(0, &header);
    for (x, y) in cells() {
        crc = update_crc(crc, &lut(x, y).to_le_bytes());
    }
    header[32..40].copy_from_slice(&crc.to_le_bytes());
    sink(&header).map_err(WriteError::Sink)?;
    let mut block = [0u8; 1024];
    let mut used = 0;
    for (x, y) in cells() {
        block[used..used + 8].copy_from_slice(&lut(x, y).to_le_bytes());
        used += 8;
        if used == block.len() {
            sink(&block).map_err(WriteError::Sink)?;
            used = 0;
        }
    }
    if used > 0 {
        sink(&block[..used]).map_err(WriteError::Sink)?;
    }
    Ok(())
}

/// Write row-major LUTs to a fallible byte sink.
pub fn write<E>(
    width: u32,
    height: u32,
    luts: &[u64],
    sink: impl FnMut(&[u8]) -> Result<(), E>,
) -> Result<(), WriteError<E>> {
    if u64::from(width) * u64::from(height) != luts.len() as u64 {
        return Err(WriteError::WrongLutCount);
    }
    write_with(
        width,
        height,
        |x, y| luts[y as usize * width as usize + x as usize],
        sink,
    )
}

/// Collect the complete file in memory.
pub fn encode(
    width: u32,
    height: u32,
    luts: &[u64],
) -> Result<Vec<u8>, WriteError<TryReserveError>> {
    let mut bytes = Vec::new();
    write(width, height, luts, |chunk| {
        bytes.try_reserve(chunk.len())?;
        bytes.extend_from_slice(chunk);
        Ok(())
    })?;
    Ok(bytes)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn specification_vectors() {
        assert_eq!(update_crc(0, b"123456789"), 0x6c40_df5f_0b49_7347);
        let one = encode(1, 1, &[0]).unwrap();
        assert_eq!(one.len(), 72);
        assert_eq!(&one[32..40], &0x9fa8_85d8_c793_0971u64.to_le_bytes());
        let four = encode(2, 2, &[0, 1, 1 << 63, 0x0123_4567_89ab_cdef]).unwrap();
        assert_eq!(four.len(), 96);
        assert_eq!(&four[32..40], &0x654d_895d_2688_20c8u64.to_le_bytes());
        assert_eq!(&four[88..], &[0xef, 0xcd, 0xab, 0x89, 0x67, 0x45, 0x23, 1]);
    }

    #[test]
    fn row_order_across_blocks() {
        let mut bytes = Vec::new();
        write_with(
            43,
            3,
            |x, y| u64::from(x + y * 43),
            |chunk| {
                bytes.extend_from_slice(chunk);
                Ok::<_, ()>(())
            },
        )
        .unwrap();
        assert_eq!(bytes.len(), 64 + 129 * 8);
        for (i, word) in bytes[64..].as_chunks::<8>().0.iter().enumerate() {
            assert_eq!(*word, (i as u64).to_le_bytes());
        }
    }

    #[test]
    fn errors() {
        assert!(matches!(
            encode(0, 1, &[]),
            Err(WriteError::InvalidDimensions)
        ));
        assert!(matches!(
            encode(u32::MAX, u32::MAX, &[]),
            Err(WriteError::WrongLutCount)
        ));
        assert!(matches!(
            write(1, 1, &[0], |_| Err(7)),
            Err(WriteError::Sink(7))
        ));
    }
}
