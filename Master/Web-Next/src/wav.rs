//! RIFF/WAVE output for little-endian, signed 16-bit mono PCM.

use std::io::{self, Write};

pub(crate) const CHANNELS: u16 = 1;
const BITS_PER_SAMPLE: u16 = 16;
pub(crate) const BYTES_PER_FRAME: u16 = CHANNELS * (BITS_PER_SAMPLE / 8);

/// Write a complete WAV, discarding an incomplete final PCM frame.
pub(crate) fn write_pcm16_mono(
    mut output: impl Write,
    pcm: &[u8],
    sample_rate: u32,
) -> io::Result<()> {
    let frame_bytes = usize::from(BYTES_PER_FRAME);
    let data_len = pcm.len() - pcm.len() % frame_bytes;
    let data_size = data_len as u32;
    let mut header = [0; 44];
    header[0..4].copy_from_slice(b"RIFF");
    header[4..8].copy_from_slice(&36u32.saturating_add(data_size).to_le_bytes());
    header[8..16].copy_from_slice(b"WAVEfmt ");
    header[16..20].copy_from_slice(&16u32.to_le_bytes());
    header[20..22].copy_from_slice(&1u16.to_le_bytes()); // PCM
    header[22..24].copy_from_slice(&CHANNELS.to_le_bytes());
    header[24..28].copy_from_slice(&sample_rate.to_le_bytes());
    header[28..32].copy_from_slice(&(sample_rate * u32::from(BYTES_PER_FRAME)).to_le_bytes());
    header[32..34].copy_from_slice(&BYTES_PER_FRAME.to_le_bytes());
    header[34..36].copy_from_slice(&BITS_PER_SAMPLE.to_le_bytes());
    header[36..40].copy_from_slice(b"data");
    header[40..44].copy_from_slice(&data_size.to_le_bytes());
    output.write_all(&header)?;
    output.write_all(&pcm[..data_len])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wav_header_valid_and_truncates_odd_byte() {
        let mut wav = Vec::new();
        write_pcm16_mono(&mut wav, &[1, 2, 3, 4, 5], 16_000).unwrap();
        assert_eq!(wav.len(), 44 + 4);
        assert_eq!(&wav[0..4], b"RIFF");
        assert_eq!(u32::from_le_bytes(wav[4..8].try_into().unwrap()), 36 + 4);
        assert_eq!(&wav[8..16], b"WAVEfmt ");
        assert_eq!(u32::from_le_bytes(wav[16..20].try_into().unwrap()), 16);
        assert_eq!(u16::from_le_bytes(wav[20..22].try_into().unwrap()), 1); // PCM
        assert_eq!(u16::from_le_bytes(wav[22..24].try_into().unwrap()), 1); // mono
        assert_eq!(u32::from_le_bytes(wav[24..28].try_into().unwrap()), 16_000);
        assert_eq!(u32::from_le_bytes(wav[28..32].try_into().unwrap()), 32_000);
        assert_eq!(u16::from_le_bytes(wav[32..34].try_into().unwrap()), 2);
        assert_eq!(u16::from_le_bytes(wav[34..36].try_into().unwrap()), 16);
        assert_eq!(&wav[36..40], b"data");
        assert_eq!(u32::from_le_bytes(wav[40..44].try_into().unwrap()), 4);
        assert_eq!(&wav[44..48], &[1, 2, 3, 4]);
    }
}
