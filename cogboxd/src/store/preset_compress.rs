//! V3 preset compression for UBIFS storage
//!
//! PRSC replaces on-disk PRST blobs

use syncro_protocol::preset::{
    Crc32, PRESET_BLOB_HEADER_LEN, PRESET_BLOB_MAGIC, PRESET_BLOB_VERSION, PresetBlob,
    preset_blob_len,
};

pub const PRESET_COMPRESSED_MAGIC: [u8; 4] = *b"PRSC";

/// PRSC format version, independent of [`PRESET_BLOB_VERSION`]
const PRSC_VERSION: u8 = 1;

// PRSC uses 61-byte PRST header with replacement magic and version
// Dictionary and opcode stream follow
const MODE_OFF: usize = 5;
const COUNT_OFF: usize = 7;
const CRC_OFF: usize = 9;
const NAME_OFF: usize = 13;

/// PRST entry: id(2) + value(4)
const ENTRY_LEN: usize = 6;
/// Dictionary limit for u8 indices
const DICT_MAX: usize = 15;

/// id(2) + value(4)
const OP_LITERAL: u8 = 0x00;
/// group_hi(1) + first_lo(1) + count(1): sequential zero-valued ids
const OP_ZERO_RUN: u8 = 0x01;
/// id(2): single zero-valued id
const OP_ZERO_ID: u8 = 0x02;
/// id(2) + dict_idx(1)
const OP_DICT: u8 = 0x03;

/// Whether data starts with PRSC magic
pub fn is_compressed(data: &[u8]) -> bool {
    data.len() >= 4 && data[0..4] == PRESET_COMPRESSED_MAGIC
}

/// Compress verified PRST blob; `None` if invalid
/// Returns original bytes when compression does not save space
pub fn compress(blob: &[u8]) -> Option<Vec<u8>> {
    let parsed = PresetBlob::parse(blob)?;

    // Dictionary: frequent nonzero values occurring at least twice
    let mut freq: Vec<([u8; 4], u32)> = Vec::new();
    for (_, value) in parsed.entries() {
        let val_bytes = value.to_le_bytes();
        if val_bytes == [0; 4] {
            continue;
        }
        if let Some(pos) = freq.iter().position(|(b, _)| *b == val_bytes) {
            freq[pos].1 += 1;
        } else {
            freq.push((val_bytes, 1));
        }
    }
    freq.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
    let dict: Vec<[u8; 4]> = freq
        .into_iter()
        .take(DICT_MAX)
        .filter(|(_, c)| *c >= 2)
        .map(|(b, _)| b)
        .collect();

    let mut out = Vec::with_capacity(blob.len());

    // PRSC header: PRST fields from mode onward; CRC updated below
    out.extend_from_slice(&PRESET_COMPRESSED_MAGIC);
    out.push(PRSC_VERSION);
    out.extend_from_slice(&blob[MODE_OFF..PRESET_BLOB_HEADER_LEN]);

    out.push(dict.len() as u8);
    for d in &dict {
        out.extend_from_slice(d);
    }

    let mut zero_run_first_id: Option<u16> = None;
    let mut zero_run_count: u8 = 0;

    fn flush_run(out: &mut Vec<u8>, first_id: Option<u16>, count: u8) {
        let Some(first_id) = first_id else { return };
        if count > 1 {
            out.push(OP_ZERO_RUN);
            out.push((first_id >> 8) as u8);
            out.push(first_id as u8);
            out.push(count);
        } else {
            out.push(OP_ZERO_ID);
            out.extend_from_slice(&first_id.to_le_bytes());
        }
    }

    for (id, value) in parsed.entries() {
        let val_bytes = value.to_le_bytes();

        if val_bytes == [0; 4] {
            // Require sequential ids in one high-byte group
            let extends_run = zero_run_first_id.is_some_and(|first| {
                id >> 8 == first >> 8
                    && zero_run_count < 255
                    && first as u32 + zero_run_count as u32 == id as u32
            });
            if extends_run {
                zero_run_count += 1;
            } else {
                flush_run(&mut out, zero_run_first_id, zero_run_count);
                zero_run_first_id = Some(id);
                zero_run_count = 1;
            }
        } else {
            flush_run(&mut out, zero_run_first_id, zero_run_count);
            zero_run_first_id = None;

            if let Some(idx) = dict.iter().position(|d| *d == val_bytes) {
                out.push(OP_DICT);
                out.extend_from_slice(&id.to_le_bytes());
                out.push(idx as u8);
            } else {
                out.push(OP_LITERAL);
                out.extend_from_slice(&id.to_le_bytes());
                out.extend_from_slice(&val_bytes);
            }
        }
    }
    flush_run(&mut out, zero_run_first_id, zero_run_count);

    let crc = crc_compressed(&out);
    out[CRC_OFF..NAME_OFF].copy_from_slice(&crc.to_le_bytes());

    if out.len() >= blob.len() {
        Some(blob.to_vec())
    } else {
        Some(out)
    }
}

/// Decode PRSC to verified PRST after checking both CRCs
pub fn decompress(data: &[u8]) -> Option<Vec<u8>> {
    if data.len() < PRESET_BLOB_HEADER_LEN + 1 {
        return None;
    }
    if data[0..4] != PRESET_COMPRESSED_MAGIC || data[4] != PRSC_VERSION {
        return None;
    }

    let stored_crc = u32::from_le_bytes(data[CRC_OFF..NAME_OFF].try_into().unwrap());
    if stored_crc != crc_compressed(data) {
        return None;
    }

    let count = u16::from_le_bytes([data[COUNT_OFF], data[COUNT_OFF + 1]]) as usize;
    let dict_count = data[PRESET_BLOB_HEADER_LEN] as usize;
    if dict_count > DICT_MAX {
        return None;
    }

    let dict_end = PRESET_BLOB_HEADER_LEN + 1 + dict_count * 4;
    if data.len() < dict_end {
        return None;
    }

    let dict: Vec<[u8; 4]> = (0..dict_count)
        .map(|i| {
            let off = PRESET_BLOB_HEADER_LEN + 1 + i * 4;
            data[off..off + 4].try_into().unwrap()
        })
        .collect();

    let mut output = vec![0u8; preset_blob_len(count as u16)];

    // Restore PRST header; recompute CRC below
    output[0..4].copy_from_slice(&PRESET_BLOB_MAGIC);
    output[4] = PRESET_BLOB_VERSION;
    output[MODE_OFF..PRESET_BLOB_HEADER_LEN]
        .copy_from_slice(&data[MODE_OFF..PRESET_BLOB_HEADER_LEN]);

    let entry_off = |idx: usize| PRESET_BLOB_HEADER_LEN + idx * ENTRY_LEN;
    let mut pos = dict_end;
    let mut entry_idx: usize = 0;

    while pos < data.len() {
        let opcode = data[pos];
        pos += 1;

        match opcode {
            OP_LITERAL => {
                if pos + ENTRY_LEN > data.len() || entry_idx >= count {
                    return None;
                }
                let off = entry_off(entry_idx);
                output[off..off + ENTRY_LEN].copy_from_slice(&data[pos..pos + ENTRY_LEN]);
                pos += ENTRY_LEN;
                entry_idx += 1;
            }
            OP_ZERO_RUN => {
                if pos + 3 > data.len() {
                    return None;
                }
                let group_hi = data[pos];
                let first_lo = data[pos + 1] as usize;
                let run_count = data[pos + 2] as usize;
                pos += 3;
                // Reject runs crossing a high-byte group
                if first_lo + run_count > 256 || entry_idx + run_count > count {
                    return None;
                }
                for n in 0..run_count {
                    let id = ((group_hi as u16) << 8) | (first_lo + n) as u16;
                    let off = entry_off(entry_idx + n);
                    output[off..off + 2].copy_from_slice(&id.to_le_bytes());
                }
                entry_idx += run_count;
            }
            OP_ZERO_ID => {
                if pos + 2 > data.len() || entry_idx >= count {
                    return None;
                }
                let off = entry_off(entry_idx);
                output[off..off + 2].copy_from_slice(&data[pos..pos + 2]);
                pos += 2;
                entry_idx += 1;
            }
            OP_DICT => {
                if pos + 3 > data.len() || entry_idx >= count {
                    return None;
                }
                let dict_idx = data[pos + 2] as usize;
                if dict_idx >= dict.len() {
                    return None;
                }
                let off = entry_off(entry_idx);
                output[off..off + 2].copy_from_slice(&data[pos..pos + 2]);
                output[off + 2..off + ENTRY_LEN].copy_from_slice(&dict[dict_idx]);
                pos += 3;
                entry_idx += 1;
            }
            _ => return None,
        }
    }

    if entry_idx != count {
        return None;
    }

    let crc = {
        let mut c = Crc32::new();
        c.update(&output[..CRC_OFF]);
        c.update(&output[NAME_OFF..]);
        c.finalize()
    };
    output[CRC_OFF..NAME_OFF].copy_from_slice(&crc.to_le_bytes());

    PresetBlob::parse(&output)?;
    Some(output)
}

fn crc_compressed(data: &[u8]) -> u32 {
    let mut c = Crc32::new();
    c.update(&data[..CRC_OFF]);
    c.update(&data[NAME_OFF..]);
    c.finalize()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::make_blob;

    #[test]
    fn zero_run_no_lo_wrap() {
        // 0x20ff -> 0x2000 wraps low byte, reject run
        // Padding selects PRSC encoding
        let mut entries: Vec<(u16, f32)> = vec![(0x20FF, 0.0), (0x2000, 0.0)];
        entries.extend((0x3000..0x3020).map(|i| (i, 0.0)));
        let blob = make_blob(0, b"wrap", &entries);
        let compressed = compress(&blob).expect("compress failed");
        assert!(is_compressed(&compressed), "expected compressed form");
        let decompressed = decompress(&compressed).expect("decompress failed");
        assert_eq!(blob, decompressed);
    }

    #[test]
    fn decompress_rejects() {
        let zeros: Vec<(u16, f32)> = (0..40).map(|i| (i, 0.0)).collect();

        let mut bad_crc = compress(&make_blob(0, b"crc", &[(0, 0.0), (1, 0.0)])).unwrap();
        bad_crc[62] ^= 0xFF;
        assert!(decompress(&bad_crc).is_none(), "bad crc");

        assert!(
            decompress(&make_blob(0, b"bad", &[(0, 1.0)])).is_none(),
            "bad magic"
        );

        let mut bad_ver = compress(&make_blob(0, b"ver", &zeros)).unwrap();
        assert!(is_compressed(&bad_ver), "expected compressed form");
        bad_ver[4] = PRSC_VERSION + 1;
        // Recompute CRC to isolate version rejection
        let crc = crc_compressed(&bad_ver);
        bad_ver[CRC_OFF..NAME_OFF].copy_from_slice(&crc.to_le_bytes());
        assert!(decompress(&bad_ver).is_none(), "unknown version");
    }

    #[test]
    fn passthrough_no_savings() {
        let entries: Vec<(u16, f32)> = (0..10).map(|i| (i, i as f32 * 0.1 + 0.5)).collect();
        let blob = make_blob(0, b"unique", &entries);
        let result = compress(&blob).expect("compress failed");
        assert_eq!(result, blob);
    }

    #[test]
    fn all_opcodes() {
        let entries = vec![
            // OP_ZERO_RUN for sequential ids in one group
            (0x2000, 0.0),
            (0x2001, 0.0),
            (0x2002, 0.0),
            // OP_ZERO_ID for nonsequential ids in separate groups
            (0x2000, 0.0),
            (0x2100, 0.0),
            // OP_DICT for repeated value
            (0x3000, 1.0),
            (0x3001, 1.0),
            (0x3002, 1.0),
            // OP_LITERAL for unique nonzero value
            (0x4000, 42.0),
        ];
        let blob = make_blob(0, b"opcodes", &entries);
        let compressed = compress(&blob).expect("compress failed");
        let decompressed = decompress(&compressed).expect("decompress failed");
        assert_eq!(blob, decompressed);
    }
}
