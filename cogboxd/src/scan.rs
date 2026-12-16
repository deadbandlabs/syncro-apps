use std::fs;
use std::path::Path;

use crate::evdev_util::event_num;

use syncro_protocol::{
    DEV_CAP_ABS_OTHER, DEV_CAP_ABS_X, DEV_CAP_ABS_Y, DEV_CAP_FF_CONSTANT, DEV_CAP_KEYS,
    DEV_CAP_REL, DEV_ROLE_NONE, DevClass, DevInfo,
};

/// Scanned device data without opening evdev.
#[derive(Clone, Debug)]
pub(crate) struct ScannedDev {
    pub(crate) event_num: u8,
    pub(crate) name: String,
    pub(crate) vendor: u16,
    pub(crate) product: u16,
    pub(crate) caps: u32,
}

/// MSW-first kernel bitmap; omitted leading words are zero.
///
/// Parse right-to-left; skip malformed words.
fn bitmap_bits(s: &str, word_bits: u32) -> Vec<u32> {
    let mut out = Vec::new();
    for (i, tok) in s.split_whitespace().rev().enumerate() {
        let base = i as u32 * word_bits;
        // Kernel words fit u64.
        let word = match u64::from_str_radix(tok, 16) {
            Ok(w) => w,
            Err(_) => continue,
        };
        for b in 0..word_bits {
            if (word >> b) & 1 == 1 {
                out.push(base + b);
            }
        }
    }
    out
}

/// Map sysfs capability bitmaps to protocol caps.
fn caps_from_bitmaps(abs: &str, key: &str, rel: &str, ff: &str, word_bits: u32) -> u32 {
    let mut caps = 0u32;
    let abs_bits = bitmap_bits(abs, word_bits);
    if abs_bits.contains(&0x00) {
        caps |= DEV_CAP_ABS_X;
    }
    if abs_bits.contains(&0x01) {
        caps |= DEV_CAP_ABS_Y;
    }
    if abs_bits.iter().any(|b| *b > 0x01) {
        caps |= DEV_CAP_ABS_OTHER;
    }
    if bitmap_bits(ff, word_bits).contains(&0x52) {
        caps |= DEV_CAP_FF_CONSTANT;
    }
    if !bitmap_bits(key, word_bits).is_empty() {
        caps |= DEV_CAP_KEYS;
    }
    if !bitmap_bits(rel, word_bits).is_empty() {
        caps |= DEV_CAP_REL;
    }
    caps
}

/// Classify protocol capability bits.
pub(crate) fn classify(caps: u32) -> DevClass {
    let main = (caps & (DEV_CAP_ABS_X | DEV_CAP_ABS_Y | DEV_CAP_FF_CONSTANT))
        == (DEV_CAP_ABS_X | DEV_CAP_ABS_Y | DEV_CAP_FF_CONSTANT);
    if main {
        DevClass::MainCandidate
    } else if caps
        & (DEV_CAP_KEYS | DEV_CAP_ABS_OTHER | DEV_CAP_REL | DEV_CAP_ABS_X | DEV_CAP_ABS_Y)
        != 0
    {
        DevClass::Accessory
    } else {
        DevClass::Other
    }
}

/// Board platform keys (user button), owned by syncro-os userbtn-default
fn is_platform_keys(name: &str) -> bool {
    matches!(name, "gpio-keys" | "gpio-keys-polled")
}

/// Read sysfs attribute, trimming its trailing newline.
fn read_attr(path: &Path) -> Option<String> {
    fs::read_to_string(path)
        .ok()
        .map(|s| s.trim_end().to_string())
}

/// Parse sysfs hexadecimal `u16`.
fn parse_hex_u16(s: &str) -> Option<u16> {
    u16::from_str_radix(s.trim(), 16).ok()
}

/// Scan sysfs input devices without opening event nodes.
///
/// Event-node opens can stall the 1 kHz loop via usbhid. `word_bits` matches
/// kernel `BITS_PER_LONG`; skip incomplete nodes.
fn scan_in(sys_root: &Path, word_bits: u32) -> Vec<ScannedDev> {
    let parse = |path: &Path| -> Option<ScannedDev> {
        let event_num = event_num(path)?;
        let dev = path.join("device");
        let name = read_attr(&dev.join("name")).filter(|n| !is_platform_keys(n))?;
        let vendor = parse_hex_u16(&read_attr(&dev.join("id/vendor"))?)?;
        let product = parse_hex_u16(&read_attr(&dev.join("id/product"))?)?;
        let abs = read_attr(&dev.join("capabilities/abs"))?;
        let key = read_attr(&dev.join("capabilities/key"))?;
        let rel = read_attr(&dev.join("capabilities/rel"))?;
        let ff = read_attr(&dev.join("capabilities/ff"))?;
        let caps = caps_from_bitmaps(&abs, &key, &rel, &ff, word_bits);
        Some(ScannedDev {
            event_num,
            name,
            vendor,
            product,
            caps,
        })
    };
    let mut devs: Vec<ScannedDev> = match fs::read_dir(sys_root) {
        Ok(rd) => rd
            .filter_map(Result::ok)
            .flat_map(|ent| parse(&ent.path()))
            .collect(),
        Err(_) => Vec::new(),
    };
    devs.sort_by_key(|d| d.event_num);
    devs
}

/// Scan sysfs devices for role resolution without opening event nodes.
pub(crate) fn scan() -> Vec<ScannedDev> {
    scan_in(Path::new("/sys/class/input"), usize::BITS)
}

/// Return raw evdev key codes from a device's sysfs bitmap.
fn enumerate_buttons_in(root: &Path, event_num: u8, word_bits: u32) -> Vec<u16> {
    let path = root.join(format!("event{event_num}/device/capabilities/key"));
    match read_attr(&path) {
        Some(s) => bitmap_bits(&s, word_bits)
            .into_iter()
            .filter_map(|b| u16::try_from(b).ok())
            .collect(),
        None => Vec::new(),
    }
}

/// Enumerate buttons from `/sys/class/input/event{N}`.
pub(crate) fn enumerate_buttons(event_num: u8) -> Vec<u16> {
    enumerate_buttons_in(Path::new("/sys/class/input"), event_num, usize::BITS)
}

impl ScannedDev {
    /// Build wire record; binding supplies role and flags.
    pub(crate) fn to_dev_info(&self, idx: u8, total: u8) -> DevInfo {
        let mut info = DevInfo {
            idx,
            total,
            event_num: self.event_num,
            class: classify(self.caps) as u8,
            bound_role: DEV_ROLE_NONE,
            flags: 0,
            vendor: self.vendor,
            product: self.product,
            caps: self.caps,
            ..Default::default()
        };
        info.set_name(&self.name);
        info
    }
}

#[cfg(test)]
mod tests;
