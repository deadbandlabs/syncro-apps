//! HID PID 1.01 force-feedback wheel report descriptor (one X axis)
//!
//! For Windows DirectInput and Linux hid-pidff, one Application collection
//! (one DirectInput device), each report usage names its Logical collection.
//!
//! f_hid answers GET_REPORT by report ID alone (type ignored)
//! Input and Feature IDs disjoint

use std::collections::BTreeMap;

pub const IN_JOY: u8 = 1;
pub const IN_STATE: u8 = 2;
pub const OUT_SET_EFFECT: u8 = 1;
pub const OUT_ENVELOPE: u8 = 2;
pub const OUT_CONDITION: u8 = 3;
pub const OUT_PERIODIC: u8 = 4;
pub const OUT_CONSTANT: u8 = 5;
pub const OUT_RAMP: u8 = 6;
pub const OUT_EFFECT_OP: u8 = 10;
pub const OUT_BLOCK_FREE: u8 = 11;
pub const OUT_DEVICE_CONTROL: u8 = 12;
pub const OUT_DEVICE_GAIN: u8 = 13;
pub const FEAT_CREATE_NEW: u8 = 17;
pub const FEAT_BLOCK_LOAD: u8 = 18;
pub const FEAT_POOL: u8 = 19;

/// Effect block indices 1..=MAX_EFFECTS
pub const MAX_EFFECTS: u8 = 40;
/// f_hid `report_length`: largest report incl. ID byte (Set Effect)
pub const REPORT_LENGTH: usize = 16;
// f_hid ep0 GET/SET data is MAX_REPORT_LENGTH 64
const _: () = assert!(REPORT_LENGTH <= 64);

/// PID usages in Set Effect / Create New Effect array order (index 1..=11)
const EFFECT_TYPES: [u32; 11] = [
    0x26, 0x27, 0x30, 0x31, 0x32, 0x33, 0x34, 0x40, 0x41, 0x42, 0x43,
];

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Kind {
    Input,
    Output,
    Feature,
}

/// Report wire length in bytes including ID byte
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Report {
    pub kind: Kind,
    pub id: u8,
    pub len: usize,
}

const MAIN: u8 = 0;
const GLOBAL: u8 = 1;
const LOCAL: u8 = 2;
const DATA_ARR: i64 = 0x00;
const DATA_VAR: i64 = 0x02;
const CNST_VAR: i64 = 0x03;
const GD: i64 = 0x01;
const BUTTON: i64 = 0x09;
const PID: i64 = 0x0F;
const ORDINAL: i64 = 0x0A;
const APPLICATION: i64 = 0x01;
const LOGICAL: i64 = 0x02;
const SECONDS: i64 = 0x1003;
const DEGREES: i64 = 0x0014;

/// Short-item writer that also sums main-item bits per (kind, report ID)
#[derive(Default)]
struct Builder {
    out: Vec<u8>,
    size: u32,
    count: u32,
    id: u8,
    bits: BTreeMap<(Kind, u8), u32>,
}

impl Builder {
    /// Smallest encoding, signed min/max fields in HID
    fn item(&mut self, tag: u8, typ: u8, value: i64, signed: bool) {
        let fits = |n: u32| {
            let (lo, hi) = if signed {
                (-(1i64 << (8 * n - 1)), (1i64 << (8 * n - 1)) - 1)
            } else {
                (0, (1i64 << (8 * n)) - 1)
            };
            (lo..=hi).contains(&value)
        };
        let n = [1u32, 2].into_iter().find(|&n| fits(n)).unwrap_or(4);
        let code = if n == 4 { 3 } else { n as u8 };
        self.out.push((tag << 4) | (typ << 2) | code);
        self.out
            .extend_from_slice(&value.to_le_bytes()[..n as usize]);
        if typ == GLOBAL {
            match tag {
                0x7 => self.size = value as u32,
                0x8 => self.id = value as u8,
                0x9 => self.count = value as u32,
                _ => {}
            }
        }
    }
    fn page(&mut self, p: i64) {
        self.item(0x0, GLOBAL, p, false);
    }
    fn usage(&mut self, u: i64) {
        self.item(0x0, LOCAL, u, false);
    }
    fn usage_ext(&mut self, pg: i64, u: i64) {
        self.item(0x0, LOCAL, (pg << 16) | u, false);
    }
    fn usage_range(&mut self, a: i64, b: i64) {
        self.item(0x1, LOCAL, a, false);
        self.item(0x2, LOCAL, b, false);
    }
    fn logical(&mut self, lo: i64, hi: i64) {
        self.item(0x1, GLOBAL, lo, true);
        self.item(0x2, GLOBAL, hi, true);
    }
    fn physical(&mut self, lo: i64, hi: i64) {
        self.item(0x3, GLOBAL, lo, true);
        self.item(0x4, GLOBAL, hi, true);
    }
    fn unit(&mut self, u: i64, exp: i64) {
        self.item(0x6, GLOBAL, u, false);
        self.item(0x5, GLOBAL, exp & 0xF, false);
    }
    fn size_count(&mut self, s: i64, c: i64) {
        self.item(0x7, GLOBAL, s, false);
        self.item(0x9, GLOBAL, c, false);
    }
    fn report_id(&mut self, i: u8) {
        self.item(0x8, GLOBAL, i as i64, false);
    }
    fn collection(&mut self, kind: i64) {
        self.item(0xA, MAIN, kind, false);
    }
    fn end(&mut self) {
        self.out.push(0xC0);
    }
    fn main(&mut self, kind: Kind, flags: i64) {
        let tag = match kind {
            Kind::Input => 0x8,
            Kind::Output => 0x9,
            Kind::Feature => 0xB,
        };
        self.item(tag, MAIN, flags, false);
        *self.bits.entry((kind, self.id)).or_default() += self.size * self.count;
    }

    fn block_index(&mut self) {
        self.page(PID);
        self.usage(0x22); // Effect Block Index
        self.logical(1, MAX_EFFECTS as i64);
        self.physical(0, 0);
        self.size_count(8, 1);
    }
    fn effect_type_array(&mut self, kind: Kind) {
        self.usage(0x25); // Effect Type
        self.collection(LOGICAL);
        for u in EFFECT_TYPES {
            self.usage(u as i64);
        }
        self.logical(1, EFFECT_TYPES.len() as i64);
        self.size_count(8, 1);
        self.main(kind, DATA_ARR);
        self.end();
    }
    fn time_ms(&mut self, u: i64) {
        self.page(PID);
        self.usage(u);
        self.logical(0, 32767);
        self.physical(0, 32767);
        self.unit(SECONDS, -3);
        self.size_count(16, 1);
        self.main(Kind::Output, DATA_VAR);
        self.unit(0, 0);
        self.physical(0, 0);
    }
    fn scalar(&mut self, u: i64, lo: i64, hi: i64, bits: i64) {
        self.page(PID);
        self.usage(u);
        self.logical(lo, hi);
        self.size_count(bits, 1);
        self.main(Kind::Output, DATA_VAR);
    }
    fn angle(&mut self) {
        self.logical(0, 35999);
        self.physical(0, 35999);
        self.unit(DEGREES, -2);
        self.size_count(16, 1);
        self.main(Kind::Output, DATA_VAR);
        self.unit(0, 0);
        self.physical(0, 0);
    }
    /// Open PID report with Logical collection named by report usage
    fn report(&mut self, u: i64, rid: u8) {
        self.page(PID);
        self.usage(u);
        self.collection(LOGICAL);
        self.report_id(rid);
    }
}

fn build() -> Builder {
    use Kind::{Feature, Input, Output};
    let mut b = Builder::default();
    b.page(GD);
    b.usage(0x04); // Joystick
    b.collection(APPLICATION);

    // Input 1: X axis + 32 buttons
    b.report_id(IN_JOY);
    b.page(GD);
    b.usage(0x01); // Pointer
    b.collection(0x00); // Physical
    b.usage(0x30);
    b.logical(-32767, 32767);
    b.size_count(16, 1);
    b.main(Input, DATA_VAR);
    b.end();
    b.page(BUTTON);
    b.usage_range(1, 32);
    b.logical(0, 1);
    b.size_count(1, 32);
    b.main(Input, DATA_VAR);

    // Input 2: PID State
    b.report(0x92, IN_STATE);
    for u in [0x9F, 0xA0, 0xA4, 0xA5, 0xA6] {
        b.usage(u); // paused, enabled, safety, override, power
    }
    b.logical(0, 1);
    b.size_count(1, 5);
    b.main(Input, DATA_VAR);
    b.size_count(1, 3);
    b.main(Input, CNST_VAR);
    b.usage(0x94); // Effect Playing
    b.size_count(1, 1);
    b.main(Input, DATA_VAR);
    b.usage(0x22);
    b.logical(1, MAX_EFFECTS as i64);
    b.size_count(7, 1);
    b.main(Input, DATA_VAR);
    b.end();

    // Output 1: Set Effect
    b.report(0x21, OUT_SET_EFFECT);
    b.block_index();
    b.main(Output, DATA_VAR);
    b.effect_type_array(Output);
    b.page(PID);
    b.usage(0x50); // Duration, 0xFFFF = infinite
    b.logical(0, 65535);
    b.physical(0, 65535);
    b.unit(SECONDS, -3);
    b.size_count(16, 1);
    b.main(Output, DATA_VAR);
    b.unit(0, 0);
    b.physical(0, 0);
    b.time_ms(0x54); // Trigger Repeat Interval
    b.time_ms(0x51); // Sample Period
    b.time_ms(0xA7); // Start Delay
    b.scalar(0x52, 0, 255, 8); // Gain
    b.scalar(0x53, 0, 8, 8); // Trigger Button
    b.page(PID);
    b.usage(0x55); // Axes Enable
    b.collection(LOGICAL);
    b.page(GD);
    b.usage(0x30);
    b.logical(0, 1);
    b.size_count(1, 1);
    b.main(Output, DATA_VAR);
    b.end();
    b.page(PID);
    b.usage(0x56); // Direction Enable
    b.size_count(1, 1);
    b.main(Output, DATA_VAR);
    b.size_count(1, 6);
    b.main(Output, CNST_VAR);
    b.usage(0x57); // Direction
    b.collection(LOGICAL);
    b.usage_ext(ORDINAL, 1);
    b.angle();
    b.end();
    b.end();

    // Output 2: Set Envelope
    b.report(0x5A, OUT_ENVELOPE);
    b.block_index();
    b.main(Output, DATA_VAR);
    b.scalar(0x5B, 0, 10000, 16); // Attack Level
    b.scalar(0x5D, 0, 10000, 16); // Fade Level
    b.time_ms(0x5C); // Attack Time
    b.time_ms(0x5E); // Fade Time
    b.end();

    // Output 3: Set Condition
    b.report(0x5F, OUT_CONDITION);
    b.block_index();
    b.main(Output, DATA_VAR);
    b.scalar(0x23, 0, 1, 4); // Parameter Block Offset (axis)
    b.page(PID);
    b.size_count(4, 1);
    b.main(Output, CNST_VAR);
    b.scalar(0x60, -10000, 10000, 16); // CP Offset
    b.scalar(0x61, -10000, 10000, 16); // Positive Coefficient
    b.scalar(0x62, -10000, 10000, 16); // Negative Coefficient
    b.scalar(0x63, 0, 10000, 16); // Positive Saturation
    b.scalar(0x64, 0, 10000, 16); // Negative Saturation
    b.scalar(0x65, 0, 10000, 16); // Dead Band
    b.end();

    // Output 4: Set Periodic
    b.report(0x6E, OUT_PERIODIC);
    b.block_index();
    b.main(Output, DATA_VAR);
    b.scalar(0x70, 0, 10000, 16); // Magnitude
    b.scalar(0x6F, -10000, 10000, 16); // Offset
    b.page(PID);
    b.usage(0x71); // Phase
    b.angle();
    b.time_ms(0x72); // Period
    b.end();

    // Output 5: Set Constant Force
    b.report(0x73, OUT_CONSTANT);
    b.block_index();
    b.main(Output, DATA_VAR);
    b.scalar(0x70, -10000, 10000, 16); // Magnitude
    b.end();

    // Output 6: Set Ramp Force
    b.report(0x74, OUT_RAMP);
    b.block_index();
    b.main(Output, DATA_VAR);
    b.scalar(0x75, -10000, 10000, 16); // Ramp Start
    b.scalar(0x76, -10000, 10000, 16); // Ramp End
    b.end();

    // Output 10: Effect Operation
    b.report(0x77, OUT_EFFECT_OP);
    b.block_index();
    b.main(Output, DATA_VAR);
    b.page(PID);
    b.usage(0x78);
    b.collection(LOGICAL);
    b.usage(0x79); // Start
    b.usage(0x7A); // Start Solo
    b.usage(0x7B); // Stop
    b.logical(1, 3);
    b.size_count(8, 1);
    b.main(Output, DATA_ARR);
    b.end();
    b.scalar(0x7C, 0, 255, 8); // Loop Count
    b.end();

    // Output 11: Block Free
    b.report(0x90, OUT_BLOCK_FREE);
    b.block_index();
    b.main(Output, DATA_VAR);
    b.end();

    // Output 12: Device Control, array directly in the 0x96 collection
    b.report(0x96, OUT_DEVICE_CONTROL);
    for u in [0x97, 0x98, 0x99, 0x9A, 0x9B, 0x9C] {
        b.usage(u); // enable, disable, stop all, reset, pause, continue
    }
    b.logical(1, 6);
    b.size_count(8, 1);
    b.main(Output, DATA_ARR);
    b.end();

    // Output 13: Device Gain
    b.report(0x7D, OUT_DEVICE_GAIN);
    b.scalar(0x7E, 0, 255, 8);
    b.end();

    // Feature 17: Create New Effect (host SET_REPORT)
    b.report(0xAB, FEAT_CREATE_NEW);
    b.effect_type_array(Feature);
    b.page(GD);
    b.usage(0x3B); // Byte Count
    b.logical(0, 511);
    b.size_count(16, 1);
    b.main(Feature, DATA_VAR);
    b.end();

    // Feature 18: Block Load (host GET_REPORT after Create New Effect)
    b.report(0x89, FEAT_BLOCK_LOAD);
    b.block_index();
    b.main(Feature, DATA_VAR);
    b.page(PID);
    b.usage(0x8B); // Block Load Status
    b.collection(LOGICAL);
    b.usage(0x8C); // Success
    b.usage(0x8D); // Full
    b.usage(0x8E); // Error
    b.logical(1, 3);
    b.size_count(8, 1);
    b.main(Feature, DATA_ARR);
    b.end();
    b.page(PID);
    b.usage(0xAC); // RAM Pool Available
    b.logical(0, 65535);
    b.size_count(16, 1);
    b.main(Feature, DATA_VAR);
    b.end();

    // Feature 19: PID Pool (host GET_REPORT at probe)
    b.report(0x7F, FEAT_POOL);
    b.page(PID);
    b.usage(0x80); // RAM Pool Size
    b.logical(0, 65535);
    b.size_count(16, 1);
    b.main(Feature, DATA_VAR);
    b.usage(0x83); // Simultaneous Effects Max
    b.logical(0, 255);
    b.size_count(8, 1);
    b.main(Feature, CNST_VAR);
    b.usage(0xA9); // Device Managed Pool
    b.usage(0xAA); // Shared Parameter Blocks
    b.logical(0, 1);
    b.size_count(1, 2);
    b.main(Feature, CNST_VAR);
    b.size_count(1, 6);
    b.main(Feature, CNST_VAR);
    b.end();

    b.end(); // Application
    b
}

/// Report descriptor bytes (configfs `report_desc`)
pub fn report_desc() -> Vec<u8> {
    build().out
}

/// Every report in the descriptor, sorted by (kind, id)
pub fn reports() -> Vec<Report> {
    build()
        .bits
        .into_iter()
        .map(|((kind, id), bits)| Report {
            kind,
            id,
            len: 1 + bits.div_ceil(8) as usize,
        })
        .collect()
}

#[cfg(test)]
mod tests;
