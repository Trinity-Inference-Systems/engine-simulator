//! SAE J1979 diagnostic services (`0x01`, `0x03`, `0x04`, `0x07`, `0x09`) and SAE J2012 DTC
//! encoding.

use crate::isotp::RxKind;

/// Negative response service identifier.
pub const SID_NEGATIVE_RESPONSE: u8 = 0x7F;
/// Negative Response Code: service not supported.
pub const NRC_SERVICE_NOT_SUPPORTED: u8 = 0x11;
/// Negative Response Code: sub-function / PID not supported.
pub const NRC_SUBFUNCTION_NOT_SUPPORTED: u8 = 0x12;
/// Negative Response Code: incorrect message length or invalid format.
pub const NRC_INCORRECT_LENGTH: u8 = 0x13;

/// An SAE J2012 two-byte OBD-II diagnostic trouble code (e.g. `P0118`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Dtc(pub u16);

impl Dtc {
    /// Parses a 5-character J2012 DTC string such as `"P0118"`, `"U0100"`, `"C0200"`,
    /// `"B0001"`.
    #[must_use]
    pub fn parse(code: &str) -> Option<Self> {
        let b = code.as_bytes();
        if b.len() != 5 {
            return None;
        }
        let cat: u16 = match b[0] {
            b'P' | b'p' => 0,
            b'C' | b'c' => 1,
            b'B' | b'b' => 2,
            b'U' | b'u' => 3,
            _ => return None,
        };
        let d1: u16 = match b[1] {
            b'0'..=b'3' => u16::from(b[1] - b'0'),
            _ => return None,
        };
        let hex = |c: u8| -> Option<u16> {
            match c {
                b'0'..=b'9' => Some(u16::from(c - b'0')),
                b'a'..=b'f' => Some(u16::from(c - b'a' + 10)),
                b'A'..=b'F' => Some(u16::from(c - b'A' + 10)),
                _ => None,
            }
        };
        let d2 = hex(b[2])?;
        let d3 = hex(b[3])?;
        let d4 = hex(b[4])?;
        Some(Self((cat << 14) | (d1 << 12) | (d2 << 8) | (d3 << 4) | d4))
    }

    /// Encodes the DTC in SAE J2012 big-endian wire order `[hi, lo]`.
    #[must_use]
    pub const fn to_bytes(self) -> [u8; 2] {
        self.0.to_be_bytes()
    }

    /// Decodes a DTC from SAE J2012 big-endian wire bytes `[hi, lo]`.
    #[must_use]
    pub const fn from_bytes(bytes: [u8; 2]) -> Self {
        Self(u16::from_be_bytes(bytes))
    }

    /// Formats the DTC as a 5-character string (e.g. `"P0118"`).
    #[must_use]
    pub fn format(self) -> String {
        let ch = match (self.0 >> 14) & 3 {
            0 => 'P',
            1 => 'C',
            2 => 'B',
            _ => 'U',
        };
        format!("{ch}{:04X}", self.0 & 0x3FFF)
    }

    /// Maps a J1939 `(spn, fmi)` pair to a standard SAE J2012 P-code where a standard
    /// sensor/fault correspondence exists, or a deterministic manufacturer-specific
    /// `P1xxx` code ([`crate::j2012::fallback_p1xxx`]) otherwise.
    #[must_use]
    pub fn from_j1939(spn: u32, fmi: u8) -> Self {
        Self::explicit_j1939(spn, fmi).unwrap_or(Self(crate::j2012::fallback_p1xxx(spn, fmi)))
    }

    /// The explicit SAE J2012 code of a J1939 `(spn, fmi)` pair, `None` for a pair that
    /// [`Self::from_j1939`] sends to the `P1xxx` fallback hash.
    #[must_use]
    pub const fn explicit_j1939(spn: u32, fmi: u8) -> Option<Self> {
        let raw = match (spn, fmi) {
            // Engine Coolant Temperature (SPN 110)
            (110, 3) => 0x0118,
            (110, 4) => 0x0117,
            (110, 0 | 15 | 16) => 0x0217,
            (110, _) => 0x0115,
            // Intake Manifold Temperature (SPN 105)
            (105, 3) => 0x0113,
            (105, 4) => 0x0112,
            (105, 0 | 15 | 16) => 0x0111,
            (105, _) => 0x0110,
            // Intake Manifold Pressure / MAP (SPN 102)
            (102, 3) => 0x0108,
            (102, 4) => 0x0107,
            (102, 0 | 16) => 0x0234,
            (102, 1 | 18) => 0x0299,
            (102, _) => 0x0105,
            // Barometric Pressure (SPN 108)
            (108, 3) => 0x2229,
            (108, 4) => 0x2228,
            (108, _) => 0x2226,
            // Engine Oil Pressure (SPN 100)
            (100, 3) => 0x0523,
            (100, 4) => 0x0522,
            (100, 1 | 17 | 18) => 0x0524,
            (100, _) => 0x0520,
            // Engine Oil Temperature (SPN 175)
            (175, 3) => 0x0198,
            (175, 4) => 0x0197,
            (175, 0 | 16) => 0x0298,
            (175, _) => 0x0195,
            // Fuel Temperature (SPN 174)
            (174, 3) => 0x0183,
            (174, 4) => 0x0182,
            (174, _) => 0x0180,
            // Accelerator / Throttle Position (SPN 91)
            (91, 3) => 0x0123,
            (91, 4) => 0x0122,
            (91, _) => 0x0120,
            // Crankshaft Speed / Timing (SPN 190 / 637) and Camshaft / Pump Position (SPN 636)
            (190, 0 | 16) => 0x0219,
            (190 | 637, _) => 0x0335,
            (636, _) => 0x0340,
            // Battery / Power Supply Voltage (SPN 168 / 158 / 627)
            (158 | 168 | 627, 3 | 0 | 16) => 0x0563,
            (158 | 168 | 627, 4 | 1 | 18) => 0x0562,
            (158 | 168 | 627, _) => 0x0560,
            // Fuel Rail / Injection Control Pressure (SPN 157 / 164) and Rail Pump Control (1347)
            (157 | 164, 3) => 0x0193,
            (157 | 164, 4) => 0x0192,
            (157 | 164, 0 | 16) => 0x0088,
            (157 | 164, 1 | 18) => 0x0087,
            (157 | 164, _) => 0x0190,
            (1347, _) => 0x0089,
            // Cylinder 1-6 Injectors (SPN 651..=656)
            (651, _) => 0x0201,
            (652, _) => 0x0202,
            (653, _) => 0x0203,
            (654, _) => 0x0204,
            (655, _) => 0x0205,
            (656, _) => 0x0206,
            // EGR Valve (SPN 27 / 2791) and EGR Temperature (SPN 412)
            (27 | 2791, _) => 0x0401,
            (412, 0 | 16) => 0x040D,
            (412, _) => 0x040A,
            // Exhaust Back Pressure / EBP (SPN 1209)
            (1209, 3) => 0x0473,
            (1209, 4) => 0x0472,
            (1209, _) => 0x0470,
            // Exhaust Throttle / Pressure Control Valve (SPN 3464)
            (3464, _) => 0x0475,
            // DPF Differential Pressure (SPN 3251), Soot Load (SPN 3719), Outlet Temp (SPN 3246)
            (3251, 0 | 16) => 0x2453,
            (3251, _) => 0x2452,
            (3719, _) => 0x2463,
            (3246, _) => 0x2428,
            // VGT / Turbocharger Actuator (SPN 641)
            (641, _) => 0x0045,
            // Water in Fuel (SPN 97): circuit high/low vs water-detected condition
            (97, 3) => 0x2267,
            (97, 4) => 0x2266,
            (97, _) => 0x2269,
            // ECU Internal Temperature (SPN 1136)
            (1136, 0 | 16) => 0x0669,
            (1136, _) => 0x0667,
            // J1939 Network #2 / CAN 2 (SPN 1231) -> U0100
            (1231, _) => 0xC100,
            // Sensor Supply 1 / 2 / 3 (SPN 1079/1080/3509, 3510, 3511)
            (1079 | 1080 | 3509, _) => 0x0641,
            (3510, _) => 0x0651,
            (3511, _) => 0x0697,
            // Engine protection derate / shutdown status codes (non-emission), in the
            // manufacturer-controlled P30xx range so the P1xxx fallback hashes never alias them.
            (1569, _) => 0x3000,
            (189, _) => 0x3001,
            (1109, _) => 0x3002,
            (1110, _) => 0x3003,
            _ => return None,
        };
        Some(Self(raw))
    }

    /// Whether this DTC is emission-related and therefore commands the SAE J1979 / J1939-73
    /// Malfunction Indicator Lamp (MIL).
    ///
    /// Pure engine-protection and power-supply faults (oil pressure, oil temperature, battery
    /// or sensor supply voltage, ECU internal temperature, engine overspeed, water-in-fuel,
    /// and engine-protection derate/shutdown indicators) illuminate AWL/RSL/Protect lamps
    /// rather than MIL.
    #[must_use]
    pub const fn is_emission_related(self) -> bool {
        !matches!(
            self.0,
            0x0520..=0x0524 // oil pressure
                | 0x0195..=0x0198 // oil temperature
                | 0x0560..=0x0563 // battery / power supply
                | 0x0641 | 0x0651 | 0x0697 // sensor reference supply 1-3
                | 0x0667..=0x0669 // ECU internal temperature
                | 0x0219 // engine overspeed
                | 0x2266..=0x2269 // water in fuel
                | 0x3000..=0x3003 // protection derate / shutdown
        )
    }

    /// Maps a J1587 `(is_sid, number, fmi)` code to an SAE J2012 P-code.
    #[must_use]
    pub fn from_j1587(is_sid: bool, number: u8, fmi: u8) -> Self {
        if !is_sid {
            let raw = match (number, fmi) {
                // J1587 PID 171: Ambient / Intake Air Temperature (DT 466 IAT)
                (171, 3) => 0x0073,
                (171, 4) => 0x0072,
                (171, _) => 0x0070,
                // J1587 PID 172: Air Inlet / Intake Manifold Temperature (Series 60 ATS)
                (172, 3) => 0x0113,
                (172, 4) => 0x0112,
                (172, _) => 0x0111,
                _ => return Self::from_j1939(u32::from(number), fmi),
            };
            Self(raw)
        } else {
            let raw = match (number, fmi) {
                // Injectors 1..=6 (SID 1..=6)
                (1..=6, _) => 0x0200 + u16::from(number),
                // Crank / Cam sensors (SID 21, 22)
                (21, _) => 0x0335,
                (22, _) => 0x0340,
                // VGT (SID 27)
                (27, _) => 0x0045,
                // Exhaust Back Pressure sensor (SID 34 on Navistar DT 466)
                (34, 3) => 0x0473,
                (34, 4) => 0x0472,
                (34, _) => 0x0471,
                // EGR (SID 146)
                (146, _) => 0x0405,
                // IDM / Injector Driver Module communication (SID 155 on Navistar DT 466)
                (155, _) => 0x1668,
                // Deterministic manufacturer-specific P1xxx fallback for other SIDs
                // (never spoofing SAE generic P2xxx codes, preserving all 5 FMI bits).
                _ => crate::j2012::fallback_j1587_sid_p1xxx(number, fmi),
            };
            Self(raw)
        }
    }
}

/// Live engine measurements exposed through SAE J1979 Service `0x01`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LiveData {
    /// Calculated engine load (`%`, `0..=100`, PID `0x04`).
    pub load_pct: Option<f64>,
    /// Engine coolant temperature (`°C`, `-40..=215`, PID `0x05`).
    pub ect_c: Option<f64>,
    /// Intake manifold absolute pressure (`kPa`, `0..=255`, PID `0x0B`).
    pub map_kpa: Option<f64>,
    /// Engine speed (`rpm`, `0..=16383.75`, PID `0x0C`).
    pub rpm: Option<f64>,
    /// Intake air / manifold temperature (`°C`, `-40..=215`, PID `0x0F`).
    pub iat_c: Option<f64>,
    /// Mass air flow (`g/s`, `0..=655.35`, PID `0x10`).
    pub maf_g_per_s: Option<f64>,
    /// Throttle / accelerator position (`%`, `0..=100`, PID `0x11`).
    pub throttle_pct: Option<f64>,
    /// Fuel rail / injection control gauge pressure (`kPa`, `0..=655350`, PID `0x23`).
    pub rail_p_kpa: Option<f64>,
    /// Barometric pressure (`kPa`, `0..=255`, PID `0x33`).
    pub bap_kpa: Option<f64>,
    /// Control module / battery voltage (`V`, `0..=65.535`, PID `0x42`).
    pub battery_v: Option<f64>,
    /// Engine oil temperature (`°C`, `-40..=215`, PID `0x5C`).
    pub eot_c: Option<f64>,
}

/// SAE J1979 Service `0x09` InfoType `0x0A` ECU name (20 bytes): a 1–4 character ECU
/// acronym left-justified in bytes `0..4` and padded with spaces, `-` at byte 4, and a text
/// name of up to 15 characters from byte 5, padded with `0x00`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EcuName([u8; 20]);

impl EcuName {
    /// Lays out `acronym` and `name`, truncated to 4 and 15 bytes.
    #[must_use]
    pub fn new(acronym: &str, name: &str) -> Self {
        let mut b = [0u8; 20];
        b[..4].fill(b' ');
        let a = acronym.as_bytes();
        let na = a.len().min(4);
        b[..na].copy_from_slice(&a[..na]);
        b[4] = b'-';
        let n = name.as_bytes();
        let nn = n.len().min(15);
        b[5..5 + nn].copy_from_slice(&n[..nn]);
        Self(b)
    }

    /// Parses `"<acronym>-<name>"` such as `"ECM-EngineControl"`: `None` unless the acronym
    /// (before the first `-`) has 1–4 and the name 1–15 printable ASCII characters.
    #[must_use]
    pub fn parse(text: &str) -> Option<Self> {
        let (acronym, name) = text.split_once('-')?;
        let printable = |s: &str| s.bytes().all(|c| c.is_ascii_graphic() || c == b' ');
        ((1..=4).contains(&acronym.len())
            && (1..=15).contains(&name.len())
            && printable(acronym)
            && printable(name))
        .then(|| Self::new(acronym, name))
    }

    /// The 20 bytes of the Service `0x09` InfoType `0x0A` response.
    #[must_use]
    pub const fn as_bytes(&self) -> &[u8; 20] {
        &self.0
    }
}

/// Static vehicle / ECU identification exposed through SAE J1979 Service `0x09`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct VehicleInfo {
    /// 17-character ASCII VIN (Service `0x09` PID `0x02`).
    pub vin: [u8; 17],
    /// Calibration ID (Service `0x09` PID `0x04`, padded with `0x00` to 16 bytes).
    pub calid: [u8; 16],
    /// ECU name (Service `0x09` PID `0x0A`).
    pub ecuname: EcuName,
}

impl VehicleInfo {
    /// Constructs [`VehicleInfo`], truncating or padding the VIN and CALID to their J1979
    /// field lengths (VIN: 17 ASCII bytes padded with `'0'`, CALID: 16 bytes padded with
    /// `0x00`).
    #[must_use]
    pub fn from_strings(vin: &str, calid: &str, ecuname: EcuName) -> Self {
        let mut v = [b'0'; 17];
        let vb = vin.as_bytes();
        let n = vb.len().min(17);
        v[..n].copy_from_slice(&vb[..n]);
        let mut c = [0u8; 16];
        let cb = calid.as_bytes();
        let nc = cb.len().min(16);
        c[..nc].copy_from_slice(&cb[..nc]);
        Self {
            vin: v,
            calid: c,
            ecuname,
        }
    }
}

impl Default for VehicleInfo {
    fn default() -> Self {
        Self::from_strings(
            "1ESIM000000000001",
            "ESIMCAL000000001",
            EcuName::new("ECM", "EngineControl"),
        )
    }
}

fn clamp_u8(x: f64) -> u8 {
    if !x.is_finite() {
        0
    } else {
        x.round().clamp(0.0, 255.0) as u8
    }
}

fn clamp_u16(x: f64) -> u16 {
    if !x.is_finite() {
        0
    } else {
        x.round().clamp(0.0, 65535.0) as u16
    }
}

fn bit(pid: u8, base: u8) -> u32 {
    let off = pid - base;
    if (1..=32).contains(&off) {
        1u32 << (32 - off)
    } else {
        0
    }
}

fn pid_support_mask(base: u8, data: &LiveData) -> u32 {
    let has_40 = data.battery_v.is_some() || data.eot_c.is_some();
    let has_20 = data.rail_p_kpa.is_some() || data.bap_kpa.is_some() || has_40;
    let mut m = 0u32;
    let supported: &[(u8, bool)] = &[
        (0x01, true),
        (0x04, data.load_pct.is_some()),
        (0x05, data.ect_c.is_some()),
        (0x0B, data.map_kpa.is_some()),
        (0x0C, data.rpm.is_some()),
        (0x0F, data.iat_c.is_some()),
        (0x10, data.maf_g_per_s.is_some()),
        (0x11, data.throttle_pct.is_some()),
        (0x20, has_20),
        (0x23, data.rail_p_kpa.is_some()),
        (0x33, data.bap_kpa.is_some()),
        (0x40, has_40),
        (0x42, data.battery_v.is_some()),
        (0x5C, data.eot_c.is_some()),
    ];
    for &(pid, ok) in supported {
        if ok && pid > base && pid <= base.saturating_add(32) {
            m |= bit(pid, base);
        }
    }
    m
}

/// SAE J1979 Service `0x01` PID `0x01` (Monitor status since DTCs cleared):
/// - Byte A: bit 7 = MIL status (`1` if any confirmed emission-related DTC is stored),
///   bits 6..0 = count of confirmed emission-related DTCs (capped at 127).
/// - Byte B: bit 3 = compression-ignition (diesel) monitors, bit 2 = comprehensive component
///   monitor supported, readiness bits = 0 (complete).
/// - Bytes C & D: non-continuous monitor support/readiness (`0x00, 0x00`).
fn monitor_status_01(confirmed: &[Dtc]) -> u32 {
    let emission_count = confirmed.iter().filter(|d| d.is_emission_related()).count();
    let mil = u8::from(emission_count > 0) << 7;
    let count = emission_count.min(127) as u8;
    let byte_a = mil | count;
    let byte_b = 0x08 | 0x04;
    u32::from_be_bytes([byte_a, byte_b, 0x00, 0x00])
}

fn push_u32(out: &mut [u8], pos: &mut usize, v: u32) -> bool {
    if *pos + 4 > out.len() {
        return false;
    }
    out[*pos..*pos + 4].copy_from_slice(&v.to_be_bytes());
    *pos += 4;
    true
}

fn push_u8(out: &mut [u8], pos: &mut usize, v: u8) -> bool {
    if *pos + 1 > out.len() {
        return false;
    }
    out[*pos] = v;
    *pos += 1;
    true
}

fn push_pid_u8(out: &mut [u8], pos: &mut usize, pid: u8, v: u8) -> bool {
    if *pos + 2 > out.len() {
        return false;
    }
    out[*pos] = pid;
    out[*pos + 1] = v;
    *pos += 2;
    true
}

fn push_pid_u16(out: &mut [u8], pos: &mut usize, pid: u8, v: u16) -> bool {
    if *pos + 3 > out.len() {
        return false;
    }
    out[*pos] = pid;
    out[*pos + 1..*pos + 3].copy_from_slice(&v.to_be_bytes());
    *pos += 3;
    true
}

fn push_pid_u32(out: &mut [u8], pos: &mut usize, pid: u8, v: u32) -> bool {
    if *pos + 5 > out.len() {
        return false;
    }
    out[*pos] = pid;
    out[*pos + 1..*pos + 5].copy_from_slice(&v.to_be_bytes());
    *pos += 5;
    true
}

fn encode_pid_01(
    pid: u8,
    data: &LiveData,
    confirmed: &[Dtc],
    out: &mut [u8],
    pos: &mut usize,
) -> bool {
    match pid {
        0x00 => push_pid_u32(out, pos, 0x00, pid_support_mask(0x00, data)),
        0x01 => push_pid_u32(out, pos, 0x01, monitor_status_01(confirmed)),
        0x20 => {
            let mask = pid_support_mask(0x20, data);
            mask != 0 && push_pid_u32(out, pos, 0x20, mask)
        }
        0x40 => {
            let mask = pid_support_mask(0x40, data);
            mask != 0 && push_pid_u32(out, pos, 0x40, mask)
        }
        0x04 => data
            .load_pct
            .is_some_and(|v| push_pid_u8(out, pos, 0x04, clamp_u8(v * 2.55))),
        0x05 => data
            .ect_c
            .is_some_and(|v| push_pid_u8(out, pos, 0x05, clamp_u8(v + 40.0))),
        0x0B => data
            .map_kpa
            .is_some_and(|v| push_pid_u8(out, pos, 0x0B, clamp_u8(v))),
        0x0C => data
            .rpm
            .is_some_and(|v| push_pid_u16(out, pos, 0x0C, clamp_u16(v * 4.0))),
        0x0F => data
            .iat_c
            .is_some_and(|v| push_pid_u8(out, pos, 0x0F, clamp_u8(v + 40.0))),
        0x10 => data
            .maf_g_per_s
            .is_some_and(|v| push_pid_u16(out, pos, 0x10, clamp_u16(v * 100.0))),
        0x11 => data
            .throttle_pct
            .is_some_and(|v| push_pid_u8(out, pos, 0x11, clamp_u8(v * 2.55))),
        0x23 => data
            .rail_p_kpa
            .is_some_and(|v| push_pid_u16(out, pos, 0x23, clamp_u16(v * 0.1))),
        0x33 => data
            .bap_kpa
            .is_some_and(|v| push_pid_u8(out, pos, 0x33, clamp_u8(v))),
        0x42 => data
            .battery_v
            .is_some_and(|v| push_pid_u16(out, pos, 0x42, clamp_u16(v * 1000.0))),
        0x5C => data
            .eot_c
            .is_some_and(|v| push_pid_u8(out, pos, 0x5C, clamp_u8(v + 40.0))),
        _ => false,
    }
}

/// Evaluates one physically addressed SAE J1979 request `req` and writes the positive or
/// negative response into `out`, returning the response length in bytes (0 if `req` is
/// empty or `out` is too small for a negative response).
pub fn handle_request(
    req: &[u8],
    data: &LiveData,
    confirmed: &[Dtc],
    pending: &[Dtc],
    info: &VehicleInfo,
    out: &mut [u8],
) -> usize {
    handle_request_addressed(req, RxKind::Physical, data, confirmed, pending, info, out)
}

/// Evaluates one SAE J1979 request `req` received via `kind` (physical or functional) and
/// writes the response into `out`, returning the response length in bytes. Per ISO
/// 15765-4 / SAE J1979, `0x7F` negative responses with `NRC 0x11` or `NRC 0x12` are
/// suppressed (returns `0`) for functionally addressed requests.
pub fn handle_request_addressed(
    req: &[u8],
    kind: RxKind,
    data: &LiveData,
    confirmed: &[Dtc],
    pending: &[Dtc],
    info: &VehicleInfo,
    out: &mut [u8],
) -> usize {
    if req.is_empty() || out.len() < 3 {
        return 0;
    }
    let sid = req[0];
    let functional = kind == RxKind::Functional;
    let nrc = |out: &mut [u8], code: u8| -> usize {
        if functional
            && matches!(
                code,
                NRC_SERVICE_NOT_SUPPORTED | NRC_SUBFUNCTION_NOT_SUPPORTED
            )
        {
            return 0;
        }
        out[0] = SID_NEGATIVE_RESPONSE;
        out[1] = sid;
        out[2] = code;
        3
    };
    match sid {
        // Service 0x01: Request Current Powertrain Diagnostic Data.
        0x01 => {
            if req.len() < 2 || req.len() > 7 {
                return nrc(out, NRC_INCORRECT_LENGTH);
            }
            let mut pos = 0;
            let _ = push_u8(out, &mut pos, 0x41);
            let mut any = false;
            for &pid in &req[1..] {
                if encode_pid_01(pid, data, confirmed, out, &mut pos) {
                    any = true;
                }
            }
            if !any {
                return nrc(out, NRC_SUBFUNCTION_NOT_SUPPORTED);
            }
            pos
        }
        // Service 0x03 (Confirmed DTCs) and Service 0x07 (Pending DTCs).
        0x03 | 0x07 => {
            if req.len() != 1 {
                return nrc(out, NRC_INCORRECT_LENGTH);
            }
            let list = if sid == 0x03 { confirmed } else { pending };
            let max_codes = (out.len().saturating_sub(2) / 2).min(255);
            let count = list.len().min(max_codes);
            let mut pos = 0;
            let _ = push_u8(out, &mut pos, sid + 0x40);
            let _ = push_u8(out, &mut pos, count as u8);
            for dtc in &list[..count] {
                let b = dtc.to_bytes();
                let _ = push_u8(out, &mut pos, b[0]);
                let _ = push_u8(out, &mut pos, b[1]);
            }
            pos
        }
        // Service 0x04: Clear/Reset Emission-Related Diagnostic Information.
        0x04 => {
            if req.len() != 1 {
                return nrc(out, NRC_INCORRECT_LENGTH);
            }
            out[0] = 0x44;
            1
        }
        // Service 0x09: Request Vehicle Information.
        0x09 => {
            if req.len() != 2 {
                return nrc(out, NRC_INCORRECT_LENGTH);
            }
            let mut pos = 0;
            match req[1] {
                // Supported info types: 0x02 (VIN), 0x04 (CALID), 0x0A (ECUNAME).
                0x00 => {
                    if out.len() < 6 {
                        return nrc(out, NRC_INCORRECT_LENGTH);
                    }
                    let mask = bit(0x02, 0x00) | bit(0x04, 0x00) | bit(0x0A, 0x00);
                    let _ = push_u8(out, &mut pos, 0x49);
                    let _ = push_u8(out, &mut pos, 0x00);
                    let _ = push_u32(out, &mut pos, mask);
                    pos
                }
                // VIN (17 bytes).
                0x02 => {
                    if out.len() < 3 + info.vin.len() {
                        return nrc(out, NRC_INCORRECT_LENGTH);
                    }
                    let _ = push_u8(out, &mut pos, 0x49);
                    let _ = push_u8(out, &mut pos, 0x02);
                    let _ = push_u8(out, &mut pos, 0x01);
                    out[pos..pos + info.vin.len()].copy_from_slice(&info.vin);
                    pos + info.vin.len()
                }
                // CALID (16 bytes).
                0x04 => {
                    if out.len() < 3 + info.calid.len() {
                        return nrc(out, NRC_INCORRECT_LENGTH);
                    }
                    let _ = push_u8(out, &mut pos, 0x49);
                    let _ = push_u8(out, &mut pos, 0x04);
                    let _ = push_u8(out, &mut pos, 0x01);
                    out[pos..pos + info.calid.len()].copy_from_slice(&info.calid);
                    pos + info.calid.len()
                }
                // ECUNAME (20 bytes).
                0x0A => {
                    let name = info.ecuname.as_bytes();
                    if out.len() < 3 + name.len() {
                        return nrc(out, NRC_INCORRECT_LENGTH);
                    }
                    let _ = push_u8(out, &mut pos, 0x49);
                    let _ = push_u8(out, &mut pos, 0x0A);
                    let _ = push_u8(out, &mut pos, 0x01);
                    out[pos..pos + name.len()].copy_from_slice(name);
                    pos + name.len()
                }
                _ => nrc(out, NRC_SUBFUNCTION_NOT_SUPPORTED),
            }
        }
        _ => nrc(out, NRC_SERVICE_NOT_SUPPORTED),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn water_in_fuel_distinguishes_circuit_high_low_and_condition() {
        assert_eq!(Dtc::from_j1939(97, 3), Dtc::parse("P2267").unwrap());
        assert_eq!(Dtc::from_j1939(97, 4), Dtc::parse("P2266").unwrap());
        assert_eq!(Dtc::from_j1939(97, 16), Dtc::parse("P2269").unwrap());
        assert_eq!(Dtc::from_j1939(97, 0), Dtc::parse("P2269").unwrap());
    }

    /// The fallback hashes fill the whole `P1xxx` space, so no non-emission code may live
    /// there: otherwise an unmapped fault aliasing it would silently lose its MIL.
    #[test]
    fn fallback_codes_never_alias_non_emission_codes() {
        for raw in 0x1000..=0x1FFF_u16 {
            assert!(Dtc(raw).is_emission_related(), "{}", Dtc(raw).format());
        }
        assert!(!Dtc::from_j1939(1569, 31).is_emission_related());
        assert!(Dtc::from_j1939(43, 9).is_emission_related());
    }

    #[test]
    fn unmapped_j1587_sids_use_p1xxx_without_12_112_collision() {
        let s12 = Dtc::from_j1587(true, 12, 3);
        let s112 = Dtc::from_j1587(true, 112, 3);
        assert!(
            (0x1000..=0x1FFF).contains(&s12.0),
            "expected P1xxx, got {s12:?}"
        );
        assert!(
            (0x1000..=0x1FFF).contains(&s112.0),
            "expected P1xxx, got {s112:?}"
        );
        assert_ne!(s12, s112, "SID 12 and SID 112 must not collide");

        let mut fmis = std::collections::BTreeSet::new();
        for fmi in 0..32u8 {
            let d = Dtc::from_j1587(true, 99, fmi);
            assert!((0x1000..=0x1FFF).contains(&d.0));
            assert!(fmis.insert(d.0), "FMI {fmi} collided on SID 99");
        }
    }
}
