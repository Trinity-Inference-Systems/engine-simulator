//! J1587 diagnostics of DDEC IV: the PID 194 code table, the PID 195 request and the
//! PID 196 response [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.549]
//! [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.531]
//! [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.550], and PID 192
//! sectioning of a parameter too long for one message
//! [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.548].

use crate::codec::{CodecError, MAX_DATA, Message};

/// PID of the multi-section parameter.
pub const PID_SECTION: u16 = 192;
/// PID of the diagnostic code table.
pub const PID_CODES: u16 = 194;
/// PID of the diagnostic data request / clear count.
pub const PID_REQUEST: u16 = 195;
/// PID of the diagnostic data / count clear response.
pub const PID_RESPONSE: u16 = 196;

/// Whether a code's identifier is a PID or a SID.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Ident {
    /// Parameter identifier.
    Pid(u8),
    /// Subsystem identifier.
    Sid(u8),
}

impl Ident {
    /// The identifier byte.
    #[must_use]
    pub fn byte(self) -> u8 {
        match self {
            Ident::Pid(x) | Ident::Sid(x) => x,
        }
    }
}

/// One standard diagnostic code as PID 194 carries it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Code {
    /// PID or SID.
    pub ident: Ident,
    /// Failure mode identifier, 0–15.
    pub fmi: u8,
    /// Active (false: inactive).
    pub active: bool,
    /// Occurrence count, if sent.
    pub count: Option<u8>,
}

impl Code {
    /// The diagnostic code character `b`: FMI in bits 1–4, bit 5 set for a SID, bit 6 set
    /// (standard code), bit 7 set when inactive, bit 8 set when a count follows.
    #[must_use]
    pub fn status_byte(&self) -> u8 {
        (self.fmi & 0x0F)
            | (u8::from(matches!(self.ident, Ident::Sid(_))) << 4)
            | (1 << 5)
            | (u8::from(!self.active) << 6)
            | (u8::from(self.count.is_some()) << 7)
    }

    /// The characters of this code in a PID 194 table.
    pub fn write(&self, out: &mut Vec<u8>) {
        out.push(self.ident.byte());
        out.push(self.status_byte());
        if let Some(c) = self.count {
            out.push(c);
        }
    }
}

/// Parses the data of a PID 194 parameter (count byte excluded); expansion (page-2) codes
/// are skipped.
///
/// # Errors
///
/// [`CodecError::Truncated`] when a code's count is missing.
pub fn parse_codes(data: &[u8]) -> Result<Vec<Code>, CodecError> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < data.len() {
        if i + 1 >= data.len() {
            return Err(CodecError::Truncated);
        }
        let (a, b) = (data[i], data[i + 1]);
        i += 2;
        let count = if b & 0x80 != 0 {
            let c = *data.get(i).ok_or(CodecError::Truncated)?;
            i += 1;
            Some(c)
        } else {
            None
        };
        if b & 0x20 == 0 {
            continue;
        }
        out.push(Code {
            ident: if b & 0x10 != 0 {
                Ident::Sid(a)
            } else {
                Ident::Pid(a)
            },
            fmi: b & 0x0F,
            active: b & 0x40 == 0,
            count,
        });
    }
    Ok(out)
}

/// What a PID 195 request asks (bits 7–8 of its code character).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RequestKind {
    /// 00: an ASCII description of the code.
    Description,
    /// 01: clear the count of the code.
    ClearCount,
    /// 10: clear the counts of every code.
    ClearAll,
    /// 11: additional diagnostic information.
    AdditionalInfo,
}

/// A parsed PID 195 request: `n a b c` with `n` = 3.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Request {
    /// MID of the device asked.
    pub mid: u8,
    /// The code (activity and count bits do not apply).
    pub ident: Ident,
    /// FMI.
    pub fmi: u8,
    /// What is asked.
    pub kind: RequestKind,
}

/// Parses the data of a PID 195 parameter (count byte excluded).
///
/// # Errors
///
/// [`CodecError::Truncated`] when it is not three characters, or
/// [`CodecError::UnsupportedCode`] when bit 5 (standard code indicator) is clear
/// (expansion / page-2 diagnostic code).
pub fn parse_request(data: &[u8]) -> Result<Request, CodecError> {
    let [mid, b, c] = data else {
        return Err(CodecError::Truncated);
    };
    if c & 0x20 == 0 {
        return Err(CodecError::UnsupportedCode);
    }
    Ok(Request {
        mid: *mid,
        ident: if c & 0x10 != 0 {
            Ident::Sid(*b)
        } else {
            Ident::Pid(*b)
        },
        fmi: c & 0x0F,
        kind: match c >> 6 {
            0 => RequestKind::Description,
            1 => RequestKind::ClearCount,
            2 => RequestKind::ClearAll,
            _ => RequestKind::AdditionalInfo,
        },
    })
}

/// The characters of a PID 195 request for `req`.
#[must_use]
pub fn request_bytes(req: &Request) -> [u8; 3] {
    let kind = match req.kind {
        RequestKind::Description => 0,
        RequestKind::ClearCount => 1,
        RequestKind::ClearAll => 2,
        RequestKind::AdditionalInfo => 3,
    };
    let sid = u8::from(matches!(req.ident, Ident::Sid(_)));
    [
        req.mid,
        req.ident.byte(),
        (req.fmi & 0x0F) | (sid << 4) | (1 << 5) | (kind << 6),
    ]
}

/// Builds the messages of one variable-length parameter `pid` with `data` from `mid`: one
/// message when it fits, else PID 192 sections: `192 n a b d c…` in the first (up to 14
/// data characters, `d` the total data count), `192 n a b c…` in the others (up to 15),
/// `b` the current section number in the upper nibble and the last section number in
/// the lower nibble. Appends to `out`.
///
/// # Errors
///
/// [`CodecError::TooLong`] for data that needs more than 16 sections or exceeds 239
/// characters (the printed limit of `d`).
pub fn sectioned(mid: u8, pid: u16, data: &[u8], out: &mut Vec<Message>) -> Result<(), CodecError> {
    // One message: PID, count and data within the 19 data characters.
    let prefix = usize::from(pid > 255);
    if prefix + 2 + data.len() <= MAX_DATA {
        let mut m = Message::new(mid);
        m.push(pid, data)?;
        out.push(m);
        return Ok(());
    }
    if data.len() > 239 || pid > 255 {
        return Err(CodecError::TooLong);
    }
    let first = 14;
    let rest = 15;
    let n_sections = 1 + (data.len().saturating_sub(first)).div_ceil(rest);
    if n_sections > 16 {
        return Err(CodecError::TooLong);
    }
    let last = (n_sections - 1) as u8;
    let mut pos = 0;
    for s in 0..n_sections {
        let mut body = [0u8; MAX_DATA];
        let mut len = 0;
        body[len] = pid as u8;
        body[len + 1] = ((s as u8) << 4) | last;
        len += 2;
        let take = if s == 0 { first } else { rest }.min(data.len() - pos);
        if s == 0 {
            body[len] = data.len() as u8;
            len += 1;
        }
        body[len..len + take].copy_from_slice(&data[pos..pos + take]);
        len += take;
        pos += take;
        let mut m = Message::new(mid);
        m.push(PID_SECTION, &body[..len])?;
        out.push(m);
    }
    Ok(())
}

/// Reassembles PID 192 sections of one sender, in order of arrival.
#[derive(Clone, Debug, Default)]
pub struct Reassembler {
    pid: u8,
    total: usize,
    next: u8,
    last: u8,
    data: Vec<u8>,
}

impl Reassembler {
    /// Feeds the data of one PID 192 parameter (count byte excluded); returns the
    /// sectioned PID and its whole data when the last section arrives. A section out of
    /// order restarts the assembly.
    pub fn feed(&mut self, data: &[u8]) -> Option<(u16, Vec<u8>)> {
        if data.len() < 2 {
            return None;
        }
        let (pid, b) = (data[0], data[1]);
        let (cur, last) = (b >> 4, b & 0x0F);
        if cur == 0 {
            if data.len() < 3 {
                return None;
            }
            self.pid = pid;
            self.total = usize::from(data[2]);
            self.next = 1;
            self.last = last;
            self.data.clear();
            self.data.extend_from_slice(&data[3..]);
        } else if cur == self.next && pid == self.pid && last == self.last {
            self.next += 1;
            self.data.extend_from_slice(&data[2..]);
        } else {
            self.next = 0;
            self.last = 0;
            self.data.clear();
            return None;
        }
        if cur == last {
            self.next = 0;
            if self.data.len() == self.total {
                return Some((u16::from(self.pid), std::mem::take(&mut self.data)));
            }
            self.data.clear();
        }
        None
    }
}
