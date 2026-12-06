//! ISO 15765-2 (ISO-TP) single-frame and multi-frame CAN transport (normal addressing,
//! 11-bit standard or 29-bit extended identifiers).

use esim_j1939::CanFrame;

/// Maximum ISO-TP payload size handled by the fixed-buffer transceiver (bytes).
pub const MAX_PDU: usize = 256;

/// Default ISO-TP `N_Bs` / `N_Cr` timeout (ms).
const TIMEOUT_MS: f64 = 1000.0;
/// Maximum standard STmin (ms) used for reserved STmin values per ISO 15765-2 Table 18.
const RESERVED_STMIN_MS: f64 = 127.0;

/// Whether a received CAN frame used physical or functional addressing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RxKind {
    /// Physical request addressed directly to this ECU (`0x7E0` / `0x18DA00F1`).
    Physical,
    /// Functional broadcast request (`0x7DF` / `0x18DB33F1`).
    Functional,
}

/// CAN identifier mapping for OBD-II ISO-TP traffic.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Addressing {
    /// 11-bit standard CAN addressing (defaults: functional `0x7DF`, physical request
    /// `0x7E0`, physical response `0x7E8`).
    Standard11 {
        /// Functional broadcast request ID (11-bit).
        func_rx: u32,
        /// Physical ECU request ID (11-bit).
        phys_rx: u32,
        /// Physical ECU response ID (11-bit).
        phys_tx: u32,
    },
    /// 29-bit extended CAN addressing (defaults: functional `0x18DB33F1`, physical request
    /// `0x18DA00F1`, physical response `0x18DAF100`).
    Extended29 {
        /// Functional broadcast request ID (29-bit).
        func_rx: u32,
        /// Physical ECU request ID (29-bit).
        phys_rx: u32,
        /// Physical ECU response ID (29-bit).
        phys_tx: u32,
    },
}

impl Addressing {
    /// Standard OBD-II 11-bit engine ECU addressing (`0x7DF` / `0x7E0` -> `0x7E8`).
    #[must_use]
    pub const fn standard_11bit() -> Self {
        Self::Standard11 {
            func_rx: 0x7DF,
            phys_rx: 0x7E0,
            phys_tx: 0x7E8,
        }
    }

    /// Standard OBD-II 29-bit engine ECU addressing (`0x18DB33F1` / `0x18DA00F1` -> `0x18DAF100`).
    #[must_use]
    pub const fn extended_29bit() -> Self {
        Self::Extended29 {
            func_rx: 0x18DB_33F1,
            phys_rx: 0x18DA_00F1,
            phys_tx: 0x18DA_F100,
        }
    }

    /// Classifies `frame` as a physical or functional request for this ECU, or `None` if
    /// not addressed to this ECU.
    #[must_use]
    pub fn classify_rx(&self, frame: &CanFrame) -> Option<RxKind> {
        match *self {
            Self::Standard11 {
                func_rx, phys_rx, ..
            } => {
                if frame.extended {
                    None
                } else if frame.id == phys_rx {
                    Some(RxKind::Physical)
                } else if frame.id == func_rx {
                    Some(RxKind::Functional)
                } else {
                    None
                }
            }
            Self::Extended29 {
                func_rx, phys_rx, ..
            } => {
                if !frame.extended {
                    None
                } else if frame.id == phys_rx {
                    Some(RxKind::Physical)
                } else if frame.id == func_rx {
                    Some(RxKind::Functional)
                } else {
                    None
                }
            }
        }
    }

    /// True if `frame` is addressed to this ECU (either functionally or physically).
    #[must_use]
    pub fn matches_rx(&self, frame: &CanFrame) -> bool {
        self.classify_rx(frame).is_some()
    }

    /// Builds an 8-byte response frame with this addressing's physical TX identifier.
    #[must_use]
    pub fn make_tx(&self, data: &[u8; 8]) -> CanFrame {
        match *self {
            Self::Standard11 { phys_tx, .. } => CanFrame::from_bytes_standard(phys_tx, *data, 8),
            Self::Extended29 { phys_tx, .. } => CanFrame::from_bytes(phys_tx, *data, 8),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum TxState {
    Idle,
    WaitFc {
        deadline: u64,
    },
    SendCf {
        next_tick: u64,
        st_min_ticks: u64,
        block_size: u8,
        block_sent: u8,
        seq: u8,
    },
}

/// Fixed-buffer ISO 15765-2 transport state machine (zero allocations during operation).
#[derive(Clone, Debug)]
pub struct IsoTp {
    addr: Addressing,
    tick_ms: f64,
    rx_active: bool,
    rx_buf: [u8; MAX_PDU],
    rx_expected: usize,
    rx_len: usize,
    rx_next_seq: u8,
    rx_deadline: u64,
    tx_buf: [u8; MAX_PDU],
    tx_len: usize,
    tx_off: usize,
    tx_state: TxState,
}

impl IsoTp {
    /// Creates an idle ISO-TP transceiver for `addr` with a 1 ms tick period.
    #[must_use]
    pub fn new(addr: Addressing) -> Self {
        Self::with_tick_ms(addr, 1.0)
    }

    /// Creates an idle ISO-TP transceiver for `addr` at controller tick period `tick_ms`
    /// (ms). Non-finite or non-positive values fall back to `1.0` ms.
    #[must_use]
    pub fn with_tick_ms(addr: Addressing, tick_ms: f64) -> Self {
        let tick_ms = if tick_ms.is_finite() && tick_ms > 0.0 {
            tick_ms
        } else {
            1.0
        };
        Self {
            addr,
            tick_ms,
            rx_active: false,
            rx_buf: [0; MAX_PDU],
            rx_expected: 0,
            rx_len: 0,
            rx_next_seq: 1,
            rx_deadline: 0,
            tx_buf: [0; MAX_PDU],
            tx_len: 0,
            tx_off: 0,
            tx_state: TxState::Idle,
        }
    }

    /// Addressing mode of this transceiver.
    #[must_use]
    pub fn addressing(&self) -> Addressing {
        self.addr
    }

    /// Configured controller tick period (ms).
    #[must_use]
    pub fn tick_ms(&self) -> f64 {
        self.tick_ms
    }

    fn ms_to_ticks(&self, ms: f64) -> u64 {
        let raw = (ms / self.tick_ms).ceil();
        if !raw.is_finite() || raw >= u64::MAX as f64 {
            u64::MAX
        } else {
            (raw.max(1.0)) as u64
        }
    }

    fn timeout_ticks(&self) -> u64 {
        self.ms_to_ticks(TIMEOUT_MS)
    }

    /// Processes one incoming CAN frame at tick `k`. Any immediate ISO-TP control frame
    /// (such as Flow Control CTS/OVFLW) is pushed to `tx_out`. Per ISO 15765-2/4,
    /// functional addressing accepts Single Frames only. When a complete request PDU is
    /// reassembled, its byte length and addressing kind are returned and the bytes live in
    /// `self.rx_pdu()`.
    pub fn on_frame(
        &mut self,
        k: u64,
        frame: &CanFrame,
        tx_out: &mut Vec<CanFrame>,
    ) -> Option<(usize, RxKind)> {
        let kind = self.addr.classify_rx(frame)?;
        let d = frame.bytes();
        if d.is_empty() {
            return None;
        }
        let pci = d[0] >> 4;
        // ISO 15765-2 §9.6.2 / ISO 15765-4: functional addressing permits Single Frames only.
        if kind == RxKind::Functional && pci != 0 {
            return None;
        }
        let timeout = self.timeout_ticks();
        match pci {
            // Single Frame (SF): 0x0N
            0 => {
                let len = (d[0] & 0x0F) as usize;
                if len == 0 || len > 7 || d.len() < 1 + len {
                    return None;
                }
                self.rx_active = false;
                self.rx_buf[..len].copy_from_slice(&d[1..1 + len]);
                self.rx_len = len;
                Some((len, kind))
            }
            // First Frame (FF): 0x1X YY
            1 => {
                if d.len() < 8 {
                    return None;
                }
                let total = (usize::from(d[0] & 0x0F) << 8) | usize::from(d[1]);
                if total < 8 {
                    return None;
                }
                if total > MAX_PDU {
                    // Flow Control: Overflow (FS = 2).
                    tx_out.push(self.addr.make_tx(&[0x32, 0, 0, 0, 0, 0, 0, 0]));
                    self.rx_active = false;
                    return None;
                }
                self.rx_buf[..6].copy_from_slice(&d[2..8]);
                self.rx_len = 6;
                self.rx_expected = total;
                self.rx_next_seq = 1;
                self.rx_active = true;
                self.rx_deadline = k.saturating_add(timeout);
                // Flow Control: Clear To Send, BS = 0 (unlimited), STmin = 0 ms.
                tx_out.push(self.addr.make_tx(&[0x30, 0, 0, 0, 0, 0, 0, 0]));
                None
            }
            // Consecutive Frame (CF): 0x2N
            2 => {
                if !self.rx_active {
                    return None;
                }
                let seq = d[0] & 0x0F;
                if seq != self.rx_next_seq {
                    self.rx_active = false;
                    return None;
                }
                let rem = self.rx_expected - self.rx_len;
                let take = rem.min(7);
                if d.len() < 1 + take {
                    self.rx_active = false;
                    return None;
                }
                self.rx_buf[self.rx_len..self.rx_len + take].copy_from_slice(&d[1..1 + take]);
                self.rx_len += take;
                self.rx_next_seq = (self.rx_next_seq + 1) & 0x0F;
                self.rx_deadline = k.saturating_add(timeout);
                if self.rx_len >= self.rx_expected {
                    self.rx_active = false;
                    return Some((self.rx_expected, RxKind::Physical));
                }
                None
            }
            // Flow Control (FC): 0x3F BS STmin
            3 => {
                if d.len() < 3 {
                    return None;
                }
                if !matches!(self.tx_state, TxState::WaitFc { .. }) {
                    return None;
                }
                let fs = d[0] & 0x0F;
                match fs {
                    // Continue To Send (CTS).
                    0 => {
                        let bs = d[1];
                        let st = d[2];
                        let st_ticks = if st == 0 {
                            0
                        } else if st <= 0x7F {
                            self.ms_to_ticks(f64::from(st))
                        } else if (0xF1..=0xF9).contains(&st) {
                            self.ms_to_ticks(f64::from(st - 0xF0) * 0.1)
                        } else {
                            // ISO 15765-2 Table 18: reserved STmin values use maximum 127 ms.
                            self.ms_to_ticks(RESERVED_STMIN_MS)
                        };
                        let seq = if self.tx_off == 6 {
                            1
                        } else {
                            (((self.tx_off - 6) / 7) as u8 + 1) & 0x0F
                        };
                        self.tx_state = TxState::SendCf {
                            next_tick: k,
                            st_min_ticks: st_ticks,
                            block_size: bs,
                            block_sent: 0,
                            seq,
                        };
                    }
                    // Wait (WT).
                    1 => {
                        self.tx_state = TxState::WaitFc {
                            deadline: k.saturating_add(timeout),
                        };
                    }
                    // Overflow or invalid: abort TX.
                    _ => {
                        self.tx_state = TxState::Idle;
                    }
                }
                None
            }
            _ => None,
        }
    }

    /// Last reassembled RX PDU slice of length `len`.
    #[must_use]
    pub fn rx_pdu(&self, len: usize) -> &[u8] {
        &self.rx_buf[..len.min(MAX_PDU)]
    }

    /// Starts transmitting `pdu` at tick `k`. Emits the Single Frame or First Frame
    /// immediately into `tx_out`.
    pub fn start_tx(&mut self, k: u64, pdu: &[u8], tx_out: &mut Vec<CanFrame>) {
        let len = pdu.len().min(MAX_PDU);
        if len == 0 {
            return;
        }
        if len <= 7 {
            let mut d = [0u8; 8];
            d[0] = len as u8;
            d[1..1 + len].copy_from_slice(&pdu[..len]);
            tx_out.push(self.addr.make_tx(&d));
            self.tx_state = TxState::Idle;
        } else {
            self.tx_buf[..len].copy_from_slice(&pdu[..len]);
            self.tx_len = len;
            self.tx_off = 6;
            let mut d = [0u8; 8];
            d[0] = 0x10 | ((len >> 8) as u8 & 0x0F);
            d[1] = (len & 0xFF) as u8;
            d[2..8].copy_from_slice(&pdu[..6]);
            tx_out.push(self.addr.make_tx(&d));
            self.tx_state = TxState::WaitFc {
                deadline: k.saturating_add(self.timeout_ticks()),
            };
        }
    }

    /// Advances ISO-TP timers and emits due Consecutive Frames at tick `k`.
    pub fn tick(&mut self, k: u64, tx_out: &mut Vec<CanFrame>) {
        let timeout = self.timeout_ticks();
        if self.rx_active && k >= self.rx_deadline {
            self.rx_active = false;
        }
        match self.tx_state {
            TxState::Idle => {}
            TxState::WaitFc { deadline } => {
                if k >= deadline {
                    self.tx_state = TxState::Idle;
                }
            }
            TxState::SendCf {
                mut next_tick,
                st_min_ticks,
                block_size,
                mut block_sent,
                mut seq,
            } => {
                while self.tx_off < self.tx_len && k >= next_tick {
                    let rem = self.tx_len - self.tx_off;
                    let take = rem.min(7);
                    let mut d = [0u8; 8];
                    d[0] = 0x20 | (seq & 0x0F);
                    d[1..1 + take].copy_from_slice(&self.tx_buf[self.tx_off..self.tx_off + take]);
                    tx_out.push(self.addr.make_tx(&d));
                    self.tx_off += take;
                    seq = (seq + 1) & 0x0F;
                    block_sent = block_sent.saturating_add(1);
                    if self.tx_off >= self.tx_len {
                        self.tx_state = TxState::Idle;
                        return;
                    }
                    if block_size > 0 && block_sent >= block_size {
                        self.tx_state = TxState::WaitFc {
                            deadline: k.saturating_add(timeout),
                        };
                        return;
                    }
                    if st_min_ticks == 0 {
                        // Emit at most one CF per tick if STmin == 0 so bus arbitration
                        // stays well-paced and deterministic.
                        next_tick = k.saturating_add(1);
                        break;
                    }
                    next_tick = k.saturating_add(st_min_ticks);
                }
                self.tx_state = TxState::SendCf {
                    next_tick,
                    st_min_ticks,
                    block_size,
                    block_sent,
                    seq,
                };
            }
        }
    }
}
