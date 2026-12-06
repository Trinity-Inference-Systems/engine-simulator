//! OBD-II responder node combining ISO 15765-2 transport and SAE J1979 services.

use esim_j1939::CanFrame;

use crate::isotp::{Addressing, IsoTp, MAX_PDU};
use crate::j1979::{self, Dtc, LiveData, VehicleInfo};

/// Configuration of an OBD-II node.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NodeConfig {
    /// CAN addressing mode (11-bit standard or 29-bit extended).
    pub addressing: Addressing,
    /// Static vehicle and calibration identity for Service `0x09`.
    pub info: VehicleInfo,
}

impl Default for NodeConfig {
    fn default() -> Self {
        Self {
            addressing: Addressing::standard_11bit(),
            info: VehicleInfo::default(),
        }
    }
}

/// OBD-II node ticking alongside a J1939 node on the same CAN bus (zero allocations in
/// [`Node::tick`]).
#[derive(Clone, Debug)]
pub struct Node {
    tp: IsoTp,
    info: VehicleInfo,
    resp: [u8; MAX_PDU],
    clear_requested: bool,
}

impl Node {
    /// Constructs a new OBD-II responder from `cfg` assuming a 1 ms controller tick.
    #[must_use]
    pub fn new(cfg: NodeConfig) -> Self {
        Self::with_tick_ms(cfg, 1.0)
    }

    /// Constructs a new OBD-II responder from `cfg` for a controller tick period of
    /// `tick_ms` (ms).
    #[must_use]
    pub fn with_tick_ms(cfg: NodeConfig, tick_ms: f64) -> Self {
        Self {
            tp: IsoTp::with_tick_ms(cfg.addressing, tick_ms),
            info: cfg.info,
            resp: [0; MAX_PDU],
            clear_requested: false,
        }
    }

    /// Returns `true` once if a valid SAE J1979 Service `0x04` (clear diagnostic
    /// information) request was accepted since the last call, resetting the latch.
    pub fn take_clear_requested(&mut self) -> bool {
        std::mem::take(&mut self.clear_requested)
    }

    /// Processes received CAN frames `rx` at tick `k`, evaluates any completed SAE J1979
    /// request against `data`, `confirmed`, and `pending`, advances ISO-TP timers, and
    /// appends response frames into `tx_out`.
    pub fn tick(
        &mut self,
        k: u64,
        rx: &[CanFrame],
        data: &LiveData,
        confirmed: &[Dtc],
        pending: &[Dtc],
        tx_out: &mut Vec<CanFrame>,
    ) {
        for f in rx {
            if let Some((len, kind)) = self.tp.on_frame(k, f, tx_out) {
                let mut req = [0u8; MAX_PDU];
                req[..len].copy_from_slice(self.tp.rx_pdu(len));
                let n = j1979::handle_request_addressed(
                    &req[..len],
                    kind,
                    data,
                    confirmed,
                    pending,
                    &self.info,
                    &mut self.resp,
                );
                if n > 0 {
                    if self.resp[0] == 0x44 {
                        self.clear_requested = true;
                    }
                    let mut pdu = [0u8; MAX_PDU];
                    pdu[..n].copy_from_slice(&self.resp[..n]);
                    self.tp.start_tx(k, &pdu[..n], tx_out);
                }
            }
        }
        self.tp.tick(k, tx_out);
    }
}
