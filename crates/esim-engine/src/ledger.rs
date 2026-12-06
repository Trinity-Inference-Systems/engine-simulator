//! The heat and mass ledger (design document section 6.4): the slots every non-stream
//! term of a volume rate passes through.
//!
//! Every term written into a control volume's rate that is not a stream between two
//! plant volumes goes through a ledger slot, so the assembled balances are complete by
//! construction. The right-hand side never lets components touch the rates directly:
//! its sink methods add a stream to both nodes' rates (or the one volume plus the
//! boundary slot) and a power to one volume and its slot, so the mass, burned-gas mass
//! and energy balances close to rounding whatever the integrator does. The sink methods
//! live on [`crate::AirPath`]; this module holds the node and slot types.

/// Which balance a ledger slot enters, and with which sign.
///
/// The invariant monitor forms `residual = Σ_v (state¹ − state⁰) + Σ_j sign_j · L_j`
/// with the ledger values `L_j` of the tick; a slot that does not enter a balance has
/// sign 0 there. The signs follow the residual formulas of design document section 8.1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SlotRole {
    /// Sign in the gas-mass balance (M).
    pub m: i32,
    /// Sign in the burned-gas mass balance (B).
    pub b: i32,
    /// Sign in the gas-energy balance (E).
    pub e: i32,
}

/// One ledger slot: its log name, unit and the balances it enters.
#[derive(Clone, Debug, PartialEq)]
pub struct SlotDef {
    /// Log name, e.g. `ledger.h_bnd_air_filter_j`.
    pub name: String,
    /// Unit suffix: `j` for energy slots, `kg` for mass slots.
    pub unit: &'static str,
    /// The balances the slot enters, with the sign of its contribution to the residual.
    pub role: SlotRole,
}

/// A slot index triple: the mass, burned-mass and enthalpy slots of one boundary edge
/// or blow-by stream.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SlotTrio {
    /// Mass slot (kg).
    pub m: usize,
    /// Burned-gas mass slot (kg).
    pub mb: usize,
    /// Enthalpy or energy slot (J).
    pub h: usize,
}

/// A node of the flow graph: either a control volume or a boundary (never neither or both).
///
/// Volumes hold state and have a `VolumeRate` entry; boundaries are fixed for the
/// tick and book their stream through the boundary slots of the edges attached to them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Node {
    /// A control volume by index.
    Volume(usize),
    /// A boundary by index.
    Boundary(usize),
}

impl Node {
    /// The volume node `idx`.
    #[must_use]
    pub const fn volume(idx: usize) -> Self {
        Self::Volume(idx)
    }

    /// The boundary node `idx`.
    #[must_use]
    pub const fn boundary(idx: usize) -> Self {
        Self::Boundary(idx)
    }

    /// True for a boundary node.
    #[must_use]
    pub const fn is_boundary(&self) -> bool {
        matches!(self, Self::Boundary(_))
    }

    /// True for a volume node.
    #[must_use]
    pub const fn is_volume(&self) -> bool {
        matches!(self, Self::Volume(_))
    }

    /// The volume index; `None` for a boundary.
    #[must_use]
    pub const fn volume_idx(&self) -> Option<usize> {
        match *self {
            Self::Volume(i) => Some(i),
            Self::Boundary(_) => None,
        }
    }

    /// The boundary index; `None` for a volume.
    #[must_use]
    pub const fn boundary_idx(&self) -> Option<usize> {
        match *self {
            Self::Boundary(i) => Some(i),
            Self::Volume(_) => None,
        }
    }
}
