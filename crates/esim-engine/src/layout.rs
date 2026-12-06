//! State layout of the assembled plant (design document section 3): the blocks of the
//! fast state vector `y_f`, their names and units, and the signal table.

/// One entry of the fast state vector `y_f`: its log name and unit.
///
/// Names follow `"<component id>.<quantity>_<unit suffix>"` (design document section
/// 3.2); the truth log uses them as column names.
#[derive(Clone, Debug, PartialEq)]
pub struct StateName {
    /// Log name, e.g. `im.m_kg`.
    pub name: String,
    /// Unit suffix, e.g. `kg`.
    pub unit: &'static str,
    /// Block the entry belongs to: `volume`, `compressor_flow`, `shaft`, `crank`,
    /// `phase`, `actuator` or `ledger`.
    pub block: &'static str,
}

/// Offsets and sizes of the blocks of `y_f`, fixed at build time.
///
/// Block order (design document section 3.1): volumes (`m`, `m_b`, `U` per volume),
/// backward-mode compressor flow states (`W_c`), turbocharger shaft speeds (`ω`), the
/// crankshaft speed (`ω_e`, `mode = "free"` only), the crank phase (`θ`), actuator
/// positions (`x`), and the passive ledger tail. Inside a block, components follow the
/// declaration order, so the summation order of every rate is fixed by the description.
#[derive(Clone, Debug, PartialEq)]
pub struct Layout {
    /// Number of control volumes.
    pub n_volumes: usize,
    /// Offset of the volume block in `y_f` (always 0).
    pub volumes_off: usize,
    /// Number of backward-mode compressor flow states.
    pub n_comp_flows: usize,
    /// Offset of the compressor flow block.
    pub comp_flows_off: usize,
    /// Number of turbocharger shafts.
    pub n_shafts: usize,
    /// Offset of the shaft block.
    pub shafts_off: usize,
    /// Offset of the crankshaft speed in `y_f`; `None` in `mode = "speed"` or without a
    /// crankshaft.
    pub crank_off: Option<usize>,
    /// Offset of the crank phase `θ`; `None` without a crankshaft.
    pub phase_off: Option<usize>,
    /// Number of actuators.
    pub n_actuators: usize,
    /// Offset of the actuator block.
    pub actuators_off: usize,
    /// Offset of the passive ledger tail.
    pub ledger_off: usize,
    /// Number of ledger states.
    pub n_ledger: usize,
    /// Total dimension of `y_f`.
    pub dim: usize,
    /// Name and unit of every entry of `y_f`, in order.
    pub names: Vec<StateName>,
}

impl Layout {
    /// Index of the total-mass state of volume `i` in `y_f`.
    #[must_use]
    pub fn volume_m(&self, i: usize) -> usize {
        self.volumes_off + 3 * i
    }

    /// Index of the burned-gas mass state of volume `i` in `y_f`.
    #[must_use]
    pub fn volume_mb(&self, i: usize) -> usize {
        self.volumes_off + 3 * i + 1
    }

    /// Index of the internal-energy state of volume `i` in `y_f`.
    #[must_use]
    pub fn volume_u(&self, i: usize) -> usize {
        self.volumes_off + 3 * i + 2
    }

    /// Index of the flow state of the `k`-th backward-mode compressor in `y_f`.
    #[must_use]
    pub fn comp_flow(&self, k: usize) -> usize {
        self.comp_flows_off + k
    }

    /// Index of the speed state of shaft `j` in `y_f`.
    #[must_use]
    pub fn shaft_omega(&self, j: usize) -> usize {
        self.shafts_off + j
    }

    /// Index of the ledger entry of slot `j` in `y_f`.
    #[must_use]
    pub fn ledger(&self, j: usize) -> usize {
        self.ledger_off + j
    }
}

/// The signal table: name and unit of every algebraic output of one right-hand-side
/// evaluation (design document section 3.3), in the order the right-hand side fills
/// them. Sensors and the truth log address signals by index, resolved from names at
/// build.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SignalTable {
    /// Signal names, e.g. `im.p_pa`, `air_filter.mdot_kg_per_s`, `cyl.tq_ind_n_m`.
    pub names: Vec<String>,
    /// Signal units, e.g. `pa`, `kg_per_s`, `n_m`.
    pub units: Vec<&'static str>,
}

impl SignalTable {
    /// Index of the signal named `name`; `None` when no signal carries that name.
    #[must_use]
    pub fn index_of(&self, name: &str) -> Option<usize> {
        self.names.iter().position(|n| n == name)
    }
}
