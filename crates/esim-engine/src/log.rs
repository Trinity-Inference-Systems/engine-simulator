//! The in-memory truth log (design document section 9.1): one row per sampling tick,
//! holding the states and the derived signals as plain arrays. Parquet writing, the
//! measured log and the run identity are later work; this is the in-memory core.

use crate::airpath::AirPath;
use crate::error::EngineError;
use crate::held::HeldInputs;

/// One logged column: name, unit and the values of every row.
pub struct LogColumn {
    /// Column name (the state or signal name, or a held/ledger name).
    pub name: String,
    /// Column unit.
    pub unit: &'static str,
    /// The values, one per row, in row order.
    pub values: Vec<f64>,
}

/// The in-memory truth log.
///
/// Columns are fixed at construction from the plant: `t_s`, every entry of `y_f` and
/// `y_s` by name, every signal, the actuator commands, the ledger powers of the tick
/// and the cumulative compensated totals. Rows are appended at sampling ticks into
/// column buffers reserved at construction for the whole run, so appending never
/// allocates (design document section 12.5, A17); a row past the reservation is
/// refused.
pub struct TruthLog {
    /// Tick index of each row.
    pub tick: Vec<u64>,
    /// The columns, in the fixed order built at construction.
    pub columns: Vec<LogColumn>,
    /// Reserved row capacity (columns reserve to this).
    capacity: usize,
}

impl TruthLog {
    /// The log for a plant, reserving `capacity` rows.
    pub fn new(
        air: &AirPath,
        slot_defs: &[(String, &'static str)],
        has_thermal: bool,
        coolant_enthalpy: bool,
        capacity: usize,
    ) -> Self {
        let layout = air.layout();
        let mut columns: Vec<LogColumn> = Vec::new();
        let mut col = |name: String, unit: &'static str| {
            columns.push(LogColumn {
                name,
                unit,
                values: Vec::with_capacity(capacity),
            });
        };

        col("t_s".to_string(), "s");
        for n in &layout.names {
            col(n.name.clone(), n.unit);
        }
        if has_thermal {
            // The coolant entry is the coolant energy (J) in the enthalpy state and a
            // temperature (K) otherwise.
            let (coolant_name, coolant_unit) = if coolant_enthalpy {
                ("thermal.coolant_j", "j")
            } else {
                ("thermal.t_coolant_k", "k")
            };
            for (name, unit) in [
                ("thermal.t_metal_k", "k"),
                (coolant_name, coolant_unit),
                ("thermal.t_oil_k", "k"),
                ("thermal.t_wax_k", "k"),
                ("thermal.t_wall_k", "k"),
                ("thermal.loss_rad_j", "j"),
                ("thermal.loss_surf_j", "j"),
                ("thermal.loss_wall_j", "j"),
            ] {
                col(name.to_string(), unit);
            }
        }
        for (name, unit) in air
            .signal_table()
            .names
            .iter()
            .zip(air.signal_table().units.iter())
        {
            col(name.clone(), unit);
        }
        for (a, _) in air.held().commands.iter().enumerate() {
            col(format!("held.command_{a}"), "1");
        }
        for (slot, unit) in slot_defs {
            col(format!("ledger_power.{slot}"), unit);
        }
        col("cum_mass_kg".to_string(), "kg");
        col("cum_burned_kg".to_string(), "kg");
        col("cum_energy_j".to_string(), "j");

        Self {
            tick: Vec::with_capacity(capacity),
            columns,
            capacity,
        }
    }

    /// The number of columns (excluding the tick index).
    #[must_use]
    pub fn n_columns(&self) -> usize {
        self.columns.len()
    }

    /// The index of the column named `name`.
    #[must_use]
    pub fn column_index(&self, name: &str) -> Option<usize> {
        self.columns.iter().position(|c| c.name == name)
    }

    /// The reserved row capacity.
    #[must_use]
    pub fn capacity(&self) -> usize {
        self.capacity
    }

    /// Appends one row; `values` holds one value per column, in column order (built by
    /// [`truth_row`]).
    ///
    /// # Errors
    ///
    /// [`EngineError::LogFull`] when the reserved capacity is spent: the log never
    /// grows, so the run must be sized for its length.
    pub(crate) fn push(&mut self, tick: u64, values: &[f64]) -> Result<(), EngineError> {
        debug_assert_eq!(values.len(), self.columns.len(), "truth log row width");
        if self.tick.len() >= self.capacity {
            return Err(EngineError::LogFull {
                rows: self.capacity,
            });
        }
        self.tick.push(tick);
        for (c, &v) in self.columns.iter_mut().zip(values.iter()) {
            c.values.push(v);
        }
        Ok(())
    }

    /// The number of rows logged so far.
    #[must_use]
    pub fn n_rows(&self) -> usize {
        self.tick.len()
    }
}

/// Builds the row values for one logged tick, in [`TruthLog`] column order.
///
/// The order matches [`TruthLog::new`]: `t_s`, `y_f`, `y_s`, signals, commands, ledger
/// powers, cumulative totals.
#[allow(clippy::too_many_arguments)]
pub fn truth_row(
    air: &AirPath,
    y_f: &[f64],
    y_s: &[f64],
    signals: &[f64],
    held: &HeldInputs,
    ledger_powers: &[f64],
    cumulative: [(f64, f64); 3],
    t_s: f64,
    out: &mut Vec<f64>,
) {
    out.clear();
    out.reserve(
        air.layout().dim
            + y_s.len()
            + signals.len()
            + held.commands.len()
            + ledger_powers.len()
            + 3
            + 1,
    );
    out.push(t_s);
    out.extend_from_slice(y_f);
    out.extend_from_slice(y_s);
    out.extend_from_slice(signals);
    out.extend_from_slice(&held.commands);
    out.extend_from_slice(ledger_powers);
    for (sum, _) in cumulative {
        out.push(sum);
    }
}
