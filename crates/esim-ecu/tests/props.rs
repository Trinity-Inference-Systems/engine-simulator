//! Property-based tests for `esim-ecu`'s fault manager: verifies state-machine safety
//! invariants across arbitrary sequences of conditions, enables, fault injections, and
//! DM3 (`ClearPrevious`) / DM11 (`ClearActive`) diagnostic services.

use esim_ecu::{DtcChange, DtcState, diag, diag::DtcStatus};
use proptest::prelude::*;

#[derive(Clone, Copy, Debug)]
enum Action {
    Step {
        cond: bool,
        enable: bool,
        forced: bool,
        suppressed: bool,
    },
    ClearPrevious,
    ClearActive,
}

fn action_strategy() -> impl Strategy<Value = Action> {
    prop_oneof![
        8 => (any::<bool>(), any::<bool>(), any::<bool>(), any::<bool>()).prop_map(
            |(cond, enable, forced, suppressed)| Action::Step {
                cond,
                enable,
                forced,
                suppressed,
            },
        ),
        1 => Just(Action::ClearPrevious),
        1 => Just(Action::ClearActive),
    ]
}

/// Applies the exact DM3 / DM11 clear semantics implemented in `Ecu::service`.
fn apply_clear(st: &mut DtcStatus, active_scope: bool) {
    if active_scope {
        if st.state == DtcState::Active {
            st.state = DtcState::Inactive;
            st.before = DtcState::Inactive;
            st.oc = 0;
            st.t_mature = 0;
            st.t_heal = 0;
            st.cond = false;
        }
    } else if st.state == DtcState::PreviouslyActive {
        st.state = DtcState::Inactive;
        st.before = DtcState::Inactive;
        st.oc = 0;
        st.t_mature = 0;
        st.t_heal = 0;
        st.cond = false;
    } else if st.state == DtcState::Pending && st.before == DtcState::PreviouslyActive {
        st.before = DtcState::Inactive;
        st.oc = 0;
    }
}

proptest! {
    #[test]
    fn fault_manager_preserves_all_safety_invariants(
        steps_mature in 0u32..=5,
        steps_heal in 1u32..=5,
        actions in prop::collection::vec(action_strategy(), 1..80),
    ) {
        let mut st = DtcStatus::default();
        let mut dm3_just_ran_without_activation = false;

        for (k, act) in actions.into_iter().enumerate() {
            match act {
                Action::Step { cond, enable, forced, suppressed } => {
                    st.forced = forced;
                    st.suppressed = suppressed;
                    let prev_state = st.state;
                    let change = diag::step(&mut st, cond, enable, steps_mature, steps_heal, k as u64);

                    if change == Some(DtcChange::Active) {
                        dm3_just_ran_without_activation = false;
                    }
                    // Safety invariant 1: occurrence count stays in SAE J1939 [0, 126].
                    prop_assert!(st.oc <= 126);
                    // Safety invariant 2: an active DTC always has occurrence count >= 1.
                    if st.state == DtcState::Active {
                        prop_assert!(st.oc >= 1);
                    }
                    // Safety invariant 3: Pending only remembers Inactive or PreviouslyActive.
                    if st.state == DtcState::Pending {
                        prop_assert!(matches!(
                            st.before,
                            DtcState::Inactive | DtcState::PreviouslyActive
                        ));
                    }
                    // Safety invariant 4: DM3 (ClearPrevious) can never be undone by a
                    // transient pending condition dropping without a fresh activation.
                    if dm3_just_ran_without_activation && prev_state != DtcState::Active {
                        prop_assert_ne!(
                            st.state,
                            DtcState::PreviouslyActive,
                            "ghost PreviouslyActive DTC resurrected after DM3"
                        );
                    }
                    // Safety invariant 5: forcing always wins over suppression and enable.
                    if forced && prev_state == DtcState::Inactive && steps_mature == 0 {
                        prop_assert_eq!(st.state, DtcState::Active);
                    }
                }
                Action::ClearPrevious => {
                    apply_clear(&mut st, false);
                    prop_assert_ne!(st.state, DtcState::PreviouslyActive);
                    if st.state != DtcState::Active {
                        dm3_just_ran_without_activation = true;
                    }
                }
                Action::ClearActive => {
                    apply_clear(&mut st, true);
                    prop_assert_ne!(st.state, DtcState::Active);
                }
            }
        }
    }
}

#[test]
fn healing_completes_on_exact_step_count_and_pending_reverts_when_condition_clears() {
    let mut st = DtcStatus::default();
    // Enters Pending on first true tick, reverts to Inactive immediately when cond drops.
    assert_eq!(
        diag::step(&mut st, true, true, 3, 2, 0),
        Some(DtcChange::Pending)
    );
    assert_eq!(st.state, DtcState::Pending);
    assert_eq!(diag::step(&mut st, true, true, 3, 2, 1), None);
    assert_eq!(st.t_mature, 1);
    assert_eq!(diag::step(&mut st, false, true, 3, 2, 2), None);
    assert_eq!(st.state, DtcState::Inactive);
    assert_eq!(st.t_mature, 0, "Pending -> before must reset t_mature to 0");

    // Matures on the exact 3rd consecutive true tick after entering Pending.
    assert_eq!(
        diag::step(&mut st, true, true, 3, 2, 2),
        Some(DtcChange::Pending)
    );
    assert_eq!(diag::step(&mut st, true, true, 3, 2, 3), None);
    assert_eq!(diag::step(&mut st, true, true, 3, 2, 4), None);
    assert_eq!(
        diag::step(&mut st, true, true, 3, 2, 5),
        Some(DtcChange::Active)
    );
    assert_eq!(st.state, DtcState::Active);

    // Heals on the exact 2nd consecutive false tick (not 3rd).
    assert_eq!(diag::step(&mut st, false, true, 3, 2, 6), None);
    assert_eq!(st.state, DtcState::Active);
    assert_eq!(
        diag::step(&mut st, false, true, 3, 2, 7),
        Some(DtcChange::Healed)
    );
    assert_eq!(st.state, DtcState::PreviouslyActive);
}

#[test]
fn occurrence_count_saturates_at_sae_j1939_cap_of_126() {
    let mut st = DtcStatus::default();
    for k in 0..140u64 {
        assert_eq!(
            diag::step(&mut st, true, true, 0, 1, 2 * k),
            Some(DtcChange::Active)
        );
        assert_eq!(
            diag::step(&mut st, false, true, 0, 1, 2 * k + 1),
            Some(DtcChange::Healed)
        );
    }
    assert_eq!(st.oc, 126);
}
