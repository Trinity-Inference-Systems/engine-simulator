---- MODULE EcuFaultMachine ----
\* Formal TLA+ model of the `esim-ecu` DTC lifecycle, DM3/DM11 clearing services,
\* and the J20 silent-vs-empty DM1 heal contract with `esim-busclient`.
EXTENDS Naturals

CONSTANTS
    StepsMature,        \* Consecutive fault steps required to mature (e.g. 2)
    StepsHeal,          \* Consecutive clear steps required to heal (e.g. 2)
    MaxOc,              \* SAE J1939 occurrence count cap (126, bounded in model cfg)
    SilentAtHeal,       \* J20: TRUE = stop DM1 broadcasts on heal; FALSE = send 1 empty DM1
    ClientTimeoutTicks  \* Client DM1 clearing timeout (3 missed periods)

VARIABLES
    state,              \* "Inactive" | "Pending" | "Active" | "PreviouslyActive"
    before,             \* "Inactive" | "PreviouslyActive"
    oc,                 \* Occurrence count in 0..MaxOc
    tMature,            \* Maturation counter
    tHeal,              \* Healing counter
    dm3Cleared,         \* Ghost-DTC monitor: TRUE after DM3 until a fresh activation
    clientActive,       \* Whether the J1939 bus client currently shows this DTC active
    ticksSinceDm1       \* Ticks since client last received a DM1 frame

vars == <<state, before, oc, tMature, tHeal, dm3Cleared, clientActive, ticksSinceDm1>>

TypeInvariant ==
    /\ state \in {"Inactive", "Pending", "Active", "PreviouslyActive"}
    /\ before \in {"Inactive", "PreviouslyActive"}
    /\ oc \in 0..MaxOc
    /\ tMature \in 0..StepsMature
    /\ tHeal \in 0..StepsHeal
    /\ dm3Cleared \in BOOLEAN
    /\ clientActive \in BOOLEAN
    /\ ticksSinceDm1 \in 0..ClientTimeoutTicks

\* Safety invariants checked across every reachable state:
\* 1. An active or previously-active DTC always has occurrence count >= 1.
\* 2. After DM3 (ClearPrevious), a transient Pending glitch can never resurrect
\*    PreviouslyActive without first activating anew.
\* 3. Once the fault is inactive and no DM1 arrives for ClientTimeoutTicks, the
\*    client has cleared its active fault list.
SafetyInvariant ==
    /\ (state \in {"Active", "PreviouslyActive"}) => oc >= 1
    /\ (state = "Pending" /\ before = "PreviouslyActive") => oc >= 1
    /\ dm3Cleared => (state /= "PreviouslyActive")
    /\ (state /= "Active" /\ ticksSinceDm1 = ClientTimeoutTicks) => ~clientActive

Init ==
    /\ state = "Inactive"
    /\ before = "Inactive"
    /\ oc = 0
    /\ tMature = 0
    /\ tHeal = 0
    /\ dm3Cleared = FALSE
    /\ clientActive = FALSE
    /\ ticksSinceDm1 = 0

OcInc(x) == IF x < MaxOc THEN x + 1 ELSE MaxOc

ClientOnStep(nextState, healedNow) ==
    IF nextState = "Active" THEN
        /\ clientActive' = TRUE
        /\ ticksSinceDm1' = 0
    ELSE IF healedNow /\ ~SilentAtHeal THEN
        /\ clientActive' = FALSE
        /\ ticksSinceDm1' = 0
    ELSE IF ticksSinceDm1 + 1 >= ClientTimeoutTicks THEN
        /\ clientActive' = FALSE
        /\ ticksSinceDm1' = ClientTimeoutTicks
    ELSE
        /\ clientActive' = clientActive
        /\ ticksSinceDm1' = ticksSinceDm1 + 1

\* Nondeterministic fault-manager step with `cond \in BOOLEAN` (enable = TRUE).
Step(cond) ==
    CASE state \in {"Inactive", "PreviouslyActive"} ->
            IF cond THEN
                IF StepsMature = 0 THEN
                    /\ state' = "Active"
                    /\ before' = state
                    /\ oc' = OcInc(oc)
                    /\ tMature' = 0
                    /\ tHeal' = 0
                    /\ dm3Cleared' = FALSE
                    /\ ClientOnStep("Active", FALSE)
                ELSE
                    /\ state' = "Pending"
                    /\ before' = state
                    /\ oc' = oc
                    /\ tMature' = 0
                    /\ tHeal' = tHeal
                    /\ dm3Cleared' = dm3Cleared
                    /\ ClientOnStep("Pending", FALSE)
            ELSE
                /\ UNCHANGED <<state, before, oc, tMature, tHeal, dm3Cleared>>
                /\ ClientOnStep(state, FALSE)
      [] state = "Pending" ->
            IF cond THEN
                IF tMature + 1 >= StepsMature THEN
                    /\ state' = "Active"
                    /\ before' = before
                    /\ oc' = OcInc(oc)
                    /\ tMature' = StepsMature
                    /\ tHeal' = 0
                    /\ dm3Cleared' = FALSE
                    /\ ClientOnStep("Active", FALSE)
                ELSE
                    /\ state' = "Pending"
                    /\ before' = before
                    /\ oc' = oc
                    /\ tMature' = tMature + 1
                    /\ tHeal' = tHeal
                    /\ dm3Cleared' = dm3Cleared
                    /\ ClientOnStep("Pending", FALSE)
            ELSE
                /\ state' = before
                /\ before' = before
                /\ oc' = oc
                /\ tMature' = 0
                /\ tHeal' = tHeal
                /\ dm3Cleared' = dm3Cleared
                /\ ClientOnStep(before, FALSE)
      [] state = "Active" ->
            IF cond THEN
                /\ state' = "Active"
                /\ before' = before
                /\ oc' = oc
                /\ tMature' = tMature
                /\ tHeal' = 0
                /\ dm3Cleared' = FALSE
                /\ ClientOnStep("Active", FALSE)
            ELSE IF tHeal + 1 >= StepsHeal THEN
                /\ state' = "PreviouslyActive"
                /\ before' = before
                /\ oc' = oc
                /\ tMature' = tMature
                /\ tHeal' = StepsHeal
                /\ dm3Cleared' = FALSE
                /\ ClientOnStep("PreviouslyActive", TRUE)
            ELSE
                /\ state' = "Active"
                /\ before' = before
                /\ oc' = oc
                /\ tMature' = tMature
                /\ tHeal' = tHeal + 1
                /\ dm3Cleared' = FALSE
                /\ ClientOnStep("Active", FALSE)

\* J1939 DM3 (ClearPrevious), including the Pending-with-PreviouslyActive fix.
\* Guarded strictly to states where DM3 clears a stored previously-active record
\* (no unconditional ELSE UNCHANGED stuttering branch).
Dm3ClearPrevious ==
    \/ /\ state = "PreviouslyActive"
       /\ state' = "Inactive"
       /\ before' = "Inactive"
       /\ oc' = 0
       /\ tMature' = 0
       /\ tHeal' = 0
       /\ dm3Cleared' = TRUE
       /\ UNCHANGED <<clientActive, ticksSinceDm1>>
    \/ /\ state = "Pending"
       /\ before = "PreviouslyActive"
       /\ state' = "Pending"
       /\ before' = "Inactive"
       /\ oc' = 0
       /\ tMature' = tMature
       /\ tHeal' = tHeal
       /\ dm3Cleared' = TRUE
       /\ UNCHANGED <<clientActive, ticksSinceDm1>>

\* J1939 DM11 (ClearActive), guarded strictly to Active (no ELSE UNCHANGED stuttering branch).
Dm11ClearActive ==
    /\ state = "Active"
    /\ state' = "Inactive"
    /\ before' = "Inactive"
    /\ oc' = 0
    /\ tMature' = 0
    /\ tHeal' = 0
    /\ dm3Cleared' = FALSE
    /\ UNCHANGED <<clientActive, ticksSinceDm1>>

\* Named step actions so TLC's `-dump dot,actionlabels` labels every transition explicitly
\* for direct conformance checking against the compiled Rust `esim_ecu::Ecu`.
StepTrue == /\ TRUE /\ Step(TRUE)
StepFalse == /\ TRUE /\ Step(FALSE)

Next ==
    \/ StepTrue
    \/ StepFalse
    \/ Dm3ClearPrevious
    \/ Dm11ClearActive

\* Temporal action property: occurrence count never decreases unless a clear service
\* resets the DTC (DM3 or DM11).
OcMonotoneWithoutClear ==
    [][(state' /= "Inactive" /\ ~dm3Cleared') => oc' >= oc]_vars

Spec == Init /\ [][Next]_vars
====
