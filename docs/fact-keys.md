# Fact keys

Engine models read facts by key, so all engines use the same keys. A key is dotted lowercase; its first segment is the topic and names the fact file (`data/engines/<engine>/facts/<topic>.toml`). The record format is in [sources/README.md](../sources/README.md#facts).

Operating point, location and circumstance go in `condition`, never in the key: `air.exhaust_temp` with `condition = "rated speed, full load, turbine outlet"`. Minimum and maximum of a range are separate facts with `.min` and `.max` suffixes. The lists below are the keys model code reads. Fact files also hold detail keys built on the same pattern (component dimensions, connector pins, fault-code thresholds); `grep -h '^key' data/engines/*/facts/*.toml | sort | uniq -c` lists every key in use.

## general
`cylinders`, `arrangement`, `cycle`, `firing_order`, `rotation`, `aspiration`, `dry_weight`, `length`, `width`, `height`, `emission_certification`, `emission_control_systems`, `model_code`, `model_years`, `serial_range`

## geometry
`bore`, `stroke`, `displacement`, `compression_ratio`, `connecting_rod_length`, `valves_per_cylinder`, `valve_timing.intake_open`, `valve_timing.intake_close`, `valve_timing.exhaust_open`, `valve_timing.exhaust_close`, `valve_lift.intake`, `valve_lift.exhaust`, `valve_lash.intake`, `valve_lash.exhaust`, `piston_protrusion`, `liner_protrusion`, `flywheel_inertia`, `intake_manifold_volume`, `exhaust_manifold_volume`

## rating
`power`, `rated_speed`, `peak_torque`, `peak_torque_speed`, `torque_rise`, `high_idle_speed`, `low_idle_speed`, `full_load_curve` (table: speed with any of power, torque, fuel consumption, BSFC), `performance_spec` (table per rating: operating point, speed, pressures and sensor voltages), `bmep`, `power_bulge`, `friction_power`, `fan_power.min`, `fan_power.max`, `duty`

## air
`intake_flow`, `exhaust_flow`, `exhaust_temp`, `intake_manifold_pressure`, `intake_manifold_temp`, `compressor_outlet_pressure`, `compressor_outlet_temp`, `air_fuel_ratio`, `intake_restriction.max`, `intake_temp_rise.max`, `exhaust_backpressure.max`, `turbocharger.manufacturer`, `turbocharger.model`, `turbocharger.part_number`, `turbocharger.type`, `turbocharger.turbine_ar`, `turbocharger.speed.max`, `cac.type`, `cac.pressure_drop.max`, `cac.outlet_temp`, `egr.present`, `egr.cooled`, `egr.rate`, `egr.cooler_outlet_temp`, `vgt.present`, `vgt.position`, `exhaust_throttle.present`, `air_throttle.present`

## fuel
`system`, `injector_type`, `injector_part_number`, `injection_pressure.max`, `rail_pressure`, `injection_control_pressure`, `injection_timing`, `consumption`, `bsfc`, `supply_pressure.min`, `supply_pressure.max`, `regulator.opening_pressure`, `inlet_restriction.max`, `return_restriction.max`, `temperature.max`, `specification`, `cetane.min`, `sulfur.max`, `lower_heating_value`

## combustion
`heat_release`, `cylinder_pressure.max`, `ignition_delay`

## lube
`oil_capacity`, `oil_pressure`, `oil_pressure.min`, `oil_pressure.max`, `oil_temp.max`, `oil_specification`, `oil_viscosity`, `oil_base_number`, `oil_sulfated_ash`, `oil_consumption`, `pressure_regulator.opening_pressure`, `filter_bypass.opening_pressure`

## cooling
`heat_rejection`, `cac_heat_rejection`, `radiated_heat`, `coolant_flow`, `coolant_capacity`, `thermostat.start_open`, `thermostat.full_open`, `coolant_temp.min`, `coolant_temp.max`, `air_to_boil.min`, `radiator_restriction.max`, `coolant_specification`, `pressure_cap`

## aftertreatment
`layout`, `doc.volume`, `dpf.volume`, `dpf.substrate`, `dpf.ash_capacity`, `dpf.regeneration_trigger`, `dpf.regen_temp.min`, `dpf.regen_temp.max`, `dpf.soot_load.max`, `dpf.inlet_temp`, `regeneration.strategy`, `regeneration.doc_temp.min`

## sensor
`sensor.<name>.<property>`. Names: `coolant_temp`, `oil_temp`, `fuel_temp`, `intake_manifold_temp`, `intake_air_temp`, `intake_manifold_pressure`, `barometric_pressure`, `oil_pressure`, `fuel_pressure`, `rail_pressure`, `injection_control_pressure`, `exhaust_backpressure`, `exhaust_temp`, `egr_temp`, `egr_position`, `egr_delta_pressure`, `vgt_position`, `turbo_speed`, `crank_position`, `cam_position`, `vehicle_speed`, `accelerator_pedal`, `coolant_level`, `water_in_fuel`, `brake_control_pressure`, `ecu_temp`, `dpf_delta_pressure`, `doc_inlet_temp`, `dpf_inlet_temp`, `dpf_outlet_temp`. Properties: `type`, `function`, `location`, `supply`, `supply_voltage`, `signal_range`, `signal_voltage`, `transfer_table` (quantity against output voltage), `resistance_table` (temperature against resistance), `frequency_table`, `teeth`, `missing_teeth`, `ecu_pin`, `return_pin`, `connector_pins`, `default_value` (value the controller substitutes on a fault), `fault_response`, `fault.<code>` (trigger threshold or text, with the code's own numbering in `<code>`: `spn110-fmi3`, `pid110`, `flash-14`).

## ecu
`controller`, `part_number`, `supply_voltage`, `vref`, `pinout` (table: pin, function, wire), `<function>_pin` (single pins, e.g. `injector_pin.cyl1`), `dtc_list` (table: code, description, trigger), `dtc.<code>.threshold`, `warning.<cause>`, `derate.<cause>`, `shutdown.<cause>`, `governor`, `idle_shutdown`, `injector_drive`

## datalink
`j1939.bit_rate`, `j1939.source_address`, `j1939.pgns` (table: PGN, name, rate), `j1939.spns`, `j1939.dm`, `j1939.ecu_pins`, `j1939.terminator_resistance.min`, `j1939.terminator_resistance.max`, `j1587.mid`, `j1587.pids` (table: PID, name, rate), `j1708.bit_rate`, `j1708.pins`, `private_can.content`, `private_can.pins`, `diagnostic_connector`

## maintenance
`<item>.interval` and `<item>.specification`. Items: `oil_change`, `oil_filter`, `fuel_filter`, `fuel_water_separator`, `air_filter`, `coolant_change`, `coolant_test`, `coolant_filter`, `valve_lash_adjust`, `belt_inspect`, `injector_service`, `turbocharger_inspect`, `damper_inspect`, `crankcase_vent`, `dpf_ash_clean`, `engine_overhaul`. Duty class or fuel consumption band goes in `condition`.

## limit
Wear and service limits as `<component>.<quantity>.<min|max>`, for example `cylinder_liner.bore.max`, `piston_ring.end_gap.max`, `main_bearing.clearance.max`, `rod_bearing.clearance.max`, `valve.recession.max`, `valve_guide.clearance.max`, `crankshaft.main_journal.min`, `camshaft.lobe_lift.min`. Operating limits as `<quantity>.<min|max>`: `compression_pressure.min`, `blowby.max`, `oil_consumption.max`, `exhaust_temp.max`, `coolant_temp.max`.

## reliability
`b10_life`, `b50_life`, `overhaul_life`, `component.<name>.life`
