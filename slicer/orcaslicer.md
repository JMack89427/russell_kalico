# Russell — OrcaSlicer Setup (8-Tool INDX, 0.60 mm Nozzles)

Turn on **Advanced** in each settings tab to see all options below.

## Machine / Basic Settings

- **G-code flavor:** `Klipper`
- **Extruders:** `8` (`T0`–`T7`)
  - **Nozzle diameter:** `0.6 mm` on all 8 extruders
  - **Single Extruder Multi Material:** `OFF`
- **Printable area:** `350 × 330 mm` (`X: 0..350`, `Y: 0..330`)
  - Front-right purge lane lives in `prime_area: [15, 28, 340, 313]` — keep the front ~35–40 mm clear when placing parts.
- **Exclude Objects (`Label objects`):** `ON`
- **Print sequence:** `By layer` *(never `By object` with multi-tool)*
- **Prime / Wipe tower:** `ON`, small purge volume (`~5–10 mm³` — each tool has its own nozzle, no color flush needed)
- **Enable tower interface features:** `OFF` *(if ON, OrcaSlicer defaults interface temp to `-1` = filament max temp)*
- **Standby temperature / Ooze prevention:** `OFF` *(induction heats in ~8 s)*
- **Retraction when switching material:** `0.8 mm` *(INDX adds the extra park retraction automatically to reach 5 mm total)*

### Current Loaded Tools (`0.60 mm`, PLA)

| Tool | Color  | X Offset | Y Offset | Z Offset |
|------|--------|----------|----------|----------|
| T0   | Orange | `0.000`  | `0.000`  | `0.000`  |
| T1   | Olive  | `+0.260` | `+0.100` | `-0.059` |
| T2   | Black  | `+0.130` | `+0.860` | `-0.020` |
| T3   | Blue   | `-0.140` | `-0.120` | `-0.031` |
| T4   | Pink   | `0.000`  | `+0.230` | `-0.035` |
| T5   | White  | `+0.170` | `+0.310` | `+0.028` |
| T6   | Green  | `+0.350` | `0.000`  | `-0.022` |
| T7   | Red    | `-0.030` | `+0.280` | `+0.021` |

*(Offsets are applied in Klipper by INDX — leave extruder X/Y/Z offsets at `0` in OrcaSlicer.)*

---

## Machine G-code

### Machine start G-code

```gcode
INDX_PRINT_START BED=[bed_temperature_initial_layer_single] EXTRUDER={nozzle_temperature_initial_layer[initial_tool]} TOOL=[initial_tool] TOOLS={if is_extruder_used[0]}0,{endif}{if is_extruder_used[1]}1,{endif}{if is_extruder_used[2]}2,{endif}{if is_extruder_used[3]}3,{endif}{if is_extruder_used[4]}4,{endif}{if is_extruder_used[5]}5,{endif}{if is_extruder_used[6]}6,{endif}{if is_extruder_used[7]}7,{endif} TEMPS={nozzle_temperature_initial_layer[0]},{nozzle_temperature_initial_layer[1]},{nozzle_temperature_initial_layer[2]},{nozzle_temperature_initial_layer[3]},{nozzle_temperature_initial_layer[4]},{nozzle_temperature_initial_layer[5]},{nozzle_temperature_initial_layer[6]},{nozzle_temperature_initial_layer[7]} MATERIALS={filament_type[0]},{filament_type[1]},{filament_type[2]},{filament_type[3]},{filament_type[4]},{filament_type[5]},{filament_type[6]},{filament_type[7]} NOZZLES={nozzle_diameter[0]},{nozzle_diameter[1]},{nozzle_diameter[2]},{nozzle_diameter[3]},{nozzle_diameter[4]},{nozzle_diameter[5]},{nozzle_diameter[6]},{nozzle_diameter[7]} FLOWS={filament_flow_ratio[0]},{filament_flow_ratio[1]},{filament_flow_ratio[2]},{filament_flow_ratio[3]},{filament_flow_ratio[4]},{filament_flow_ratio[5]},{filament_flow_ratio[6]},{filament_flow_ratio[7]}
```

### Change filament G-code

```gcode
PRINT_TOOLCHANGE NEXT=[next_extruder] TEMP={if layer_num == 0}{nozzle_temperature_initial_layer[next_extruder]}{else}{nozzle_temperature[next_extruder]}{endif} TOWER={if enable_prime_tower}1{else}0{endif} RETRACT={retract_length_toolchange[next_extruder]} PREV_RETRACT={if previous_extruder < 0}0{else}{retract_length_toolchange[max(previous_extruder, 0)]}{endif} LAYER=[layer_num] MAXVOL={filament_max_volumetric_speed[next_extruder]} FLEX={if filament_type[next_extruder] == "FLEX" or filament_type[next_extruder] == "TPU"}1{else}0{endif}
T[next_extruder]
```

### Machine end G-code

```gcode
INDX_PRINT_END RETRACT={retract_length_toolchange[current_extruder]} RETRACTED={retraction_length[current_extruder]}
```

---

## Notes

- **First-layer Z trim:** `global_z_offset = -0.100 mm` is currently saved in Klipper (`INDX_FIRST_LAYER`). Live-babystep during your first `0.6 mm` print if needed — INDX saves babysteps automatically on the next tool change.
- **Per-plate Z offset (optional):** Append `Z_ADJUST={if curr_bed_type=="Textured PEI Plate"}-0.04{else}0{endif}` to the `INDX_PRINT_START` line (never use `SET_GCODE_OFFSET Z_ADJUST=` in start G-code).
- **Bed soak:** `60 °C` soak is set to `10 min` (`INDX_SET_SOAK BED=60 MIN=10`) and is skipped automatically if the bed is already at temperature.
