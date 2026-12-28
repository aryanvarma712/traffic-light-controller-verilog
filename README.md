# Parameterized Traffic Light Controller (Verilog FSM)

A beginner-friendly **Moore Finite State Machine (FSM)** project in Verilog HDL for a 4-way intersection (North-South & East-West) with a latched pedestrian crossing request and an emergency override.

## Key VLSI Concepts Covered
- **3-Block Moore FSM Architecture**: Separate sequential state/timer registers, combinational next-state logic, and combinational Moore output logic.
- **Parameterized Design**: Configurable `GREEN_TIME`, `YELLOW_TIME`, `PED_TIME`, `TIMER_WIDTH`, and `ACTIVE_LOW` (7-segment polarity).
- **7-Segment Countdown Display**: Hierarchical BCD-to-7-segment decoder (`seven_seg_decoder`) displaying the remaining phase time (`seg_tens`, `seg_ones`).
- **Input Latching**: Captures a short pedestrian button pulse (`ped_req`) in a `ped_pending` flip-flop so it is not missed between phases.
- **Self-Checking Testbench**: Automated pass/fail checks, safety invariant assertions (never green on both roads simultaneously), and `.vcd` waveform generation.

## Project Structure
```text
traffic_light_controller/
├── src/
│   ├── seven_seg_decoder.v             # BCD to 7-segment display decoder
│   └── traffic_light_controller.v      # Parameterized Moore FSM RTL
├── tb/
│   └── tb_traffic_light_controller.v   # Self-checking testbench
├── sim/                                # Compiled binary & .vcd waveform output
└── README.md
```

## Ports & Parameters

### Parameters
| Parameter | Default | Description |
|---|---|---|
| `GREEN_TIME` | `5` | Clock cycles in `S_NS_GREEN` and `S_EW_GREEN` |
| `YELLOW_TIME` | `2` | Clock cycles in `S_NS_YELLOW` and `S_EW_YELLOW` |
| `PED_TIME` | `4` | Clock cycles in `S_PED_WALK` |
| `TIMER_WIDTH` | `8` | Bit-width of the phase timer counter |
| `ACTIVE_LOW` | `0` | 7-segment polarity: `0` = active-high (common-cathode), `1` = active-low (common-anode FPGA) |

### Ports
| Port | Direction | Width | Description |
|---|---|---|---|
| `clk` | Input | 1 | System clock |
| `rst` | Input | 1 | Synchronous active-high reset |
| `ped_req` | Input | 1 | Pedestrian crossing button (active-high) |
| `emergency` | Input | 1 | Emergency override (active-high, forces all RED) |
| `ns_light` | Output | 3 | North-South light `{Red, Yellow, Green}` (`3'b100`, `3'b010`, `3'b001`) |
| `ew_light` | Output | 3 | East-West light `{Red, Yellow, Green}` |
| `ped_walk` | Output | 1 | `1` = WALK, `0` = DON'T WALK |
| `seg_tens` | Output | 7 | 7-segment tens digit `{a,b,c,d,e,f,g}` |
| `seg_ones` | Output | 7 | 7-segment ones digit `{a,b,c,d,e,f,g}` |

## FSM State Flow
```mermaid
stateDiagram-v2
    [*] --> S_NS_GREEN : rst = 1
    S_NS_GREEN --> S_NS_YELLOW : timer == GREEN_TIME - 1
    S_NS_YELLOW --> S_EW_GREEN : timer == YELLOW_TIME - 1
    S_EW_GREEN --> S_EW_YELLOW : timer == GREEN_TIME - 1
    S_EW_YELLOW --> S_PED_WALK : timer == YELLOW_TIME - 1 && ped_pending
    S_EW_YELLOW --> S_NS_GREEN : timer == YELLOW_TIME - 1 && !ped_pending
    S_PED_WALK --> S_NS_GREEN : timer == PED_TIME - 1
    S_EMERGENCY --> S_NS_GREEN : emergency == 0
```
*(Any state transitions immediately to `S_EMERGENCY` on the next clock edge when `emergency == 1`.)*

## How to Simulate (Icarus Verilog + GTKWave)
From the `traffic_light_controller/` directory:

```powershell
# 1. Compile RTL + Testbench
iverilog -g2012 -Wall -o sim/sim.vvp src/seven_seg_decoder.v src/traffic_light_controller.v tb/tb_traffic_light_controller.v

# 2. Run simulation
vvp sim/sim.vvp

# 3. Open waveforms in GTKWave
gtkwave sim/traffic_light_controller.vcd
```

## Suggested Next Extensions (To Level Up)
1. **Add a Clock Divider**: Convert a 50 MHz / 100 MHz FPGA clock down to a 1 Hz tick enable (`tick_1hz`).
2. **7-Segment Countdown Display**: Output the remaining time in BCD to drive a 7-segment display.
3. **Direction-Aware Pedestrian Crossing**: Service `S_PED_WALK` after *either* yellow phase instead of only after `S_EW_YELLOW`.
