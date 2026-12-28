# Three-Phase Synchronous Motor Simulation (MATLAB)

Steady-state and load-step analysis of a 415 V, 50 Hz, 4-pole cylindrical-rotor synchronous motor connected to an infinite bus.

## Objectives
- Plot V-curves (armature current vs excitation EMF) at 0, 12.5, 25 and 50 kW
- Study how excitation changes power factor and reactive power at 50 kW
- Simulate a 25 kW to 50 kW load step using the swing equation

## Model and assumptions
| Parameter | Value |
|---|---|
| Line voltage | 415 V |
| Frequency / poles | 50 Hz / 4 |
| Synchronous reactance | 3 ohm per phase |
| Armature resistance | Neglected |
| Moment of inertia J | 2 kg·m² (assumed) |
| Damping coefficient D | 20 N·m·s/rad (assumed) |
| Excitation EMF for load step | 317.7 V per phase |

- Power: `P = 3 V E sin(δ) / Xs`
- Current: `Ia = (V - E∠-δ) / (j Xs)`
- Swing equation: `J δ'' = (p/2)(T_load - T_max sin δ) - D δ'` (δ in electrical radians)

## Results

### V-curves
![V-curves](Synchronous_Motor_V_Curves.png)

Effect of excitation at 50 kW:

| E (V/phase) | Load angle | Ia (A) | Power factor |
|---|---|---|---|
| 260 | 53.4° | 75.0 | 0.93 lagging |
| 317.7 | 41.1° | 69.6 | 1.00 |
| 400 | 31.4° | 77.4 | 0.90 leading |

### Load step: 25 kW to 50 kW
![Load step response](Synchronous_Motor_Load_Response.png)

- Load angle: 19.2° to 41.1°, peak 51.3°
- Settling time (2% of final angle): 0.57 s
- Pull-out power: 76.1 kW

## How to run
1. Open `synchronous_motor.m` in MATLAB (R2020a or newer).
2. Press **Run**. Results print in the Command Window and both graphs are saved as PNG files.

## Limitations
The load-step study uses the steady-state power-angle relation with constant excitation. It does not model damper windings, field transients or armature resistance, and J and D are assumed values.
