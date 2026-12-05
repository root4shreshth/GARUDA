# Stage 2 – GARUDA physics numbers

Every value in `garuda_base/model.sdf`, `garuda/model.sdf` and the `4050_gz_garuda` airframe
comes from this page. Change it here first, then in the files.

## Mass and geometry

| Item | Value | Source |
|---|---|---|
| All-up mass | 4.5 kg | weight budget |
| Rotor link (15×5 CF prop) | 0.025 kg × 4 | typical 15" carbon prop |
| `base_link` mass | 4.5 − 4 × 0.025 = **4.4 kg** | |
| Wheelbase | 650 mm (Tarot 650) | |
| Motor position | ±0.23 m on X and Y (0.325 m from centre) | 650 / 2 / √2 |
| Visual scale vs x500 | 0.23 / 0.174 = 1.322 in X/Y | x500 motors at ±0.174 m |
| Prop visual scale | x500 prop mesh × 15/11 → 1.1538 | x500 mesh is scaled to 11" |

## Inertia (box approximation, no CAD yet)

Box 0.45 × 0.45 × 0.25 m, m = 4.4 kg:

- Ixx = Iyy = m (0.45² + 0.25²) / 12 = 4.4 × 0.265 / 12 = **0.0972 kg·m²**
- Izz = m (0.45² + 0.45²) / 12 = 4.4 × 0.405 / 12 = **0.1485 kg·m²**

Replace with Fusion 360 values once the CAD model exists.

Rotor link (thin rod, 0.381 m, 0.025 kg): Izz ≈ Iyy ≈ m L² / 12 = **3.0e-4 kg·m²**, Ixx ≈ 3e-6.

## Motor model (T-Motor MN4014 KV400 + 15×5 CF, 6S 22.2 V bench data)

| Throttle | Thrust | RPM | ω (rad/s) | k = T/ω² |
|---|---|---|---|---|
| 50 % | 1250 g = 12.26 N | 4500 | 471.2 | 5.52e-5 |
| 65 % | 1630 g = 15.99 N | 5200 | 544.5 | 5.39e-5 |
| 75 % | 1950 g = 19.13 N | 5800 | 607.4 | 5.18e-5 |
| 85 % | 2370 g = 23.25 N | 6400 | 670.2 | 5.18e-5 |
| 100 % | 2620 g = 25.70 N | – | – | – |

- **motorConstant k = 5.25e-5 N/(rad/s)²** (mean of the high-throttle points, where we fly)
- **maxRotVelocity = 700 rad/s** (≈ 6,680 RPM): √(25.70 / 5.25e-5) = 699.7
- Max thrust per motor = 5.25e-5 × 700² = 25.7 N (2.62 kg)
- momentConstant 0.016 (yaw torque / thrust), timeConstantUp 0.0125 s, Down 0.025 s (x500 values)
- rotorDragCoefficient, rollingMomentCoefficient, rotorVelocitySlowdownSim: x500 values

In Gazebo's MulticopterMotorModel `thrust = motorConstant × ω²` with ω in real rad/s;
`rotorVelocitySlowdownSim` only slows the visual spin, so the numbers above are used directly.

PX4 side: `SIM_GZ_EC_MAX = 700` (rad/s at full command), `SIM_GZ_EC_MIN = 100` (idle), so the
motor speed is ω = 100 + 600·u and the true thrust fraction is ((100 + 600u)/700)².
PX4 models thrust as `fac·u² + (1−fac)·u`; the best fit is **`THR_MDL_FAC = 0.69`**
(error < 1 % at 25 % and 43 % thrust). With `THR_MDL_FAC = 1` the first test run reported a
hover thrust of 36 % although the motors spun at the predicted 458 rad/s, because the idle
offset was ignored.

## What this predicts

| Check | Prediction | Guide target |
|---|---|---|
| Hover thrust per motor | 4.5 × 9.81 / 4 = 11.04 N (1125 g) | |
| Hover thrust / max thrust | 11.04 / 25.7 = **43 %** | 40–60 % ✔ |
| Hover motor speed | √(11.04 / 5.25e-5) = 459 rad/s (≈ 4,380 RPM) | |
| Thrust-to-weight | 4 × 2.62 / 4.5 = **2.33 : 1** | ≈ 2.9 : 1 ✘ |

**Thrust-to-weight differs from the guide.** The guide's 2.9 : 1 assumed 745 rad/s at full
load (80 % of the 8,880 RPM no-load speed). T-Motor's bench data gives 2,620 g per motor at
full throttle, which is 2.33 : 1 at 4.5 kg. The simulation uses the bench data. Getting 2.9 : 1
would need ≈ 3.26 kg per motor (e.g. 16×5.4 at 3,020 g gives 2.68 : 1; 17×5.8 at 3,360 g gives
2.99 : 1) or a lighter build (≤ 3.6 kg). Team decision.

## Battery and failsafes (airframe)

| Parameter | Value | Why |
|---|---|---|
| BAT1_N_CELLS | 6 | 6S |
| BAT1_CAPACITY | 10000 mAh | 6S 10 Ah |
| SIM_BAT_DRAIN | 1020 s | full battery ≈ 17 min (guide) |
| SIM_BAT_MIN_PCT | 0 | let the sim battery reach the failsafe thresholds (default stops at 50 %) |
| COM_LOW_BAT_ACT | 3 | Return at critical (7 %), land at emergency (5 %) → RTL after ≈ 15.8 min |
| RTL_RETURN_ALT | 30 m | guide |
| NAV_DLL_ACT | 2 (Return) | data-link loss |
| NAV_RCL_ACT | 2 (Return) | RC loss |
| GF_ACTION / GF_MAX_HOR_DIST / GF_MAX_VER_DIST | 3 (Return) / 1000 m / 120 m | geofence |

Sources: T-Motor MN4014 KV400 test report (15×5 CF, 22.2 V), as listed on
https://store.tmotor.com/product/mn4014-kv400-motor-navigator-type.html and
https://openelab.io/products/tmotor-mn4014-400kv-motor
