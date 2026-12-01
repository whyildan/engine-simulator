<div align="center">

# EngineSim

**A real-time internal-combustion engine simulator — with sound that comes out of the physics and a full ECU tuning platform.**

[![Release](https://img.shields.io/github/v/release/whyildan/engine-simulator?sort=semver)](https://github.com/whyildan/engine-simulator/releases)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
![Platform](https://img.shields.io/badge/platform-Windows%20x64-lightgrey)
![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C)

![Virtual dyno: WOT sweep of the I6 3.0 preset](docs/images/dyno.png)

</div>

EngineSim simulates every cylinder (or every rotor face) of an engine in real time: gas exchange, combustion,
heat, friction and the pressure waves in the intake and exhaust. The sound you hear is **not sampled** — it is
the exhaust flow of the simulated engine, radiated from the tailpipe. Change the firing order, the header
lengths or the rotary porting and the engine *sounds* different because it *is* different.

On top sits an ECU that only sees virtual sensors and runs on editable calibration maps, like real tuning
software: VE / lambda / ignition tables, closed-loop fuel trims, knock control, boost control, engine
protection, a virtual dyno and a calibration manager. Everything is changed **live, while the engine runs**.

## Highlights

| | |
|---|---|
| 🔊 **Physics-based sound** | Waveguide intake / exhaust network, per-pipe gas temperature, impulse-response convolution, mechanical noise, afterfire pops. |
| ⚙️ **Any layout** | Inline, V, boxer, 1–16 cylinders, odd-fire / big-bang, custom firing orders — and **Wankel rotaries** with 1–4 rotors and four porting styles. |
| 🌀 **The rotary "brap"** | A bridge-ported 13B idles lumpy because exhaust floods back through the port overlap and the diluted charges misfire — modelled, not faked. |
| 🔧 **ECU tuning platform** | Table editor with live operating point and 3D view, speed density / alpha-N / MAF / hybrid load, enrichments, STFT / LTFT, per-cylinder knock control, ECU boost control; trigger wheels (60-2, 36-1, 36-2-2-2 …) with crank / cam sync, sequential / semi-sequential / batch injection, coil dwell table. |
| 🛢️ **Diesel** | Compression ignition with direct injection: Assanis ignition delay, pump or common rail injection (rail pressure, nozzle orifice flow, pilots / main / post), premixed / diffusion burn, no throttle (the load is the fuel quantity), smoke limiter, idle and max-speed governors, glow plugs with pre- and post-heat, variable geometry turbo, cooled EGR, engine-out NOx and soot (smoke number) — and the diesel clatter from the chamber ringing through the engine structure. |
| 🏍️ **Two-stroke** | One power stroke per revolution: piston-controlled exhaust and transfer ports, the crankcase pumping the charge in through a spring-mass reed valve, a piston port or a disc valve - its intake tract as 1D gas dynamics too -, a servo-driven power valve, scavenging from cylinders measured on Blair's QUB rig, and an expansion chamber (Blair's empirical design) simulated as 1D unsteady gas dynamics, whose suction and plugging waves push the escaped charge back and move the power band with its tuning; Blair-style ignition delay and Vibe burn, squish velocity from the chamber, premix oil — checked against Blair's measured 125 cc racing engine with its own pipe (delivery ratio within 0.05, charging within 0.04). Light load four-strokes on its own residual; twins and triples step their pipes on extra cores (same result as one core). |
| 🧊 **3D engine view** | A GPU-rendered (Direct3D 11) model built from the engine's own dimensions: pistons, rods, crank, valvetrain (DOHC / SOHC / OHV) and its belt, chain or gears, manifolds, turbo / supercharger, the diesel's injection system, the two-stroke's ports and expansion chamber, the rotary's housings — moving live with valve lift, spark, gas by stroke and glowing headers. |
| ⛽ **Fuels and flex fuel** | Regular / premium / race gasoline, E10, E20, E85, E100 and methanol, each with its own stoichiometric AFR, heating value, octane (knock), charge cooling, flame speed and cold start; a tank you can refuel with a blend or drain (the engine runs out of fuel: the pump sucks air and it stalls), and a flex fuel sensor the ECU uses to adapt its fuelling, spark and cold enrichment. |
| 🛡️ **Engine protection** | Ten configurable rules (overboost, oil pressure, coolant, lean, knock, EGT, sensor failure …) with limp mode and shutdown. |
| 🌬️ **Forced induction** | Turbos with lag, wastegate and anti-lag; compressor surge as Greitzer compression-system dynamics (the "stu-tu-tu" flutter on a lift-off comes out of the charge-pipe volume), a spring-mass blow-off valve (vented or recirculating), compressor whistle at the shaft order with blade-pass, buzz-saw, tip-clearance and whoosh noise; compressor / turbine maps (built in or loaded from CSV) with efficiency islands, surge and choke; intercooler heat soak; Roots, twin-screw and centrifugal superchargers. **Twin turbos**: parallel (a turbo per bank, or an inline's front / rear halves) or sequential (pre-spool bypass, exhaust and intake control valves, 13B-REW / 2JZ-GTE style); cast log, tubular and twin-scroll manifolds; screamer pipe. |
| 📈 **Virtual dyno** | WOT sweeps, steady-state step tests and holds, SAE J1349 / DIN 70020 / ISO 1585 / SAE J607 correction, altitude, cell fan, BSFC / EGT / boost per point, before / after comparison, CSV export. |
| 🔩 **Valvetrain dynamics** | Spring-mass valves on an elastic train: valve float, loft, late closing and seat bounce past the float speed, from the springs, moving mass and lifter type. |
| 🏁 **Motorsport** | Launch control (2-step) with pops and bangs, 3-step / flat shift, shift cut, traction control, transbrake, rolling anti-lag, progressive wet / dry nitrous, torque management and rev limit / timing by gear. |
| 🗂️ **Data logging** | 62 channels at 10–100 Hz, markers, stacked graphs over time or rpm, CSV export / import, session compare tied to the calibration version. |
| 🎛️ **Custom dashboard** | Your own grid of gauges, digital readouts and bars with warning / alarm thresholds and a sensor status strip. |
| 🗺️ **Flow map and engine health** | The gas path drawn from the engine's own configuration: particles move at the gas velocity, coloured by temperature, and gas pushed backwards (reversion, standoff, compressor surge) moves the other way. Components turn green / yellow / red from their real state, hover shows pressures, temperatures, flows and turbo efficiencies, and a health panel covers check engine, knock, plugs, sensors, valves, rods, crank, pistons and repair. |
| 🔥 **Exhaust systems** | Log, 4-1, 4-2-1 headers or open stacks; true dual, H-pipe, X-pipe or Y crossover; ceramic or high-flow cat; inline or tuned Helmholtz resonator; straight-through, glasspack, chambered, reverse-flow (OEM three-pass), turbo or valved (active flap) mufflers; split dual / quad tips. |
| 🏗️ **Build your own** | A grouped, searchable preset list and *New engine from scratch*: petrol, diesel, two-stroke or rotary, layout, cylinders, size, valvetrain, fuel system, induction and character - bore, stroke, valves, cams, intake, exhaust, the car and the base calibration are sized from them. Engine Setup is a step bar: engine, parts, valvetrain, induction, intake and fuel, exhaust, vehicle, sound. |
| 🚗 **Drive it** | Car or motorcycle as the load: manual / auto-clutch / automatic gearbox, clutch, tyre slip, 0–100 and 1/4-mile timers. |
| 🧪 **Virtual sensors** | Lag, noise, 10-bit ADC, transport delay, faults (open / short / stuck / noisy) and the ECU's fallbacks. The wideband reads the gas in the pipe (misfires read lean, rich products rich; collector or downpipe), EMAP with the drive pressure ratio, EGT per cylinder and after the turbine. |
| 💾 **Calibration manager** | JSON calibrations per engine, version history, compare, locks, validation. |
| 📤 **Share engines** | Save the whole engine (hardware, car, sound and its calibration) as your own preset under *My engines*, export it as one `.engine.json` file and import someone else's. |

| | |
|---|---|
| ![VE map editor with 3D surface](docs/images/ve-map-3d.png) | ![Live dashboard](docs/images/dashboard.png) |
| *Fuel Tuning — VE map with operating point and 3D surface* | *Live Dashboard — gauges, readouts, rotatable 2.5D engine view* |
| ![Engine setup](docs/images/engine-setup.png) | ![Engine protection](docs/images/protection.png) |
| *Engine Setup — geometry, firing order, engine view (K20A i-VTEC)* | *Engine Protection — rules, live state, actions* |

## Getting started

**Download:** grab `EngineSim-<version>-win64.zip` from the [Releases](https://github.com/whyildan/engine-simulator/releases)
page, unzip it anywhere and run `enginesim.exe` (Windows 10/11 x64, any DirectX 11 GPU). The release page also
has short audio samples.

Then: pick a preset in the header, press **START ENGINE** (or hold `S`), and use `W` / `Space` for throttle.
The first start of each engine measures its base fuel map on a virtual dyno in the background (a few seconds,
cached afterwards in `basemaps/` next to the exe).

```bash
enginesim.exe --preset 23 --section 11   # start with the bridge-port rotary, in the Virtual Dyno section
```

### Controls

| Key | Action |
|---|---|
| `S` (hold) | starter (switches the ignition on) |
| `I` | ignition on / off |
| `W` / `↑` (hold) | throttle (opens gradually) · `Space` (hold) full throttle |
| `1`…`9`, `0` | fixed throttle 10 %…90 %, 100 % · `↓` release |
| `D` | dyno sweep |
| `R` | data log: start / stop recording · `M` marker |
| `C` + full throttle, standing | 2-step launch limiter (when launch control is on) |
| `T` (hold) | transbrake · `G` (hold) rolling anti-lag · `X` nitrous arming switch |
| `L` | listener: tailpipe / engine bay / cabin |
| `V` | driving mode (car as the load) |
| Game controller | `R2`/`RT` gas · `L2`/`LT` clutch (analog) · `R1`/`RB` shift up · `L1`/`LB` shift down · `✕`/`A` or right stick back: brake · `△`/`Y` neutral · `Options`/`Start` start the engine · `Share`/`Back` ignition · `○`/`B` driving mode · D-pad ←/→ listener (Xbox pads via XInput; DualShock 4 / DualSense directly or via Steam / DS4Windows). The engine's vibration through its mounts drives the rumble motors (piston shaking forces and couples, firing pulses; big motor below ~35 Hz, small above) |
| `E` / `Q` | shift up / down · `N` neutral · `C` (hold) clutch · `B` brake |

### Presets

| # | Engine | # | Engine |
|---|---|---|---|
| 0 | **I4 2.0 K20A-style (i-VTEC, 8600 rpm)** | 12 | Rotary 13B 2-rotor |
| 1 | I3 1.0 EFI | 13 | Rotary 20B 3-rotor (street port) |
| 2 | I6 3.0 EFI | 14 | Rotary 26B 4-rotor (peripheral port race) |
| 3 | V6 3.5 EFI | 15 | Rotary 1-rotor carb |
| 4 | V8 5.7 crossplane, 4-barrel carb (vacuum secondaries) | 16 | I4 2.0 turbo (hot hatch) |
| 5 | V8 4.5 flatplane EFI | 17 | V8 6.2 Roots blower |
| 6 | V10 5.2 EFI | 18 | **Rotary 13B sequential twin turbo (13B-REW-style)** |
| 7 | V12 6.0 EFI | 19 | I6 3.0 big single turbo + anti-lag |
| 8 | Flat-4 2.5 boxer (unequal headers) | 20 | V6 3.5 centrifugal supercharger |
| 9 | V-twin 1.6 45° CV carb | 21 | I5 2.5 EFI |
| 10 | Single 0.5 thumper, flat-slide carb | 22 | Flat-6 3.6 boxer |
| 11 | I4 1.6 ITB race | 23 | **Rotary 13B bridge port (brap idle)** |
|  |  | 24 | **I4 1.9 turbo diesel (VGT, EGR, glow plugs)** |
|  |  | 25 | **250 two-stroke single (reed valve, expansion chamber)** |
|  |  | 26 | **I4 2.0 common rail diesel (EA189-style: 1800 bar, multi-pulse, cooled EGR)** |
|  |  | 27 | **I6 5.9 inline-pump truck diesel (6BT-style)** |
|  |  | 28 | **V8 6.6 common rail diesel (Duramax L5P-style)** |
|  |  | 29 | **1-cyl 0.46 air-cooled diesel (Hatz 1B40-style)** |
|  |  | 30 | **350 two-stroke twin with power valve (RD350 YPVS-style)** |
|  |  | 31 | **500 piston-port two-stroke triple, air-cooled (H1-style)** |
|  |  | 32 | **300 two-stroke EFI single, oil pump, power valve (300 TPI-style)** |
|  |  | 33 | **I6 3.0 sequential twin turbo (2JZ-GTE-style)** |
|  |  | 34 | **I6 2.6 parallel twin turbo, ITB (RB26DETT-style)** |
|  |  | 35 | **V6 3.0 twin turbo, one per bank (VG30DETT-style)** |
|  |  | 36 | **I4 1.6 twin Weber DCOE side-draft carbs (Lotus Twin Cam-style)** |
|  |  | 37 | **I4 1.8 K-Jetronic (Golf GTI Mk1-style)** |
|  |  | 38 | **I4 2.3 16v KE-Jetronic (190E 2.3-16-style)** |
|  |  | 39 | **I4 2.0 Kugelfischer injection (2002tii-style)** |
|  |  | 40 | **V8 5.7 Hilborn injection on methanol (sprint-style)** |

## Building from source

Requirements: Windows, Visual Studio 2019 or newer (MSVC, C++17), CMake ≥ 3.16. Dependencies — Dear ImGui
1.90.9-docking, ImPlot 0.16, ImPlot3D 0.2, miniaudio 0.11.21 — are fetched automatically on the first configure.

```bash
cmake -S . -B build -G "Visual Studio 16 2019" -A x64
```

```bash
cmake --build build --config Release
```

If CMake is not on your PATH, use the one bundled with Visual Studio
(`…/Common7/IDE/CommonExtensions/Microsoft/CMake/CMake/bin/cmake.exe`). The app is `build/Release/enginesim.exe`.

## The application

A fixed header (ignition, START ENGINE, throttle, preset, RPM / MAP / AFR / timing / boost / EGT readouts and
warning lamps) and a 12-section navigation in the style of ECU software:

1. **Engine Setup** — geometry, valvetrain / rotary ports / two-stroke ports (power valve, reed / piston port / disc
   valve inlet, squish band, premix oil, expansion chamber with Blair's design or your measured dimensions), exhaust,
   vehicle, sound, components, and the
   **engine view**: a GPU-rendered (Direct3D 11) 3D model built from the engine's own dimensions - pistons, rods,
   crank, valvetrain (DOHC buckets, SOHC rockers or OHV pushrods from a block cam) and the timing belt, chain or
   gear train inside glass liners and heads, cooling fins on air-cooled engines, intake and exhaust manifolds, turbo
   (VGT) / centrifugal / Roots / twin-screw superchargers and intercooler, the diesel's injection pump, high-pressure
   lines, glow plugs and EGR, the two-stroke's ports, transfers, reed and folded expansion chamber, and the rotary's
   housings and rotors. Camshaft layout, cam drive and cooling are engine settings (drawn only, not simulated yet). Live: valve lift, VTEC cam, spark / injection, gas by
   stroke, headers glowing with the exhaust temperature, the turbo spinning with its shaft speed, afterfire flames
   at the tail pipe. Drag to orbit, right-drag to pan, wheel to zoom; "Flat view" keeps the older 2.5D cutaways
2. **ECU Setup** — loop rate, trigger wheel and cam sensor, injection timing, coil type and dwell, cold start, simulation pause / reset
3. **Fuel Tuning** — VE (speed density / alpha-N), lambda, enrichments, corrections (IAT, charge temperature estimate, fuel temperature), injectors (dead time over voltage and fuel pressure, short pulse adder, injection timing table), closed loop, flex fuel, fuel system (fuel type, tank, refuel, empty tank), base map
4. **Ignition Tuning** — ignition map, corrections, knock control, per-cylinder trims
5. **Boost Control** — turbo / supercharger hardware (generic or compressor / turbine maps), ECU boost control, anti-lag, nitrous
6. **Engine Control** — idle control, drive-by-wire pedal map, soft / hard rev limiter, cam control (VTEC / VTC), launch / shift, traction control, torque limit and rev limit / spark trim by gear
7. **Sensor Configuration** — true vs measured values, noise, lag, fault injection
8. **Engine Protection** — protection rules, limp mode, shutdown
9. **Live Dashboard** — gauges, readouts, scopes (pressure, P-V, boost, fuel map, sound), a configurable
   *Custom* dashboard (layout saved to `dashboard.cfg` next to the exe) and the **Flow map**: the gas path of
   the engine as configured with live flow particles, component health colours, hover values, a diagnosis mode
   (every sensor at its mounting position, faulty ones blink) and the engine health panel
10. **Data Logging** — record channels, markers, graphs vs time / rpm, CSV export / import, session compare
11. **Virtual Dyno** — sweeps, step tests, holds, correction standards, cell fan, before / after comparison, Nm / kW or lb-ft / hp, CSV export
12. **Calibration Manager** — files, versions, compare, validation

<details>
<summary><b>Everything you can configure (all live)</b></summary>

- **Engine**: piston / rotary; inline / V / boxer; 1–16 cylinders, bank angle, bore, stroke, rod, compression,
  flywheel, **firing order**, even firing or **free per-cylinder phasing** (odd-fire V-twin, big-bang), exhaust
  bank split.
- **Valvetrain**: valves and diameters, cam duration, lift, centerline / LSA, cam advance (VVT), lash, with a
  valve lift / overlap graph; **VTEC-style two-stage cams** (high-cam profile, ECU switch-over by rpm / load /
  coolant with hysteresis) and a **VTC-style intake cam phaser** (advance map over rpm × MAP).
- **Fuel & intake**: EFI (port / throttle body, injector size and dead time) or a carburettor; throttle body or
  ITBs, plenum, runners, air filter.
- **Carburettors** built from their circuits (Heywood ch. 7): the venturi signal lifts the fuel over the float level
  (the main jet starts late and leans at low flow), the main-well air bleed / air corrector flattens what the
  expanding throat gas would richen; idle port and progression slot fed by the manifold vacuum, fading as the main
  nozzle takes over; power valve (Holley-rated in inHg), accelerator pump (a second one on a double pumper). Seven
  types: fixed venturi, progressive 2-barrel (secondary from 2/3 travel), 4-barrel with vacuum secondaries (diaphragm
  on the venturi signal - Holley's spring chart) or mechanical secondaries (they kill the primary signal at low rpm:
  bog), twin-choke side-draft (one choke per cylinder), constant velocity / SU (a piston holds the depression over a
  needle-metered jet constant; its damper holds it on a snap opening) and the motorcycle slide (pilot, cutaway,
  needle, main jet each over their part of the travel - Mikuni). Fixed jets run richer in thin air (altitude, heat);
  carburettor icing in cold humid air at part throttle (carb heat clears it); hot soak percolation floods a hot
  restart; fuel sloshing off the jets under hard acceleration.
- **Knock control as a standalone ECU does it**: the end gas that autoignites makes the chamber ring at its acoustic
  modes (Draper; ~900 / (pi r) Hz); the block carries it to piezo knock sensors (weaker from far cylinders) together
  with the engine's own noise (valve seating, broadband - rising steeply with rpm). The ECU's knock chip band-passes
  it at its knock frequency, applies a gain per cylinder and averages it over an angle window after each cylinder's
  firing TDC: one knock level per combustion, against a threshold table over rpm x cylinder or the background it
  learns. Retard steps grow with how far the level went over; optional knock learning per rpm x MAP; a silent sensor
  is caught and runs a safety retard. Knock scope: the raw and filtered signal with the window, levels vs threshold,
  levels over rpm.
- **Auxiliary outputs an ECU drives**: every electrical load is crank torque through the alternator (about half its
  rating at idle; beyond it the battery sags); the radiator fan on the radiator's thermal switch, an ECU relay or PWM
  over coolant (airflow with the duty, power with its cube); fuel pump speed by a duty table or closed loop on the fuel
  pressure sensor (electronic returnless - a slowed turbine pump loses pressure with the square of its speed); a belt
  A/C compressor (up to 14 N m, its condenser heating the radiator air) with idle-up, clutch delay and cuts;
  water / methanol injection (charge cooling, water vapour as diluent, methanol as fuel, spark and fuel curves, flow
  protection); intercooler water spray towards the wet-bulb temperature; a 5-stage shift light; a pit lane limiter.
- **Mechanical injection**: Bosch K-Jetronic - a sensor plate in the air ahead of the throttle lifts the fuel
  distributor's plunger (lift ~ air / sqrt(air density x control pressure)), continuous spray into the ports, a warm-up
  regulator (cold control pressure = richer, heated to warm in ~2 min, full-load diaphragm), cold start valve on a
  thermo-time switch, auxiliary air device, plate overshoot on a snap opening, residual pressure (a leaking accumulator
  boils the fuel on a hot soak); K-Jetronic Lambda with its frequency valve; KE-Jetronic with the ECU's actuator current
  (warm-up, acceleration, lambda control, deceleration cut). Hilborn constant flow: a pump at half crank speed through
  nozzles, pill bypass, barrel valve and high-speed lean-out - the mixture follows the engine's VE. Kugelfischer: a
  timed inline plunger pump with its 3D cam as an editable table, ground from the measured air.
- **Crankcase ventilation and EVAP**: gas leaks past the rings (blow-by, more with worn or broken rings) into a
  crankcase at the oil temperature; a PCV valve meters it into the manifold (little at idle vacuum, most at light load,
  shut under boost - then it leaves through the breather), or a breather / road draft tube. Faults: PCV valve stuck
  open, a cracked PCV hose (unmetered air - a MAF engine's fuel trim goes positive), a blocked breather. Fuel gets into
  the oil on a cold engine and comes back through the PCV when the oil is hot (a rich mixture the closed loop takes
  out). The tank's vapour (as it warms - Reddy, SAE 892089 - and when refuelling - AP-42) loads a charcoal canister; the
  ECU's purge valve (duty table, closed loop only, ramped, backed off near the trim limit) draws it into the manifold
  and learns its vapour concentration. The intake air
  picks up heat from the runner and port walls on its way in (a lot at idle, little at full load - pipe-flow heat
  transfer); the fuel in the rail or float bowl warms with the engine (a returnless rail more) and warm fuel meters
  less mass; port injectors have a non-linear short-pulse range (the needle turns back before full lift) and a dead
  time that grows with the pressure across them.
- **Standalone-ECU fuel model** (as Link / Haltech): charge temperature estimate (IAT / ECT blend by air flow) or
  IAT + a fixed offset, fuel temperature correction, dead time over battery voltage and fuel pressure, short pulse
  adder, injection timing table over rpm x MAP marking the start, centre or end of the pulse.
- **Exhaust**: log manifold / N-into-1 / tri-Y headers, per-cylinder primary lengths ("boxer rumble"),
  collector, true dual / H / X / Y crossover, cat, resonator (inline chamber or a Helmholtz side branch tuned
  against the cruise drone), muffler type (chambered with optional extended inlet / outlet tubes), tailpipe. The
  open tailpipe end radiates like a real unflanged pipe (Levine & Schwinger reflection and end correction).
- **Sound**: *Smooth* (engine-sim style: exhaust pulse pressure + band limit + air noise + impulse response) or
  *Raw* (pure tailpipe flow radiation); pulse pressure mix, rasp (jet noise), punch, optional wave steepening,
  environment reverb (open road, garage, dyno cell, tunnel), impulse responses (built-in or **your own WAV**),
  listener position (tailpipe / engine bay / cabin), *imperfection* (cylinder-to-cylinder and cycle-to-cycle
  spread).
- **Components** — every part has a physical effect: piston / rod / crank material and mass (inertia, safe rpm),
  ring tension (friction), lifters and springs (**valve float** from a spring-mass valvetrain model, with a valve
  motion plot at any rpm), throttle type, injectors, coils and plugs
  (misfire, pre-ignition, fouling), oil and water pumps. Optional **mechanical failure** when parts are
  overloaded, the engine knocks hard or valves hit pistons.
- **Separate ECU + virtual sensors**: TPS, pedal, MAP, MAF, IAT, ECT, narrowband O2, wideband, CKP, CMP, knock,
  EGT, oil pressure / temperature, fuel pressure, fuel temperature, speed, gear, battery — with lag, noise, ADC, faults and
  out-of-range fallbacks (MAP failure → alpha-N limp, CMP lost → batch fire, CKP lost → engine stops).
- **Ambient**: temperature and altitude (barometric pressure from the standard atmosphere; the ECU reads it).
- **Thermal, fuel supply, electrics**: coolant / oil / intake temperatures, thermostat, radiator and fan;
  rail pressure from pump + regulator; battery and alternator (injector dead time follows the voltage).
- **Exhaust sensors**: the wideband sees the gas leaving the cylinders, mixed in the collector (or turbine housing and downpipe) after its transport delay - unburned fuel from a misfire diffuses through the sensor more slowly than oxygen and reads lean, rich-burn products read rich. EMAP before the turbine and the drive pressure ratio (EMAP / MAP) with a protection rule; EGT thermocouples per primary and after the turbine (the turbine's work comes out of the gas).
- **Fuels**: gasoline RON 90 / 92 / 95 / 98 / race 104, E10, E20, E85, E100, methanol and any blend (refuelling mixes
  by volume; a new fuel reaches the injectors through the fuel line over about half a minute). Each has its
  stoichiometric AFR, heating value, octane (RON / MON → knock threshold), heat of vaporisation (charge cooling),
  flame speed and cold-wall vaporisation. Injectors and carburettor jets pass volume, so a gasoline setup runs lean
  on alcohol. Flex fuel sensor (alcohol %) → ECU stoich AFR, injector mass flow, spark, cold enrichment and knock
  threshold curves; without it the ECU uses its calibration's fallback.
- **ECU calibration**: VE maps (speed density and alpha-N), target lambda, ignition, cranking / warm-up /
  after-start / acceleration / DFCO-exit enrichments, IAT / ECT corrections, injector data, per-cylinder trims,
  load mode SD / alpha-N / MAF / hybrid. The base VE map is **measured on a virtual motoring dyno** for every
  engine (and again when you change its air path); wideband auto-tune refines it.
- **ECU control loops**: STFT + learned LTFT table (learning conditions, limits), per-cylinder knock control via
  a crank-angle knock window, idle target over coolant temperature with PID and idle spark control,
  drive-by-wire pedal map, soft limiter (retard + partial spark cut), ECU boost control (target over rpm ×
  throttle × gear, feed-forward + PID to a wastegate solenoid, overboost cut, boost cut).
- **Motorsport**: launch control (2-step: rpm, timing, spark or fuel cut, enrichment), clutch-in limiter while
  moving (3-step at a fixed rpm, or flat shift holding the clutch-in rpm), shift cut on the gear-change signal,
  traction control (slip target over speed, PI → retard then spark cut), transbrake (automatic / auto-clutch:
  holds the car, the engine loads against it like a converter at stall), anti-lag on lift-off and rolling
  anti-lag on a button, nitrous (shot size, wet or dry kit, bottle, arming switch, rpm / throttle / coolant
  window, delay, progressive ramp, timing retard, lean shut-off).
- **Data logging & dashboard**: pick channels and a rate (10 / 20 / 50 / 100 Hz of simulated time), add markers
  (automatic ones on protection actions, limp mode, gear changes, launch and nitrous), up to 6 stacked graph panels with linked
  zoom / pan over time or rpm, overlay a second session, export the channels you choose to CSV (with engine,
  calibration name and revision in the header) and load CSV logs back. Custom dashboard widgets show any log
  channel as a gauge, digital readout or bar with low / high warning and alarm thresholds.
- **Engine protection**: over-rev, overboost, coolant / oil temperature, oil / fuel pressure, lean at load,
  excessive knock, EGT, sensor failure — each with warning, limit, delay, recovery and an action (warning,
  retard, boost reduction, throttle limit, fuel limit, limp mode, shutdown).
- **Rotaries**: 1–4 rotors, R / e / B, compression, apex seal wear, port timing and area, porting presets
  (stock side port, street port, **bridge port**, peripheral port).
- **Forced induction**: turbo (compressor size, turbine A/R, inertia, wastegate, BOV, anti-lag) or supercharger
  (Roots, twin-screw, centrifugal; size, pulley, bypass), intercooler, live compressor map.
- **Vehicle**: gears and ratios, final drive, clutch, mass, Cd·A, rolling resistance, tyres and grip, gradient.

Pipe length / diameter changes glide smoothly; topology changes (cylinders, engine type, header type …)
rebuild the engine with a short sound crossfade, without stopping it.

</details>

<details>
<summary><b>How it works — the physics</b></summary>

- **Cylinders**: control volumes (mass, energy, fuel and burned-gas fractions), slider-crank kinematics,
  compressible orifice flow through the valves, **Wiebe** combustion whose duration depends on rpm, λ and
  residual gas, cycle-to-cycle variation, misfire (lean, rich, dilution, weak spark, fouled plug), Woschni heat
  transfer, end-gas knock index. The exhaust temperature is mass-weighted over each exhaust event; the gas loses
  heat to the water-cooled port (Dittus–Boelter convection, pulsating-flow factor) and the EGT gauge is a
  thermocouple in the header (convection from the gas, radiation to the slowly warming pipe wall) — so idle reads
  ~450 C, full load ~850–950 C, and a lift-off barely moves it. Fuel that burns in the manifold (overrun pops, a spark-cut 2-step) heats the
  exhaust gas further — that is what spools a turbo on the 2-step.
- **Afterfire**: unburned fuel only pops where it meets oxygen in a flammable mixture — a misfired or cut charge,
  or the overrun. The exhaust of a rich burn has no oxygen; mixture that slips through a firing cylinder
  (overlap scavenging, late burning) keeps burning as a continuous flame (heat, no bang); the trace of fuel the
  port walls give off during a fuel cut is far too lean to ignite. Fuel-cut cycles do not count as misfires.
- **Nitrous**: N₂O is fed to the ports as air-equivalent charge (its extra oxygen plus its decomposition heat),
  with a wet kit's own fuel and charge cooling from the liquid flashing to gas; a 100 hp jet flows ~32 g/s.
- **Intake & exhaust**: a **digital waveguide network** — bidirectional delay lines with frequency-dependent
  losses, N-way scattering junctions, gas composition carried along each pipe, and open ends that radiate. Each
  pipe has its own gas temperature following the EGT, so resonances move with load.
- **Sound**: the tailpipe flow radiates as a monopole; the *Smooth* chain adds the exhaust pulse pressure and
  band-limits it, then an impulse response supplies the muffler / body timbre. Structure-borne noise comes from
  block and head resonance modes excited by combustion, valve seating and pops; the cabin listener hears it
  through a low-pass and cabin booms.
- **Rotary**: three chambers per rotor, 1080° cycle, `V = Vc + Vd/2·(1 − cos(2θ/3))`, `Vd = 3√3·R·e·B`, ports
  opened by the rotor flanks, slow long-chamber combustion, apex seal leakage. A big port overlap lets exhaust
  revert into the intake at idle; the diluted charges misfire, the next one fires on fresh charge and the
  unburned mixture pops in the exhaust — the "brap brap" of a ported rotary.
- **Forced induction**: centrifugal compressor maps with surge and choke, turbine power from the exhaust energy,
  shaft dynamics (natural lag), positive-displacement blowers with leakage. With map tables the compressor runs
  on corrected speed and flow (speed lines resampled along their length, interpolated between lines, fan laws
  outside them) and the turbine on its reduced flow vs expansion ratio and efficiency vs blade speed ratio.
  The intercooler is a heat exchanger against a core that soaks heat and sheds it to the air blown through it.
- **Valvetrain**: one valve event integrated per rpm: mass on its spring, driven through an elastic train
  (stiffness by lifter type), landing on an elastic seat. The deviation from the cam lift (loft, late closing,
  seat bounce) goes straight into the valve flow area.
- **ECU**: a separate controller at its own loop rate (100–5000 Hz) that only reads the sensor layer;
  injection by crank angle, X-tau wall-film compensation, asynchronous tip-in fuel.
- **Vehicle**: friction clutch with stick / slip, gearbox, wheel inertia, Pacejka-like tyre slip curve,
  aerodynamic drag, gradient, brakes — clutch torque feeds back into the crank (engine braking, push starts).

More detail on the ECU platform and its roadmap: [docs/ECU_PLAN.md](docs/ECU_PLAN.md).

</details>

<details>
<summary><b>Headless test & analysis tools</b></summary>

```bash
build/Release/sim_tests.exe survey   # every preset: start, idle, blip, return to idle
```

```bash
build/Release/sim_tests.exe fuzz 300 # random live parameter changes, checks for NaN / runaway states
```

```bash
build/Release/control_test.exe      # fuel trims, knock control, soft limiter, idle / DBW, boost control, protection
```

```bash
build/Release/ecu_test.exe          # sensors, ECU fallbacks, closed loop, thermal, fuel pump, ECU rate
```

```bash
build/Release/cal_test.exe          # calibration files: JSON round trip, validation, diff, version history
```

```bash
build/Release/engine_file_test.exe  # engine files: every preset round trips, partial / bad files, save / export / import
```

```bash
build/Release/fuel_test.exe          # fuels: properties, knock by octane, E85 / methanol with and without flex fuel, refuel, cold start
build/Release/fuel_drain_test.exe    # running out of fuel: EFI, carburettor and diesel stall on an empty tank and restart after refuelling
build/Release/vibration_test.exe     # engine vibration: a V-twin shakes, a V12 / straight six stays smooth, an I4's secondary grows with revs
build/Release/fuel_model_test.exe    # fuel model: charge heating + the ECU's estimate, hot day, big injectors' short pulses, injection timing by pulse end
build/Release/carb_test.exe          # carburettors: float head / air bleed / altitude, power valve, staging (progressive, vacuum, mechanical), CV, slide circuits, icing, percolation, slosh
build/Release/knock_test.exe         # knock ringing at the bore's mode, background vs rpm, signal-to-noise and a wrong filter, cylinder path / gain, per-cylinder retard, learned background, silent sensor, knock learning
build/Release/aux_test.exe           # fan on/off vs PWM, alternator at idle, A/C idle-up, fuel pump duty / closed loop, water / methanol knock and dry tank, intercooler spray, shift light, pit limiter
build/Release/mech_injection_test.exe  # K-Jetronic mixture over load, warm-up regulator, altitude, plate overshoot, cold start valve, residual pressure / vapour; Lambda-K and KE closed loop, KE decel cut; Hilborn flow ~ rpm, pill, lean-out; Kugelfischer cam and wax element
build/Release/evap_pcv_test.exe      # blow-by vs DieselNet's yardstick, ring wear, PCV / breather / boost, cracked PCV hose (MAF vs speed density), purge + vapour learning, refuelling vapour, fuel in the oil
```

```bash
build/Release/exhaust_sensor_test.exe   # wideband from the pipe gas, EMAP / drive pressure protection, EGT per cylinder / after the turbine
```

```bash
build/Release/flow_test.exe          # flow map: the gas-path flows add up, reversion / standoff / surge show, health levels follow their thresholds
```

```bash
build/Release/sound_test.exe         # exhaust acoustics vs theory: open-end reflection (Levine & Schwinger), chamber / side-branch / Helmholtz transmission loss
build/Release/diesel_test.exe        # diesel: ignition delay vs hand calculation, governors, smoke limit, cetane, clatter, pilot injection, glow plugs / cold start, VGT, EGR,
                                     #   common rail / multi-pulse, NOx / soot, EGR cooler, VGT efficiency, glow post-heat, the diesel presets
build/Release/twostroke_test.exe     # two-stroke: ports, crankcase / reed, scavenging, Blair 125 validation, ignition delay / burn, expansion chamber tuning, four-stroking, start / idle, power valve sweep, piston port / disc valve, squish, premix oil, pipe gas temperature, presets 30-32
build/Release/turbo_test.exe         # turbo: Greitzer surge on a lift-off, rhythm vs charge volume, blow-off valve vent / recirculating, whistle at the shaft order
build/Release/model_test.exe         # 3D engine view model (GPU stubbed): every preset builds with sane bounds, no new meshes while turning
```

```bash
build/Release/parts_test.exe        # physical effect of each component
```

```bash
build/Release/log_test.exe          # data logging: sampling, markers, CSV round trip
```

```bash
build/Release/misfire_probe.exe 0   # misfires (by cause) and pops per phase: idle, cruise, blips, WOT, decel
```

```bash
build/Release/dyno_sweep.exe 0      # WOT sweep: torque, power, AFR, spark, VTEC / VTC, VE per rpm
```

```bash
build/Release/motorsport_test.exe   # 2-step, flat shift, shift cut, traction control, transbrake, rolling ALS, nitrous
```

```bash
build/Release/phase6_test.exe       # turbo maps + CSV, valve float, altitude, intercooler heat soak, dyno step test / correction
```

```bash
build/Release/valve_probe.exe 4     # valvetrain dynamics of a preset: float speed, loft / bounce over rpm
```

```bash
build/Release/phase7_test.exe       # trigger wheels / sync, injection modes, dwell, torque management, gear control
```

```bash
build/Release/basemap_warm.exe 14   # measure every preset's base map in parallel (fills the cache)
```

```bash
build/Release/egt_probe.exe         # EGT / spark / AFR per preset at idle, part load and WOT
```

```bash
build/Release/drive_test.exe 0       # driving: automatic, manual + auto clutch, manual, clutch dump
```

```bash
build/Release/idle_hold.exe 30       # every preset idles 30 s on its own - reports any stall
```

```bash
build/Release/idle_probe.exe 0       # idle quality: rpm spread, idle valve jumps, cycle-to-cycle IMEP (CoV), thumps
```

```bash
build/Release/egt_trace.exe 0        # EGT at idle and WOT, and a lift-off from the redline traced every 20 ms
```

```bash
build/Release/silence_probe.exe      # every preset must be silent with the engine off
```

```bash
build/Release/stop_probe.exe 0      # an engine parked at any crank angle / after key off must be silent
```

```bash
build/Release/op_trace.exe 11       # idle, 3000 rpm part load, WOT: operating point, lambda per cylinder, protection
```

```bash
build/Release/render_wav.exe 23 brap.wav idle=8   # record 8 s of warm idle to WAV
```

```bash
python tools/analyze_wav.py brap.wav 0 8 900       # level + spectral peaks (engine orders)
```

</details>

## Roadmap

- [x] Phase 1 — ECU-style UI, component catalogue, separate ECU with virtual sensors, thermal model
- [x] Phase 2 — calibration tables, table editor, measured base maps, calibration manager
- [x] Phase 3 — closed-loop trims, knock control, idle / DBW, ECU boost control, engine protection
- [x] Phase 4 — configurable dashboard, data logging with CSV export, dyno export
- [x] Phase 5 — launch control, 2-step / 3-step, flat shift, traction control, transbrake, nitrous
- [x] Phase 6 — compressor / turbine maps, valvetrain dynamics, altitude, intercooler heat soak, dyno step test and correction
- [x] Phase 7 — trigger wheels and sync, sequential / semi-sequential / batch injection, coil dwell, torque management, gear-based control
- [x] Package 1 — fuel types (gasoline grades, ethanol blends, methanol), tank and refuelling, flex fuel sensor
- [x] Package 2 — exhaust sensors: wideband reading the pipe gas, EMAP and drive pressure, EGT per cylinder / after the turbine
- [x] Package 3 — flow map of the gas path and the engine health panel
- [x] Package 4 — diesel (compression ignition, direct injection, VGT + EGR, smoke limit, glow plugs, diesel clatter)
- [x] Package 5 — two-stroke engines (crankcase scavenging through a reed valve, piston-controlled ports, measured-cylinder scavenging, 1D gas-dynamic expansion chamber, four-stroking)
- [x] Package 5 follow-up — 1D intake tract, power valve, piston-port / disc-valve inlets, premix oil, squish, measured pipe dimensions, twin / triple / EFI presets
- [x] Package E1 — carburettor types (fixed venturi, progressive, vacuum / mechanical secondaries, side-draft, CV, slide) and their circuits, icing, percolation
- [x] Package S3 — standalone-style knock control: knock sensor signal (chamber modes, block noise), interface chip (band-pass, gain per cylinder, angle window), threshold table / learned background, knock learning, sensor diagnosis, knock scope
- [x] Package S4 — auxiliary outputs: alternator load, ECU radiator fan (on / off, PWM), fuel pump speed (duty, closed loop), A/C with idle-up, water / methanol injection, intercooler spray, shift light, pit lane limiter
- [x] Package E2 — mechanical injection: K-Jetronic, K-Jetronic Lambda, KE-Jetronic, Hilborn constant flow, Kugelfischer plunger pump
- [x] Package S7 — blow-by past the rings, crankcase ventilation (PCV valve, breather, road draft tube) with faults, fuel in the oil, EVAP canister and ECU purge control with vapour learning

## Acknowledgements

The *Smooth* sound chain (pulse pressure + air noise + impulse response) is inspired by
[engine-sim](https://github.com/ange-yaghi/engine-sim) by Ange Yaghi; the per-pipe temperature zones,
structure-borne modes and cabin model by [ICEsim](https://github.com/Agent00PED/ice-simulator). Both MIT.
Built with [Dear ImGui](https://github.com/ocornut/imgui), [ImPlot](https://github.com/epezent/implot),
[ImPlot3D](https://github.com/brenocq/implot3d) and [miniaudio](https://github.com/mackron/miniaudio).

## License

MIT — see [LICENSE](LICENSE). Third-party libraries keep their own licenses (Dear ImGui, ImPlot, ImPlot3D: MIT;
miniaudio: public domain / MIT-0).
