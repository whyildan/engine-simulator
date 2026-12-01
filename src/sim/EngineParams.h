#pragma once
#include "sim/Components.h"
#include "ecu/SensorDefs.h"
#include "ecu/Calibration.h"
#include "sim/TurboMap.h"
#include <algorithm>
// All user-tweakable parameters. Plain-old-data so it can be copied between the
// UI thread and the simulation thread cheaply and compared with memcmp.
#include <cstdint>
#include <cmath>
#include <cstring>

namespace es {

constexpr int kMaxCyl = 16;

enum class Layout : int32_t { Inline = 0, V = 1, Boxer = 2 };
enum class FuelSystem : int32_t { EFI = 0, Carburetor = 1, DieselDI = 2, Mechanical = 3 };   // DieselDI: compression ignition, direct injection (Package 4);
                                                                                         // Mechanical: K / KE-Jetronic, Hilborn, Kugelfischer (E2, sim/MechInjection.h)
enum class Injection : int32_t { Port = 0, ThrottleBody = 1 };
// OpenStacks: every primary open to the air on its own (zoomies / race stacks) - no collector, no silencer
// TwinScroll (turbo): the cylinders in two groups by firing order - each pulse into its own scroll of the turbine
enum class HeaderType : int32_t { Log = 0, Collector = 1, TriY = 2, OpenStacks = 3, TwinScroll = 4 };
enum class Crossover : int32_t { TrueDual = 0, HPipe = 1, XPipe = 2, MergeY = 3 };
// Glasspack: a short straight-through can with thin packing; ReverseFlow: the OEM three-pass box; Valved: a chambered
// box with a bypass pipe behind a flap that opens with rpm / load (active exhaust)
enum class Muffler : int32_t { None = 0, StraightThrough = 1, Chambered = 2, Turbo = 3, Glasspack = 4, ReverseFlow = 5, Valved = 6 };
enum class Limiter : int32_t { IgnitionCut = 0, FuelCut = 1 };
enum class ListenerPos : int32_t { Tailpipe = 0, EngineBay = 1, Cabin = 2 };
enum class DynoMode : int32_t { Off = 0, Hold = 1, Sweep = 2, Step = 3 };
enum class Environment : int32_t { OpenRoad = 0, Garage = 1, DynoCell = 2, Tunnel = 3 };
enum class EngineType : int32_t { Piston = 0, Rotary = 1, TwoStroke = 2 };   // TwoStroke: Package 5
enum class Induction : int32_t { Natural = 0, Turbo = 1, Supercharger = 2 };
enum class Supercharger : int32_t { Roots = 0, TwinScrew = 1, Centrifugal = 2 };
enum class TransMode : int32_t { Manual = 0, ManualAutoClutch = 1, Automatic = 2 };
// how the engine is built (the engine view draws it; the simulation does not use these yet)
enum class CamLayout : int32_t { DOHC = 0, SOHC = 1, OHV = 2 };   // OHV: one cam in the block, pushrods and rockers
enum class CamDrive : int32_t { Belt = 0, Chain = 1, Gears = 2 };
enum class Cooling : int32_t { Liquid = 0, Air = 1 };              // Air: finned cylinders and heads
constexpr int kMaxGears = 8;

struct EngineParams {
    char name[48];

    // ---------------------------------------------------------- geometry / crank
    int32_t cylinders;
    Layout layout;
    float bankAngle;          // deg (V)
    float bore_mm, stroke_mm, rod_mm;
    float compression;        // CR
    float flywheel;           // kg m^2 (total rotating inertia)
    int32_t firingOrder[kMaxCyl];   // 0-based cylinder index in firing sequence
    int32_t evenFire;               // bool: phases derived from firing order
    float phase[kMaxCyl];           // deg 0..720, used when !evenFire
    int32_t bank[kMaxCyl];          // 0/1 - which exhaust bank a cylinder belongs to

    // ---------------------------------------------------------- valvetrain
    int32_t intakeValves, exhaustValves;
    float intakeValveDia_mm, exhaustValveDia_mm;
    float intakeDuration, exhaustDuration;     // crank deg
    float intakeLift_mm, exhaustLift_mm;
    float intakeCenterline;   // deg ATDC (overlap TDC)
    float exhaustCenterline;  // deg BTDC (overlap TDC)
    float intakeCamAdvance, exhaustCamAdvance; // deg (+ = earlier)
    float valveLash_mm;
    CamLayout camLayout;      // valvetrain / timing drive / cooling hardware: drawn by the engine view only (for now)
    CamDrive camDrive;
    Cooling cooling;
    // two-stage cam switching (VTEC-style): a second, high-rpm profile the ECU locks the rockers onto
    int32_t vtec;
    float vtecInDuration, vtecInLift_mm, vtecExDuration, vtecExLift_mm;
    // continuously variable intake cam phaser (VTC-style): the ECU advances the intake cam from its map
    int32_t vtc;
    float vtcRange;           // crank deg of phaser authority (advance from the base centerline)

    // ---------------------------------------------------------- ignition
    float baseAdvance;        // deg BTDC
    float mechAdvance;        // extra deg at mechAdvanceRpm
    float mechAdvanceRpm;
    float vacuumAdvance;      // extra deg at high vacuum (part load)
    float revLimit;
    float redline;            // tach red zone / shift light (0 = 300 rpm below the rev limit)
    float frictionMult;       // mechanical friction multiplier (1 = as built)
    Limiter limiter;

    // ---------------------------------------------------------- intake
    float throttleBore_mm;
    int32_t itb;              // individual throttle bodies
    float plenum_L;
    float runnerLen_mm, runnerDia_mm;
    float airFilter;          // 0 = open / no filter, 1 = restrictive

    // ---------------------------------------------------------- fuel
    FuelSystem fuelSystem;
    // EFI
    Injection injection;
    float injector_ccmin;
    float afrCruise, afrWot;
    int32_t veLearning;       // ECU adapts its VE table (tuned ECU)
    float injectionAngle;     // deg (end of injection, 0..720 from firing TDC)
    float idleTargetRpm;
    // carburetor
    int32_t carbBarrels;
    float venturi_mm;
    float mainJet;            // 1.0 = nominal (AFR ~12.8)
    float idleMixture;        // 1.0 = nominal
    float idleScrew;          // throttle crack %, 0..10
    float accelPump;          // 0..2
    float choke;              // 0..1
    // carburettor circuits and type (package E1, sim/Carburetor.h)
    int32_t carbType;         // CarbType
    float floatLevel_mm;      // fuel level below the main nozzle's spill point (the head the signal must lift)
    float airBleed;           // main-well air bleed / air corrector: 1 = compensated (flat), more = leaner at high flow
    float powerValve_kPa;     // power valve / power piston: opens below this manifold vacuum (0 = none)
    float powerEnrich;        // what the power circuit adds to the main circuit's fuel (0.12 = +12 %)
    float secondaryOpen;      // progressive / mechanical: pedal share where the secondaries start;
                              // vacuum: primary venturi depression (kPa) where the diaphragm starts to open them
    float cvDepression_kPa;   // CV: the piston's (about constant) depression - its weight + spring over its area
    float cvDamper_s;         // CV: the oil damper's delay of the piston's rise
    float needle;             // CV / slide: needle (clip position): mid-range mixture, x
    float slideCutaway;       // slide: cutaway (Mikuni number, mm of the slide's intake side): more = leaner 1/8-1/4
    int32_t carbHeat;         // hot-air intake / carburettor heat on
    // mechanical injection (package E2, fuelSystem Mechanical - sim/MechInjection.h)
    int32_t mechType;         // MechType: K-Jetronic, K-Jetronic Lambda, KE-Jetronic, Hilborn, Kugelfischer
    float mechMixture;        // mixture screw (K / KE: the CO screw on the plate lever; Kugelfischer: the full-load
                              // stop / rack adjust): 1 = nominal
    int32_t mechResidualLeak; // fault (K / KE): the accumulator / pump check valve leaks - no residual pressure after
                              // shut-off: the fuel in the lines boils on a hot soak (hard hot start)
    float mechPumpCc;         // Hilborn: pump displacement, cc per pump revolution (the pump turns at half crank speed; 0 = sized for the engine)
    float mechNozzle;         // Hilborn: nozzle size (Hilborn number, 0 = sized for the engine)
    float mechPill_in;        // Hilborn: main bypass pill (in; 0 = jetted for the engine)
    float mechLeanOutRpm;     // Hilborn: high-speed lean-out valve starts to open at this rpm (0 = none fitted)
    // fuel (Package 1): what the tank is filled with, and the ethanol (flex fuel) sensor in the fuel line
    int32_t fuelType;         // FuelType (sim/Fuel.h)
    int32_t flexSensor;       // flex fuel sensor fitted: the ECU reads the alcohol content of the fuel
    // crankcase ventilation and evaporative emissions (S7, sim/Breathing.h)
    float ringWear;           // piston ring wear: 0 new, 1 worn (twice the blow-by), 2 broken / stuck ring (< 0: sealed - test rigs)
    int32_t pcvType;          // PcvType: road draft tube / PCV valve into the manifold / breather into the intake
    int32_t pcvFault;         // PcvFault: PCV valve stuck open, cracked PCV hose (vacuum leak), blocked breather
    float canister_L;         // EVAP charcoal canister volume (0 = no evaporative system)
    int32_t evapFault;        // EvapFault: purge valve stuck open / shut
    // diesel (Package 4, fuelSystem DieselDI): fuel injected straight into the cylinder near TDC, lit by the
    // compressed air after an ignition delay; no throttle (the load is the amount of fuel)
    float dieselInjRate;      // mg per ms one injector delivers at its rail pressure (sets the injection duration)
    float dieselMaxFuel;      // mg per stroke at full pedal (the driver's demand map; the smoke limiter can cut it)
    float soiBase;            // deg BTDC start of injection at idle (static timing)
    float soiAdvance;         // deg added by rated speed (speed advance, like a mechanical pump's timing device)
    int32_t glowPlugs;        // 0 none, 1 metal sheathed-element, 2 ceramic (heat-up: CombustionNoise.h / Engine)
    float egrValveDia_mm;     // exhaust gas recirculation valve (exhaust manifold -> intake), 0 = none (Package 4b)
    int32_t egrCooler;        // 0 = none (the gas arrives at the exhaust temperature), 1 = water-cooled EGR cooler (D4)
    float egrCoolerEff;       // its thermal effectiveness: T_out = T_in - eff (T_in - T_coolant)
    // injection hardware (D2): 0 = cam-driven pump / unit injector - the fuel goes in at the constant rate
    // dieselInjRate; 1 = common rail - the rate follows the rail pressure through the nozzle holes (orifice flow),
    // with the needle's opening / closing ramps; pilots, main and post injections (D1) need it
    int32_t dieselInjSystem;
    float railMaxBar;         // common rail: highest rail pressure
    int32_t nozzleHoles;      // injector nozzle holes
    float nozzleHoleDia_mm;

    // ---------------------------------------------------------- exhaust sensors (Package 2)
    int32_t emapSensor;       // exhaust manifold pressure sensor (turbo: before the turbine)
    int32_t widebandPos;      // 0 = collector (before a turbine), 1 = downpipe (after the turbine)
    int32_t knockSensors;     // knock sensors on the block (S3): -1 auto (one per bank / per half of a long inline), 0-2
    int32_t knockScopeCyl;    // the cylinder the knock scope shows (UI; 0-based)
    int32_t egtPerCyl;        // a thermocouple in every primary (per-cylinder EGT)
    int32_t egtPostTurbo;     // second thermocouple after the turbine

    // ---------------------------------------------------------- exhaust
    HeaderType header;
    float primaryLen_mm[kMaxCyl];
    float primaryDia_mm;
    float secondaryLen_mm;    // tri-Y / 4-2-1
    float collectorLen_mm, collectorDia_mm;
    Crossover crossover;
    float pipeDia_mm;
    float midpipeLen_mm;
    int32_t cat;              // 0 none, 1 ceramic (OEM), 2 high-flow metallic
    int32_t resonator;        // 0 none, 1 inline chamber, 2 Helmholtz side branch (tuned: resonatorHz)
    Muffler muffler;
    float tailpipeLen_mm;
    float resonatorHz;        // Helmholtz resonator tuning, Hz (0 = auto: firing frequency at 2000 rpm - cruise drone)
    int32_t mufflerExtTubes;  // chambered muffler: extended inlet / outlet tubes (L/2, L/4) inside each chamber
    int32_t exhaustSplit;     // 1: every pipe splits into two before its muffler - two silencers, two tips (dual / quad exit)
    int32_t exhaustValveMode; // valved muffler: 0 auto (opens above exhaustValveRpm or under load), 1 always open, 2 always shut
    float exhaustValveRpm;
    int32_t wgScreamer;       // turbo: the wastegate vents to the air through its own short pipe (a screamer pipe)

    // ---------------------------------------------------------- driver controls
    float throttle;           // 0..1 pedal
    int32_t ignition;         // key on
    int32_t starter;          // cranking
    float ambientTemp_C;
    float baro_kPa;           // ambient (barometric) pressure, from the altitude; 0 = sea level
    float humidity_pct;       // ambient relative humidity (carburettor icing)

    // ---------------------------------------------------------- audio
    ListenerPos listener;
    float volume;             // 0..2
    int32_t oversample;       // 1..4  (sim rate = 48k * oversample)

    // ---------------------------------------------------------- dyno
    DynoMode dynoMode;
    float dynoHoldRpm;
    float sweepStartRpm, sweepEndRpm, sweepRate; // rpm/s
    int32_t sweepRequest;     // incremented by UI to start a sweep (sweep or step test)
    float stepRpm;            // step test: rpm between the held points
    float stepHold_s;         // step test: averaging time at each point (after it has settled)
    float coolingFan_kmh;     // dyno cell fan: air speed blown at the radiator / intercooler when not driving

    // ---------------------------------------------------------- rotary (Wankel)
    // In rotary mode `cylinders` is the number of rotors (1..4). Every rotor has 3 chambers
    // (faces); a chamber's 4-stroke cycle takes 1080 deg of eccentric shaft rotation.
    EngineType engineType;
    float rotorRadius_mm;     // generating radius R
    float eccentricity_mm;    // e
    float rotorWidth_mm;      // housing width B
    float rIntakeOpen;        // shaft deg ATDC (negative = BTDC -> overlap)
    float rIntakeClose;       // shaft deg ABDC
    float rIntakeArea_cm2;    // intake port area per rotor
    float rExhaustOpen;       // shaft deg BBDC
    float rExhaustClose;      // shaft deg ATDC
    float rExhaustArea_cm2;   // exhaust port area per rotor
    float apexLeak;           // 0 = perfect apex seals, 1 = worn out

    // ---------------------------------------------------------- two-stroke (Package 5)
    // Crankcase scavenged, loop scavenged: the piston uncovers the exhaust and transfer ports in the cylinder wall;
    // the charge comes in through a reed valve into the crankcase, which the underside of the piston pumps up into
    // the cylinder through the transfer ports. One working cycle per crank revolution; no valvetrain.
    float tsExhaustOpen;      // deg ATDC the piston crown uncovers the exhaust port (it closes as far before TDC)
    float tsTransferOpen;     // deg ATDC ... the transfer ports
    float tsExhaustWidth;     // exhaust port width (all its openings), share of the bore
    float tsTransferWidth;    // transfer ports, total width, share of the bore
    float tsCrankcaseCR;      // primary (crankcase) compression ratio: crankcase volume with the piston at TDC / at BDC
    float tsReedArea_cm2;     // reed valve flow area with the petals fully open
    int32_t tsScavenge;       // scavenging: which of Blair's measured cylinders (kScavCylinders, sim/Scavenge.h)
    int32_t tsPipe;           // exhaust: 0 = the ordinary header / pipes, 1 = an expansion chamber (tuned pipe) per cylinder
    float tsPipeRpm;          // ... the speed the expansion chamber is tuned for (sets its length)
    float tsPipeClass;        // ... its design (Blair): 0 = broad enduro pipe, 0.5 = motocross, 1 = road racing
    float tsBurnDeg;          // combustion: burn period (Vibe, deg) - the combustion chamber's (squish) speed
    float tsTransferLen;      // transfer passages: length of the gas column, share of the stroke (its inertia)
    // power valve (exhaust timing control valve, Blair sec. 5.2.2): lowers the exhaust port's top edge at low speed
    int32_t tsPowerValve;     // 0 none, 1 fitted (worked by a servo from engine speed)
    float tsPvLowOpen;        // deg ATDC the exhaust opens with the valve fully lowered (later than tsExhaustOpen)
    float tsPvRpmLow, tsPvRpmHigh;   // the valve starts to lift / is fully lifted
    // inlet: how the charge gets into the crankcase
    int32_t tsInlet;          // 0 reed valve, 1 piston port (the skirt uncovers it), 2 disc (rotary) valve on the crank
    float tsInletOpen;        // piston port: deg BTDC the skirt opens it (closes as far ATDC); disc: deg BTDC it opens
    float tsInletClose;       // disc valve: deg ATDC it closes
    float tsInletArea_cm2;    // piston port / disc valve: the port's full area
    // lubrication: premix oil in the fuel (fuel : oil by volume, e.g. 40 = 40:1); 0 = an oil pump (none in the fuel)
    float tsOilRatio;
    // combustion chamber: squish band (Blair sec. 4.5) - the burn period can follow from it
    int32_t tsBurnFromSquish; // 1: burn period from the squish velocity instead of tsBurnDeg
    float tsSquishArea;       // squish area ratio: share of the bore area under the squish band
    float tsSquishClear_mm;   // squish clearance, piston crown to head at TDC
    // expansion chamber with measured dimensions instead of Blair's empirical design
    int32_t tsPipeCustom;
    float tsPipeLen_mm[7];    // L1..L7 (Blair Fig. 5.7): first pipe, three diffuser cones, belly, rear cone, tail pipe
    float tsPipeDia_mm[7];    // d at the end of each: d1 (first pipe), d2, d3, d4 (belly), d5 (belly end), d6, d7

    // ---------------------------------------------------------- forced induction
    Induction induction;
    Supercharger scType;
    float compFlow_gs;        // compressor choke flow at max wheel speed (g/s)  -> compressor size
    int32_t turboCount;       // 1 or 2 turbochargers (compFlow_gs, turbineAR, turboInertia: each one's)
    int32_t twinMode;         // two: 0 parallel (a V / boxer: one per bank; an inline: front and rear cylinders),
                              //      1 sequential (one manifold; the second joins above seqRpm under load)
    float seqRpm;             // sequential: the speed the second turbo comes in
    float turbineAR;          // turbine housing A/R (0.3 small/fast .. 1.4 big/laggy)
    float turboInertia;       // rotating assembly inertia (kg cm^2)
    float wastegateBar;       // boost target (bar gauge)
    // variable geometry turbine (Package 4b): guide vanes instead of a wastegate - closed = small flow area (fast
    // spool, high back pressure), open = full area; the ECU positions them for its boost target
    int32_t vgt;
    float vgtMinArea;         // flow area with the vanes closed, share of the open area
    int32_t intercooler;
    float icEfficiency;       // 0..1
    float chargeVolume_L;     // compressor -> throttle piping + intercooler volume
    int32_t bov;              // blow-off valve (else: compressor surge flutter)
    int32_t bovType;          // ... 0 vents to the air (loud), 1 recirculates into the compressor inlet (quiet)
    float bovSpringBar;       // ... pressure across the piston (charge over manifold) that cracks it open
    int32_t compBlades;       // compressor wheel blades at the exducer (full + splitter): blade-pass frequency
    int32_t antiLag;          // retard + throttle crack on lift-off to keep the turbo spooled
    float boostRetard;        // ignition retard per bar of boost (deg)
    float afrBoost;           // ECU target AFR at 1 bar boost
    float scDisplacement_L;   // positive displacement blower: litres per blower revolution
    float scRatio;            // blower : crank drive ratio (centrifugal: impeller : crank)
    int32_t scBypass;         // PD blower bypass valve at part throttle
    TurboMaps turbo;          // compressor / turbine maps (Phase 6); used when turbo.useMaps is set

    // ---------------------------------------------------------- vehicle / drivetrain
    int32_t vehicle;          // driving mode: the car is the load (dyno disabled)
    TransMode transMode;
    int32_t gears;            // number of forward gears
    float gearRatio[kMaxGears];
    float finalDrive;
    float mass_kg;
    float cdA;                // drag coefficient x frontal area (m^2)
    float crr;                // rolling resistance coefficient
    float tireRadius_mm;
    float grip;               // tyre friction coefficient
    float driveFrac;          // share of the car's weight on the driven wheels
    float clutchTorque;       // clutch capacity (N m)
    float drivelineEff;
    float grade_pct;          // road slope (+ uphill)
    // driver inputs for the car
    int32_t gear;             // manual: selected gear (0 = neutral); automatic: 0 = N, 1 = D
    float clutchPedal;        // 0 = released (engaged) .. 1 = pressed (disengaged)
    float brake;              // 0..1

    // ---------------------------------------------------------- motorsport hardware and switches (Phase 5)
    int32_t nitrous;          // nitrous system fitted
    float n2oShotHp;          // jetted for this many hp (sets the N2O flow)
    int32_t n2oWet;           // 1 = wet kit (its own fuel solenoid adds the fuel), 0 = dry (the ECU adds the fuel)
    float n2oBottleKg;        // bottle size
    int32_t n2oRefill;        // incremented by the UI: refill the bottle
    // driver switches - the ECU reads them as digital inputs (the clutch switch comes from clutchPedal)
    int32_t n2oArm;           // nitrous arming switch
    int32_t transbrake;       // transbrake button held (automatic / auto-clutch gearbox: holds the car)
    int32_t rollingAlsButton; // rolling anti-lag button held

    // ---------------------------------------------------------- auxiliary hardware and switches (S4, sim/Auxiliary.h)
    float altAmps;            // alternator rating (A at 14 V; about half of it at idle)
    float fanW;               // radiator fan(s) electrical power at full speed (0 = the size's default)
    int32_t acFitted;         // A/C compressor on the belt
    int32_t acSwitch;         // A/C switched on in the cabin (the ECU's A/C request input)
    int32_t wmiFitted;        // water / methanol injection kit
    float wmiTankL, wmiMethPct, wmiNozzleCcMin, wmiPumpBar;   // tank, methanol share by volume, nozzle at the pump pressure
    int32_t wmiRefill;        // incremented by the UI: fill the WMI tank
    int32_t icSprayFitted;    // water spray on the intercooler core
    float icSprayTankL, icSprayLmin;   // tank, nozzles' flow
    int32_t icSprayButton;    // manual spray button held
    int32_t icSprayRefill;    // incremented by the UI: fill the spray tank
    int32_t pitButton;        // pit lane speed limiter switch

    // ---------------------------------------------------------- exhaust tone / acoustics
    float exhaustRasp;        // turbulent jet noise at the tailpipe (0 = off, 1 = physical estimate)
    float exhaustPunch;       // low-frequency "body" (gas pulse pressure) mixed into the radiated sound
    float exhaustSteep;       // finite-amplitude wave steepening in the pipes (0 = linear acoustics, 1 = physical)
    int soundStyle;           // 0 = smooth (engine-sim style: pulse pressure, band-limited, IR), 1 = raw (original monopole only)
    float pressureMix;        // smooth style: share of the pulse-pressure signal vs the radiated dU/dt (0..1)
    float smoothHz;           // smooth style: 4th-order low-pass on the simulated exhaust signal (Hz)
    Environment environment;  // acoustic space around the car
    float reverbMix;          // 0..1
    int32_t irChoice;         // exhaust impulse response (see audio/ImpulseResponses.h)
    float irMix;              // 0 = dry simulated sound, 1 = fully convolved
    float imperfection;       // per-cylinder manufacturing spread + cycle-to-cycle jitter (0..2)

    // ---------------------------------------------------------- hardware components
    ComponentSet comp;

    // ---------------------------------------------------------- ECU / sensors / simulation
    float ecuRateHz;          // ECU control loop frequency (sensors sampled at this rate)
    int32_t coldStart;        // 1 = engine starts at ambient temperature, 0 = warm (88 C)
    // refuelling (bench): incremented by the UI - adds refuelLitres of refuelType to what is in the tank
    int32_t refuelRequest;
    int32_t refuelType;
    float refuelLitres;
    int32_t drainRequest;     // incremented by the UI: drains the tank completely (the engine then runs out of fuel)
    // bench state (S7), applied when the request counter changes (and when the engine is built): fuel dissolved in
    // the engine oil (% by mass), charcoal canister load (% of its working capacity)
    int32_t oilFuelRequest;
    float oilFuel_pct;
    int32_t canisterRequest;
    float canisterLoad_pct;
    SensorConfig sensors[kSensorCount];

    // ---------------------------------------------------------- ECU calibration (maps, curves, settings)
    Calibration cal;
};

// fill p.cal with a base calibration derived from the engine (generic VE guess, lambda / ignition
// from the AFR and distributor-curve settings, enrichment curves, injector data)
void generateCalibration(EngineParams& p);
// Kugelfischer (E2): grind the 3D cam from the alpha-N VE map (the factory matched it on the dyno) - full load at the
// engine's WOT mixture, part load at its cruise mixture (unless the cam table is locked)
void mechCamFromVe(const EngineParams& p, Calibration& c);

// imperfection actually used by the physics (the raw sound style is the original, perfectly even engine)
inline double effImperfection(const EngineParams& p) {
    return p.soundStyle == 1 ? 0.0 : std::min(3.0, std::max(0.0, (double)p.imperfection));
}

// the starter is released once the engine runs by itself above this speed (like a driver holding
// the key until the engine has really caught, not at the first cough)
// (cold: the fast-idle target is higher, so the engine has to be spinning faster before it is on its own)
inline double starterReleaseRpm(const EngineParams& p, double coolantC = 88.0) {
    double cold = 1.0 - std::min(1.0, std::max(0.0, (coolantC - 15.0) / 60.0));
    return std::max(600.0, 0.75 * ((double)p.idleTargetRpm + 300.0 * cold));
}

inline bool isBoosted(const EngineParams& p) { return p.induction != Induction::Natural; }
// redline (tach red zone / shift light): set, or 300 rpm below the rev limiter
inline float redlineRpm(const EngineParams& p) { return p.redline > 500.0f ? p.redline : p.revLimit - 300.0f; }
// mechanical friction multiplier (1 = the friction model as built)
inline double frictionScale(const EngineParams& p) { return p.frictionMult > 0.05f ? p.frictionMult : 1.0; }
// ambient pressure in Pa (sea level when unset)
inline double ambientPressurePa(const EngineParams& p) { return p.baro_kPa > 30.0f ? p.baro_kPa * 1000.0 : 101325.0; }
// standard atmosphere: pressure (kPa) at an altitude (m) and back
inline double baroAtAltitude(double m) { return 101.325 * std::pow(std::max(0.0, 1.0 - 2.25577e-5 * m), 5.25588); }
inline double altitudeOfBaro(double kPa) { return (1.0 - std::pow(std::max(1.0, kPa) / 101.325, 1.0 / 5.25588)) / 2.25577e-5; }

// Nitrous oxide is modelled as extra intake charge: 1 kg of N2O carries the oxygen of 1.57 kg of air and
// releases its decomposition heat on top, so it is fed to the ports as this much air-equivalent mass (and
// burns with the matching fuel). The flow per jetted hp follows from ~2.3 MJ of brake work per kg of N2O.
constexpr double kN2oAirEquiv = 2.2;
constexpr double kN2oKgsPerHp = 3.2e-4;
inline double n2oFullFlowKgs(const EngineParams& p) { return std::max(0.0f, p.n2oShotHp) * kN2oKgsPerHp; }

inline bool isRotary(const EngineParams& p) { return p.engineType == EngineType::Rotary; }
inline bool isDiesel(const EngineParams& p) { return p.fuelSystem == FuelSystem::DieselDI; }
inline bool isTwoStroke(const EngineParams& p) { return p.engineType == EngineType::TwoStroke; }
// length of one working cycle of a chamber in crank / eccentric-shaft degrees
inline double cycleDeg(const EngineParams& p) { return isRotary(p) ? 1080.0 : isTwoStroke(p) ? 360.0 : 720.0; }
// shaft revolutions between two firings of the same cylinder / rotor (four-stroke 2; a rotor and a two-stroke 1)
inline double revsPerFiring(const EngineParams& p) { return isRotary(p) || isTwoStroke(p) ? 1.0 : 2.0; }
// rated displacement in litres (rotary: Mazda convention = one face per rotor)
inline double ratedDisplacementL(const EngineParams& p) {
    if (isRotary(p)) return p.cylinders * 5.196152 * p.rotorRadius_mm * p.eccentricity_mm * p.rotorWidth_mm * 1e-6;
    return p.cylinders * 3.14159265 * 0.25 * p.bore_mm * p.bore_mm * p.stroke_mm * 1e-6;
}
// litres swept per two shaft revolutions (what a 4-stroke of that size would breathe)
inline double equivalentDisplacementL(const EngineParams& p) { return ratedDisplacementL(p) * (2.0 / revsPerFiring(p)); }

// Fields whose change requires rebuilding the engine object (with an audio crossfade).
struct StructuralKey {
    int32_t cylinders; Layout layout; int32_t bank[kMaxCyl];
    int32_t itb; FuelSystem fuelSystem; Injection injection; int32_t carbBarrels;
    HeaderType header; Crossover crossover; int32_t cat, resonator; Muffler muffler; float resonatorHz; int32_t mufflerExtTubes;
    int32_t exhaustSplit, wgScreamer, turboCount, twinMode;
    int32_t oversample;
    int32_t evenFire; int32_t firingOrder[kMaxCyl]; // affects tri-Y pairing
    EngineType engineType;
    Induction induction; Supercharger scType;
    int32_t tsPipe; float tsPipeRpm;   // (the expansion chamber's geometry is built with the exhaust:
    float tsPipeGeo[5];                //  its design and what it is proportioned from - the exhaust port and the stroke)
    int32_t tsPipeCustom; float tsPipeDim[14];   // (or its measured dimensions)

    static StructuralKey of(const EngineParams& p) {
        StructuralKey k;
        std::memset(&k, 0, sizeof(k));
        k.cylinders = p.cylinders; k.layout = p.layout;
        for (int i = 0; i < kMaxCyl; ++i) { k.bank[i] = p.bank[i]; k.firingOrder[i] = p.firingOrder[i]; }
        k.itb = p.itb; k.fuelSystem = p.fuelSystem; k.injection = p.injection; k.carbBarrels = p.carbBarrels;
        k.header = p.header; k.crossover = p.crossover; k.cat = p.cat; k.resonator = p.resonator;
        k.muffler = p.muffler; k.oversample = p.oversample; k.evenFire = p.evenFire;
        k.resonatorHz = p.resonatorHz; k.mufflerExtTubes = p.mufflerExtTubes; k.exhaustSplit = p.exhaustSplit;
        k.wgScreamer = p.induction == Induction::Turbo ? p.wgScreamer : 0;
        k.turboCount = p.induction == Induction::Turbo ? p.turboCount : 1; k.twinMode = k.turboCount > 1 ? p.twinMode : 0;
        k.engineType = p.engineType;
        k.induction = p.induction; k.scType = p.scType;
        k.tsPipe = isTwoStroke(p) ? p.tsPipe : 0; k.tsPipeRpm = isTwoStroke(p) && p.tsPipe ? p.tsPipeRpm : 0.0f;
        if (isTwoStroke(p) && p.tsPipe) {
            k.tsPipeGeo[0] = p.tsPipeClass; k.tsPipeGeo[1] = p.tsExhaustOpen; k.tsPipeGeo[2] = p.tsExhaustWidth;
            k.tsPipeGeo[3] = p.bore_mm; k.tsPipeGeo[4] = p.stroke_mm;
            k.tsPipeCustom = p.tsPipeCustom;
            if (p.tsPipeCustom) for (int j = 0; j < 7; ++j) { k.tsPipeDim[j] = p.tsPipeLen_mm[j]; k.tsPipeDim[7 + j] = p.tsPipeDia_mm[j]; }
        }
        return k;
    }
    bool operator==(const StructuralKey& o) const { return std::memcmp(this, &o, sizeof(*this)) == 0; }
    bool operator!=(const StructuralKey& o) const { return !(*this == o); }
};

// firing phase (deg, 0..720) for each cylinder
void computePhases(const EngineParams& p, float out[kMaxCyl]);
// checks firing order is a permutation and phases are distinct; returns message or nullptr
const char* validateFiring(const EngineParams& p);

int presetCount();
const char* presetName(int i);
EngineParams makePreset(int i);
// re-derive dependent defaults when the user changes cylinder count / layout
void applyLayoutDefaults(EngineParams& p);
// rotary port timing presets: 0 stock side, 1 street, 2 bridge, 3 peripheral
void applyRotaryPorting(EngineParams& p, int style);
const char* rotaryPortingName(int style);
// sensible forced-induction defaults sized to the engine
void applyInductionDefaults(EngineParams& p, Induction ind, Supercharger sc = Supercharger::Roots);
// one turbo or two: each of two sized for its half of the engine (compressor 0.55x, wheel inertia 0.45x one big turbo's;
// a sequential pair 0.70x / 0.63x - its first turbo carries the engine alone up to the change-over)
void applyTurboCount(EngineParams& p, int count);
void applyTwinMode(EngineParams& p, int mode);
// size a plausible car (or motorcycle) and gearbox to the engine
void applyVehicleDefaults(EngineParams& p);

// ---- the preset list, grouped for the picker
int presetGroupCount();
const char* presetGroupName(int g);
int presetGroup(int presetIdx);

// ---- an engine from scratch (New engine): a handful of top-level choices; everything else is sized from them by
//      rules of thumb (Presets.cpp, buildEngine) and finished like a preset (vehicle, components, base calibration)
enum class BuildKind : int32_t { Petrol = 0, Diesel = 1, TwoStroke = 2, Rotary = 3 };
struct EngineRecipe {
    BuildKind kind = BuildKind::Petrol;
    Layout layout = Layout::Inline;
    int cylinders = 4;              // rotors for a rotary
    float displacement_L = 2.0f;    // rated (a rotary: rotors x chamber displacement)
    float boreStroke = 1.0f;        // bore / stroke (not a rotary)
    int valves = 4;                 // per cylinder: 2 or 4 (four-strokes)
    CamLayout cam = CamLayout::DOHC;
    CamDrive drive = CamDrive::Chain;
    int fuel = 0;                   // petrol: 0 port EFI, 1 ITB, 2 carburettor | two-stroke: 0 carburettor, 1 EFI
    int aspiration = 0;             // 0 natural, 1 turbo, 2 Roots, 3 twin-screw, 4 centrifugal (diesel: 0 / 1)
    int character = 0;              // 0 street, 1 sport, 2 race | rotary: the porting, 0 stock .. 3 peripheral
    Cooling cooling = Cooling::Liquid;
    char name[48] = "";
};
// a sensible starting recipe for a kind of engine
EngineRecipe defaultRecipe(BuildKind k);
// cylinder counts the kind / layout can be built with (returns how many, written to out)
int recipeCylinderChoices(BuildKind k, Layout l, int* out, int maxOut);
// the displacement range (L, total) for the kind and cylinder count
void recipeDisplacementRange(BuildKind k, int cylinders, float& lo, float& hi);
// the name an engine from this recipe gets when none is typed ("I4 2.0 turbo", "2-rotor 1.3 bridge port"...)
void recipeAutoName(const EngineRecipe& r, char* out, int outSize);
// whether a choice works with the rest of the recipe (what: 0 the rotary porting, 1 the fuel system); recipeLimit swaps
// the ones that do not for the nearest that does (buildEngine applies it)
bool recipeAllowed(const EngineRecipe& r, int what, int value);
void recipeLimit(EngineRecipe& r);
EngineParams buildEngine(const EngineRecipe& r);

} // namespace es
