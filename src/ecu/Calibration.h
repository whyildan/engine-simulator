#pragma once
// ECU calibration: editable maps (2D tables over rpm x load) and curves (1D), plus scalar settings.
// Plain data (POD) so it can travel inside EngineParams to the simulation thread.
#include <cstdint>

namespace es {

constexpr int kTabMax = 16;      // max breakpoints per table axis
constexpr int kCurveMax = 10;    // max breakpoints of a 1D curve
constexpr int kCalMaxCyl = 16;

struct Table2D {
    int32_t nx, ny;              // columns (x = rpm), rows (y = load)
    float x[kTabMax], y[kTabMax];
    float v[kTabMax][kTabMax];   // v[row = y][col = x]
    int32_t locked;              // locked: no edits, no auto-tune
};

struct Curve1D {
    int32_t n;
    float x[kCurveMax];
    float v[kCurveMax];
    int32_t locked;
};

enum class LoadMode : int32_t { SpeedDensity = 0, AlphaN = 1, Maf = 2, Hybrid = 3 };

// trigger wheels (Phase 7): crank teeth with missing-tooth gaps; the ECU syncs on a gap (or on the cam tooth)
enum TriggerPattern : int { kTrig60_2, kTrig36_1, kTrig36_2_2_2, kTrig24_1, kTrig12_1, kTrig4Cam, kTrigCount };
struct TriggerInfo { const char* name; int teeth; int gaps; bool camRef; };   // camRef: sync only from the cam tooth
const TriggerInfo& triggerInfo(int pattern);
const char* triggerNames();     // ImGui combo list
// injection timing: sequential (each port at its own angle), semi-sequential (each port twice per cycle, half the
// fuel each), batch (all injectors together twice per cycle at one crank angle)
enum InjMode : int { kInjSequential, kInjSemiSequential, kInjBatch, kInjModeCount };
const char* injModeNames();
// which part of the pulse the injection timing table places at its angle
enum InjTimingRef : int { kInjRefStart, kInjRefCentre, kInjRefEnd, kInjRefCount };
const char* injTimingRefNames();
// charge temperature in the fuel equation: IAT + a fixed offset, or estimated (IAT / ECT blend by air flow)
enum ChargeTempMode : int { kChargeFixed, kChargeEstimate, kChargeModeCount };
const char* chargeTempModeNames();

// engine protection (Phase 3): one rule per monitored condition
enum ProtId : int { kProtOverRev, kProtOverboost, kProtCoolant, kProtOilTemp, kProtOilPress, kProtFuelPress, kProtLean,
                    kProtKnock, kProtEgt, kProtSensor, kProtBackpressure, kProtWmi, kProtCount };
enum ProtAction : int { kActWarn, kActRetard, kActBoostReduce, kActThrottleLimit, kActFuelLimit, kActLimp, kActShutdown, kActCount };
struct ProtRule {
    int32_t enabled;
    float warn, limit;   // thresholds in the condition's unit (high or low depending on the condition)
    float delay;         // s beyond the limit before the action engages
    float recover;       // hysteresis: the value must come back this far past the limit to clear
    int32_t action;      // ProtAction
};

struct Calibration {
    LoadMode loadMode;
    float hybridTpsLo, hybridTpsHi;  // hybrid: speed density below lo, alpha-N above hi (TPS %)
    Table2D veMap;       // VE % over rpm x MAP (kPa)      - speed density / hybrid
    Table2D veTps;       // VE % over rpm x TPS (%)        - alpha-N / hybrid
    Table2D lambda;      // target lambda over rpm x MAP
    Table2D ignition;    // spark advance deg BTDC over rpm x MAP
    float powerTpsLo, powerTpsHi;  // power enrichment: blend to powerLambda as the throttle opens (TPS %)
    float powerLambda;
    float crankAdvance;  // spark advance while cranking
    Curve1D crankAfr;    // cranking target AFR over coolant C
    Curve1D warmup;      // warm-up enrichment % over coolant C
    float afterStartAfr; // richest target right after start, fading out over afterStartTime
    float afterStartTime;
    Curve1D accel;       // acceleration enrichment % over throttle opening rate (%/s)
    float accelDecay;    // s
    float accelColdMult; // extra multiplier on a stone-cold engine
    float dfcoExitEnrich; // % extra fuel when injection resumes after decel fuel cut (re-wets the ports)
    float dfcoExitDecay;  // s
    int32_t asyncTipIn;   // extra (asynchronous) injection when the load jumps after a port was already fuelled
    Curve1D iatFuel;     // fuel correction % over intake air C
    Curve1D iatSpark;    // spark correction deg over intake air C
    Curve1D ectSpark;    // spark correction deg over coolant C
    Curve1D deadTime;    // injector dead time ms over battery V
    float injFlow;       // injector flow the ECU assumes (cc/min at 3 bar)
    float cylFuel[kCalMaxCyl];   // per-cylinder fuel trim %
    float cylSpark[kCalMaxCyl];  // per-cylinder spark trim deg
    int32_t autoTune;    // learn the active VE table from the wideband
    int32_t closedLoop;  // short-term fuel trim on the wideband at part load

    // ---- fuel model and injector characterisation (S1 / S2, as standalone ECUs - Link G4X, Haltech - have them).
    //      The charge temperature goes into the air density of the fuel equation: the IAT plus a fixed offset, or the
    //      IAT / ECT blend by air flow (the air picks up heat from the runner and port walls - most at low flow)
    int32_t chargeTempMode;   // ChargeTempMode
    float chargeTempOffset;   // K added to the IAT (fixed-offset mode)
    Curve1D chargeBias;       // % of the way from IAT to ECT, over engine air flow g/s (estimate mode)
    Curve1D fuelTempFuel;     // fuel correction % over fuel temperature C (warm fuel is less dense)
    Curve1D deadPress;        // dead time added (ms) over the pressure across the injector, bar
    Curve1D shortPulse;       // short pulse adder ms over the effective pulse (ms) - the injector's non-linear range
    Table2D injTiming;        // injection angle deg (0..cycle from firing TDC) over rpm x MAP
    int32_t injTimingRef;     // InjTimingRef: the angle marks the start, the centre or the end of the pulse

    // ---- cam control (changes the air the engine breathes, so it sits before the trim / control settings
    //      that the base map cache ignores)
    float vtecRpm, vtecHyst;   // high cam above vtecRpm, back to the low cam below vtecRpm - hyst
    float vtecMinMap;          // kPa: only under load (part throttle cruising stays on the low cam)
    float vtecMinEct;          // C
    Table2D vtcMap;            // intake cam advance deg over rpm x MAP

    // ---- closed-loop lambda (STFT / LTFT)
    float stftGain;      // per s (fraction of the lambda error integrated per second)
    float stftLimit;     // +- %
    int32_t ltftLearn;   // move the short-term trim into the long-term table
    float ltftRate;      // fraction of the STFT moved into the LTFT cell per second
    float ltftLimit;     // +- %
    float clMinEct;      // C: closed loop / learning only above this coolant temperature
    float clDelay;       // s after start / a transient before closed loop resumes
    float clMaxMap;      // kPa: above this the engine runs open loop (power)
    Table2D ltft;        // learned long-term trim % over rpm x MAP

    // ---- knock control
    int32_t knockControl;
    float knockThreshold;   // knock sensor index that counts as a knock event
    float knockRetardStep;  // deg per knock event (per cylinder, via the crank-angle window)
    float knockMaxRetard;   // deg
    float knockRecover;     // deg per second back towards the map
    float knockMinRpm;

    // ---- idle / throttle / limiter
    Curve1D idleTarget;  // rpm over coolant C
    float idleKp, idleKi, idleKd;          // idle valve PID (fraction per rpm of error / rpm s / rpm per s)
    float idleSparkGain, idleSparkMin, idleSparkMax;   // idle spark control deg per rpm of error, limits
    Curve1D dbwMap;      // drive-by-wire: throttle % over pedal %
    float softLimitBand; // rpm below the hard limiter where the soft limiter starts (0 = off)
    float softLimitRetard;  // deg of retard at the hard limit
    float softLimitCut;     // fraction of sparks cut at the hard limit (0..1)

    // ---- boost control (turbo)
    int32_t boostControl;   // 0: wastegate spring only, 1: ECU closed loop on a solenoid
    Table2D boostTarget;    // bar gauge over rpm x TPS
    Curve1D boostGear;      // % of the target over gear (0 = neutral)
    float boostKp, boostKi, boostKd;   // duty per bar of error / bar s / bar per s
    float wgDutyMax;        // 0..1
    float overboostMargin;  // bar above target ...
    float overboostTime;    // ... for this long -> fuel cut until back at target
    float boostCutBar;      // bar gauge: instant fuel cut above this

    // ---- protection
    ProtRule prot[kProtCount];
    float limpThrottle;     // % max throttle in limp mode / throttle limitation
    float limpRpm;          // rpm cap in limp mode / fuel limitation
    float protRetard;       // deg of retard for the retard action / limp mode

    // ---- motorsport (Phase 5)
    // launch control (2-step) and the clutch-in limiters while moving (3-step / flat shift)
    int32_t launchControl;
    float launchRpm;        // 2-step: rpm held at standstill with the clutch in (or the transbrake on)
    float launchTiming;     // deg BTDC while a launch / 3-step limit is armed (turbo: retarded timing builds boost)
    float launchMinTps;     // % throttle that arms the limiters
    float launchMaxSpeed;   // km/h: below = standing (2-step), above = moving (3-step / flat shift)
    float launchCutBand;    // rpm: the cut ramps from 0 to 100 % across +-band around the limit
    int32_t launchCutMode;  // 0 spark cut (unburned fuel bangs in the exhaust), 1 fuel cut
    float launchEnrich;     // % extra fuel while a launch limit is holding
    int32_t clutchMovingMode;   // clutch in while moving: 0 off, 1 3-step (fixed rpm), 2 flat shift (hold the clutch-in rpm)
    float threeStepRpm;
    float flatShiftMargin;  // rpm above the clutch-in rpm
    float flatShiftRetard;  // deg
    int32_t shiftCut;       // spark cut on the gear-change signal (sequential / auto-clutch / automatic gearbox)
    float shiftCutTime;     // s
    float shiftCutMinTps;   // %
    // anti-lag (on lift-off) and rolling anti-lag (on its button)
    float alsTiming;        // deg BTDC
    float alsThrottle;      // % throttle crack
    float alsMaxTime;       // s after lift-off
    float alsMinRpm;
    int32_t rollingAls;
    float rollingAlsMinSpeed;   // km/h
    // traction control (driven wheel speed against the vehicle speed)
    int32_t tractionControl;
    Curve1D tcSlipTarget;   // allowed slip % over vehicle speed km/h
    float tcKp, tcKi;       // torque reduction (0..1) per % slip above the target / per % s
    float tcMaxRetard;      // deg: the first 40 % of the reduction is retard ...
    float tcMaxCut;         // ... the rest cuts up to this share of the sparks (0..1)
    // nitrous controller
    float n2oMinTps, n2oMinRpm, n2oMaxRpm, n2oMinEct, n2oMinSpeed;
    float n2oDelay;         // s the conditions must hold before the solenoid opens
    float n2oRampTime;      // s from the start duty to full (progressive controller)
    float n2oStartPct;      // % duty at the start of the ramp
    float n2oRetard;        // deg at full flow
    float n2oFlowGs;        // dry kit: the N2O flow (g/s at full duty) the ECU adds fuel for
    float n2oLeanLambda;    // wideband leaner than this while spraying -> nitrous off until the throttle is lifted

    // ---- decel fuel cut resume (after Phase 5)
    float dfcoResumeAbove;  // rpm above the idle target where fuel comes back (never below 1600 rpm)
    float dfcoAnticipate;   // s: resume earlier by the rpm the engine will lose in this time (falling revs)
    float dfcoDelay;        // s the throttle must be closed before fuel is cut (a blip or a quick lift does not cut)

    // ---- ECU configuration (Phase 7): trigger, injection timing, ignition dwell
    int32_t triggerPattern; // TriggerPattern
    int32_t camSensor;      // cam phase sensor fitted: sequential injection once synced (else semi-sequential)
    int32_t injMode;        // InjMode the ECU runs once it knows the cycle phase
    Curve1D dwell;          // coil dwell ms over battery V
    float dwellMaxDuty;     // the coil may charge at most this share of the time between its sparks

    // ---- torque management and gear-based control (Phase 7)
    int32_t torqueMgmt;
    Curve1D tqLimitGear;    // torque limit over gear, % of a full naturally aspirated charge (boost: > 100)
    float tqMaxRetard;      // deg: the first 15 % of a reduction is retard (with DBW: while the throttle closes) ...
    float tqMaxCut;         // ... the rest cuts up to this share of the sparks (0..1)
    float tqThrottleRate;   // DBW: how fast the throttle cap follows the limit (per s per % of error)
    int32_t gearControl;
    Curve1D gearRevLimit;   // rpm limit over gear (above the main rev limit: the main limiter)
    Curve1D gearSpark;      // spark trim deg over gear

    // ---- fuel and flex fuel (Package 1). The ECU's picture of the fuel: its stoichiometric AFR follows the
    //      alcohol content (flex fuel sensor, or the fallback below without one / when it fails), blending the
    //      two stoich values by mass. Curves over the alcohol content add fuel / spark / cold enrichment.
    float stoichGasoline;   // AFR of the gasoline part (14.7)
    float stoichAlcohol;    // AFR of the alcohol the sensor measures (ethanol 9.0, methanol 6.45)
    float flexFallbackPct;  // alcohol % the ECU assumes without a (working) flex fuel sensor
    Curve1D flexFuel;       // fuel trim % over alcohol %
    Curve1D flexSpark;      // spark added (deg) over alcohol %
    Curve1D flexCold;       // extra cranking / warm-up fuel % when fully cold, over alcohol %
    Curve1D flexKnock;      // knock threshold multiplier over alcohol %

    // ---- diesel (Package 4): the load is the fuel quantity (no throttle)
    Table2D dieselFuel;     // driver demand: injected fuel mg/stroke over rpm x pedal %
    Table2D soi;            // start of injection deg BTDC over rpm x fuel mg/stroke
    float smokeLambda;      // smoke limiter: never more fuel than the measured air / (smokeLambda x stoich)
    float dieselIdleKp, dieselIdleKi;   // idle governor: mg per rpm of error, mg per rpm s
    float dieselGovBand;    // rpm: the max-speed governor takes the fuel to zero over this band below the rev limit
    float dieselStartFuel;  // mg/stroke while cranking
    // glow plugs: pre-heat when the key turns on (time over coolant temperature), heating while cranking, post-heat
    // after the start until the coolant reaches afterglowEct or for afterglowTime at most
    Curve1D glowPreheat;    // s over coolant C
    float afterglowTime;    // s
    float afterglowEct;     // C
    // pilot injection: a small injection before the main one - it lights first and shortens the main injection's
    // ignition delay (less premixed burn, less combustion noise)
    float pilotMg;          // mg (0 = off)
    float pilotDwellUs;     // us from the end of the pilot to the start of the main injection (from 1500 rpm)
    float pilotDwellIdleUs; // ... at idle (blended to pilotDwellUs by 1500 rpm): the pilot needs time to light first
    float pilotMaxRpm;      // rpm: no pilot above
    // exhaust gas recirculation (Package 4b): valve opening over rpm x fuel, only with a warm engine
    Table2D egrMap;         // % over rpm x fuel mg/stroke
    // common rail (D2): rail pressure target, bar over rpm x fuel mg/stroke
    Table2D railMap;
    // more injections (D1, common rail only): a second pilot ahead of the first, a post injection after the main
    float pilot2Mg;         // mg (0 = off)
    float pilot2DwellUs;    // us from its end to the first pilot's start
    float postMg;           // mg (0 = off), taken out of the demand like the pilots
    float postDwellUs;      // us from the end of the main injection to its start
    float postMaxRpm;       // used up to here (and above the idle)
    float egrMinEct;        // C
    float egrMinLambda;     // EGR is held back below this lambda (fresh air per stroke over the fuel)

    // ---- EVAP canister purge (S7): the purge valve's duty over rpm x MAP, only in closed loop on a warm engine. The
    //      duty ramps up slowly (the canister's vapour is fuel the injectors were not told about) and backs off while
    //      the short-term trim is near its limit; the ECU learns how much vapour the purge air carries and takes that
    //      fuel off the injectors (OEM practice - purge flow / vapour concentration adaptation), holding the long-term
    //      trim while it purges
    Table2D purgeMap;       // duty % over rpm x MAP
    float purgeMinEct;      // C
    float purgeDelay;       // s of closed loop before purging starts
    float purgeRamp;        // % of the table duty added per s
    float purgeTrimLimit;   // |STFT| % above which the duty is pulled back
    int32_t purgeLearn;     // learn the vapour concentration and correct the fuel for it
    float purgeFlowGs;      // the valve's flow at full duty with a choked (deep) manifold vacuum, g/s

    // ---- knock sensing as a standalone ECU does it (S3, sim/KnockSensor.h): the interface chip's band-pass frequency,
    //      a gain per cylinder, the listening window after each cylinder's firing TDC (start / width over rpm); the
    //      level each combustion gives is compared with a threshold over rpm per cylinder (knockThreshold multiplies
    //      it), or with the background noise the ECU learns x a factor. Retard: a step plus a share of how far the
    //      level went over. Knock learning keeps a retard per rpm x MAP cell. A sensor that gives less than
    //      knockMinNoise above 2000 rpm is taken as failed (safety retard).
    float knockFreqHz;
    float knockGain[kCalMaxCyl];
    Curve1D knockWinStart;  // deg after firing TDC, over rpm
    Curve1D knockWinWidth;  // deg, over rpm
    Table2D knockThr;       // knock level threshold over rpm x cylinder (1..n)
    int32_t knockThrMode;   // 0 the threshold table, 1 learned background x knockNoiseFactor
    float knockNoiseFactor;
    float knockRetardProp;  // deg added per 100 % the level is above the threshold
    int32_t knockLearn;     // learn a retard per rpm x MAP cell
    float knockLearnRate;   // share of each event's retard moved into the cell
    float knockLearnDecay;  // deg/s the learned retard of the cell in use gives back while it stays clean
    Table2D knockLearned;   // learned retard deg over rpm x MAP
    float knockMinNoise;    // level: a sensor quieter than this above 2000 rpm is taken as failed

    // ---- auxiliary outputs (S4, sim/Auxiliary.h)
    // radiator fan: 0 the thermal switch on the radiator (not the ECU), 1 ECU on / off, 2 ECU PWM over coolant
    int32_t fanMode;
    float fanOnC, fanOffC;  // on / off mode: switch points
    Curve1D fanDuty;        // PWM mode: duty % over coolant C
    float fanAcMin;         // % the fan runs at least while the A/C compressor runs
    float fanRunOn;         // s the fan keeps running after the key goes off while the coolant is hot
    float fanIdleUp;        // idle valve opening added for the fan's load at full speed (0..1)
    // fuel pump: 0 relay (full speed), 1 duty over injector duty, 2 closed loop on the fuel pressure sensor (electronic
    // returnless: the pump speed holds the pressure, no regulator - a small bleed keeps fuel moving)
    int32_t pumpMode;
    Curve1D pumpDuty;       // % over injector duty %
    float pumpTargetBar;    // closed loop: pressure across the injectors (bar)
    float pumpKp, pumpKi;   // % per bar, % per bar s
    float pumpMinDuty;      // %
    float pumpPrime;        // s at full speed after key on
    // A/C: the request switch -> idle up first, the compressor clutch after a delay; cut on full throttle, high
    // revs, a hot engine, revs falling towards a stall
    float acIdleUp;         // rpm added to the idle target
    float acIacStep;        // idle valve opening added (feed-forward, 0..1)
    float acDelay;          // s from the request to the clutch
    float acCutTps;         // % throttle that cuts the compressor
    float acCutTime;        // s it stays cut after the throttle comes back
    float acCutRpm, acCutEct, acMinRpm;
    // water / methanol injection: duty over rpm x MAP, a spark advance and fuel trim over the duty, the flow switch
    // protection (kProtWmi)
    int32_t wmiEnable;
    Table2D wmiMap;         // duty % over rpm x MAP
    Curve1D wmiSpark;       // deg added over duty %
    Curve1D wmiFuel;        // fuel % over duty % (the methanol's own fuel)
    float wmiMinEct;        // C
    // intercooler spray: 0 manual button only, 1 automatic (IAT over the threshold under load, for at most a burst)
    int32_t icSprayMode;
    float icSprayIat, icSprayMinTps, icSprayMaxTime;
    // shift light: shift rpm by gear (gear 0 / no gear sensor: the first point), 5 stages over the range below it, the
    // lights flash at the shift point
    int32_t shiftLight;
    Curve1D shiftRpm;
    float shiftRange;
    // pit lane speed limiter (Haltech style): armed by its switch below pitArmMax, ignition (or fuel) cut ramping over
    // +-pitBand around the speed limit, retard while held, a DBW throttle cap
    int32_t pitLimiter;
    float pitSpeed, pitBand, pitArmMax, pitRetard, pitThrottle;
    int32_t pitCutMode;     // 0 spark cut, 1 fuel cut
    // mechanical injection (E2): the Kugelfischer pump's 3D cam - plunger delivery mm^3 per stroke over the governor's
    // rpm x throttle % (hardware: ground to match the engine; kept with the calibration so it can be edited as a table)
    Table2D mechCam;
};

// table identities (UI / files)
enum CalTableId : int { kCalVeMap, kCalVeTps, kCalLambda, kCalIgnition, kCalLtft, kCalBoostTarget, kCalVtc, kCalDieselFuel, kCalSoi, kCalEgr, kCalRail,
                        kCalInjTiming, kCalPurge, kCalKnockThr, kCalKnockLearn, kCalWmi, kCalMechCam, kCalTableCount };
enum CalCurveId : int { kCalCrankAfr, kCalWarmup, kCalAccel, kCalIatFuel, kCalIatSpark, kCalEctSpark, kCalDeadTime,
                        kCalIdleTarget, kCalDbwMap, kCalBoostGear, kCalTcSlip, kCalDwell, kCalTqGear, kCalGearRev,
                        kCalGearSpark, kCalFlexFuel, kCalFlexSpark, kCalFlexCold, kCalFlexKnock, kCalGlowPreheat,
                        kCalChargeBias, kCalFuelTemp, kCalDeadPress, kCalShortPulse, kCalKnockWinStart, kCalKnockWinWidth,
                        kCalFanDuty, kCalPumpDuty, kCalWmiSpark, kCalWmiFuel, kCalShiftRpm, kCalCurveCount };
// what the launch / shift limiters are doing (telemetry)
enum LaunchState : int { kLaunchOff, kLaunch2Step, kLaunch3Step, kLaunchFlatShift, kLaunchShiftCut, kLaunchRollingAls, kLaunchStateCount };
const char* launchStateName(int s);
struct TableInfo { const char* key; const char* name; const char* xName; const char* yName; const char* unit; float lo, hi; float step; };
const TableInfo& calTableInfo(int id);
const TableInfo& calCurveInfo(int id);
Table2D& calTable(Calibration& c, int id);
const Table2D& calTable(const Calibration& c, int id);
Curve1D& calCurve(Calibration& c, int id);
const Curve1D& calCurve(const Calibration& c, int id);

// interpolation (axes clamped at the ends)
struct CellWeights { int ix0, ix1, iy0, iy1; float wx, wy; };   // bilinear: (1-wx)(1-wy) at (iy0, ix0) ...
CellWeights tableWeights(const Table2D& t, double x, double y);
double tableLookup(const Table2D& t, double x, double y);
double curveLookup(const Curve1D& c, double x);

// protection metadata (UI / files / validation)
struct ProtInfo { const char* key; const char* name; const char* unit; bool high; float lo, hi; };
const ProtInfo& protInfo(int id);
const char* protActionName(int a);

} // namespace es
