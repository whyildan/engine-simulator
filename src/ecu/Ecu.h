#pragma once
// Engine control unit. Runs its control loop at the configured rate on SensorReadings only and
// answers per-cylinder injection events with a pulse width - it never looks at the physics.
// Everything it does is driven by the calibration (EngineParams::cal): VE / lambda / ignition maps,
// enrichment and correction curves, injector data. For carburetted engines it is only the
// ignition module (ignition map + limiter).
#include "ecu/Sensors.h"
#include "ecu/Calibration.h"
#include "sim/EngineParams.h"
#include <vector>

namespace es {

// diesel: the stoichiometric AFR the ECU calculates the smoke limit with (Fuel.h: 14.5)
constexpr double kDieselStoichEcu = 14.5;
constexpr double kDieselDensityEcu = 837.0;   // kg/m3 (EN 590 diesel; the ECU's figure for its injector maths)

struct ActuatorCommands {
    double iac = 0.35;            // idle air control valve opening 0..1
    double sparkAdvance = 10;     // deg BTDC (before per-cylinder trims)
    bool sparkCut = false;        // rev limiter (ignition cut)
    bool fuelCut = false;         // rev limiter (fuel cut)
    bool antiLag = false;         // retarded spark + cracked throttle
    double throttleCrack = 0;     // minimum throttle opening requested (anti-lag)
    bool syncLost = false;        // no crank signal: no spark, no injection
    bool batchFire = false;       // no cam signal: inject on every revolution, half each time
    bool limiter = false;
    // Phase 3
    double cylRetard[kMaxCyl] = {};  // knock retard per cylinder (port), deg
    double cutFraction = 0;       // soft limiter: share of sparks cut (0..1)
    double throttleTarget = -1;   // drive-by-wire throttle request 0..1 (-1: the pedal drives the throttle directly)
    double wgDuty = -1;           // wastegate solenoid duty 0..1 (-1: no ECU boost control, spring only)
    // Phase 5
    double fuelCutFraction = 0;   // launch limiter in fuel-cut mode: share of injection events dropped
    double n2oDuty = 0;           // nitrous solenoid duty 0..1 (progressive controller)
    // cam control
    bool vtec = false;            // high cam engaged
    double vtcAdvance = 0;        // intake cam advance request, crank deg
    // Phase 7
    int injMode = 0;              // InjMode in effect (semi-sequential until the cam is synced)
    double dwellMs = 3.0;         // coil dwell
    // diesel (Package 4)
    double dieselFuelMg = 0;      // fuel per injection, mg/stroke
    double soi = 0;               // start of injection, deg BTDC (main injection)
    double pilotMg = 0;           // pilot injection, mg (0 = none)
    double pilotSoi = 0;          // its start, deg BTDC
    double pilot2Mg = 0, pilot2Soi = 0;   // a second pilot ahead of the first (common rail)
    double postMg = 0, postSoi = 0;       // a post injection after the main (common rail), start deg BTDC (< 0: after TDC)
    double railBar = 0;           // common rail: rail pressure target, bar
    bool glow = false;            // glow plugs powered
    double egr = 0;               // EGR valve opening 0..1
    // S7
    double purgeDuty = 0;         // EVAP canister purge valve duty 0..1
    // S4 auxiliary outputs
    double fanDuty = -1;          // radiator fan 0..1 (-1: not the ECU's - the radiator's thermal switch)
    double pumpDuty = 1;          // fuel pump 0..1
    bool acClutch = false;        // A/C compressor clutch
    double wmiDuty = 0;           // water / methanol pump / solenoid 0..1
    bool icSpray = false;         // intercooler spray pump
    // mechanical injection (E2): a K-Jetronic Lambda's frequency valve duty, a KE-Jetronic's actuator current
    double freqDuty = 0.5;
    double ehaMa = 8.0;
};

class Ecu {
public:
    void init(const EngineParams& p, double vdCyl, int ports, double revsPerEvent);
    void apply(const EngineParams& p);
    // control loop (idle, spark, limiter, enrichments, closed loop, auto-tune, anti-lag)
    void update(double dt, const SensorReadings& s, bool starter);
    // injection event of a port: pulse width in seconds (0 = none); share < 1 for batch fire
    double injectionPulse(int port, const SensorReadings& s, double share = 1.0);
    // asynchronous tip-in fuel (kg) per port, taken by the engine right after update()
    std::vector<double> asyncFuel;
    // turn a fuel mass into a pulse width with the ECU's injector data (s)
    double pulseFor(double fuelKg, const SensorReadings& s);
    double cylSpark(int port) const { return port >= 0 && port < kCalMaxCyl ? cal_.cylSpark[port] : 0.0; }

    ActuatorCommands cmd;
    static constexpr double kIacNominal = 0.35;
    bool holdIac = false;         // calibration run: idle valve held at its nominal opening
    double veOverride = 0;        // calibration run: VE % used instead of the speed density table (0 = off)
    const Calibration& cal() const { return cal_; }
    int learnSeq = 0;            // bumps whenever auto-tune changed a VE table
    // diagnostics / telemetry
    double targetAfr = 14.7, injDuty = 0, trim = 1.0, warmup = 0, accel = 0, deadComp_ms = 0, flowComp = 1;
    // the fuel as the ECU sees it (flex fuel sensor, or the calibration's fallback): alcohol %, stoichiometric AFR,
    // density (injector mass flow), and the target lambda behind targetAfr
    double flexPct = 0, stoichEcu = 14.7, densityEcu = 0.745, targetLambda = 1.0, flexCold = 0;
    bool flexLive = false;       // the alcohol content comes from a working sensor
    double lambdaOf(double afr) const { return afr / std::max(1.0, stoichEcu); }
    double baro() const { return ambientPressurePa(p_) * 1e-3; }   // kPa, the ECU's barometric sensor
    double mapUsed = 101.3;
    double driveFf_ = 0;         // idle valve feed-forward for the drive / transbrake load
    double rpmIdle_ = 0;         // speed for the idle controllers (averaged over about one firing interval)
    // torque management / gear-based control (Phase 7)
    double tqLoad = 0;           // ECU torque estimate, % of a full naturally aspirated charge
    double tqLimit = 0;          // active limit (0 = none)
    double tqReduction = 0;      // share of the torque taken off by retard / cut
    double tqThrCap = 1;         // DBW throttle cap from the torque limit
    double gearLimitRpm = 0;     // rev limit in effect
    double tqRetard_ = 0, tqCut_ = 0;
    void torqueStep(double dt, const SensorReadings& s, double rpm, double tpsPct, bool dbw, bool running);      // kPa used for the fuel load (sensor or alpha-N fallback)
    double veUsed = 0, loadX = 0, loadY = 0, tpsUsed = 0;   // operating point on the maps
    double airPerCyl = 0;        // g per cylinder event the ECU calculated
    // fuel model (S1): the charge temperature the fuel equation uses (K), the air flow it estimates it from (g/s),
    // the bias applied (% of the way from IAT to ECT) and the fuel temperature correction (%)
    double chargeTempK = 313.0, airFlowGs = 0, chargeBiasPct = 0, fuelTempPct = 0;
    // injector characterisation (S2): the short pulse adder applied to the last pulse (ms)
    double shortPulseMs = 0, effMs = 0;   // (effMs: the flowing time the last pulse asked for)
    // injection timing (S2): the table's angle now (deg from firing TDC) and where in the pulse it sits (0 start,
    // 0.5 centre, 1 end); the engine places each port's pulse with the width it last had
    double injAngle = 0, injRefFrac = 0;
    double lastPulseS(int port) const { return port >= 0 && port < (int)lastPw_.size() ? lastPw_[port] : 0.0; }
    bool closedLoop = false, tuning = false;
    // Phase 3 telemetry
    double stft = 0, ltftNow = 0;            // fuel trims %
    int ltftSeq = 0;                         // bumps when the learned LTFT table changed
    double knockRetard[kMaxCyl] = {};        // deg
    int knockEvents = 0;
    // S3: each cylinder's last knock level, the threshold it was held against, the background the ECU has learned,
    // the learned retard in use, a knock sensor taken as failed (too quiet)
    double knockLevel[kMaxCyl] = {}, knockThrNow[kMaxCyl] = {}, knockNoise[kMaxCyl] = {};
    double knockLearnNow = 0;
    int knockLearnSeq = 0;                   // bumps when the learned knock retard table changed
    bool knockSensorFault = false;
    double boostTargetBar = 0, boostBar = 0; // gauge
    bool overboostCut = false, boostCut = false;
    double idleTargetNow = 800;
    int protState[kProtCount] = {};          // 0 ok, 1 warning, 2 action active
    double protValue[kProtCount] = {};
    bool limp = false, shutdown = false, throttleLimited = false;
    bool smokeLimited = false;    // diesel: the smoke limiter is holding the fuel back
    bool glowLight = false;       // diesel: pre-heating (the dashboard glow lamp - wait before cranking)
    // Phase 5 telemetry
    int launchState = kLaunchOff;
    double launchLimitRpm = 0;               // rpm the active launch / shift limiter holds (0 = none)
    double tcSlip = 0, tcTarget = 0, tcReduction = 0, tcRetard = 0, tcCut = 0;   // %, %, 0..1, deg, 0..1
    bool n2oLeanLock = false;
    // EVAP purge (S7): the share of the table duty the ramp has reached, the purge air the ECU thinks flows (g/s), the
    // vapour per gram of that air it has learned, and the fuel it takes off the injectors for it (g/s)
    double purgeRampF = 0, purgeAirEst = 0, purgeConc = 0, purgeFuelEst = 0;
    bool purging = false;
    // S4: shift light (stage 0..5, flashing at the shift point), the pit lane limiter holding
    int shiftStage = 0;
    bool shiftFlash = false;
    double shiftRpmNow = 0;
    bool pitActive = false;
    double acIdleUpNow() const { return acIdleUpNow_; }
    // a latched engine shutdown clears once the engine has stood still; this clears it at once
    void clearProtection();

private:
    double coldFactor(const SensorReadings& s) const;
    void protectionStep(double dt, const SensorReadings& s, double rpm, double tpsPct, bool running);
    void fuelTrimStep(double dt, const SensorReadings& s, double rpm, bool running);
    void knockStep(double dt, const SensorReadings& s, double rpm);
    void boostStep(double dt, const SensorReadings& s, double rpm, double tpsPct);
    void autoTuneStep(double dt, const SensorReadings& s);
    void motorsportStep(double dt, const SensorReadings& s, double rpm, double tpsPct, bool running);
    void purgeStep(double dt, const SensorReadings& s, double rpm);
    void auxStep(double dt, const SensorReadings& s, double rpm, double tpsPct, bool running);
    void mechFuelStep(double dt, const SensorReadings& s, double rpm, double tpsPct, bool running);
    double acCutT_ = 0, acReqT_ = 0, acIdleUpNow_ = 0, auxFf_ = 0, fanRunT_ = 0, lastFan_ = 0, keyOnT_ = 0, pumpI_ = 0, sprayT_ = 0;
    bool fanLatch_ = false, sprayLock_ = false, pitLatched_ = false;
    double purgeClT_ = 0;         // s in closed loop (purge waits for purgeDelay)
    EngineParams p_{};
    Calibration cal_{}, lastIn_{};
    double vdCyl_ = 5e-4, revsPerEvent_ = 2.0;
    int ports_ = 4;
    std::vector<double> filmEst_, evapAcc_, lastInjT_, lastAir_, lastAfr_, lastPw_;
    double airEstimate(const SensorReadings& s, double rpm, double tpsPct);
    double chargeTemp(const SensorReadings& s);              // K (S1)
    double fuelToPulse(double fuel, const SensorReadings& s, bool telemetry);   // s, with the injector data (S2)
    double time_ = 0, tauFilm_ = 0.07;
    // idle control
    double iacI_ = 0.35, dash_ = 0, sinceRelease_ = 10, prevRpm_ = 0, rpmRate_ = 0, afterStart_ = 0;
    double dIdleI_ = 0;           // diesel idle governor integral (mg/stroke)
    double egrTrim_ = 1;          // diesel: EGR valve trim from the air-mass floor (0..1)
    double qDemand_ = 0;          // diesel: fuel demand before the smoke limiter (mg/stroke) - the EGR map's axis
    double mafAcc_ = 0, mafT_ = 0, mafSeg_ = 0;   // diesel: air mass over the current crank segment (kg, deg), last one (kg)
    bool pilotRpmOk_ = true;      // pilot injection below its rpm limit (hysteresis)
    int glowPhase_ = 0;           // 0 key off, 1 pre-heat / cranking, 3 running (post-heat)
    double keyT_ = 0, preheatS_ = 0, afterT_ = 0; bool afterOk_ = false;
    bool limiterOn_ = false;
    double alsTimer_ = 10;
    // transients
    double prevTps_ = 0, tpsRate_ = 0, prevMap_ = 101.3, mapRate_ = 0, mapRateSlow_ = 0, aeNow_ = 0, aeTps_ = 0, sinceCut_ = 100;
    bool wasCut_ = false;
    bool dfcoArmed_ = true;      // decel cut allowed (re-armed by opening the throttle after a cut ended)
    double closedFor_ = 0;       // s the throttle has been closed (decel fuel cut entry delay)
    double portDry_ = 0;         // 0..1: how dry the port walls are after decel fuel cut (drives the exit enrichment)
    bool fuelling_ = false;
    bool keCut_ = false, keDfcoArmed_ = true, dfcoWas_ = false;   // KE-Jetronic (E2)
    // Phase 3 state
    double sinceTransient_ = 0, capOn_ = 0;
    int misfireSeen_ = -1;
    double sinceMisfire_ = 10;   // s since the crank-speed misfire detection last saw one
    bool capLimiter_ = false;
    int knockSeqSeen_[kMaxCyl] = {};
    bool knockSeqInit_ = false;
    double noiseEst_[kMaxCyl][kTabMax] = {};   // learned background per cylinder per threshold-table rpm column
    int noiseN_[kMaxCyl][kTabMax] = {};
    double quietSum_ = 0, quietT_ = 0, cleanT_ = 0, knockSeqT_ = 0;
    int quietN_ = 0;
    double boostI_ = 0, boostRate_ = 0, prevBoost_ = 0, overboostT_ = 0;
    double protTimer_[kProtCount] = {};
    bool protActive_[kProtCount] = {};
    double stoppedFor_ = 0, ltftSeqT_ = 0;
    bool dbwIdentity_ = true;
    // protection actions currently in force
    bool actRetard_ = false, actBoost_ = false, actThrottle_ = false, actFuel_ = false;
    // Phase 5 state: what the launch / shift limiters, traction control and nitrous ask of the spark and fuel
    double msCut_ = 0, msRetard_ = 0, msEnrich_ = 0;
    bool msTimingOn_ = false;
    double msTiming_ = 0;
    bool prevShift_ = false, flatLatched_ = false, rollLatched_ = false;
    double shiftCutT_ = 0, flatRpm_ = 0, rollRpm_ = 0, tcI_ = 0;
    double n2oOnT_ = 0, n2oLeanT_ = 0;
    uint32_t rng_ = 0x9e3779b9u;
    double rand01() { rng_ = rng_ * 1664525u + 1013904223u; return (rng_ >> 8) * (1.0 / 16777216.0); }
    // auto-tune history (what was commanded, matched to the wideband after the transport delay)
    struct Hist { double t, rpm, map, tps, w, lam, trim; bool ok; };
    static constexpr int kHist = 1024;
    Hist hist_[kHist] = {};
    int histW_ = 0;
};

} // namespace es
