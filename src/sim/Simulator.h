#pragma once
#include "sim/Dyno.h"
#include "sim/Engine.h"
#include "sim/Vehicle.h"
#include "audio/Listener.h"
#include "audio/Convolver.h"
#include "core/SpscRing.h"
#include <atomic>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace es {

struct Telemetry {
    float rpm = 0, crankDeg = 0, torque = 0, powerKw = 0;
    float mapKPa = 101, afr = 14.7f, targetAfr = 14.7f, ve = 0;
    float airFlow = 0, fuelFlow = 0, injDuty = 0, advance = 0, iac = 0;
    float knock = 0, egt = 0, egtGas = 0, dynoLoad = 0, dynoTarget = 0, dynoProgress = 0;
    // diesel (Package 4)
    float dieselFuelMg = 0, soi = 0, ignDelayDeg = 0; bool smokeLimited = false;
    float pilotMg = 0, pilotSoi = 0, mainDelayDeg = 0;   // pilot injection; the main injection's own delay after it
    float pilot2Mg = 0, postMg = 0, postSoi = 0;            // second pilot, post injection (common rail)
    float railBar = 0, railTargetBar = 0, pumpKw = 0;      // common rail pressure / target, its pump's drive power
    float noxPpm = 0, noxGs = 0, sootMgM3 = 0, smokeFsn = 0;   // diesel emissions (engine-out)
    float egrGasC = 0;                                     // EGR gas into the intake (after the cooler)
    float glowTipC = 0; bool glowOn = false, glowLight = false;
    float tsDelivery = 0, tsTrapping = 0, tsScavenging = 0;   // two-stroke, cylinder 1, last cycle: delivery ratio, TE, SE
    float tsCrankcaseKPa = 0, tsReed = 0;                     // ... crankcase pressure, inlet opening 0..1 (reed lift / port)
    float tsPowerValve = 1, tsOilSmokeGh = 0;
    float exhValve = -1;
    int turboUnits = 1, seqStage = 0;                          // twin turbos; sequential: 0 first alone, 1 pre-spool, 2 both
    float shaftRpm2 = 0, speedFrac2 = 0;                       // the second turbo                                       // valved muffler's flap 0 shut..1 open (-1: no valve)
    float bovLift = 0;                                         // blow-off valve lift 0..1                 // ... power valve 0 lowered..1 lifted, unburned oil out (g/h)
    float tsSquishMs = 0, tsSquishKeMJ = 0, tsBurnDeg = 0;    // ... max squish velocity, squished kinetic energy, burn period
    float egrPos = 0, egrGs = 0, egrRate = 0, vgtOpen = 0;   // EGR valve 0..1, flow g/s, share of the charge; VGT vane opening
    int dynoState = 0, dynoRun = 0;
    int misfires = 0, afterfires = 0;
    bool running = false, limiter = false;
    // hardware components
    float stress = 0, floatIn = 0, floatEx = 0, sparkMargin = 9, sparkAvail = 0, oilBar = 0, plugTempC = 0, fouling = 0, damage = 0;
    int failure = 0;
    // thermal / electrical / fuel supply
    float coolantC = 88, oilC = 85, iatC = 25, battery = 12.6f, fuelBar = 3, thermostat = 0, radiatorKw = 0;
    bool fan = false;
    // ECU
    float ecuTrim = 1, ecuWarmup = 0, ecuDeadMs = 0, ecuFlowComp = 1, ecuMap = 101;
    // fuel model / injector data (S1 / S2): the ECU's charge temperature, its bias and air flow, the fuel temperature
    // correction, the short pulse adder, the injection angle; the actual air temperature at the ports
    float ecuChargeC = 40, ecuChargeBias = 0, ecuAirGs = 0, ecuFuelTempPct = 0, ecuShortPulseMs = 0, ecuEffMs = 0, ecuInjAngle = 0;
    float portAirC = 40, fuelTempC = 25;
    // carburettor (E1): nozzle depression, secondaries / piston (slide), power valve, ice, circuit shares, venturi air
    float carbSignalKPa = 0, carbSecondary = 0, carbPiston = 0, carbPowerValve = 0, carbIce = 0;
    float carbIdleShare = 0, carbMainShare = 0, carbVenturiC = 25, carbSurfaceC = 25, carbPercGs = 0;
    // crankcase ventilation / EVAP (S7): blow-by, crankcase pressure (gauge), PCV / breather (+ out) / cracked-hose
    // flows, the oil's fuel and what evaporates from it, vapour into the intake from the crankcase; canister load,
    // purge valve duty (actual), purge air and its vapour; the ECU's purge estimate / learned vapour per gram of air
    float blowbyLpm = 0, blowbyGs = 0, crankcaseKPa = 0, pcvGs = 0, breatherGs = 0, pcvLeakGs = 0;
    float oilFuelPct = 0, oilFuelGs = 0, ccFuelGs = 0;
    float canisterG = 0, canisterPct = 0, purgeDuty = 0, purgeGs = 0, purgeHcGs = 0, tankC = 25, evapLossG = 0;
    float ecuPurgeDuty = 0, ecuPurgeAirGs = 0, ecuPurgeConc = 0, ecuPurgeFuelGs = 0, ecuPurgeRamp = 0;
    bool closedLoop = false, syncLost = false, batchFire = false;
    // sensors: truth (diagnostics only), what the ECU reads, pin voltage, status
    float snsTruth[kSensorCount] = {}, snsValue[kSensorCount] = {}, snsVolts[kSensorCount] = {};
    int snsStatus[kSensorCount] = {};
    bool snsFallback[kSensorCount] = {};
    bool paused = false;
    float simLoad = 0, ringFill = 0, peak = 0;
    int cylinders = 0;
    // forced induction
    float boostBar = 0, shaftRpm = 0, speedFrac = 0, pr = 1, compFlow = 0, wastegate = 0, chargeT = 25, fiPowerKw = 0;
    bool surging = false, bovOpen = false, antiLag = false;
    // Phase 6: map operating point, intercooler core, ambient, valvetrain dynamics
    float compEff = 0, compFlowCorr = 0, turbEff = 0, turbEr = 1, turbUc = 0, turbMfp = 0, surgeMargin = 1, icCoreC = 25;
    bool mapComp = false, mapTurb = false;
    float baroKPa = 101.3f, coolAirKmh = 0;
    // Phase 7: trigger / injection / dwell, torque management, gear control
    int injMode = 0;
    bool crankSync = true, camSync = true;
    float dwellMs = 0, syncDeg = 0, tqLoad = 0, tqLimit = 0, tqReduction = 0, tqThrCap = 1, gearLimitRpm = 0;
    float loftIn = 0, loftEx = 0, bounceIn = 0, bounceEx = 0, lateCloseIn = 0, lateCloseEx = 0;   // mm, deg
    // vehicle
    // fuel (Package 1): what burns now (fuel line), what is in the tank, and what the ECU believes
    float lambda = 1, fuelStoich = 14.7f, fuelAlcohol = 0, fuelRon = 95, fuelMon = 85, fuelLhv = 43.5f;
    float tankAlcohol = 0, tankRon = 95, tankLitres = 30, tankCap = 50;
    float vibTrX[1080] = {}, vibTrY[1080] = {}, vibTrRoll[1080] = {};   // block motion over the cycle (m, rad)
    float vibLow = 0, vibHigh = 0;   // engine vibration through the mounts, m/s^2 RMS below / above ~35 Hz
    float fuelSupply = 1;   // 0..1 liquid fuel still reaching the engine (Engine::fuelSupply)
    float ecuFlexPct = 0, ecuStoich = 14.7f, ecuTargetLambda = 1, ecuFlexCold = 0;
    bool ecuFlexLive = false;
    // exhaust sensors (Package 2): gas at the wideband (before its delay), EMAP, drive pressure ratio, EGT after the
    // turbine and per cylinder (thermocouple readings, C), the sensor positions
    float lambdaPipe = 1, emapKPa = 101, driveRatio = 1, egtPostC = 0, egtCylC[kMaxCyl] = {}, turbineDropK = 0;
    bool egtPerCyl = false, widebandPost = false, emapFitted = false;
    // flow map (Package 3): forward / reverse flow per section of the gas path, pressures and temperatures
    FlowState flow;
    bool vehicle = false;
    int gear = 0;
    float speedKmh = 0, clutchEng = 0, clutchTq = 0, wheelSlip = 0, distance = 0, t100 = 0, tQuarter = 0, vQuarter = 0, runTime = 0;
    bool clutchLocked = false, shifting = false;
    // ECU VE table snapshot (rpm x MAP)
    // ECU calibration as the ECU holds it (auto-tune learns into the VE maps) + operating point
    Table2D calVeMap{}, calVeTps{};
    int learnSeq = 0;
    // Phase 3: trims, knock control, boost control, idle / throttle, protection
    Table2D calLtft{};
    int ltftSeq = -1;
    Table2D calKnockLearned{};   // S3: the ECU's learned knock retard table (copied when it changes)
    // S3 knock sensing: per cylinder the last level, the threshold it met, the learned background, the knock index the
    // physics gave (the truth the sensor tries to see) and its sensor's path gain; the learned retard in use, a sensor
    // taken as failed; the knock scope (selected cylinder, per crank degree: raw / filtered peak volts, window) and the
    // last levels with their rpm
    float knockLevel[kMaxCyl] = {}, knockThr[kMaxCyl] = {}, knockNoise[kMaxCyl] = {}, knockIdx[kMaxCyl] = {}, knockPath[kMaxCyl] = {};
    int knockSensorOf[kMaxCyl] = {};
    float knockLearnNow = 0;
    bool knockSensorFault = false;
    int knockSensors = 0;
    float knockScopeRaw[KnockSystem::kScope] = {}, knockScopeFilt[KnockSystem::kScope] = {};
    unsigned char knockScopeWin[KnockSystem::kScope] = {};
    float knockHistLevel[KnockSystem::kHist] = {}, knockHistRpm[KnockSystem::kHist] = {};
    unsigned char knockHistCyl[KnockSystem::kHist] = {};
    // S4 auxiliary outputs: fan duty / power, electrical load beyond the base / alternator limit / its crank torque, fuel
    // pump duty / speed / power, pressure across the injectors; A/C clutch / compressor power / torque / condenser heat /
    // idle-up active; water / methanol duty / flow / expected / tank / flow %; spray on / tank / heat; shift light;
    // pit limiter
    float fanDuty = 0, fanW = 0, elecExtraW = 0, altMaxW = 0, altW = 0, altTorque = 0;
    float pumpDuty = 1, pumpSpeed = 1, pumpW = 0, fuelDeltaBar = 0;
    bool acClutch = false, acRequest = false;
    float acKw = 0, acTorque = 0, condenserKw = 0, acIdleUp = 0;
    float wmiDuty = 0, wmiCcMin = 0, wmiExpectCcMin = 0, wmiLevelL = 0, wmiFlowPct = 100, wmiCoolK = 0;
    bool spray = false;
    float sprayLevelL = 0, sprayKw = 0;
    int shiftStage = 0;
    bool shiftFlash = false, pitActive = false;
    float shiftRpm = 0;
    // mechanical injection (E2): what the hardware does
    bool mech = false;
    int mechType = 0;
    float mechSystemBar = 0, mechControlBar = 0, mechPlate = 0, mechRichness = 1, mechEhaMa = 0, mechFreqDuty = 0;
    float mechNozzleLh = 0, mechBypassLh = 0, mechPumpLh = 0, mechLeanOut = 0, mechDeliveryMm3 = 0, mechFuelGs = 0;
    float mechAuxAir = 0, mechVapour = 0, mechColdLeftS = 0, mechGovRpm = 0, mechCamMm3 = 0;
    bool mechColdStart = false;
    float mechPumpCc = 0, mechNozzleNo = 0, mechPillIn = 0, mechLeanOutBar = 0;   // Hilborn sizes in use
    int knockLearnSeq = -1;
    float ecuStft = 0, ecuLtft = 0;
    float knockRetard[kMaxCyl] = {};
    int knockEvents = 0;
    float boostTargetBar = 0, ecuBoostBar = 0, wgDuty = -1;
    bool overboostCut = false, boostCut = false;
    float idleTarget = 0, throttleTarget = -1, cutFraction = 0, wastegatePos = 0;
    int protState[kProtCount] = {};
    float protValue[kProtCount] = {};
    bool limp = false, shutdown = false, throttleLimited = false;
    // Phase 5: launch / shift limiters, traction control, nitrous, transbrake
    int launchState = 0;
    float launchLimitRpm = 0;
    float tcSlip = 0, tcTarget = 0, tcReduction = 0, tcRetard = 0, tcCut = 0, wheelKmh = 0;
    float n2oDuty = 0, n2oFlowGs = 0, n2oBottleKg = 0;
    bool n2oLeanLock = false, transbrake = false;
    // cam control
    float vtecEngaged = 0, vtcAdvance = 0, vtcTarget = 0;
    bool vtecCmd = false;
    int misfireCause[5] = {};
    float ecuVe = 0, ecuLoadX = 0, ecuLoadY = 0, ecuTps = 0, ecuAccel = 0, ecuAirMg = 0;
    bool tuning = false;
    float throttle = 0;
    float cylImep[kMaxCyl] = {}, cylPmax[kMaxCyl] = {}, cylLambda[kMaxCyl] = {};
    static constexpr int kTrace = 1080;
    int traceLen = 720;              // cycle length in degrees (720 piston, 1080 rotary)
    float traceP[kTrace] = {}, traceV[kTrace] = {}, traceExh[kTrace] = {}, traceInt[kTrace] = {};
    static constexpr int kScope = 4096;
    float scope[kScope] = {};
    int scopePos = 0;
};

class Simulator {
public:
    static constexpr int kOutRate = 48000;

    explicit Simulator(const EngineParams& p);
    ~Simulator();

    void setParams(const EngineParams& p);           // any thread (UI)
    void render(float* stereo, int frames);           // offline or sim thread
    void startThread();
    void stopThread();
    size_t pullAudio(float* stereo, size_t frames);   // audio callback
    void getTelemetry(Telemetry& out);
    void takeDynoPoints(std::vector<DynoPoint>& out, int& runId);
    // data logging: sample every log channel at `rateHz` (sim time) while on; the UI collects the samples
    void setLogging(bool on, double rateHz);
    void takeLogSamples(std::vector<double>& times, std::vector<float>& values);   // values: channel-major per sample
    // custom exhaust impulse response (already resampled to kOutRate); used when irChoice = custom
    void setCustomIR(const std::vector<float>& ir);
    // simulation control (any thread)
    void setPaused(bool on) { paused_.store(on); }
    bool paused() const { return paused_.load(); }
    void requestReset() { resetReq_.fetch_add(1); }
    // tests / tools only (same thread as render): the running engine
    const Engine* engineForTests() const { return eng_.get(); }
    void requestClearProtection() { protClearReq_.fetch_add(1); }   // e.g. un-latch an engine shutdown
    int activeIR() const { return irActive_; }

private:
    void syncParams();
    void rebuild(bool crossfade);
    void threadMain();

    std::mutex paramMx_;
    EngineParams pending_;
    std::atomic<uint32_t> version_{1};
    uint32_t seen_ = 0;
    EngineParams cur_;
    double fsSim_ = 96000;
    int os_ = 2;

    std::unique_ptr<Engine> eng_, old_;
    double fade_ = 1, fadeStep_ = 0;
    Dyno dyno_;
    Vehicle vehicle_;
    int prevVehicle_ = 0;
    Listener listener_;
    Biquad dec_[5][2];
    // exhaust impulse-response convolution
    void updateIR();
    Convolver convL_, convR_;
    std::vector<float> dryL_, dryR_;
    int dryPos_ = 0;
    int irActive_ = -1;
    double wet_ = 0;
    std::mutex irMx_;
    std::vector<float> customIR_;
    uint32_t customVer_ = 0, customUsed_ = ~0u;

    SpscRing<float> ring_{1 << 15};
    std::atomic<bool> paused_{false};
    std::atomic<int> resetReq_{0};
    int resetSeen_ = 0;
    std::atomic<int> protClearReq_{0};
    int protClearSeen_ = 0;
    std::thread thread_;
    std::atomic<bool> run_{false};
    float lastL_ = 0, lastR_ = 0;

    std::mutex telMx_;
    Telemetry tel_;
    std::vector<DynoPoint> dynoPts_;
    std::atomic<bool> logOn_{false};
    std::atomic<double> logRate_{50.0};
    double simTime_ = 0, nextLog_ = 0;
    std::vector<double> logTimes_;
    std::vector<float> logVals_;
    float scopeTmp_[Telemetry::kScope] = {};
    int scopeW_ = 0;
    double loadAvg_ = 0;
};

} // namespace es
