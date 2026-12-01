#include "ecu/Ecu.h"
#include "sim/Injector.h"
#include "sim/Breathing.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

namespace es {

static constexpr double kRgas = 287.0;

void Ecu::init(const EngineParams& p, double vdCyl, int ports, double revsPerEvent) {
    p_ = p;
    cal_ = lastIn_ = p.cal;
    vdCyl_ = vdCyl; ports_ = ports; revsPerEvent_ = revsPerEvent;
    filmEst_.assign(ports, 0.0);
    evapAcc_.assign(ports, 0.0);
    lastInjT_.assign(ports, -1.0); lastAir_.assign(ports, 0.0); lastAfr_.assign(ports, 14.7);   // (AFR of the fuel; only a starting value)
    lastPw_.assign(ports, 0.0);
    airFlowGs = 0; chargeTempK = 273.15 + p.ambientTemp_C + 15.0;
    asyncFuel.assign(ports, 0.0);
    iacI_ = 0.35; driveFf_ = 0; rpmIdle_ = 0; cmd = ActuatorCommands();
}

// take the new calibration - except VE tables the tuner did not touch (they may hold auto-tune results)
void Ecu::apply(const EngineParams& p) {
    p_ = p;
    Table2D keepVe = cal_.veMap, keepTps = cal_.veTps, keepLtft = cal_.ltft, keepKnock = cal_.knockLearned;
    bool veSame = std::memcmp(&p.cal.veMap, &lastIn_.veMap, sizeof(Table2D)) == 0;
    bool tpsSame = std::memcmp(&p.cal.veTps, &lastIn_.veTps, sizeof(Table2D)) == 0;
    bool ltftSame = std::memcmp(&p.cal.ltft, &lastIn_.ltft, sizeof(Table2D)) == 0;
    bool knockSame = std::memcmp(&p.cal.knockLearned, &lastIn_.knockLearned, sizeof(Table2D)) == 0;
    cal_ = p.cal;
    if (veSame) { cal_.veMap = keepVe; cal_.veMap.locked = p.cal.veMap.locked; }
    if (tpsSame) { cal_.veTps = keepTps; cal_.veTps.locked = p.cal.veTps.locked; }
    if (ltftSame) { cal_.ltft = keepLtft; cal_.ltft.locked = p.cal.ltft.locked; }
    if (knockSame) { cal_.knockLearned = keepKnock; cal_.knockLearned.locked = p.cal.knockLearned.locked; }
    lastIn_ = p.cal;
    dbwIdentity_ = true;
    for (int i = 0; i < cal_.dbwMap.n && i < kCurveMax; ++i)
        if (std::fabs(cal_.dbwMap.v[i] - cal_.dbwMap.x[i]) > 0.01f) dbwIdentity_ = false;
}

void Ecu::clearProtection() {
    shutdown = false;
    stoppedFor_ = 0;
    for (int i = 0; i < kProtCount; ++i) { protActive_[i] = false; protTimer_[i] = 0; }
}

// ---- engine protection: every rule watches one sensor-derived value; past its limit for `delay` seconds the
//      rule's action engages, and it clears once the value is back past limit -/+ recover
void Ecu::protectionStep(double dt, const SensorReadings& s, double rpm, double tpsPct, bool running) {
    const bool efi = p_.fuelSystem == FuelSystem::EFI;
    const double load = std::max(mapUsed / 101.325, tpsPct * 0.01);
    double v[kProtCount];
    v[kProtOverRev] = rpm;
    v[kProtOverboost] = (mapUsed - baro()) / 100.0;
    v[kProtCoolant] = s.value[kSnsECT];
    v[kProtOilTemp] = s.value[kSnsOilT];
    v[kProtOilPress] = s.value[kSnsOilP];
    v[kProtFuelPress] = s.value[kSnsFuelP] - (mapUsed - baro()) / 100.0;     // pressure across the injectors
    v[kProtLean] = s.value[kSnsWideband];
    double kr = 0;
    for (int i = 0; i < ports_ && i < kMaxCyl; ++i) kr = std::max(kr, knockRetard[i]);
    v[kProtKnock] = kr;
    v[kProtEgt] = s.value[kSnsEGT];
    if (p_.egtPerCyl) for (int i = 0; i < ports_ && i < kMaxCyl; ++i) v[kProtEgt] = std::max(v[kProtEgt], s.egtCyl[i]);
    v[kProtBackpressure] = s.value[kSnsEMAP] / std::max(10.0, mapUsed);   // drive pressure ratio
    v[kProtWmi] = s.in.wmiFlowPct;
    static const int critical[] = {kSnsTPS, kSnsMAP, kSnsIAT, kSnsECT, kSnsCKP, kSnsCMP, kSnsWideband, kSnsKnock, kSnsOilP, kSnsFuelP};
    int failed = 0;
    for (int id : critical) failed += s.fallback[id] ? 1 : 0;
    v[kProtSensor] = failed;

    bool aRet = false, aBoost = false, aThr = false, aFuel = false, aLimp = false;
    for (int i = 0; i < kProtCount; ++i) {
        const ProtRule& r = cal_.prot[i];
        const ProtInfo& in = protInfo(i);
        protValue[i] = v[i];
        bool applicable = r.enabled != 0;
        // readings that mean nothing in some states
        if (i == kProtOilPress || i == kProtFuelPress) applicable = applicable && running && afterStart_ > 2.0;
        if (i == kProtFuelPress) applicable = applicable && efi;
        if (i == kProtOverboost) applicable = applicable && isBoosted(p_);
        if (i == kProtBackpressure) applicable = applicable && p_.induction == Induction::Turbo && p_.emapSensor && !s.fallback[kSnsEMAP] &&
                                                 running && mapUsed > baro() + 30.0;   // (meaningful under boost)
        if (i == kProtWmi) applicable = applicable && p_.wmiFitted && cmd.wmiDuty > 0.2;   // (the flow means something while it sprays)
        if (i == kProtLean) applicable = applicable && efi && running && fuelling_ && afterStart_ > 2.0 && load > 0.85 &&
                                         !s.fallback[kSnsWideband] && sinceTransient_ > 0.3;
        double limit = r.limit, warn = r.warn;
        if (i == kProtOilPress) { const double k = clampv(rpm / 3000.0, 0.25, 1.0); limit *= k; warn *= k; }   // needed pressure grows with rpm
        auto past = [&](double x, double lim) { return in.high ? x > lim : x < lim; };
        const bool over = applicable && past(v[i], limit);
        const bool warnOver = applicable && past(v[i], warn);
        const bool clear = !applicable || (in.high ? v[i] < limit - r.recover : v[i] > limit + r.recover);
        if (over) {
            protTimer_[i] += dt;
            if (protTimer_[i] >= r.delay) protActive_[i] = true;
        } else {
            protTimer_[i] = std::max(0.0, protTimer_[i] - dt);
            if (protActive_[i] && clear) protActive_[i] = false;
        }
        protState[i] = protActive_[i] ? 2 : warnOver ? 1 : 0;
        if (!protActive_[i]) continue;
        switch (r.action) {
        case kActRetard: aRet = true; break;
        case kActBoostReduce: aBoost = true; break;
        case kActThrottleLimit: aThr = true; break;
        case kActFuelLimit: aFuel = true; break;
        case kActLimp: aLimp = true; break;
        case kActShutdown: shutdown = true; break;   // latched
        default: break;
        }
    }
    actRetard_ = aRet; actBoost_ = aBoost; actThrottle_ = aThr; actFuel_ = aFuel; limp = aLimp;
    // a shutdown holds until the engine has stood still for a moment (the driver has to restart it)
    if (shutdown) {
        stoppedFor_ = rpm < 30.0 ? stoppedFor_ + dt : 0.0;
        if (stoppedFor_ > 2.0) clearProtection();
    }
}

// ---- knock control: the knock window attributes each combustion's knock to its cylinder; a knocking cylinder
//      is retarded a step, every cylinder creeps back to the map at the recovery rate
//      (S3: the level each combustion gives through the knock interface chip - band-pass, gain, window - against the
//      threshold table over rpm x cylinder, or against the background the ECU learns from the clean combustions x a
//      factor; the step grows with how far the level went over; optional knock learning per rpm x MAP cell; a sensor
//      that stays too quiet at speed is taken as failed)
void Ecu::knockStep(double dt, const SensorReadings& s, double rpm) {
    const bool sparkEngine = !isDiesel(p_);
    const bool on = cal_.knockControl && sparkEngine && rpm > cal_.knockMinRpm && !s.fallback[kSnsKnock];
    const double flexK = curveLookup(cal_.flexKnock, flexPct);
    // threshold-table column nearest this speed (the background is learned per column)
    int col = 0;
    for (int k = 1; k < cal_.knockThr.nx; ++k)
        if (std::fabs(cal_.knockThr.x[k] - rpm) < std::fabs(cal_.knockThr.x[col] - rpm)) col = k;
    bool anyEvent = false;
    double levelSum = 0; int levelN = 0;
    // the learned background of a cylinder is held to 1.3x the cylinders' median: a cylinder that knocks from the
    // start would otherwise learn its own knock as its background
    double bgMed = 0;
    {
        double v[kMaxCyl]; int m = 0;
        for (int i = 0; i < ports_ && i < kMaxCyl; ++i) if (noiseN_[i][col] >= 20) v[m++] = noiseEst_[i][col];
        if (m > 0) { std::sort(v, v + m); bgMed = m % 2 ? v[m / 2] : 0.5 * (v[m / 2 - 1] + v[m / 2]); }
    }
    for (int i = 0; i < kMaxCyl; ++i) {
        bool event = false;
        double added = 0;
        if (s.knockSeq[i] != knockSeqSeen_[i]) {
            const double lv = s.knockCyl[i];
            knockLevel[i] = lv;
            double thr = tableLookup(cal_.knockThr, rpm, i + 1.0) * std::max(0.0f, cal_.knockThreshold);
            // (a cylinder that has too few clean combustions yet - it may knock all the time - takes the others')
            if (cal_.knockThrMode == 1 && bgMed > 0)
                thr = (noiseN_[i][col] >= 20 ? std::min(noiseEst_[i][col], 1.3 * bgMed) : 1.3 * bgMed) * std::max(1.0f, cal_.knockNoiseFactor);
            thr *= flexK;
            knockThrNow[i] = thr;
            if (knockSeqInit_ && i < ports_) {
                if (on && lv > thr && thr > 0) {
                    event = true;
                    added = cal_.knockRetardStep + std::max(0.0f, cal_.knockRetardProp) * (lv / thr - 1.0);
                } else if (lv > 0 && lv < 1.5 * std::max(1e-6, noiseN_[i][col] > 0 ? noiseEst_[i][col] : lv)) {
                    // a clean combustion: the background (an outlier - knock below the threshold - is left out)
                    noiseEst_[i][col] += (lv - noiseEst_[i][col]) * (noiseN_[i][col] < 20 ? 1.0 / (noiseN_[i][col] + 1) : 0.05);
                    ++noiseN_[i][col];
                }
                levelSum += lv; ++levelN;
            }
            knockSeqSeen_[i] = s.knockSeq[i];
        }
        knockNoise[i] = noiseN_[i][col] > 0 ? noiseEst_[i][col] : 0.0;
        if (event) {
            knockRetard[i] = std::min((double)cal_.knockMaxRetard, knockRetard[i] + added); ++knockEvents; anyEvent = true;
            // knock learning: part of the step goes into the cell (bilinear, like the LTFT)
            if (cal_.knockLearn && !cal_.knockLearned.locked) {
                Table2D& t = cal_.knockLearned;
                const CellWeights w = tableWeights(t, rpm, mapUsed);
                const int iy[2] = {w.iy0, w.iy1}, ix[2] = {w.ix0, w.ix1};
                const double wy[2] = {1 - w.wy, w.wy}, wx[2] = {1 - w.wx, w.wx};
                for (int a = 0; a < 2; ++a)
                    for (int b = 0; b < 2; ++b) {
                        if ((a && iy[1] == iy[0]) || (b && ix[1] == ix[0])) continue;
                        float& cell = t.v[iy[a]][ix[b]];
                        cell = (float)clampv(cell + cal_.knockLearnRate * added * wy[a] * wx[b], 0.0, (double)cal_.knockMaxRetard);
                    }
                ++knockLearnSeq;
            }
        }
        else knockRetard[i] = std::max(0.0, knockRetard[i] - cal_.knockRecover * dt);
        if (!cal_.knockControl || i >= ports_) knockRetard[i] = 0;
    }
    // the learned retard gives back slowly while the cell in use stays clean (after 2 s without knock)
    cleanT_ = anyEvent ? 0.0 : cleanT_ + dt;
    if (cal_.knockLearn && !cal_.knockLearned.locked && on && cleanT_ > 2.0) {
        Table2D& t = cal_.knockLearned;
        const CellWeights w = tableWeights(t, rpm, mapUsed);
        const int iy[2] = {w.iy0, w.iy1}, ix[2] = {w.ix0, w.ix1};
        const double wy[2] = {1 - w.wy, w.wy}, wx[2] = {1 - w.wx, w.wx};
        for (int a = 0; a < 2; ++a)
            for (int b = 0; b < 2; ++b) {
                float& cell = t.v[iy[a]][ix[b]];
                cell = (float)std::max(0.0, cell - cal_.knockLearnDecay * dt * wy[a] * wx[b]);
            }
        if (time_ - knockSeqT_ > 0.5) { ++knockLearnSeq; knockSeqT_ = time_; }
    }
    knockLearnNow = cal_.knockLearn && cal_.knockControl ? tableLookup(cal_.knockLearned, rpm, mapUsed) : 0.0;
    // sensor plausibility: above 2000 rpm the engine's own noise must show - a quiet sensor is disconnected / dead
    // (the mean level of the combustions over each second at speed)
    if (sparkEngine && cal_.knockControl && rpm > 2000.0) {
        quietSum_ += levelSum; quietN_ += levelN; quietT_ += dt;
        if (quietT_ >= 1.0) {
            if (quietN_ > 0) knockSensorFault = quietSum_ / quietN_ < cal_.knockMinNoise;
            quietSum_ = quietT_ = 0; quietN_ = 0;
        }
    } else { quietSum_ = quietT_ = 0; quietN_ = 0; }
    if (!cal_.knockControl || !sparkEngine) knockSensorFault = false;
    for (int i = 0; i < kMaxCyl; ++i) {
        cmd.cylRetard[i] = i < ports_ ? knockRetard[i] + knockLearnNow : 0.0;
        // failed knock sensor: no knock detection -> a fixed safety retard instead
        if (cal_.knockControl && sparkEngine && (s.fallback[kSnsKnock] || knockSensorFault) && i < ports_)
            cmd.cylRetard[i] = std::max(cmd.cylRetard[i], 0.5 * cal_.knockMaxRetard);
    }
    knockSeqInit_ = true;
}

// ---- torque management: the ECU estimates the torque from the cylinder air charge (% of a full naturally
//      aspirated charge) and holds it under a limit per gear. With drive-by-wire a throttle cap integrates towards
//      the limit (clean); what is still above it right now is taken off with retard and then spark cuts.
void Ecu::torqueStep(double dt, const SensorReadings& s, double rpm, double tpsPct, bool dbw, bool running) {
    const double gear = s.fallback[kSnsGear] ? 0.0 : s.value[kSnsGear];
    const double full = 101325.0 * vdCyl_ / (kRgas * 298.0);
    tqLoad = full > 0 ? airEstimate(s, rpm, tpsPct) / full * 100.0 : 0.0;
    tqLimit = 0; tqReduction = 0; tqRetard_ = 0; tqCut_ = 0;
    if (!cal_.torqueMgmt || !running || gear < 0.5 || rpm < 1000.0) {
        tqThrCap = std::min(1.0, tqThrCap + dt * 2.0);
        return;
    }
    tqLimit = std::max(5.0, curveLookup(cal_.tqLimitGear, gear));
    const double over = tqLoad - tqLimit;
    if (dbw) tqThrCap = clampv(tqThrCap - over * std::max(0.0f, cal_.tqThrottleRate) * dt, 0.03, 1.0);
    else tqThrCap = 1.0;
    const double red = tqLoad > 1.0 ? clampv(over / tqLoad, 0.0, 0.95) : 0.0;
    tqReduction = red;
    // retard takes off the first ~15 % (a full retard costs about that much torque), dropped sparks the rest
    // (each dropped spark removes its cylinder's share)
    const double byRetard = std::min(red, 0.15);
    tqRetard_ = byRetard / 0.15 * std::max(0.0f, cal_.tqMaxRetard);
    tqCut_ = std::min(std::max(0.0, (red - byRetard) / (1.0 - byRetard)), clampv((double)cal_.tqMaxCut, 0.0, 1.0));
}

// ---- boost control: target from rpm x throttle (x gear), feed-forward from the wastegate spring + PID on the
//      MAP sensor -> solenoid duty. Overboost and boost cut work as fuel cuts.
void Ecu::boostStep(double dt, const SensorReadings& s, double rpm, double tpsPct) {
    boostBar = (mapUsed - baro()) / 100.0;
    const double rate = (boostBar - prevBoost_) / std::max(1e-4, dt);
    prevBoost_ = boostBar;
    boostRate_ += (rate - boostRate_) * std::min(1.0, dt / 0.03);
    const bool turbo = p_.induction == Induction::Turbo;
    const bool vgt = turbo && p_.vgt;
    const bool ctl = turbo && (cal_.boostControl || vgt) && !holdIac;
    // (a diesel has no throttle: its boost target is read over the pedal)
    const double loadAxis = isDiesel(p_) ? s.value[kSnsAPP] : tpsPct;
    double target = 0;
    if (ctl) target = std::max(0.0, tableLookup(cal_.boostTarget, rpm, loadAxis)) * curveLookup(cal_.boostGear, s.value[kSnsGear]) * 0.01;
    if (actBoost_ || limp) target = 0;   // back to the wastegate spring - the ECU cannot hold boost lower than that
    boostTargetBar = target;
    if (!ctl) { cmd.wgDuty = -1; boostI_ = 0; }
    else if (vgt) {
        // VGT: the duty closes the vanes (more boost, more back pressure). PID on the boost from a half-closed
        // starting point; the integral only runs while the output is not pinned at an end (no wind-up)
        if (target <= 0.02 || s.fallback[kSnsMAP]) { cmd.wgDuty = 0; boostI_ = 0; }
        else {
            const double err = target - boostBar;
            const double out = 0.5 + cal_.boostKp * err + boostI_ - cal_.boostKd * boostRate_;
            const double hi = clampv((double)cal_.wgDutyMax, 0.0, 1.0);
            if ((out > 0.0 || err > 0) && (out < hi || err < 0)) boostI_ = clampv(boostI_ + cal_.boostKi * err * dt, -0.5, 0.5);
            cmd.wgDuty = clampv(out, 0.0, hi);
        }
    }
    else if (target <= 0.02 || s.fallback[kSnsMAP]) { cmd.wgDuty = 0; boostI_ = 0; }
    else {
        const double spring = std::max(0.05, (double)p_.wastegateBar);
        // the solenoid bleeds the actuator signal: it sees boost x (1 - 0.9 duty), so the spring holds spring / (1 - 0.9 duty)
        const double ff = target > spring ? (1.0 - spring / target) / 0.9 : 0.0;
        const double err = target - boostBar;
        if (boostBar > 0.5 * target) boostI_ = clampv(boostI_ + cal_.boostKi * err * dt, -0.4, 0.4);   // no wind-up while spooling
        cmd.wgDuty = clampv(ff + cal_.boostKp * err + boostI_ - cal_.boostKd * boostRate_, 0.0, clampv((double)cal_.wgDutyMax, 0.0, 1.0));
    }
    if (target > 0.02 && boostBar > target + cal_.overboostMargin) overboostT_ += dt; else overboostT_ = 0;
    if (overboostT_ > cal_.overboostTime) overboostCut = true;
    else if (overboostCut && boostBar < target) overboostCut = false;
    if (boostBar > cal_.boostCutBar) boostCut = true;
    else if (boostBar < cal_.boostCutBar - 0.15) boostCut = false;
    if (!isBoosted(p_) || holdIac) overboostCut = boostCut = false;
}

// ---- motorsport (Phase 5): launch control (2-step), the clutch-in limiters while moving (3-step / flat shift),
//      the shift cut, rolling anti-lag, traction control and the nitrous controller. Everything works through
//      the spark (cut share, retard), the fuel (cut share, enrichment) and the nitrous solenoid.
void Ecu::motorsportStep(double dt, const SensorReadings& s, double rpm, double tpsPct, bool running) {
    const DigitalInputs& in = s.in;
    const double vss = s.fallback[kSnsVSS] ? 0.0 : s.value[kSnsVSS];
    const bool standing = vss <= cal_.launchMaxSpeed;
    msCut_ = 0; msRetard_ = 0; msEnrich_ = 0; msTimingOn_ = false;
    cmd.fuelCutFraction = 0;
    launchState = kLaunchOff;
    launchLimitRpm = 0;

    // ---- launch / shift limiters (one at a time, in this order)
    if (in.shift && !prevShift_) shiftCutT_ = cal_.shiftCutTime;
    prevShift_ = in.shift;
    shiftCutT_ = std::max(0.0, shiftCutT_ - dt);
    const bool armedTps = tpsPct >= cal_.launchMinTps;
    // flat shift: the rpm where the clutch went in (at full throttle, moving) is held until it comes out
    if (cal_.clutchMovingMode == 2 && in.clutch && !standing && armedTps && running) {
        if (!flatLatched_) { flatLatched_ = true; flatRpm_ = rpm; }
    } else flatLatched_ = false;
    // rolling anti-lag: the rpm where the button went in is held, with anti-lag timing, to build boost on the move
    if (cal_.rollingAls && in.rollingAls && vss >= cal_.rollingAlsMinSpeed && tpsPct >= cal_.launchMinTps && running && !limp) {
        if (!rollLatched_) { rollLatched_ = true; rollRpm_ = rpm; }
    } else rollLatched_ = false;
    if (cal_.launchControl && (in.clutch || in.transbrake) && standing && armedTps) {
        launchState = kLaunch2Step; launchLimitRpm = cal_.launchRpm;
        msTimingOn_ = true; msTiming_ = cal_.launchTiming; msEnrich_ = cal_.launchEnrich;
    } else if (cal_.clutchMovingMode == 1 && in.clutch && !standing && armedTps) {
        launchState = kLaunch3Step; launchLimitRpm = cal_.threeStepRpm;
        msTimingOn_ = true; msTiming_ = cal_.launchTiming; msEnrich_ = cal_.launchEnrich;
    } else if (flatLatched_) {
        launchState = kLaunchFlatShift; launchLimitRpm = flatRpm_ + cal_.flatShiftMargin;
        msRetard_ = cal_.flatShiftRetard;
    } else if (cal_.shiftCut && shiftCutT_ > 0 && tpsPct >= cal_.shiftCutMinTps) {
        launchState = kLaunchShiftCut;
        msCut_ = 1.0;
    } else if (rollLatched_) {
        launchState = kLaunchRollingAls; launchLimitRpm = rollRpm_;
        msTimingOn_ = true; msTiming_ = cal_.alsTiming; msEnrich_ = cal_.launchEnrich;
    }
    if (launchLimitRpm > 0) {
        // the cut share ramps from 0 at limit - band to 100 % at limit + band: the revs settle on the limit
        const double band = std::max(30.0f, cal_.launchCutBand);
        const double f = clampv((rpm - (launchLimitRpm - band)) / (2.0 * band), 0.0, 1.0);
        if (cal_.launchCutMode == 1 && p_.fuelSystem == FuelSystem::EFI) cmd.fuelCutFraction = f;
        else msCut_ = f;
    }

    // ---- pit lane speed limiter (S4, Haltech style): armed by its switch below pitArmMax (latched while it is held);
    //      the cut ramps from 0 at limit - band to 100 % at limit + band, retard while active (spark section), a DBW
    //      throttle cap
    if (cal_.pitLimiter && in.pitButton && running) {
        if (!pitLatched_ && vss <= cal_.pitArmMax && !s.fallback[kSnsVSS]) pitLatched_ = true;
    } else pitLatched_ = false;
    pitActive = pitLatched_;
    if (pitActive) {
        const double band = std::max(0.5f, cal_.pitBand);
        const double f = clampv((vss - (cal_.pitSpeed - band)) / (2.0 * band), 0.0, 1.0);
        if (cal_.pitCutMode == 1 && p_.fuelSystem == FuelSystem::EFI) cmd.fuelCutFraction = std::max(cmd.fuelCutFraction, f);
        else msCut_ = std::max(msCut_, f);
    }

    // ---- traction control: driven wheel speed against the vehicle speed
    tcSlip = in.wheelKmh > 3.0 ? (in.wheelKmh - vss) / std::max(vss, 10.0) * 100.0 : 0.0;
    tcTarget = curveLookup(cal_.tcSlipTarget, vss);
    const bool tcOn = cal_.tractionControl && running && !s.fallback[kSnsVSS];
    if (tcOn) {
        const double err = tcSlip - tcTarget;
        const double pTerm = cal_.tcKp * err;
        // anti-windup: no further integration while the P term alone already saturates the output, and the
        // integrator lets go quickly once the tyres have hooked up (a wound-up integrator bogs the engine)
        if (!(err > 0 && pTerm >= 1.0)) tcI_ += cal_.tcKi * err * (err < 0 ? 3.0 : 1.0) * dt;
        tcI_ = clampv(tcI_, 0.0, 1.0);
        tcReduction = clampv(pTerm + tcI_, 0.0, 1.0);
    } else { tcI_ = 0; tcReduction = 0; }
    // the first 40 % of the reduction is retard (smooth), the rest cuts sparks (strong; on a turbo engine the
    // retard alone even feeds the turbine)
    tcRetard = std::min(1.0, tcReduction / 0.4) * cal_.tcMaxRetard;
    tcCut = clampv((tcReduction - 0.4) / 0.6, 0.0, 1.0) * clampv((double)cal_.tcMaxCut, 0.0, 1.0);

    // ---- nitrous: armed, full throttle, inside the rpm window, warm, not limiting - then after a delay
    //      the solenoid opens progressively (start duty -> 100 % over the ramp time)
    const bool lean = !s.fallback[kSnsWideband] && s.value[kSnsWideband] > cal_.n2oLeanLambda;
    n2oLeanT_ = (lean && cmd.n2oDuty > 0 && n2oOnT_ > cal_.n2oDelay + 0.3) ? n2oLeanT_ + dt : 0.0;
    if (n2oLeanT_ > 0.2) n2oLeanLock = true;                  // lean while spraying: off until the throttle is lifted
    if (tpsPct < cal_.n2oMinTps) n2oLeanLock = false;
    const bool n2oOk = p_.nitrous && in.n2oArm && running && tpsPct >= cal_.n2oMinTps && rpm >= cal_.n2oMinRpm &&
                       rpm <= cal_.n2oMaxRpm && s.value[kSnsECT] >= cal_.n2oMinEct && vss >= cal_.n2oMinSpeed &&
                       launchState == kLaunchOff && !limiterOn_ && !limp && !shutdown && !n2oLeanLock;
    n2oOnT_ = n2oOk ? n2oOnT_ + dt : 0.0;
    double duty = 0;
    if (n2oOnT_ > cal_.n2oDelay) {
        const double u = cal_.n2oRampTime > 0.01f ? clampv((n2oOnT_ - cal_.n2oDelay) / cal_.n2oRampTime, 0.0, 1.0) : 1.0;
        duty = lerp(clampv(cal_.n2oStartPct * 0.01, 0.0, 1.0), 1.0, u);
    }
    cmd.n2oDuty = duty;
}

// ---- auxiliary outputs (S4): radiator fan, fuel pump speed, A/C (idle-up, clutch, cuts), water / methanol duty,
//      intercooler spray, shift light
void Ecu::auxStep(double dt, const SensorReadings& s, double rpm, double tpsPct, bool running) {
    const DigitalInputs& in = s.in;
    const double ect = s.value[kSnsECT];
    keyOnT_ = in.keyOn ? keyOnT_ + dt : 0.0;

    // ---- A/C: request -> idle-up and a valve step at once, the clutch after the delay; cut on full throttle (and a
    //      while after), high revs, a hot engine, revs sagging towards a stall
    // (a stall cut holds for the cut time too: let straight back in, the clutch hunted - in, dip, out, in again)
    if (tpsPct >= cal_.acCutTps || (in.acRequest && running && rpmIdle_ < cal_.acMinRpm)) acCutT_ = cal_.acCutTime;
    else acCutT_ = std::max(0.0, acCutT_ - dt);
    const bool acOk = in.acRequest && running && acCutT_ <= 0.0 && rpm < cal_.acCutRpm && ect < cal_.acCutEct &&
                      !limp && !shutdown;
    acReqT_ = acOk ? acReqT_ + dt : 0.0;
    cmd.acClutch = acOk && acReqT_ >= cal_.acDelay;
    acIdleUpNow_ = acOk ? cal_.acIdleUp : 0.0;

    // ---- radiator fan
    double fan = -1;
    if (cal_.fanMode == 1) {
        if (ect > cal_.fanOnC) fanLatch_ = true; else if (ect < cal_.fanOffC) fanLatch_ = false;
        fan = fanLatch_ ? 1.0 : 0.0;
    } else if (cal_.fanMode == 2) fan = clampv(curveLookup(cal_.fanDuty, ect) * 0.01, 0.0, 1.0);
    if (fan >= 0.0 && cmd.acClutch) fan = std::max(fan, clampv(cal_.fanAcMin * 0.01, 0.0, 1.0));
    // run-on: the ECU keeps its relay after the key goes off while the coolant is hot
    if (fan >= 0.0) {
        if (in.keyOn) { fanRunT_ = 0; lastFan_ = fan; }
        else { fanRunT_ += dt; fan = (fanRunT_ < cal_.fanRunOn && ect > cal_.fanOffC) ? std::max(lastFan_, 0.5) : 0.0; }
    }
    cmd.fanDuty = fan;
    auxFf_ = (acOk ? cal_.acIacStep : 0.0) + cal_.fanIdleUp * std::max(0.0, fan);

    // ---- fuel pump: prime after key on, then only with the engine turning
    double pump = 1.0;
    const bool turning = rpm > 50.0 || afterStart_ > 0.0;
    if (cal_.pumpMode == 0) pump = in.keyOn ? 1.0 : 0.0;
    else if (!in.keyOn) pump = 0.0;
    else if (!turning && keyOnT_ > cal_.pumpPrime) { pump = 0.0; pumpI_ = 0; }
    else if (!turning) pump = 1.0;
    else {
        const double ff = curveLookup(cal_.pumpDuty, injDuty * 100.0) * 0.01;
        if (cal_.pumpMode == 1) pump = ff;
        else {
            // closed loop on the pressure across the injectors (fuel pressure sensor gauge - manifold gauge)
            const double err = cal_.pumpTargetBar - (s.value[kSnsFuelP] - (mapUsed - baro()) / 100.0);
            if (!s.fallback[kSnsFuelP]) pumpI_ = clampv(pumpI_ + cal_.pumpKi * 0.01 * err * dt, -1.0, 1.0);
            pump = s.fallback[kSnsFuelP] ? 1.0 : ff + cal_.pumpKp * 0.01 * err + pumpI_;
        }
        pump = clampv(pump, clampv(cal_.pumpMinDuty * 0.01, 0.0, 1.0), 1.0);
    }
    cmd.pumpDuty = pump;

    // ---- water / methanol
    double wmi = 0;
    if (cal_.wmiEnable && p_.wmiFitted && running && ect >= cal_.wmiMinEct)
        wmi = clampv(tableLookup(cal_.wmiMap, rpm, mapUsed) * 0.01, 0.0, 1.0);
    cmd.wmiDuty = wmi;

    // ---- intercooler spray: the button, or automatic - hot charge under load, a burst of at most icSprayMaxTime, then
    //      off until the throttle has come back below the threshold
    bool spray = in.sprayButton;
    if (cal_.icSprayMode == 1 && p_.icSprayFitted && running) {
        const bool want = s.value[kSnsIAT] > cal_.icSprayIat && tpsPct >= cal_.icSprayMinTps;
        if (want && !sprayLock_) { sprayT_ += dt; if (sprayT_ > cal_.icSprayMaxTime) sprayLock_ = true; }
        if (tpsPct < cal_.icSprayMinTps) { sprayT_ = 0; sprayLock_ = false; }
        spray = spray || (want && !sprayLock_);
    }
    cmd.icSpray = spray && p_.icSprayFitted;

    // ---- shift light: 5 stages over the range below the shift point, flashing at it
    shiftStage = 0; shiftFlash = false;
    if (cal_.shiftLight) {
        const double gear = s.fallback[kSnsGear] ? 0.0 : s.value[kSnsGear];
        shiftRpmNow = curveLookup(cal_.shiftRpm, gear);
        const double r0 = shiftRpmNow - std::max(100.0f, cal_.shiftRange);
        if (rpm >= r0) shiftStage = std::min(5, 1 + (int)((rpm - r0) / (std::max(100.0f, cal_.shiftRange) / 5.0)));
        shiftFlash = rpm >= shiftRpmNow;
    }
}

// ---- fuel trims: STFT integrates the wideband error in closed loop and decays in open loop; the LTFT table
//      slowly takes over what the STFT keeps correcting in a load cell, so it is there next time (open loop too)
void Ecu::fuelTrimStep(double dt, const SensorReadings& s, double rpm, bool running) {
    const bool efi = p_.fuelSystem == FuelSystem::EFI;
    const bool ltftOn = efi && cal_.ltftLearn;
    ltftNow = ltftOn ? tableLookup(cal_.ltft, rpm, mapUsed) : 0.0;
    // with auto-tune on, learning the VE map IS the closed loop (two integrators on one error would fight)
    // (a Lambda-K / KE-Jetronic: the lambda module trims the frequency valve / the actuator - E2)
    const bool mechLam = p_.fuelSystem == FuelSystem::Mechanical && (p_.mechType == 1 || p_.mechType == 2);
    closedLoop = (efi || mechLam) && cal_.closedLoop && (!cal_.autoTune || mechLam) && targetAfr > 13.5 && s.value[kSnsECT] > cal_.clMinEct &&
                 afterStart_ > cal_.clDelay && sinceTransient_ > 0.5 * cal_.clDelay && mapUsed < cal_.clMaxMap && running && fuelling_;
    // misfires: unburned fuel makes the lambda sensor read lean - fuel adaptation is held while they happen
    if (s.in.misfireCount != misfireSeen_) { if (misfireSeen_ >= 0) sinceMisfire_ = 0; misfireSeen_ = s.in.misfireCount; }
    else sinceMisfire_ += dt;
    if (closedLoop && sinceMisfire_ > 0.5) {
        if (!s.fallback[kSnsWideband]) stft += cal_.stftGain * (s.value[kSnsWideband] / targetLambda - 1.0) * 100.0 * dt;
        else if (!s.fallback[kSnsO2]) stft += (s.value[kSnsO2] > 0.45 ? -8.0 : 8.0) * dt;
        else closedLoop = false;
    }
    if (!closedLoop) stft *= std::exp(-dt / 0.5);
    stft = clampv(stft, -(double)cal_.stftLimit, (double)cal_.stftLimit);
    // EVAP purge (S7): the vapour concentration learned from what the trim keeps correcting while purging - handed
    // over from the STFT like the LTFT is (the fuel it takes off the injectors replaces the trim's share)
    if (closedLoop && purging && cal_.purgeLearn && purgeAirEst > 0.02 && sinceMisfire_ > 0.5) {
        const double fuelGs = std::max(0.05, airFlowGs / std::max(5.0, targetAfr > 0 ? targetAfr : stoichEcu));
        const double rate = clampv(1.0 * dt, 0.0, 1.0);   // per s of the trim moved (chosen)
        const double dConc = -stft * 0.01 * fuelGs / purgeAirEst * rate;
        const double before = purgeConc;
        purgeConc = clampv(purgeConc + dConc, 0.0, 2.0);
        stft += (purgeConc - before) * purgeAirEst / fuelGs * 100.0;
    }
    purgeFuelEst = purging ? purgeConc * purgeAirEst : 0.0;
    // (the long-term trim does not learn while purging: the vapour would be learned as an injector / air error)
    if (closedLoop && ltftOn && !cal_.ltft.locked && sinceTransient_ > cal_.clDelay && !purging) {
        const double move = stft * clampv(cal_.ltftRate * dt, 0.0, 1.0);
        Table2D& t = cal_.ltft;
        const CellWeights w = tableWeights(t, rpm, mapUsed);
        const int iy[2] = {w.iy0, w.iy1}, ix[2] = {w.ix0, w.ix1};
        const double wy[2] = {1 - w.wy, w.wy}, wx[2] = {1 - w.wx, w.wx};
        // each corner moves by its weight / sum(weight^2): the interpolated value at this point then moves by `move`
        double sw2 = 0;
        for (int a = 0; a < 2; ++a)
            for (int b = 0; b < 2; ++b)
                if (!((a && iy[1] == iy[0]) || (b && ix[1] == ix[0]))) sw2 += wy[a] * wx[b] * wy[a] * wx[b];
        const double before = tableLookup(t, rpm, mapUsed);
        for (int a = 0; a < 2; ++a)
            for (int b = 0; b < 2; ++b) {
                if ((a && iy[1] == iy[0]) || (b && ix[1] == ix[0])) continue;
                float& cell = t.v[iy[a]][ix[b]];
                cell = (float)clampv(cell + move * wy[a] * wx[b] / std::max(1e-6, sw2), -(double)cal_.ltftLimit, (double)cal_.ltftLimit);
            }
        stft -= tableLookup(t, rpm, mapUsed) - before;   // hand over exactly what the table took (limits may stop it)
        if (time_ - ltftSeqT_ > 0.25) { ++ltftSeq; ltftSeqT_ = time_; }
    }
    if (cal_.autoTune && !mechLam) stft = 0;   // (auto-tune learns the VE map - not with a mechanical system)
    trim = (1.0 + stft * 0.01) * (1.0 + ltftNow * 0.01);
}

// EVAP purge (S7): the valve opens only in closed loop (the lambda control has to see the vapour) on a warm engine,
// after purgeDelay s of it and with manifold vacuum; its duty climbs at purgeRamp % of the table per second and is
// pulled back fast while the short-term trim is near its limit (US 5351193 / US 5682862: duty learned against the
// fuel control authority, lower duty for richer vapour). The ECU's estimate of the purge air: its valve flow figure x
// the valve's duty / pressure-ratio shape.
void Ecu::purgeStep(double dt, const SensorReadings& s, double rpm) {
    const bool fitted = p_.fuelSystem == FuelSystem::EFI && hasEvap(p_);
    purgeClT_ = closedLoop ? purgeClT_ + dt : 0.0;
    const bool enable = fitted && closedLoop && purgeClT_ >= cal_.purgeDelay && s.value[kSnsECT] >= cal_.purgeMinEct &&
                        mapUsed < baro() - 5.0;
    if (!enable) purgeRampF = std::max(0.0, purgeRampF - dt / 0.1);
    else if (std::fabs(stft) > cal_.purgeTrimLimit) purgeRampF = std::max(0.0, purgeRampF - 0.5 * dt);
    else purgeRampF = std::min(1.0, purgeRampF + std::max(0.0f, cal_.purgeRamp) * 0.01 * dt);
    const double duty = fitted ? clampv(tableLookup(cal_.purgeMap, rpm, mapUsed) * 0.01 * purgeRampF, 0.0, 1.0) : 0.0;
    cmd.purgeDuty = duty;
    purging = duty > kPurgeDeadDuty;
    purgeAirEst = purging ? std::max(0.0f, cal_.purgeFlowGs) * purgeFlowShape(duty, mapUsed / std::max(1.0, baro())) : 0.0;
}

double Ecu::coldFactor(const SensorReadings& s) const { return 1.0 - smoothstep(15.0, 75.0, s.value[kSnsECT]); }

void Ecu::update(double dt, const SensorReadings& s, bool starter) {
    time_ += dt;
    const bool efi = p_.fuelSystem == FuelSystem::EFI;
    const bool carb = p_.fuelSystem == FuelSystem::Carburetor;
    const bool diesel = isDiesel(p_);
    // mechanical injection (E2): the ECU has no hand in the fuel - except a KE-Jetronic's actuator (all of its
    // corrections and the fuel cuts) and the idle air valve it drives; a Lambda-K's lambda module only trims
    const bool ke = p_.fuelSystem == FuelSystem::Mechanical && p_.mechType == 2;
    const bool noFuelCtl = carb || (p_.fuelSystem == FuelSystem::Mechanical && !ke);
    const bool ecuIdle = efi || ke;
    cmd.syncLost = s.fallback[kSnsCKP];
    // trigger decoder: no crank sync -> no spark / fuel; no cycle phase (cam not synced, no cam sensor or it failed)
    // -> injection twice per cycle (semi-sequential) unless batch fire is what the calibration asks for anyway
    cmd.syncLost = cmd.syncLost || !s.in.crankSync;
    {
        const bool phase = !s.fallback[kSnsCMP] && s.in.camSync;
        const int want = clampv((int)cal_.injMode, 0, kInjModeCount - 1);
        cmd.injMode = want == kInjBatch ? kInjBatch : (phase ? want : kInjSemiSequential);
    }
    cmd.batchFire = cmd.injMode != kInjSequential;
    const double rpm = s.value[kSnsCKP];
    const double pedal = s.value[kSnsAPP] * 0.01;
    const double tpsPct = s.value[kSnsTPS];
    const double cold = coldFactor(s);

    // ---- MAP: sensor, or an alpha-N estimate from the throttle when it is implausible
    if (!s.fallback[kSnsMAP]) mapUsed = s.value[kSnsMAP];
    else mapUsed = baro() * clampv(0.25 + 0.95 * std::pow(tpsPct * 0.01, 0.6), 0.2, 1.0);

    // ---- the ECU's own air flow (g/s, from what it last calculated per event) for the charge temperature estimate,
    //      and the injection angle for this operating point (S1 / S2)
    {
        const double events = ports_ * std::max(0.0, rpm) / (60.0 * revsPerEvent_);
        const double gs = rpm > 50.0 ? airPerCyl * events : 0.0;
        airFlowGs += (gs - airFlowGs) * std::min(1.0, dt / 0.2);
        injAngle = tableLookup(cal_.injTiming, rpm, mapUsed);
        injRefFrac = 0.5 * clampv((int)cal_.injTimingRef, 0, kInjRefCount - 1);
    }

    // ---- transients: throttle opening rate (acceleration enrichment), MAP rate (auto-tune steadiness)
    tpsRate_ += ((tpsPct - prevTps_) / std::max(1e-4, dt) - tpsRate_) * (1.0 - std::exp(-dt / 0.03));
    prevTps_ = tpsPct;
    mapRate_ += ((mapUsed - prevMap_) / std::max(1e-4, dt) - mapRate_) * (1.0 - std::exp(-dt / 0.05));
    mapRateSlow_ += ((mapRate_) - mapRateSlow_) * (1.0 - std::exp(-dt / 0.15));   // sustained MAP rise, not idle pulsation
    prevMap_ = mapUsed;
    aeNow_ *= std::exp(-dt / std::max(0.02, (double)cal_.accelDecay));
    aeTps_ *= std::exp(-dt / std::max(0.02, (double)cal_.accelDecay));
    if (tpsRate_ > 0) {
        double ae = curveLookup(cal_.accel, tpsRate_) * 0.01 * (1.0 + (cal_.accelColdMult - 1.0) * cold);
        aeNow_ = std::max(aeNow_, ae);
        aeTps_ = std::max(aeTps_, ae);
    }
    // MAP-rate enrichment: catches air increases the throttle does not show (idle valve opening to catch a
    // falling idle, a dashpot) - the MAP sensor lags the port, so speed density alone runs lean there
    // (the fast rate only while the revs are falling - catching a sagging idle; at a steady idle the manifold
    //  pulsation would make the fast rate enrich all the time, so there only the sustained rate counts)
    // Not where the MAP is not the load signal (alpha-N, individual throttle bodies): there the MAP pulses with
    // every intake stroke, and on a lumpy big-cam idle (revs falling half the time) it enriched by up to 40 % all
    // the time - the idle ran at lambda 0.75, misfired, and a tip-in on top of that drowned the engine
    const bool mapIsLoad = !s.fallback[kSnsMAP] && cal_.loadMode != LoadMode::AlphaN &&
                           !(cal_.loadMode == LoadMode::Hybrid && tpsPct >= cal_.hybridTpsHi);
    const double mapRise = rpmRate_ < -300.0 ? std::max(mapRate_, mapRateSlow_) : mapRateSlow_;
    if (mapIsLoad && mapRise > 20.0 && s.value[kSnsCKP] > 400.0 && tpsPct < 2.0 && !holdIac)   // (not on the calibration rig)
        aeNow_ = std::max(aeNow_, std::min(0.4, 0.004 * (mapRise - 20.0)) * (1.0 + (cal_.accelColdMult - 1.0) * cold));
    accel = aeNow_;
    sinceCut_ += dt;
    closedFor_ = tpsPct < 1.0 ? closedFor_ + dt : 0.0;
    // port wall dryness: builds up during a fuel cut (dry after ~0.6 s), recovers once fuel flows again;
    // repeated short cuts add up instead of each starting from wet walls
    if (wasCut_) portDry_ = std::min(1.0, portDry_ + dt / 0.6);
    else portDry_ *= std::exp(-dt / std::max(0.02, (double)cal_.dfcoExitDecay));

    // a real transient: the throttle moving, a large MAP swing or real (throttle) acceleration enrichment - not the
    // MAP-rate enrichment with which the ECU itself catches a sagging idle: that is idle control, and resetting the
    // closed loop on every idle dip would keep a hunting idle out of closed loop for good
    sinceTransient_ = (std::fabs(tpsRate_) > 60.0 || std::fabs(mapRate_) > 150.0 || aeTps_ > 0.05) ? 0.0 : sinceTransient_ + dt;
    // idle control works on the speed averaged over about one firing interval: the speed ripple between two firings
    // made the idle spark jump from cycle to cycle (rough idle, "dung") and the valve twitch; real dips are not delayed
    {
        const double fire = 60.0 * revsPerEvent_ / (std::max(rpm, 300.0) * std::max(1, ports_));
        const double tau = clampv(fire, 0.005, 0.08);
        rpmIdle_ += (rpm - rpmIdle_) * (1.0 - std::exp(-dt / tau));
    }
    const double d = dt > 0 ? (rpm - prevRpm_) / dt : 0.0;
    prevRpm_ = rpm;
    // ---- fuel: alcohol content from the flex fuel sensor (or the calibration's fallback) -> stoichiometric AFR
    //      and density (by mass / volume of the blend), and the flex corrections looked up over it
    {
        flexLive = p_.flexSensor && !s.fallback[kSnsFlex];
        flexPct = clampv(flexLive ? s.value[kSnsFlex] : (double)cal_.flexFallbackPct, 0.0, 100.0);
        const double v = flexPct * 0.01;
        const double mg = (1.0 - v) * 0.745, ma = v * 0.790;
        const double wa = ma / std::max(1e-6, mg + ma);
        stoichEcu = std::max(3.0, (1.0 - wa) * cal_.stoichGasoline + wa * cal_.stoichAlcohol);
        densityEcu = mg + ma;
        flexCold = curveLookup(cal_.flexCold, flexPct) * 0.01;
    }
    rpmRate_ += (d - rpmRate_) * (1.0 - std::exp(-dt / 0.12));
    afterStart_ = rpm < 300 ? 0.0 : afterStart_ + dt;
    const bool running = rpm > 380 && !starter;
    const bool dbw = p_.comp.throttleType == ThrottleType::DriveByWire;

    // ---- protection (decides the actions), then boost control (needs them)
    protectionStep(dt, s, rpm, tpsPct, running);
    boostStep(dt, s, rpm, tpsPct);

    // ---- cam control: VTEC on rpm + load with hysteresis (part-throttle cruising stays on the economical low
    //      cam), VTC intake advance from its map
    if (p_.vtec && !limp) {
        const bool loadOk = mapUsed >= cal_.vtecMinMap && s.value[kSnsECT] >= cal_.vtecMinEct;
        if (!cmd.vtec && loadOk && rpm > cal_.vtecRpm) cmd.vtec = true;
        else if (cmd.vtec && (rpm < cal_.vtecRpm - cal_.vtecHyst || mapUsed < cal_.vtecMinMap - 10.0)) cmd.vtec = false;
    } else cmd.vtec = false;
    cmd.vtcAdvance = p_.vtc ? clampv(tableLookup(cal_.vtcMap, rpm, mapUsed), 0.0, (double)std::max(0.0f, p_.vtcRange)) : 0.0;

    // ---- gear-based control: rev limit and spark trim per gear (gear position sensor)
    const double gear = s.fallback[kSnsGear] ? 0.0 : s.value[kSnsGear];
    const bool gearCtl = cal_.gearControl && gear >= 0.5;
    double revLim = p_.revLimit;
    if (gearCtl) { const double gl = curveLookup(cal_.gearRevLimit, gear); if (gl > 500.0) revLim = std::min(revLim, gl); }
    gearLimitRpm = revLim;

    // ---- rev limiter: hard limit at the rev limit, plus an rpm cap for fuel limitation / limp mode
    //      (and for a throttle limitation the cable throttle cannot do)
    if (rpm > revLim) limiterOn_ = true;
    else if (rpm < revLim - 150) limiterOn_ = false;
    const bool capWanted = actFuel_ || limp || (actThrottle_ && !dbw);
    const double cap = std::max(1500.0f, cal_.limpRpm);
    if (capWanted && rpm > cap) capLimiter_ = true;
    else if (!capWanted || rpm < cap - 150) capLimiter_ = false;
    cmd.limiter = limiterOn_ || capLimiter_;
    const bool limFuel = limiterOn_ && (p_.limiter == Limiter::FuelCut || diesel) && !noFuelCtl;   // (a diesel has no spark to cut)
    const bool otherCut = capLimiter_ || overboostCut || boostCut;
    cmd.fuelCut = !noFuelCtl && (limFuel || otherCut || shutdown);
    cmd.sparkCut = (limiterOn_ && !limFuel) || shutdown || (noFuelCtl && otherCut);
    // soft limiter: retard and a growing share of cut sparks over the last band before the hard limit
    const double band = cal_.softLimitBand;
    const double soft = band > 1.0 ? clampv((rpm - (revLim - band)) / band, 0.0, 1.0) : 0.0;
    cmd.cutFraction = soft * clampv((double)cal_.softLimitCut, 0.0, 1.0);
    // launch / shift limiters, traction control, nitrous
    motorsportStep(dt, s, rpm, tpsPct, running);
    auxStep(dt, s, rpm, tpsPct, running);
    torqueStep(dt, s, rpm, tpsPct, dbw, running);
    cmd.cutFraction = std::max(cmd.cutFraction, std::max(std::max(msCut_, tcCut), tqCut_));

    // ---- spark: ignition map + temperature corrections (per-cylinder trims added by the engine)
    double adv;
    if (rpm < 400) adv = cal_.crankAdvance;
    else adv = tableLookup(cal_.ignition, rpm, mapUsed) + curveLookup(cal_.iatSpark, s.value[kSnsIAT]) +
               curveLookup(cal_.ectSpark, s.value[kSnsECT]);
    const double idleTarget = curveLookup(cal_.idleTarget, s.value[kSnsECT]) + acIdleUpNow_;   // fast idle when cold (+ A/C idle-up, S4)
    idleTargetNow = idleTarget;
    if (ecuIdle && pedal < 0.02 && rpm > 400 && rpm < idleTarget + 500)      // idle spark control
        adv += clampv((idleTarget - rpmIdle_) * cal_.idleSparkGain, (double)cal_.idleSparkMin, (double)cal_.idleSparkMax);
    adv -= soft * cal_.softLimitRetard;
    if (actRetard_ || limp) adv -= cal_.protRetard;
    if (msTimingOn_ && rpm >= 400) adv = msTiming_;              // launch / 3-step / rolling anti-lag timing
    if (rpm >= 400) adv -= msRetard_ + tcRetard + cal_.n2oRetard * cmd.n2oDuty + tqRetard_;
    if (gearCtl && rpm >= 400) adv += curveLookup(cal_.gearSpark, gear);
    if (rpm >= 400 && !msTimingOn_) adv += curveLookup(cal_.flexSpark, flexPct);   // more knock resistance with alcohol
    if (rpm >= 400 && !msTimingOn_ && cmd.wmiDuty > 0.0) adv += curveLookup(cal_.wmiSpark, cmd.wmiDuty * 100.0);   // (S4: water / methanol)
    if (pitActive && rpm >= 400) adv -= cal_.pitRetard;
    // anti-lag on lift-off: very late spark + a cracked throttle keep the turbine fed
    if (pedal > 0.3) alsTimer_ = 0; else if (pedal < 0.05) alsTimer_ += dt;
    cmd.antiLag = p_.antiLag && p_.induction == Induction::Turbo && p_.ignition && pedal < 0.05 && rpm > cal_.alsMinRpm &&
                  alsTimer_ < cal_.alsMaxTime && !limp;
    cmd.throttleCrack = cmd.antiLag ? clampv(cal_.alsThrottle * 0.01, 0.0, 1.0) : 0.0;
    if (cmd.antiLag) adv = cal_.alsTiming;
    if (launchState == kLaunchRollingAls) cmd.antiLag = true;
    cmd.sparkAdvance = adv;
    // coil dwell from the battery voltage, never more than the allowed share of the time between its sparks
    cmd.dwellMs = std::min(curveLookup(cal_.dwell, s.value[kSnsBattery]),
                           clampv((double)cal_.dwellMaxDuty, 0.05, 0.95) * ComponentModel::coilInterval(p_, std::max(rpm, 100.0)) * 1e3);
    knockStep(dt, s, rpm);

    // ---- drive-by-wire: pedal map and throttle limitation (protection / limp mode)
    throttleLimited = dbw && (actThrottle_ || limp);
    cmd.throttleTarget = -1;
    if (dbw && !holdIac && (!dbwIdentity_ || throttleLimited || s.fallback[kSnsAPP] || tqThrCap < 0.999 || pitActive)) {
        double req = s.fallback[kSnsAPP] ? 0.0 : curveLookup(cal_.dbwMap, s.value[kSnsAPP]) * 0.01;   // failed pedal: idle only
        if (throttleLimited) req = std::min(req, cal_.limpThrottle * 0.01);
        req = std::min(req, tqThrCap);
        if (pitActive) req = std::min(req, clampv(cal_.pitThrottle * 0.01, 0.0, 1.0));   // (S4: pit limiter throttle cap)
        cmd.throttleTarget = clampv(req, 0.0, 1.0);
    }

    // ---- X-tau wall-film model runs continuously: the film keeps evaporating during fuel cut
    tauFilm_ = 0.07 * (1.0 + 1.5 * cold);
    for (int i = 0; i < ports_; ++i) {
        double e = filmEst_[i] * (1.0 - std::exp(-dt / tauFilm_));
        filmEst_[i] -= e;
        evapAcc_[i] += e;
    }

    // ---- idle air control (EFI)
    if (ecuIdle && (holdIac || s.fallback[kSnsMAP])) {
        // calibration run / MAP failure limp mode: the idle valve sits at its nominal opening so the
        // throttle-angle (alpha-N) map describes the total air path
        cmd.iac = kIacNominal;
    } else if (ecuIdle) {
        // drive load: an automatic in gear loads the idle through its converter, against the transbrake like a
        // converter at stall - the ECU opens the idle valve ahead of the dip (neutral / drive switch)
        double ffTarget = 0;
        if (p_.vehicle && s.value[kSnsGear] > 0.5) {
            if (p_.transMode == TransMode::Automatic) ffTarget = 0.05;
            if (s.in.transbrake && p_.transMode != TransMode::Manual) ffTarget = 0.35;
        }
        ffTarget += auxFf_;   // (S4: A/C idle-up step, the fan's load)
        driveFf_ += (ffTarget - driveFf_) * std::min(1.0, dt / 0.12);
        if (!running) { iacI_ = 0.35; cmd.iac = 0.35; }
        else if (pedal < 0.02) {
            double err = clampv(idleTarget - rpmIdle_, -500.0, 500.0);
            sinceRelease_ += dt;
            if (std::fabs(err) < 400 || sinceRelease_ > 2.5) iacI_ = clampv(iacI_ + cal_.idleKi * err * dt, 0.05, 1.0);
            dash_ *= std::exp(-dt / 0.9);
            double floor = std::max(iacI_ * 0.75, dash_);
            // proportional term stronger when the revs are low (stall side) than when they are high
            cmd.iac = clampv(iacI_ + driveFf_ + cal_.idleKp * (err > 0 ? 1.0 : 0.43) * err - cal_.idleKd * rpmRate_, floor + driveFf_, 1.0);
        } else {
            dash_ = std::max(dash_, std::min(1.0, 0.4 + pedal));
            sinceRelease_ = 0;
            cmd.iac = std::max(iacI_, 0.3);
        }
    }

    // ---- diesel: air per stroke as the air mass meter's flow integrated over each crank segment (one firing interval
    //      of crank angle). Dividing the instantaneous flow by the instantaneous speed instead overstated it: at low
    //      speed and full load the crank speed swings +-5 % over a cycle and the fuel is decided near its low point -
    //      the smoke limiter landed at lambda ~1.29-1.33 instead of its 1.38.
    if (diesel) {
        mafAcc_ += s.value[kSnsMAF] * 1e-3 * dt;                           // kg
        mafT_ += std::max(0.0, rpm) * 6.0 * dt;                            // crank degrees
        const double seg = 360.0 * revsPerEvent_ / std::max(1, ports_);
        if (mafT_ >= seg) { mafSeg_ = mafAcc_ * seg / mafT_; mafAcc_ = 0; mafT_ = 0; }
        if (rpm < 50.0) { mafAcc_ = 0; mafT_ = 0; mafSeg_ = 0; }
    }
    // ---- diesel (Package 4): the load is the fuel quantity. Driver demand from the pedal map; an idle governor
    //      (PI on the idle speed) that holds at least the idle fuel; the max-speed governor that takes the fuel
    //      away over the last band before the rev limit; the smoke limiter: never more fuel than the measured air
    //      allows at the smoke lambda. Start of injection from its map over speed and the fuel quantity.
    if (diesel) {
        double q;
        smokeLimited = false;
        if (starter || (!running && rpm < 400)) { q = cal_.dieselStartFuel; qDemand_ = q; dIdleI_ = 0.25 * cal_.dieselStartFuel; }   // start fuel until it runs
        else {
            q = s.fallback[kSnsAPP] ? 0.0 : tableLookup(cal_.dieselFuel, rpm, pedal * 100.0);
            const double err = clampv(idleTarget - rpmIdle_, -400.0, 400.0);
            if (pedal < 0.02) dIdleI_ = clampv(dIdleI_ + cal_.dieselIdleKi * err * dt, 0.0, 0.5 * (double)p_.dieselMaxFuel);
            q = std::max(q, std::max(0.0, dIdleI_ + cal_.dieselIdleKp * err));
            if (cal_.dieselGovBand > 1.0) q *= clampv((revLim - rpm) / cal_.dieselGovBand, 0.0, 1.0);
            qDemand_ = q;   // (the EGR map reads the demand: read after the smoke limiter, less fuel opened the valve, the EGR
                            //  took the place of fresh air and the limiter cut more fuel - a loop that strangled the engine)
            const double qSmoke = airEstimate(s, rpm, tpsPct) * 1e6 / (std::max(1.0f, cal_.smokeLambda) * kDieselStoichEcu);
            if (q > qSmoke) { q = qSmoke; smokeLimited = true; }
            if (actFuel_ || limp) q = std::min(q, 0.5 * (double)p_.dieselMaxFuel);
        }
        cmd.dieselFuelMg = std::max(0.0, q);
        cmd.soi = tableLookup(cal_.soi, std::max(rpm, (double)p_.idleTargetRpm * 0.5), cmd.dieselFuelMg);
        // common rail (D2): the rail pressure target from its map; every pulse's energizing time from its quantity,
        // the measured rail pressure and an assumed chamber pressure (Injector.h) - a cam-driven pump delivers at its
        // fixed rate instead
        const bool cr = p_.dieselInjSystem == 1;
        cmd.railBar = cr ? clampv((double)tableLookup(cal_.railMap, std::max(rpm, (double)p_.idleTargetRpm * 0.5), cmd.dieselFuelMg),
                                  150.0, (double)p_.railMaxBar) : 0.0;
        const double railNow = cr ? (s.fallback[kSnsRail] ? sensorDef(kSnsRail).fallback : std::max(0.0, s.value[kSnsRail])) : 0.0;
        auto durMs = [&](double mg) {   // the injector's open time for a quantity, ms
            if (!cr) return mg / std::max(1.0, (double)p_.dieselInjRate);
            const double full = nozzleFlow(p_, kDieselDensityEcu, railNow * 1e5, kInjAssumedCylBar * 1e5);
            return energizingFor(mg * 1e-6, full) * 1e3;
        };
        const double degPerMs = 6.0 * std::max(rpm, 300.0) * 1e-3;
        // pilot: taken out of the demanded quantity, ahead of the main injection by its own duration plus the dwell
        cmd.pilotMg = 0; cmd.pilotSoi = cmd.soi;
        cmd.pilot2Mg = 0; cmd.pilot2Soi = cmd.soi;
        cmd.postMg = 0; cmd.postSoi = cmd.soi;
        // (rpm limit with 200 rpm of hysteresis: no switching on and off with every wobble of the revs)
        if (rpm > cal_.pilotMaxRpm) pilotRpmOk_ = false;
        else if (rpm < cal_.pilotMaxRpm - 200.0) pilotRpmOk_ = true;
        if (running && cal_.pilotMg > 0 && pilotRpmOk_ && cmd.dieselFuelMg > 2.0 * cal_.pilotMg) {
            cmd.pilotMg = cal_.pilotMg;
            cmd.dieselFuelMg -= cmd.pilotMg;
            const double dwellUs = lerp((double)cal_.pilotDwellIdleUs, (double)cal_.pilotDwellUs,
                                        smoothstep((double)p_.idleTargetRpm, std::max(p_.idleTargetRpm + 100.0, 1500.0), rpm));
            cmd.pilotSoi = cmd.soi + (durMs(cmd.pilotMg) + std::max(0.0, dwellUs) * 1e-3) * degPerMs;
            // (D1, common rail) a second pilot ahead of the first, by its own duration plus its dwell
            if (cr && cal_.pilot2Mg > 0 && cmd.dieselFuelMg > 2.0 * cal_.pilot2Mg) {
                cmd.pilot2Mg = cal_.pilot2Mg;
                cmd.dieselFuelMg -= cmd.pilot2Mg;
                cmd.pilot2Soi = cmd.pilotSoi + (durMs(cmd.pilot2Mg) + std::max(0.0f, cal_.pilot2DwellUs) * 1e-3) * degPerMs;
            }
        }
        // (D1, common rail) a close-coupled post injection after the main: its fuel burns in the main's hot,
        // still-burning gas and oxidises soot (O'Connor & Musculus, Sandia - ICEF2013-19037). Taken out of the demand
        // like the pilots; part load above the idle and below postMaxRpm
        if (cr && running && cal_.postMg > 0 && rpm > p_.idleTargetRpm + 300.0 && rpm < cal_.postMaxRpm && cmd.dieselFuelMg > 4.0 * cal_.postMg) {
            cmd.postMg = cal_.postMg;
            cmd.dieselFuelMg -= cmd.postMg;
            cmd.postSoi = cmd.soi - (durMs(cmd.dieselFuelMg) + std::max(0.0f, cal_.postDwellUs) * 1e-3) * degPerMs;
        }
        fuelling_ = cmd.dieselFuelMg > 0 && !cmd.fuelCut;
        targetAfr = 0;
        // EGR: valve from its map over speed and fuel quantity, only on a warm running engine (none in limp mode)
        // ... held back by the fresh air the MAF measures: below egrMinLambda (air per stroke over the fuel) a trim
        // closes the valve, recovering slowly above it - as diesel ECUs run their EGR on an air-mass target. (Open
        // loop, hot EGR could take the place of nearly all the fresh air: the hot charge breathes less, the EGR share
        // rises, the charge gets hotter.)
        {
            const double airNow = airEstimate(s, rpm, tpsPct);
            const double lamEst = airNow / std::max(1e-9, std::max(0.5, cmd.dieselFuelMg + cmd.pilotMg + cmd.pilot2Mg + cmd.postMg) * 1e-6 * kDieselStoichEcu);
            if (lamEst < cal_.egrMinLambda) egrTrim_ = std::max(0.0, egrTrim_ - dt / 0.3);
            else egrTrim_ = std::min(1.0, egrTrim_ + dt / 2.0);
        }
        cmd.egr = (p_.egrValveDia_mm > 0 && running && !limp && s.value[kSnsECT] >= cal_.egrMinEct)
                      ? clampv(tableLookup(cal_.egrMap, rpm, qDemand_) * 0.01 * egrTrim_, 0.0, 1.0) : 0.0;
        // glow plugs (BorgWarner / BERU technical information): pre-heat from key-on for the time the coolant
        // temperature calls for (the glow lamp is on - wait for it before cranking), heating while cranking a cold
        // engine, post-heat after the start until the coolant reaches afterglowEct or for afterglowTime at most
        // (none when the coolant was already that warm at the start)
        const double ect = s.value[kSnsECT];
        if (!p_.glowPlugs || !p_.ignition) { glowPhase_ = 0; cmd.glow = false; glowLight = false; }
        else {
            if (glowPhase_ == 0) { glowPhase_ = 1; keyT_ = 0; preheatS_ = std::max(0.0, curveLookup(cal_.glowPreheat, ect)); }
            keyT_ += dt;
            if (running && glowPhase_ != 3) { glowPhase_ = 3; afterT_ = 0; afterOk_ = ect < cal_.afterglowEct; }
            else if (!running && glowPhase_ == 3 && rpm < 100) glowPhase_ = 1;   // stalled: heat again for the restart
            if (glowPhase_ == 3) afterT_ += dt;
            const bool pre = glowPhase_ == 1 && keyT_ < preheatS_;
            const bool crankHeat = glowPhase_ == 1 && starter && preheatS_ > 0;
            const bool post = glowPhase_ == 3 && afterOk_ && afterT_ < cal_.afterglowTime && ect < cal_.afterglowEct;
            cmd.glow = pre || crankHeat || post;
            glowLight = pre;
        }
    }

    // ---- EVAP canister purge (S7), then the closed-loop fuel trims (short-term on the wideband, long-term learned
    //      per load cell)
    purgeStep(dt, s, rpm);
    fuelTrimStep(dt, s, rpm, running);
    mechFuelStep(dt, s, rpm, tpsPct, running);

    // ---- asynchronous tip-in fuel: a port that was fuelled for a lower load and has not inducted yet
    //      gets the missing fuel at once (otherwise its cylinder fires lean on the first cycle)
    for (int i = 0; i < ports_; ++i) asyncFuel[i] = 0;
    if (efi && cal_.asyncTipIn && fuelling_ && !cmd.fuelCut && rpm > 400 && tpsRate_ > 50.0) {
        const double cyc = 60.0 * revsPerEvent_ / std::max(rpm, 100.0);
        const double airNow = airEstimate(s, rpm, tpsPct);
        for (int i = 0; i < ports_; ++i) {
            if (lastInjT_[i] < 0 || time_ - lastInjT_[i] > 0.7 * cyc) continue;
            if (airNow > lastAir_[i] * 1.1) {
                asyncFuel[i] = (airNow - lastAir_[i]) / std::max(8.0, lastAfr_[i]);
                lastAir_[i] = airNow;
            }
        }
    }

    // ---- auto-tune: remember what was commanded, learn once the gas reaches the wideband
    Hist& h = hist_[histW_];
    h.t = time_; h.rpm = rpm; h.map = mapUsed; h.tps = tpsPct; h.lam = targetLambda;
    h.w = s.fallback[kSnsMAP] ? 1.0
        : cal_.loadMode == LoadMode::Hybrid ? smoothstep(cal_.hybridTpsLo, cal_.hybridTpsHi, tpsPct)
        : cal_.loadMode == LoadMode::AlphaN ? 1.0 : 0.0;
    // the MAP only has to be steady where it is the load signal: on individual throttle bodies (alpha-N) it
    // pulses with every intake stroke, and requiring it steady kept the VE map from ever learning there
    const bool steady = std::fabs(tpsRate_) < 20.0 && (h.w > 0.99 || std::fabs(mapRate_) < 40.0) && aeNow_ < 0.01 && sinceMisfire_ > 0.5;
    h.trim = trim;
    h.ok = efi && fuelling_ && steady && running && afterStart_ > 3.0 && s.value[kSnsECT] > 60.0 && targetAfr > 0 &&
           cal_.loadMode != LoadMode::Maf;
    histW_ = (histW_ + 1) % kHist;
    tuning = false;
    if (efi && cal_.autoTune && !s.fallback[kSnsWideband]) autoTuneStep(dt, s);
}

void Ecu::autoTuneStep(double dt, const SensorReadings& s) {
    // the ECU's own estimate of exhaust transport + sensor response delay
    const double rpm = std::max(300.0, s.value[kSnsCKP]);
    double delay = clampv(0.015 + 25.0 / rpm, 0.02, 0.12) + 0.05;
    // a wideband after the turbine sees the gas later and better mixed (turbine housing + downpipe): the ECU knows
    // where its sensor sits
    if (p_.widebandPos && p_.induction == Induction::Turbo) delay += 0.5 * clampv(0.015 + 25.0 / rpm, 0.02, 0.12) + 0.02 + clampv(6.0 / rpm, 0.0, 0.05);
    const double want = time_ - delay;
    int k = (histW_ - 1 + kHist) % kHist;
    for (int n = 0; n < kHist && hist_[k].t > want; ++n) k = (k - 1 + kHist) % kHist;
    const Hist& h = hist_[k];
    const Hist& now = hist_[(histW_ - 1 + kHist) % kHist];
    if (!h.ok || !now.ok || h.t <= 0 || h.lam <= 0) return;
    const double ratio = clampv(s.value[kSnsWideband] / h.lam * h.trim, 0.7, 1.4);   // >1: lean -> more VE
    const double g = std::min(1.0, dt / 0.6);
    auto learn = [&](Table2D& t, double x, double y, double weight) {
        if (t.locked || weight <= 0.01) return;
        CellWeights w = tableWeights(t, x, y);
        const int iy[2] = {w.iy0, w.iy1}, ix[2] = {w.ix0, w.ix1};
        const float wy[2] = {1 - w.wy, w.wy}, wx[2] = {1 - w.wx, w.wx};
        for (int a = 0; a < 2; ++a)
            for (int b = 0; b < 2; ++b) {
                double cw = wy[a] * wx[b] * weight;
                if (cw < 0.02 || (a && iy[1] == iy[0]) || (b && ix[1] == ix[0])) continue;
                float& v = t.v[iy[a]][ix[b]];
                v = (float)clampv(v + g * cw * (v * ratio - v), 5.0, 160.0);
            }
        tuning = true;
    };
    learn(cal_.veMap, h.rpm, h.map, 1.0 - h.w);
    learn(cal_.veTps, h.rpm, h.tps, h.w);
    if (tuning) ++learnSeq;
}

// the charge temperature for the fuel equation (S1): IAT + a fixed offset, or the IAT / ECT blend by the air flow the
// ECU itself calculated (the air picks up heat from the runner and port walls on its way - most when it moves slowly)
double Ecu::chargeTemp(const SensorReadings& s) {
    const double iat = s.value[kSnsIAT], ect = s.value[kSnsECT];
    if (cal_.chargeTempMode == kChargeEstimate) {
        chargeBiasPct = clampv(curveLookup(cal_.chargeBias, airFlowGs), 0.0, 100.0);
        chargeTempK = iat + 273.15 + chargeBiasPct * 0.01 * (ect - iat);
    } else {
        chargeBiasPct = 0;
        chargeTempK = iat + 273.15 + cal_.chargeTempOffset;
    }
    return chargeTempK;
}

// fuel mass -> pulse width with the ECU's injector data (S2): flow at the pressure across the injector, the dead
// time over battery voltage plus its pressure term, and the short pulse adder over the effective (flowing) time
double Ecu::fuelToPulse(double fuel, const SensorReadings& s, bool telemetry) {
    if (fuel <= 0) return 0;
    const double rated = std::max(10.0, (double)cal_.injFlow) * densityEcu * 1e-3 / 60.0;   // kg/s at 3 bar (volume x density)
    const double mapGauge = (mapUsed - baro()) / 100.0;
    double rail = s.fallback[kSnsFuelP] ? p_.comp.fuelPressure_bar + (p_.comp.fuelRegulator == FuelRegulator::MapReferenced ? mapGauge : 0.0)
                                        : s.value[kSnsFuelP];
    const double dP = std::max(0.3, rail - mapGauge);
    const double fc = std::sqrt(dP / 3.0);
    const double eff = fuel / (rated * fc);
    const double dead = curveLookup(cal_.deadTime, s.value[kSnsBattery]) + curveLookup(cal_.deadPress, dP);
    const double adder = curveLookup(cal_.shortPulse, eff * 1e3);
    if (telemetry) { flowComp = fc; deadComp_ms = dead; shortPulseMs = adder; effMs = eff * 1e3; }
    return std::max(0.0, eff + (dead + adder) * 1e-3);
}

double Ecu::airEstimate(const SensorReadings& s, double rpm, double tpsPct) {
    const double mapPa = mapUsed * 1000.0;
    const double airT = chargeTemp(s);
    const double airSD = (veOverride > 0 ? veOverride : tableLookup(cal_.veMap, rpm, mapUsed)) * 0.01 * mapPa * vdCyl_ / (kRgas * airT);
    const double airAN = tableLookup(cal_.veTps, rpm, tpsPct) * 0.01 * baro() * 1000.0 * vdCyl_ / (kRgas * airT);
    const LoadMode mode = s.fallback[kSnsMAP] && cal_.loadMode != LoadMode::Maf ? LoadMode::AlphaN : cal_.loadMode;
    switch (mode) {
    case LoadMode::AlphaN: return airAN;
    case LoadMode::Hybrid: { double w = smoothstep(cal_.hybridTpsLo, cal_.hybridTpsHi, tpsPct); return (1 - w) * airSD + w * airAN; }
    case LoadMode::Maf: {
        double events = std::max(1.0, ports_ * std::max(rpm, 100.0) / (60.0 * revsPerEvent_));
        if (s.fallback[kSnsMAF]) return airSD;
        if (isDiesel(p_) && mafSeg_ > 0) return mafSeg_;   // (diesel: integrated over the last crank segment)
        return s.value[kSnsMAF] * 1e-3 / events;
    }
    default: return airSD;
    }
}

double Ecu::pulseFor(double fuel, const SensorReadings& s) {
    // (asynchronous tip-in fuel: the same temperature correction as a timed pulse)
    return fuelToPulse(fuel * (1.0 + curveLookup(cal_.fuelTempFuel, s.value[kSnsFuelT]) * 0.01), s, false);
}

double Ecu::injectionPulse(int port, const SensorReadings& s, double share) {
    if (p_.fuelSystem != FuelSystem::EFI || port < 0 || port >= ports_) return 0;
    if (cmd.syncLost) { targetAfr = 0; injDuty = 0; fuelling_ = false; return 0; }
    const double rpm = s.value[kSnsCKP];
    const double tpsPct = s.value[kSnsTPS];
    const double mapPa = mapUsed * 1000.0;
    const double cold = coldFactor(s);
    // deceleration fuel cut-off; resume early when the revs are dropping fast (anticipate ~0.3 s)
    double resume = std::max(1600.0, idleTargetNow + cal_.dfcoResumeAbove) + cal_.dfcoAnticipate * std::max(0.0, -rpmRate_);
    // one cut per deceleration: once fuel is back it stays on until the throttle has been opened again (the resume
    // point moves with the decel rate, which itself drops as soon as the engine fires - otherwise the cut chatters)
    if (tpsPct > 2.0) dfcoArmed_ = true;
    bool dfco = tpsPct < 1.0 && rpm > resume && (wasCut_ || dfcoArmed_) && (wasCut_ || closedFor_ >= cal_.dfcoDelay);
    // launch limiter in fuel-cut mode: a share of the injection events is dropped
    const bool limitDrop = cmd.fuelCutFraction > 0 && rand01() < cmd.fuelCutFraction;
    if (cmd.fuelCut || dfco || limitDrop) {
        if (limitDrop && !cmd.fuelCut && !dfco) { injDuty = 0; return 0; }   // not a decel cut: no port-wall bookkeeping
        targetAfr = 0; injDuty = 0; fuelling_ = false; evapAcc_[port] = 0;   // film evaporated into the cut cycles
        wasCut_ = true;
        return 0;
    }
    if (wasCut_) { wasCut_ = false; sinceCut_ = 0; dfcoArmed_ = false; }
    fuelling_ = true;
    // ---- air per cylinder event from the load model
    const double airT = chargeTemp(s);                                    // the air at the port (S1)
    const double airSD = (veOverride > 0 ? veOverride : tableLookup(cal_.veMap, rpm, mapUsed)) * 0.01 * mapPa * vdCyl_ / (kRgas * airT);
    const double airAN = tableLookup(cal_.veTps, rpm, tpsPct) * 0.01 * baro() * 1000.0 * vdCyl_ / (kRgas * airT);
    double air;
    // a failed MAP sensor: limp home on the throttle-angle (alpha-N) map
    const LoadMode mode = s.fallback[kSnsMAP] && cal_.loadMode != LoadMode::Maf ? LoadMode::AlphaN : cal_.loadMode;
    switch (mode) {
    case LoadMode::AlphaN: air = airAN; veUsed = tableLookup(cal_.veTps, rpm, tpsPct); break;
    case LoadMode::Hybrid: {
        double w = smoothstep(cal_.hybridTpsLo, cal_.hybridTpsHi, tpsPct);
        air = (1 - w) * airSD + w * airAN;
        veUsed = (1 - w) * tableLookup(cal_.veMap, rpm, mapUsed) + w * tableLookup(cal_.veTps, rpm, tpsPct);
        break;
    }
    case LoadMode::Maf: {
        double events = std::max(1.0, ports_ * std::max(rpm, 100.0) / (60.0 * revsPerEvent_));
        air = s.fallback[kSnsMAF] ? airSD : s.value[kSnsMAF] * 1e-3 / events;
        veUsed = air * kRgas * airT / std::max(1.0, mapPa * vdCyl_) * 100.0;
        break;
    }
    case LoadMode::SpeedDensity: default: air = airSD; veUsed = veOverride > 0 ? veOverride : tableLookup(cal_.veMap, rpm, mapUsed); break;
    }
    airPerCyl = air * 1000.0;
    lastInjT_[port] = time_; lastAir_[port] = air;
    loadX = rpm; loadY = mapUsed; tpsUsed = tpsPct;
    // ---- target mixture
    const bool cranking = rpm < 400;
    double lamT = tableLookup(cal_.lambda, rpm, mapUsed);
    // power enrichment on throttle angle (wide open before the manifold / boost has caught up)
    lamT = std::min(lamT, lerp(lamT, (double)cal_.powerLambda, smoothstep(cal_.powerTpsLo, std::max(cal_.powerTpsLo + 1.0f, cal_.powerTpsHi), tpsPct)));
    // (the cranking and after-start AFR are gasoline AFR: as lambda they hold for any fuel)
    double afrG = cranking ? curveLookup(cal_.crankAfr, s.value[kSnsECT]) : lamT * 14.7;
    if (!cranking) afrG = std::min(afrG, lerp((double)cal_.afterStartAfr, afrG, smoothstep(0.0, std::max(0.1, (double)cal_.afterStartTime), afterStart_)));
    targetLambda = afrG / 14.7;
    const double afr = targetLambda * stoichEcu;
    targetAfr = afr;
    lastAfr_[port] = afr;
    double fuel = air / std::max(5.0, afr);
    // EVAP purge (S7): the vapour the ECU expects the purge air to bring takes its share off the injectors
    if (purgeFuelEst > 0 && rpm > 300) {
        const double eventsPerS = ports_ * rpm / (60.0 * revsPerEvent_);
        fuel = std::max(0.3 * fuel, fuel - purgeFuelEst * 1e-3 / eventsPerS);
    }
    // dry nitrous kit: the ECU adds the fuel for the N2O it believes is flowing (its own calibration value)
    if (p_.nitrous && !p_.n2oWet && cmd.n2oDuty > 0 && rpm > 300) {
        const double eventsPerS = ports_ * rpm / (60.0 * revsPerEvent_);
        fuel += cal_.n2oFlowGs * 1e-3 * cmd.n2oDuty * kN2oAirEquiv / std::max(5.0, afr) / eventsPerS;
    }
    if (launchState != kLaunchOff && launchState != kLaunchShiftCut) fuel *= 1.0 + msEnrich_ * 0.01;
    // ---- enrichments and corrections
    warmup = cranking ? 0.0 : curveLookup(cal_.warmup, s.value[kSnsECT]) * 0.01;   // cranking AFR already covers it
    // the longer the cut, the drier the port walls: full enrichment after ~0.6 s of cut
    const double dfcoExit = cal_.dfcoExitEnrich * 0.01 * (1.0 + (cal_.accelColdMult - 1.0) * cold) * portDry_;
    fuel *= (1.0 + warmup) * (1.0 + (cranking ? 0.0 : aeNow_ + dfcoExit)) * (1.0 + curveLookup(cal_.iatFuel, s.value[kSnsIAT]) * 0.01) *
            (1.0 + cal_.cylFuel[clampv(port, 0, kCalMaxCyl - 1)] * 0.01);
    // flex fuel: trim over the alcohol content, and the extra cold fuel alcohol needs (it stays liquid on cold walls)
    fuel *= (1.0 + curveLookup(cal_.flexFuel, flexPct) * 0.01) * (1.0 + flexCold * cold);
    if (cmd.wmiDuty > 0.0) fuel *= 1.0 + curveLookup(cal_.wmiFuel, cmd.wmiDuty * 100.0) * 0.01;   // (S4: the methanol's own fuel)
    if (p_.injection == Injection::Port) {
        // X-tau wall-film model (the ECU's own estimate of the fuel film on the port walls)
        const double dep = 0.20 + 0.12 * cold;
        double evap = evapAcc_[port];
        evapAcc_[port] = 0;
        double cmdFuel = std::max(0.0, (fuel - evap) / (1.0 - dep));
        filmEst_[port] += cmdFuel * dep;
        fuel = cmdFuel;
    } else evapAcc_[port] = 0;
    fuel *= trim;   // short-term (closed loop) x long-term trim
    // warm fuel is less dense: an injector passes less mass in the same time (S1)
    fuelTempPct = curveLookup(cal_.fuelTempFuel, s.value[kSnsFuelT]);
    fuel *= 1.0 + fuelTempPct * 0.01;
    fuel *= share;
    // ---- fuel mass -> pulse width with the ECU's injector data
    const double cyc = rpm > 30 ? 60.0 * revsPerEvent_ / rpm : 1.0;
    double pw = fuelToPulse(fuel, s, true);
    if (fuel <= 0) pw = 0;
    injDuty = std::min(1.5, pw / cyc / std::max(1e-3, share));
    pw = std::min(pw, cyc);
    lastPw_[port] = pw;
    return pw;
}

// ---- mechanical injection (E2). Lambda-K: the lambda module drives the frequency valve - 50 % in open loop (cold,
//      full load), the short-term trim moves it in closed loop, within its 15..90 % (ATI "K-Lambda watchdog").
//      KE-Jetronic: the ECU wants a fuel factor over the plate's base mixture (lambda 1 at the base current) - the
//      target mixture (cranking / after-start / map, power enrichment), warm-up, acceleration, the closed-loop trim and an
//      altitude correction (the plate richens in thin air as 1/sqrt(rho)) - and turns it into the actuator current: the
//      slits' pressure drop 0.2 bar + 10 mbar/mA, the flow with its square root. A fuel cut (rev limit, protection,
//      deceleration) drives the current negative: the distributor's diaphragms close (ATI "KE-Jetronic strategies").
void Ecu::mechFuelStep(double dt, const SensorReadings& s, double rpm, double tpsPct, bool running) {
    (void)dt;
    const bool mech = p_.fuelSystem == FuelSystem::Mechanical;
    const int t = mech ? (int)p_.mechType : -1;
    if (t != 1 && t != 2) { cmd.freqDuty = 0.5; cmd.ehaMa = t == 0 || t >= 3 ? 0.0 : 8.0; return; }
    const bool cranking = rpm < 400;
    double lamT = tableLookup(cal_.lambda, rpm, mapUsed);
    lamT = std::min(lamT, lerp(lamT, (double)cal_.powerLambda, smoothstep(cal_.powerTpsLo, std::max(cal_.powerTpsLo + 1.0f, cal_.powerTpsHi), tpsPct)));
    double afrG = cranking ? curveLookup(cal_.crankAfr, s.value[kSnsECT]) : lamT * 14.7;
    if (!cranking) afrG = std::min(afrG, lerp((double)cal_.afterStartAfr, afrG, smoothstep(0.0, std::max(0.1, (double)cal_.afterStartTime), afterStart_)));
    if (t == 1) {
        // Lambda-K: the hardware decides the mixture; the module only knows "rich / lean" around lambda 1
        targetLambda = cranking ? 1.0 : std::min(1.0, lamT);
        targetAfr = targetLambda * stoichEcu;
        fuelling_ = rpm > 50;
        cmd.freqDuty = closedLoop ? clampv(0.5 + stft / 50.0, 0.15, 0.90) : 0.5;
        cmd.ehaMa = 0;
        return;
    }
    targetLambda = afrG / 14.7;
    targetAfr = targetLambda * stoichEcu;
    // deceleration cut: closed throttle above the resume speed (as the EFI one, without its port-wall bookkeeping)
    const double resume = std::max(1600.0, idleTargetNow + cal_.dfcoResumeAbove) + cal_.dfcoAnticipate * std::max(0.0, -rpmRate_);
    if (tpsPct > 2.0) keDfcoArmed_ = true;
    const bool dfco = tpsPct < 1.0 && rpm > resume && keDfcoArmed_ && closedFor_ >= cal_.dfcoDelay;
    if (keCut_ && !dfco && dfcoWas_) keDfcoArmed_ = false;   // one cut per deceleration
    dfcoWas_ = dfco;
    const bool cut = cmd.fuelCut || dfco || cmd.syncLost;
    keCut_ = cut;
    double f = 1.0 / std::max(0.5, targetLambda);
    // (acceleration: the plate's own swing already enriches a snap opening - the ECU adds a third of its EFI amount;
    //  warm-up: half the EFI curve - the plate meters the cold, dense air by mass, the after-start target does the rest -
    //  both chosen: the full EFI amounts flooded a cold start)
    if (!cranking) f *= (1.0 + 0.5 * curveLookup(cal_.warmup, s.value[kSnsECT]) * 0.01) * (1.0 + 0.33 * aeNow_);
    if (closedLoop) f *= 1.0 + stft * 0.01;
    f *= std::sqrt(clampv(baro() / 101.325, 0.4, 1.2));
    const double dp0 = 0.2 + 0.01 * 8.0;
    const double ma = (f * f * dp0 - 0.2) / 0.01;
    cmd.ehaMa = cut ? -60.0 : clampv(ma, -60.0, 120.0);
    cmd.freqDuty = 0.5;
    fuelling_ = !cut && (running || cranking);
    (void)running;
}

} // namespace es
