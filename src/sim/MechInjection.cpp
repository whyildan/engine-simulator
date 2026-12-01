#include "sim/MechInjection.h"
#include "sim/Fuel.h"
#include "core/MathUtil.h"
#include <algorithm>
#include <cmath>

// Sources (numbers used below):
//  Bosch, "Gasoline fuel-injection system K-Jetronic", technical instruction (2000): suspended-body plate, linear
//    lift, 0.1 bar across the slits, system pressure ~5 bar, control pressure ~0.5 bar cold / ~3.7 bar warm,
//    injectors open at ~3.5 bar, thermo-time switch off above ~+35 C and 7.5 s at -20 C, auxiliary air device, plate
//    overshoot on a snap opening (acceleration enrichment), Lambda version frequency valve
//  VW Golf Mk1 workshop manual, "Checking warm-up valve": cold control pressure by ambient (20 C 1.0-1.7 bar, 30 C
//    1.3-2.2 bar), warm 3.4-3.8 bar, 1.3-2.5 min to warm with the heater
//  isham-research (Audi quattro K-Jetronic pressures): full-load diaphragm 3.45-3.75 -> 2.75-3.05 bar
//  Scribd K-Jet pressure tests / isham: residual pressure >= 2.6 bar after 10 min, ~2.8 bar after 30 min
//  automotivetechinfo.com, "K-Lambda watchdog" (1988): frequency valve 50 % centre, ~15..90 % limits;
//    "KE-Jetronic strategies" (1988): EHA ~-60..+120 mA, 7-10 mA warm open loop, 4-16 mA closed loop, 0 mA ~0.2 bar
//    (lean limp home), negative current = deceleration cut; k-jet.biz bench: lower chamber -10 mbar per mA
//  Hilborn product catalogue: pump at half crank speed (16 / 32 tooth pulleys), PG150 0.67-2.8 gpm at 1800 pump rpm;
//    pills 0.020-0.250 in, bigger = leaner; secondary bypass off at >= 25 deg throttle; high-speed lean-out "usually
//    around 6500 rpm"; Engine Labs: pumps sized 25-50 % over the engine's need; racecarbook nozzle list (#4 0.016 in ..
//    #20 0.035 in: d ~ 0.0079 sqrt(N) in); Kinsler "Orifice theory": pressure ~ flow^2
//  BMW E12 520i injection spec: Kugelfischer PL 04 nozzles open at 30-38 kg/cm2; bimmerlife: warm-up wax element
//    -20..+80 C

namespace es {

static const char* kNames[] = {"K-Jetronic (CIS)", "K-Jetronic Lambda", "KE-Jetronic", "Hilborn constant flow", "Kugelfischer plunger pump"};
const char* mechTypeName(int t) { return kNames[clampv(t, 0, (int)MechType::Count - 1)]; }
const char* mechTypeNames() { return "K-Jetronic (CIS)\0K-Jetronic Lambda\0KE-Jetronic\0Hilborn constant flow\0Kugelfischer plunger pump\0"; }
const char* mechTypeShort(int t) {
    static const char* s[] = {"K-Jet", "K-Jet L", "KE-Jet", "Hilborn", "Kugelf."};
    return s[clampv(t, 0, (int)MechType::Count - 1)];
}

void applyMechType(EngineParams& p, int t) {
    p.fuelSystem = FuelSystem::Mechanical;
    p.mechType = clampv(t, 0, (int)MechType::Count - 1);
    p.mechMixture = 1.0f;
    if (t == (int)MechType::Hilborn) {
        // a race system: individual stacks (the lean-out is fitted where the engine's VE falls off at the top - none by default)
        p.itb = 1;
    }
    p.mechLeanOutRpm = 0;
    p.mechPumpCc = 0; p.mechNozzle = 0; p.mechPill_in = 0;
    if (p.idleScrew < 1.0f) p.idleScrew = 3.0f;
}

static double nozzleDiaIn(double n) { return 0.0079 * std::sqrt(std::max(0.5, n)); }
static double circIn(double dIn) { const double d = dIn * 0.0254; return kPi * d * d * 0.25; }
constexpr double kCdNozzle = 0.7, kCdPill = 0.7;   // sharp-edged orifices (chosen)

// the engine's air at rated speed, wide open (VE 0.95 - chosen), and the fuel for the full-load mixture
static void ratedFlows(const EngineParams& p, double vd, double& nRated, double& air, double& fuelKgs, FuelProps& fp) {
    fp = fuelProps(fuelTypeBlend(p.fuelType));
    nRated = std::max(3000.0, 0.88 * (double)p.revLimit);
    // VE 0.95 (chosen: a racing system is jetted on the dyno with the pill - this only sizes the parts)
    air = 0.95 * 1.18 * vd * nRated / 120.0;
    const double lam = clampv((double)p.afrWot / 14.7, 0.7, 1.0);
    fuelKgs = air / (std::max(3.0, fp.stoich) * lam);
}

MechInjection::HilbornSize MechInjection::hilbornAutoSize(const EngineParams& p, double vd, int ports) {
    double nR, air, fuel; FuelProps fp;
    ratedFlows(p, vd, nR, air, fuel, fp);
    const double rho = fp.density * 1000.0;
    HilbornSize s;
    // pump: 35 % over the need at rated speed (Engine Labs: 25-50 %)
    const double pumpRps = nR / 2.0 / 60.0;
    s.pumpCc = p.mechPumpCc > 0.0f ? p.mechPumpCc : std::round(1.35 * fuel / rho / pumpRps * 1e6 * 10.0) / 10.0;
    // nozzles: the rated fuel at ~50 psi (3.45 bar - a common top-end pressure)
    if (p.mechNozzle > 0.0f) s.nozzleNo = p.mechNozzle;
    else {
        const double aEach = fuel / std::max(1, ports) / (kCdNozzle * std::sqrt(2.0 * rho * 3.45e5));
        const double dIn = std::sqrt(aEach / (0.25 * kPi)) / 0.0254;
        s.nozzleNo = std::max(2.0, std::round(std::pow(dIn / 0.0079, 2.0)));
    }
    // pill: what the pump gives beyond the nozzles' share at rated speed, at the pressure those nozzles need
    if (p.mechPill_in > 0.0f) s.pillIn = p.mechPill_in;
    else {
        const double an = std::max(1, ports) * kCdNozzle * circIn(nozzleDiaIn(s.nozzleNo));
        const double pr = std::pow(fuel / an, 2.0) / (2.0 * rho);
        const double byp = std::max(0.0, s.pumpCc * 1e-6 * pumpRps * rho - fuel);
        const double dp = std::max(0.05e5, pr - kHilbornCrackBar * 1e5);
        const double ap = byp / std::sqrt(2.0 * rho * dp) / kCdPill;
        s.pillIn = clampv(std::round(std::sqrt(ap / (0.25 * kPi)) / 0.0254 / 0.005) * 0.005, 0.02, 0.25);
    }
    return s;
}

void MechInjection::setup(const EngineParams& p, int ports, double vdCyl) {
    type_ = clampv((int)p.mechType, 0, (int)MechType::Count - 1);
    ports_ = std::max(1, ports);
    vd_ = vdCyl * ports_;
    double nR, air, fuel; FuelProps fp;
    ratedFlows(p, vd_, nR, air, fuel, fp);
    // the plate is at ~85 % of its travel at the rated air (chosen: some reserve before it hits its stop)
    airMax_ = air / 0.85;
    fuelRated_ = fuel;
    rate_.assign(ports_, 0.0);
    spread_.resize(ports_);
    // distributor / pump element spread (Bosch allows 10 % on the test bench - a few % here, chosen)
    for (int i = 0; i < ports_; ++i) spread_[i] = 1.0 + 0.025 * effImperfection(p) * cylSpread(i, ports_, 23);
    if (type_ == (int)MechType::Hilborn) {
        const HilbornSize s = hilbornAutoSize(p, vd_, ports_);
        hPumpCc_ = s.pumpCc;
        hAn_ = ports_ * kCdNozzle * circIn(nozzleDiaIn(s.nozzleNo));
        hAp_ = kCdPill * circIn(s.pillIn);
        tel.pumpCc = s.pumpCc; tel.nozzleNo = s.nozzleNo; tel.pillIn = s.pillIn;
        // the lean-out poppet's set pressure: what the system makes at that speed, wide open
        hLoBar_ = 0;
        if (p.mechLeanOutRpm > 500.0f) {
            double a, b, c;
            const double q = hPumpCc_ * 1e-6 * p.mechLeanOutRpm / 2.0 / 60.0;
            hLoBar_ = hilbornSolve(q, 1.0, 0.0, fp.density * 1000.0, a, b, c) / 1e5;
        }
        tel.leanOutBar = hLoBar_;
        // the engine as an orifice: the area that passes its air at 40 % of rated speed with a 20 kPa drop, against
        // the throttles' full area (Cd 0.82 as the intake's) - for the barrel valve's contour (chosen)
        {
            const double mMid = 0.9 * 1.18 * vd_ * 0.4 * nR / 120.0;
            const double aEng = mMid / (0.82 * std::sqrt(2.0 * 1.18 * 2e4));
            const double aThr = (p.itb ? ports_ : 1) * kPi * 0.25 * std::pow(std::max(20.0f, p.throttleBore_mm) * 1e-3, 2.0);
            hBvC_ = aEng / std::max(1e-6, aThr);
        }
    }
}

void MechInjection::reset(const EngineParams& p, double ectC) {
    // a warm engine was just running: the accumulator still holds its residual pressure (~3 bar - Bosch / isham)
    sys_ = mechIsCis(type_) && ectC > 40.0 ? 3.0 : 0.0;
    keyOnT_ = 0; lift_ = liftV_ = airF_ = 0; tts_ = 0; ttsIdle_ = 100; vap_ = 0; gov_ = 0; strokeMm3_ = 0;
    wur_ = auxH_ = smoothstep(20.0, 70.0, ectC);
    coldKgs_ = 0; aux_ = 0;
    std::fill(rate_.begin(), rate_.end(), 0.0);
    (void)p;
}

double MechInjection::strokeKg(int i) const {
    if (i < 0 || i >= (int)spread_.size()) return 0.0;
    return strokeMm3_ * 1e-9 * rhoF_ * spread_[i];
}

// the pump's pressure (Pa gauge) for its flow through all the outlets; per outlet the mass flows out
double MechInjection::hilbornSolve(double q, double thr, double backBar, double rho, double& noz, double& byp, double& lo) const {
    const double want = q * rho;
    auto flows = [&](double P, double& n, double& b, double& l) {
        // the nozzles sit in the stacks above the butterflies (atmospheric - the manifold vacuum does not pull on them;
        // boost would push back: Kinsler)
        const double back = std::max(0.0, backBar) * 1e5;
        n = hAn_ * std::sqrt(2.0 * rho * std::max(0.0, P - back));
        // barrel valve: returns fuel at part throttle, shut wide open. Its slot is contoured to the air the throttles pass:
        // the share of the full-throttle air at this angle (the butterflies' open area against the engine's own
        // equivalent orifice, hBvC_) - 8x the nozzle area at idle (contour and size chosen)
        const double alpha = 0.5 * kPi * std::pow(clampv(thr, 0.0, 1.0), 0.85), a = 1.0 - std::cos(alpha);
        const double fr = clampv(a / (a + hBvC_) * (1.0 + hBvC_), 0.0, 1.0);
        const double abv = 8.0 * hAn_ * std::pow(1.0 - fr, 1.5);
        b = abv * std::sqrt(2.0 * rho * P);
        // main bypass: check poppet then the pill
        const double cr = kHilbornCrackBar * 1e5;
        b += hAp_ * clampv((P - cr) / 0.1e5, 0.0, 1.0) * std::sqrt(2.0 * rho * std::max(0.0, P - cr));
        // secondary bypass: a relief poppet (~10 psi - chosen) that only works below ~25 deg of throttle
        const double s = 1.0 - smoothstep(0.20, 0.28, thr);
        if (s > 0) b += hAp_ * s * std::sqrt(2.0 * rho * std::max(0.0, P - 0.7e5));
        l = 0;
        if (hLoBar_ > 0.0) {
            const double set = hLoBar_ * 1e5;
            l = clampv((P - set) / (0.5 * set), 0.0, 1.0);
            b += 0.6 * hAp_ * l * std::sqrt(2.0 * rho * std::max(0.0, P - set));
        }
        return n + b;
    };
    double lo_ = 0.0, hi = 80e5;
    for (int it = 0; it < 48; ++it) {
        const double mid = 0.5 * (lo_ + hi);
        double a, b, c;
        if (flows(mid, a, b, c) > want) hi = mid; else lo_ = mid;
    }
    const double P = 0.5 * (lo_ + hi);
    flows(P, noz, byp, lo);
    return P;
}

void MechInjection::step(double dt, const EngineParams& p, const MechIn& in) {
    if (dt <= 0) return;
    rhoF_ = in.rhoF;
    const int t = type_;
    const bool running = in.rpm > 50.0;
    keyOnT_ = in.ignition ? keyOnT_ + dt : 0.0;
    const double engHeat = smoothstep(20.0, 70.0, in.ectC);
    const double rhoRel = std::sqrt(in.rhoF / 745.0) * in.flowScale;   // an orifice's mass flow ~ sqrt(rho)
    std::fill(rate_.begin(), rate_.end(), 0.0);
    coldKgs_ = 0; aux_ = 0;
    double total = 0;

    // ---- auxiliary air device / fast idle (K / Lambda-K / Kugelfischer): open cold, closed once its heater (on while the
    //      engine runs) and the engine have warmed it - ~5 min (time constants chosen). On the Kugelfischer the warm-up
    //      device holds the throttle linkage open a little - which also turns the cam (below)
    if (t == (int)MechType::KJetronic || t == (int)MechType::KLambda || t == (int)MechType::Kugelfischer) {
        const double tgt = std::max(engHeat, running && in.ignition ? 1.0 : 0.0);
        auxH_ += (tgt - auxH_) * (1.0 - std::exp(-dt / (tgt > auxH_ ? 100.0 : 900.0)));
        aux_ = clampv(1.0 - auxH_, 0.0, 1.0) * (1.0 - engHeat);
    }
    // ---- cold start valve + thermo-time switch (K / KE / Kugelfischer): sprays while cranking a cold engine, for at
    //      most 7.5 s at -20 C, none above +35 C (Bosch); it resets after the starter has been off a while (chosen 30 s)
    auto coldStart = [&](double pressOk) {
        const double allow = 7.5 * clampv((35.0 - in.ectC) / 55.0, 0.0, 1.0);
        if (in.starter) { ttsIdle_ = 0; tts_ += dt; } else { ttsIdle_ += dt; if (ttsIdle_ > 30.0) tts_ = 0; }
        const bool on = in.starter && in.ectC < 35.0 && tts_ < allow && pressOk > 0.5;
        tel.coldStart = on ? 1.0 : 0.0;
        tel.coldStartLeftS = std::max(0.0, allow - tts_);
        // its flow: 6 % of the rated fuel (chosen - a few times the cranking air's own fuel)
        coldKgs_ = on ? 0.06 * fuelRated_ * rhoRel * in.supply : 0.0;
    };

    if (mechIsCis(t)) {
        // ---- system pressure: the electric pump runs while the engine turns (safety circuit) and ~1 s after key on;
        //      its accumulator holds the pressure after shut-off (>= 2.6 bar after 10 min - Scribd / isham: time
        //      constant 2400 s chosen); a leaking accumulator / check valve loses it in ~30 s
        const double sysBar = t == (int)MechType::KEJetronic ? 5.4 : 5.0;
        const bool pumpOn = in.ignition && (running || keyOnT_ < 1.0);
        if (pumpOn) sys_ += (sysBar * clampv(in.supply, 0.0, 1.0) - sys_) * std::min(1.0, dt / 0.3);
        else sys_ *= std::exp(-dt / (p.mechResidualLeak ? 30.0 : 2400.0));
        const double injOpen = smoothstep(kCisInjOpenBar - 0.2, kCisInjOpenBar + 0.3, sys_);
        // ---- vapour: hot fuel in the distributor boils once its pressure is gone (a lost residual pressure on a hot soak);
        //      fresh fuel from the running pump flushes it out in seconds. Boiling point of the light ends ~50 C + 12 K
        //      per bar absolute (chosen)
        {
            const double boil = 50.0 + 12.0 * (sys_ + 1.0);
            const double tgt = smoothstep(0.0, 15.0, in.fuelTempC - boil);
            if (tgt > vap_) vap_ += (tgt - vap_) * std::min(1.0, dt / 20.0);
            else vap_ += (tgt - vap_) * std::min(1.0, dt / (pumpOn ? 6.0 : 60.0));
        }
        // ---- control pressure (K / Lambda-K): the warm-up regulator's bimetal, heated electrically while the engine runs
        //      (warm in ~2 min: time constant 45 s, chosen within VW's 1.3-2.5 min) and by the engine; cold value from
        //      VW's table by ambient (~1.35 bar at 20 C, +0.04 bar/K, 0.5 bar floor - Bosch); the full-load diaphragm
        //      takes ~0.7 bar off near wide open throttle (manifold vacuum below ~2-8 kPa - chosen)
        double plateRich = 1.0;
        if (t != (int)MechType::KEJetronic) {
            const double tgt = std::max(engHeat, running && in.ignition ? 1.0 : 0.0);
            wur_ += (tgt - wur_) * (1.0 - std::exp(-dt / (tgt > wur_ ? 45.0 : 600.0)));
            const double pcCold = clampv(1.35 + 0.04 * (in.ambientC - 20.0), 0.5, kCisPcWarm);
            const double vac = (in.baroPa - in.mapPa) * 1e-3;
            double pc = pcCold + (kCisPcWarm - pcCold) * wur_;
            pc -= kCisPcFullLoad * (1.0 - smoothstep(2.0, 8.0, vac));
            // the plunger's counter force: control pressure on its end plus a constant share (the plunger's spring /
            // friction - 0.6 bar equivalent, chosen: ~1.5x richer at 20 C cold, ~1.1x at full load)
            constexpr double kF0 = 0.6;
            plateRich = std::sqrt((kCisPcWarm + kF0) / (std::max(0.2, pc) + kF0));
            tel.controlBar = pc;
        } else tel.controlBar = 0;
        // ---- the sensor plate: lift ~ air / sqrt(rho_air x counter force); a mass-spring-damper with its damping
        //      restriction (12 Hz, damping 0.7 - chosen): it swings past its new position on a snap opening (Bosch: the
        //      K-Jetronic's acceleration enrichment) and smooths the pulsating air
        const double rhoAir = in.baroPa / (287.05 * (in.iatC + 273.15));
        airF_ += (std::max(0.0, in.airKgs) - airF_) * std::min(1.0, dt / 0.025);   // (the damping restriction - 25 ms, chosen)
        const double liftTgt = airF_ / airMax_ * std::sqrt(1.204 / std::max(0.3, rhoAir)) * plateRich;
        const double w = 2.0 * kPi * 12.0, z = 0.7;
        const int sub = std::max(1, (int)std::ceil(dt * w / 0.2));
        for (int k = 0; k < sub; ++k) {
            const double h = dt / sub;
            liftV_ += (w * w * (liftTgt - lift_) - 2.0 * z * w * liftV_) * h;
            lift_ += liftV_ * h;
            if (lift_ < 0) { lift_ = 0; liftV_ = std::max(0.0, liftV_); }
            if (lift_ > 1.15) { lift_ = 1.15; liftV_ = std::min(0.0, liftV_); }
        }
        // ---- the funnel's steps: richer at idle (steeper walls) and full load, leaner at part load (Bosch; the amounts
        //      chosen: +8 % idle, -3 % part load, +4 % full load)
        const double L = lift_;
        const double shape = 1.0 + 0.08 * (1.0 - smoothstep(0.03, 0.12, L)) - 0.03 * smoothstep(0.10, 0.22, L) * (1.0 - smoothstep(0.55, 0.75, L)) +
                             0.04 * smoothstep(0.70, 0.90, L);
        // ---- the mixture: base AFR of the warm plate (K: CO ~1.5 % - 14.0 chosen; Lambda-K: 14.6 at 50 % duty; KE: 14.7 at
        //      the base current) for petrol by volume through the slits
        double typeF = 1.0, baseAfr = 14.0;
        if (t == (int)MechType::KLambda) {
            // frequency valve: the duty moves the lower chamber pressure; +-50 % fuel per unit of duty around 50 % (chosen
            // so the 15..90 % range spans ~-18..+20 %)
            const double d = clampv(in.freqDuty, 0.0, 1.0);
            typeF = 1.0 + 0.5 * (d - 0.5);
            baseAfr = 14.6;
            tel.freqDuty = d;
        } else if (t == (int)MechType::KEJetronic) {
            // EHA: pressure drop across the slits 0.2 bar + 10 mbar per mA (ATI / k-jet.biz); the flow ~ sqrt of it
            const double dp = kKeDp0 + kKeDpPerMa * clampv(in.ehaMa, -60.0, 120.0);
            const double dp0 = kKeDp0 + kKeDpPerMa * kKeBaseMa;
            typeF = std::sqrt(std::max(0.0, dp) / dp0);
            baseAfr = 14.7;
            tel.ehaMa = in.ehaMa;
        }
        tel.richness = plateRich * typeF;
        // starting: the plate meters only the air through the throttle - as the engine catches and pumps the plenum
        // down, the cylinders take the stored air too and the mixture goes lean (as a carburettor's): the same
        // cranking richness as the carburettor model's (x1.5 below 250 rpm, gone by 600), and for the first ~1.5 s of
        // running +30 % fading (the fuel laid down in the ports while cranking - chosen). Warm engine only: cold, the
        // control pressure and the cold start valve are the enrichment
        runT_ = in.rpm > 400.0 ? runT_ + dt : 0.0;
        const double startRich = 1.0 + engHeat * (0.5 * (1.0 - smoothstep(250.0, 600.0, in.rpm)) +
                                                  0.3 * (1.0 - smoothstep(0.0, 1.5, runT_)) * (in.rpm > 400.0 ? 1.0 : 0.0));
        const double fuelAll = airMax_ / baseAfr * L * shape * startRich * typeF * clampv((double)p.mechMixture, 0.5, 1.6) * rhoRel * injOpen *
                               (1.0 - 0.6 * vap_);
        for (int i = 0; i < ports_; ++i) { rate_[i] = fuelAll / ports_ * spread_[i]; total += rate_[i]; }
        coldStart(sys_ > 3.0 ? 1.0 : 0.0);
        tel.systemBar = sys_; tel.plateLift = L; tel.vapour = vap_;
    } else if (t == (int)MechType::Hilborn) {
        // ---- constant flow: the pump's flow through the orifices sets the pressure; nozzles get their share
        const double rho = in.rhoF;
        const double q = running ? hPumpCc_ * 1e-6 * in.rpm / 2.0 / 60.0 * clampv(in.supply, 0.0, 1.0) : 0.0;
        double noz = 0, byp = 0, lo = 0, P = 0;
        if (q > 0) P = hilbornSolve(q, in.thr, (in.mapPa - in.baroPa) / 1e5, rho, noz, byp, lo);
        noz *= in.flowScale; byp *= in.flowScale;
        for (int i = 0; i < ports_; ++i) { rate_[i] = noz / ports_ * spread_[i]; total += rate_[i]; }
        // priming: the pump barely turns while cranking - a methanol racing engine is primed by squirting fuel into the
        // stacks (a hand primer) as it is pushed / cranked: ~5 % of the rated fuel for the first 1.5 s of cranking (chosen)
        if (in.starter) { ttsIdle_ = 0; tts_ += dt; } else { ttsIdle_ += dt; if (ttsIdle_ > 30.0) tts_ = 0; }
        coldKgs_ = in.starter && in.ignition && tts_ < 1.5 ? 0.05 * fuelRated_ * in.flowScale * in.supply : 0.0;
        tel.coldStart = coldKgs_ > 0 ? 1.0 : 0.0;
        tel.coldStartLeftS = std::max(0.0, 1.5 - tts_);
        tel.systemBar = P / 1e5;
        tel.pumpLh = q * 3.6e6; tel.nozzleLh = noz / rho * 3.6e6; tel.bypassLh = byp / rho * 3.6e6; tel.leanOut = lo;
    } else {
        // ---- Kugelfischer: the cam's delivery at the governor's speed (flyweights: 0.1 s lag - chosen) x warm-up wax
        //      element (+30 % at -20 C to none at +80 C - chosen over its range) x barometric aneroid (the air per stroke
        //      falls with the ambient pressure); the plungers need the lift pump's feed (the tank pickup)
        gov_ += (in.rpm - gov_) * std::min(1.0, dt / 0.1);
        const double warm = 1.0 + 0.3 * (1.0 - clampv((in.ectC + 20.0) / 100.0, 0.0, 1.0));
        const double baro = in.baroPa / 101325.0;
        // (the fast-idle linkage: at closed throttle the cam turns with the extra air it lets in - +1.2 x the open share,
        //  as the intake's idle opening grows; chosen)
        const double fastIdle = 1.0 + 1.2 * aux_ * (1.0 - smoothstep(0.02, 0.10, in.thr));
        strokeMm3_ = running && in.ignition ? std::max(0.0, in.camMm3) * warm * fastIdle * baro * clampv((double)p.mechMixture, 0.5, 1.6) * clampv(in.supply, 0.0, 1.0) : 0.0;
        tel.deliveryMm3 = strokeMm3_;
        tel.systemBar = in.ignition ? 1.0 * in.supply : 0.0;   // lift pump feed (chosen 1 bar)
        tel.richness = warm;
        coldStart(in.ignition && in.supply > 0.5 ? 1.0 : 0.0);
        // (the deliveries themselves are timed: Engine)
        total = strokeMm3_ * 1e-9 * in.rhoF * ports_ * in.rpm / 120.0;
    }
    tel.auxAir = aux_;
    tel.fuelGs = (total + coldKgs_) * 1e3;
}

} // namespace es
