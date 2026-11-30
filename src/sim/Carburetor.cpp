#include "sim/Carburetor.h"
#include "core/MathUtil.h"
#include <algorithm>
#include <cmath>

namespace es {

namespace {
constexpr double kRair = 287.05, kG = 9.81, kGamma = 1.4;
// the jets are sized for the default conditions - sea level, 25 C, gasoline at 20 C (chosen): away from them the
// fixed jets meter by volume against an air density that is not the one they were sized for
constexpr double kRhoA0 = 101325.0 / (kRair * 298.15), kRhoF0 = 745.0;
// the generic carburettor's mixtures before E1: main jet 1.0 -> AFR ~12.8 at full throttle, idle mixture 1.0 -> ~13
constexpr double kAfrMain = 12.8, kAfrIdle = 13.0;
constexpr double kAfrEconP = 14.2, kAfrEconS = 11.65;   // progressive 2-barrel without a power valve (chosen)
constexpr double kCdV = 0.9;            // venturi discharge coefficient (the old model's; a clean venturi tube 0.94-0.99,
                                        // textbook carburettor examples 0.8 - NACA Report 49, AMIE notes)
constexpr double kBoosterGain = 2.5;    // booster venturi: depression at the nozzle / main venturi's (chosen)
constexpr double kAuxGain = 3.0;        // side-draft auxiliary venturi (chosen)
// idle circuit: the depression it needs to lift its fuel (chosen)
constexpr double kVacLift = 1e3;
// progression (transfer) slot: fed like the idle port for the plate gap it uncovers, up to this share of the
// primaries' bore area (chosen)
constexpr double kProgCap = 0.035;
constexpr double kNeedleMid = 0.93;     // needle jet mid-range mixture vs the main jet's (chosen: ~13.8 vs 12.8)
constexpr double kCutPerMm = 0.10;      // slide cutaway: fuel per mm about 2.5 over 1/8-1/4 (Mikuni VM Super Tuning
                                        // Manual fig. 17: about +-8-10 % across the cutaways)
constexpr double kJetAhead = 0.025;     // main jets ahead of the bowl's centre (m, chosen): fuel level at the jet
                                        // drops by kJetAhead * a / g under acceleration
// icing (chosen, so that the venturi air drops up to ~35 K below ambient - UK CAA Safety Sense 14: up to 35 C;
// CASA: up to 39 K - and most at closed throttle, where icing is worst): share of the fuel that evaporates in the
// venturi, recovery of the plate's expansion cooling at the metal, how much of the manifold's heat reaches the
// carburettor body, the share of the excess vapour that freezes on
constexpr double kEvapShare = 0.5, kRecovery = 0.7, kBodyWarm = 0.10, kCapture = 0.05;

double butterfly(double t) { return 1.0 - std::cos(0.5 * kPi * std::pow(clampv(t, 0.0, 1.0), 0.85)); }
// a flat-bottomed slide lifted h (share of the bore) in a round bore: the open circular segment's share
double segment(double h) {
    h = clampv(h, 0.0, 1.0);
    const double th = 2.0 * std::acos(1.0 - 2.0 * h);
    return (th - std::sin(th)) / (2.0 * kPi);
}
// expansibility of the gas through a nozzle / venturi throat at a pressure drop dp (ISO 5167-4, small diameter ratio)
double expansibility(double dp, double p) {
    const double r = clampv(1.0 - dp / std::max(1.0, p), 0.53, 1.0);
    if (1.0 - r < 1e-6) return 1.0;
    const double g = kGamma;
    return std::sqrt(g / (g - 1.0) * std::pow(r, 2.0 / g) * (1.0 - std::pow(r, (g - 1.0) / g)) / (1.0 - r));
}
double sq(double x) { return x * x; }
} // namespace

double satVapourPa(double tC, bool overIce) {
    if (overIce && tC < 0.0) return 611.15 * std::exp((23.036 - tC / 333.7) * (tC / (279.82 + tC)));
    return 611.21 * std::exp((18.678 - tC / 234.5) * (tC / (257.14 + tC)));
}

const char* carbTypeName(int t) {
    static const char* k[] = {"Fixed venturi (all barrels together)", "Progressive 2-barrel", "4-barrel, vacuum secondaries",
                              "4-barrel, mechanical secondaries", "Side-draft twin-choke (one per cylinder)",
                              "Constant velocity (CV / SU)", "Slide (motorcycle)"};
    return k[clampv(t, 0, (int)CarbType::Count - 1)];
}
const char* carbTypeShort(int t) {
    static const char* k[] = {"Carburettor", "2-barrel (progressive)", "4-barrel (vacuum sec.)", "4-barrel (mech. sec.)",
                              "Side-draft carb", "CV carburettor", "Slide carburettor"};
    return k[clampv(t, 0, (int)CarbType::Count - 1)];
}
const char* carbTypeNames() {
    return "Fixed venturi (all barrels together)\0Progressive 2-barrel\0004-barrel, vacuum secondaries\0"
           "4-barrel, mechanical secondaries\0Side-draft twin-choke (one per cylinder)\0Constant velocity (CV / SU)\0"
           "Slide (motorcycle)\0";
}

void applyCarbType(EngineParams& p, int type) {
    p.carbType = clampv(type, 0, (int)CarbType::Count - 1);
    const CarbType t = (CarbType)p.carbType;
    p.itb = t == CarbType::SideDraft ? 1 : (p.fuelSystem == FuelSystem::Carburetor && p.itb && t != CarbType::Slide && t != CarbType::CV ? 0 : p.itb);
    p.airBleed = 1; p.powerValve_kPa = 0; p.powerEnrich = 0;
    switch (t) {
    case CarbType::FixedVenturi:
        p.powerValve_kPa = 22; p.powerEnrich = 0.15f; p.accelPump = 1.0f;
        break;
    case CarbType::Progressive2:
        p.carbBarrels = 2; p.secondaryOpen = 0.66f; p.accelPump = 1.0f;
        break;
    case CarbType::VacuumSec4:
        p.carbBarrels = 4; p.powerValve_kPa = 22; p.powerEnrich = 0.15f; p.secondaryOpen = 1.0f; p.accelPump = 1.0f;
        break;
    case CarbType::MechSec4:
        p.carbBarrels = 4; p.powerValve_kPa = 22; p.powerEnrich = 0.15f; p.secondaryOpen = 0.4f; p.accelPump = 1.0f;
        break;
    case CarbType::SideDraft:
        p.carbBarrels = 1; p.accelPump = 1.0f;
        break;
    case CarbType::CV:
        p.cvDepression_kPa = 1.5f; p.cvDamper_s = 0.15f; p.needle = 1; p.accelPump = 0;
        break;
    case CarbType::Slide:
        p.carbBarrels = 1; p.needle = 1; p.slideCutaway = 2.5f; p.accelPump = 0;
        break;
    default: break;
    }
}

void Carburetor::reset(const EngineParams& p, int inlets) {
    type_ = p.carbType;
    plateP_ = plateS_ = secVac_ = secPos_ = lift_ = pv_ = 0;
    piston_.assign(std::max(1, inlets), 0.06);
    pistonDp_.assign(std::max(1, inlets), 0.0);
    iceKg_ = 0; surfK_ = 273.15 + p.ambientTemp_C; accel_ = 0;
    sigP_ = vac_ = far_ = maTot_ = dpV_ = 0;
    Ta_ = 273.15 + p.ambientTemp_C; pa_ = 101325; hvap_ = 350e3;
    fIdle_ = fMain_ = fAll_ = 0;
    tel = CarbTelemetry();
}

double Carburetor::openFraction(const EngineParams& p, double thr, double dt) {
    type_ = p.carbType;
    thr = clampv(thr, 0.0, 1.0);
    lift_ = thr;
    const int nB = std::max(1, (int)p.carbBarrels);
    const bool staged = carbStaged(type_) && nB >= 2;
    const int nP = staged ? std::max(1, nB / 2) : nB, nS = nB - nP;
    plateS_ = 0; secPos_ = 0;
    if (type_ == (int)CarbType::Slide) {
        plateP_ = segment(thr);
        return plateP_;
    }
    plateP_ = butterfly(thr);
    if (staged) {
        if (type_ == (int)CarbType::VacuumSec4) {
            // the diaphragm pulls the secondaries open against its spring once the primary venturi's depression
            // passes the opening point (fully open ~2x that), a check ball slows the opening, they snap shut; a
            // lockout keeps them shut until the primaries are well open
            // (Holley: one port in a primary venturi, one in a secondary - the opening secondaries help themselves on;
            //  its spring chart: the stock spring starts them at ~2240 rpm and has them full open at ~8160 on a 350 CID
            //  at full throttle - Holley 20-13 instructions. The depression grows with the square of the flow: full
            //  open at ~13x the starting depression)
            const double so = std::max(0.05, (double)p.secondaryOpen) * 1e3;
            const double tgt = smoothstep(so, 13.0 * so, sigP_ + sigS_) * smoothstep(0.45, 0.85, thr);
            const double tau = tgt > secVac_ ? 0.35 : 0.08;
            secVac_ += (tgt - secVac_) * (1.0 - std::exp(-dt / tau));
            secPos_ = std::min(secVac_, thr);
        } else {
            // linkage: the secondaries start at secondaryOpen of the pedal and reach full open with the primaries
            const double so = clampv((double)p.secondaryOpen, 0.0, 0.95);
            secPos_ = clampv((thr - so) / (1.0 - so), 0.0, 1.0);
        }
        plateS_ = butterfly(secPos_);
    }
    return (nP * plateP_ + nS * plateS_) / nB;
}

double Carburetor::bridgeArea(int k, double aVenturi) const {
    if (type_ != (int)CarbType::CV || piston_.empty()) return 0.0;
    // near full lift the piston clears the bore and the venturi recovers its pressure like a fixed one (chosen)
    const double x = piston_[clampv(k, 0, (int)piston_.size() - 1)];
    return kCdV * aVenturi * x / std::max(1e-3, 1.0 - smoothstep(0.85, 1.0, x));
}

double Carburetor::meter(const EngineParams& p, int k, const CarbIn& in, double dt) {
    const double ma = std::max(0.0, in.ma);
    const double rhoA = in.pa / (kRair * in.Ta);
    const double fuelDens = std::sqrt(in.rhoF / kRhoF0) * in.flowScale;     // jets meter by volume
    const double dens = fuelDens * std::sqrt(kRhoA0 / rhoA);               // thin (hot / high) air: richer
    const double vac = std::max(0.0, in.pa - in.pm);
    const double head = std::max(0.0, in.rhoF * kG * ((double)p.floatLevel_mm * 1e-3 + kJetAhead * accel_ / kG));
    const double ice = tel.ice;
    const int nB = std::max(1, (int)p.carbBarrels);
    const bool staged = carbStaged(type_) && nB >= 2;
    const int nP = staged ? std::max(1, nB / 2) : nB, nS = nB - nP;
    // ---- main circuit(s)
    double fMain = 0, sig = 0, sigN = 0;   // venturi depression, depression at the nozzle / jet
    double mainFrac = 0;                   // how far the (primary) main circuit has come in, 0..1
    auto mainOf = [&](double m, double aV, double gain, double afrNom) -> double {
        if (m <= 1e-9 || aV <= 1e-9) return 0.0;
        double dp = sq(m / (kCdV * aV)) / (2.0 * rhoA);
        double Y = expansibility(dp, in.pa);
        dp /= Y * Y;
        Y = expansibility(dp, in.pa);
        const double dpN = gain * dp;
        const double lift = std::max(0.0, dpN - head) / std::max(1.0, dpN);
        // without a bleed the expanding throat gas makes it ~1/Y richer; the bleed sized (1) takes that away
        const double bleed = std::pow(Y, (double)p.airBleed - 1.0);
        if (sig == 0.0) { sig = dp; mainFrac = std::sqrt(lift); }
        return m * (double)p.mainJet / afrNom * dens * std::sqrt(lift) * bleed / std::max(0.3, 1.0 - 0.5 * ice);
    };
    const bool hasPv = p.powerValve_kPa > 0.0f;
    // the main jet's size (mainJet 1 = 12.8 at full throttle) is the type's design: a downdraft with a power valve
    // runs a lean main jet (+15 % from the valve at full load - chosen), the others jet the main for full power. A
    // missing / plugged valve leaves the lean main jet: lean at full load until rejetted
    const bool pvDesign = type_ == (int)CarbType::FixedVenturi || type_ == (int)CarbType::VacuumSec4 || type_ == (int)CarbType::MechSec4;
    const double afrNom = kAfrMain * (pvDesign ? 1.15 : 1.0);
    const double av = in.aVenturi * (1.0 - 0.5 * ice);
    if (type_ == (int)CarbType::CV) {
        // the piston rises until its depression balances its weight + spring: the bridge opens with the air flow and
        // the depression over the jet stays ~cvDepression; the oil damper delays the rise after a snap opening - the
        // depression (and the jet's flow) rise above it meanwhile; past full lift it is a fixed venturi
        const double dpCv = std::max(0.3, (double)p.cvDepression_kPa) * 1e3;
        const int kk = std::min((int)piston_.size() - 1, k);
        double& x = piston_[kk];
        // the depression across the gap under the piston (at equilibrium ~dpCv; above it while the damper holds the
        // piston down; past full lift the fixed venturi's)
        double dp = sq(ma / (kCdV * av * std::max(0.02, x))) / (2.0 * rhoA);
        dp = std::min(dp, std::max(vac, 0.25 * dpCv));
        // the piston answers the force of the depression over it, averaged over the intake pulses by its mass (~30 ms,
        // chosen): it moves towards the lift where that depression would equal its weight + spring - rising through
        // the damper, falling freely (the damper's valve opens)
        double& dpm = pistonDp_[kk];
        dpm += (dp - dpm) * std::min(1.0, dt / 0.03);
        const double xeq = clampv(x * std::sqrt(std::max(0.0, dpm) / dpCv), 0.06, 1.0);
        const double tau = xeq > x ? std::max(0.005, (double)p.cvDamper_s) : 0.04;
        x += (xeq - x) * (1.0 - std::exp(-dt / tau));
        const double Y = expansibility(dp, in.pa);
        // the needle's profile: the mid-range mixture through most of the lift, the main jet's towards full lift
        const double needleMid = (double)p.needle * kNeedleMid;
        const double needleRel = needleMid + ((double)p.mainJet - needleMid) * smoothstep(0.55, 0.95, x);
        const double onset = smoothstep(0.04, 0.2, x);   // the needle's thick end all but closes the jet at the bottom
        const double lift = std::min(1.5, std::max(0.0, dp - head) / std::max(1.0, dp) / std::max(0.05, 1.0 - in.rhoF * kG * p.floatLevel_mm * 1e-3 / dpCv));
        // the fuel follows the jet's depression; the air through the bridge stops growing with it as the gas
        // expands (Y): a lagging piston enriches
        fMain = ma * needleRel / kAfrMain * onset * dens * std::sqrt(lift) / Y * std::pow(Y, (double)p.airBleed - 1.0);
        sig = sigN = dp;
        mainFrac = onset * std::sqrt(lift);
        if (k == 0) tel.piston = x;
    } else if (type_ == (int)CarbType::Slide) {
        // the slide is the throttle and the venturi: the needle jet sits under it, the depression from the air
        // through the gap; the needle (on the slide) and then the main jet meter, the cutaway sets 1/8-1/4
        const double s = lift_;
        const double aSl = std::max(1e-7, 0.85 * segment(s) * in.aBore);
        double dp = std::min(sq(ma / aSl) / (2.0 * rhoA), std::max(vac, 1.0));
        const double Y = expansibility(dp, in.pa);
        const double needleRel = (double)p.needle * (kNeedleMid + 0.03 * smoothstep(0.25, 0.6, s));
        const double rel = needleRel + ((double)p.mainJet - needleRel) * smoothstep(0.6, 0.95, s);
        const double bump = smoothstep(0.04, 0.125, s) * (1.0 - smoothstep(0.25, 0.45, s));
        const double cut = std::max(0.5, 1.0 - kCutPerMm * ((double)p.slideCutaway - 2.5) * bump);
        const double onset = smoothstep(0.03, 0.2, s);   // the needle's thick end all but shuts the jet below ~1/8
        const double lift = std::max(0.0, dp - head) / std::max(1.0, dp);
        fMain = ma * rel / kAfrMain * cut * onset * dens * std::sqrt(lift) * std::pow(Y, (double)p.airBleed - 1.0);
        sig = sigN = dp;
        mainFrac = onset * std::sqrt(lift);
        if (k == 0) tel.piston = s;
    } else {
        // fixed venturis: the air splits between primaries and secondaries by their open area (the idle air goes
        // through the primaries)
        const double aB = in.aBore / nB;
        const double openP = nP * plateP_ + in.aIdle / std::max(1e-9, aB), openS = nS * plateS_;
        const double share = openP / std::max(1e-12, openP + openS);
        const double gain = type_ == (int)CarbType::SideDraft ? kAuxGain : kBoosterGain;
        // a progressive 2-barrel without a power valve: economy-jetted primary, power-jetted secondary (together
        // ~12.8 at full throttle - chosen, the DGV's 'cruise on the primary' design)
        const bool econ = type_ == (int)CarbType::Progressive2 && !hasPv;
        const double mP = mainOf(ma * share, av * nP / nB, gain, econ ? kAfrEconP : afrNom) * (1.0 + (hasPv ? (double)p.powerEnrich * pv_ : 0.0));
        const double sigPrim = sig;
        sig = 0;
        const double mS = nS > 0 ? mainOf(ma * (1.0 - share), av * nS / nB, gain, econ ? kAfrEconS : kAfrMain) : 0.0;
        if (k == 0) sigS_ = nS > 0 ? sig : 0.0;
        fMain = mP + mS;
        sig = sigPrim;
        sigN = gain * sigPrim;
    }

    fMain *= ma > 1e-12 ? clampv(in.fresh / ma, 0.0, 1.0) : 0.0;   // (only the fresh air is metered)

    // ---- idle + progression: the idle port below the closed plate and the transfer slot at its edge, fed by the
    //      depression downstream of the plate through the idle jet - they meter the air that passes the plate's gap
    //      (the idle screw's crack, and the slot while the plate's edge is at it; past it the slot sits above the
    //      plate). As the venturi signal brings the main nozzle in, the idle flow tapers off (Holley 2300C / 4160
    //      service manual): the idle jet is fed from the main well, whose level the main nozzle draws down - taken
    //      as complementary to the main circuit's flow (chosen)
    double fIdle = 0;
    {
        const double aPrim = in.aBore * nP / nB;
        const bool slide = type_ == (int)CarbType::Slide;
        const double plate = slide ? segment(lift_) : plateP_;
        const double gap = plate * aPrim, cap = kProgCap * aPrim;
        double prog = std::min(gap, cap) * (1.0 - smoothstep(cap, 4.0 * cap, gap));
        // a slide carburettor's pilot outlet and bypass sit just behind the slide: they carry it up to ~1/8-1/4
        // (Mikuni VM tuning manual: pilot circuit idle to ~1/4)
        if (slide) prog = std::min(gap, segment(0.15) * in.aBore) * (1.0 - smoothstep(0.15, 0.3, lift_));
        const double aOpen = in.aIdle + (slide ? plate * in.aBore : (nP * plateP_ + nS * plateS_) / nB * in.aBore);
        const double share = (in.aIdle + prog) / std::max(1e-12, aOpen);
        const double lift = std::sqrt(std::max(0.0, vac - kVacLift) / std::max(1.0, vac));
        const double taper = 1.0 - 0.9 * mainFrac;
        fIdle = std::max(0.0, in.fresh) * share * (double)p.idleMixture / kAfrIdle * fuelDens * lift * taper;
    }
    if (k == 0) {
        // shared state from the first inlet (one carburettor; ITB / side-draft chokes all alike)
        sigP_ = sig;
        vac_ = vac; Ta_ = in.Ta; pa_ = in.pa; hvap_ = in.hvap;
        dpV_ = sig;
        tel.signalKPa = sig * 1e-3;
    }
    maTot_ += ma * dt;
    fIdle_ += fIdle * dt; fMain_ += fMain * dt;
    return fIdle + fMain;
}

void Carburetor::stepShared(const EngineParams& p, double dt, double humidityPct, double accelLong, double wallK) {
    accel_ += (accelLong - accel_) * std::min(1.0, dt / 0.2);
    // power valve: a spring holds it open, the manifold vacuum on its diaphragm closes it (Holley: rated in inHg)
    const double pvTgt = p.powerValve_kPa > 0.0f ? smoothstep(p.powerValve_kPa * 1e3 + 2e3, p.powerValve_kPa * 1e3 - 2e3, vac_) : 0.0;
    pv_ += (pvTgt - pv_) * (1.0 - std::exp(-dt / 0.05));
    tel.powerValve = pv_;
    tel.secondary = carbStaged(p.carbType) ? secPos_ : 0.0;
    if (!carbHasNeedle(p.carbType)) tel.piston = 0;

    const double maKgs = maTot_ / std::max(1e-9, dt), fuel = (fIdle_ + fMain_) / std::max(1e-9, dt);
    far_ = maKgs > 1e-6 ? std::min(0.2, fuel / maKgs) : 0.0;
    if (fIdle_ + fMain_ > 1e-15) { tel.idleShare = fIdle_ / (fIdle_ + fMain_); tel.mainShare = fMain_ / (fIdle_ + fMain_); }
    else tel.idleShare = tel.mainShare = 0;

    // ---- icing: the venturi air cools by the fuel evaporating in it and by its expansion (the venturi's, and the
    //      plate's - mostly recovered at the metal); the body sits on the manifold and takes a little of its heat. Below
    //      0 C the moisture beyond what saturated air holds at the metal freezes onto it and closes the throttle.
    {
        const double cp = 1005.0;
        const double dTevap = kEvapShare * far_ * hvap_ / cp;
        const double rV = clampv(1.0 - dpV_ / std::max(1.0, pa_), 0.3, 1.0), rP = clampv(1.0 - vac_ / std::max(1.0, pa_), 0.3, 1.0);
        const double dTexp = Ta_ * (1.0 - std::pow(rV, 0.2857)) + (1.0 - kRecovery) * Ta_ * (1.0 - std::pow(rP, 0.2857));
        const double tv = Ta_ - (maKgs > 1e-5 ? std::min(60.0, dTevap + dTexp) : 0.0);
        const double tgt = tv + kBodyWarm * (wallK - tv);
        surfK_ += (tgt - surfK_) * std::min(1.0, dt / 20.0);
        tel.venturiC = tv - 273.15; tel.surfaceC = surfK_ - 273.15;
        const double rh = clampv(humidityPct, 0.0, 100.0) * 0.01;
        const double ambC = Ta_ - 273.15;
        const double pvA = rh * satVapourPa(ambC, false);
        const double wA = 0.622 * pvA / std::max(1.0, pa_ - pvA);
        const double sC = surfK_ - 273.15;
        if (sC < 0.0) {
            const double ps = satVapourPa(sC, true);
            const double wS = 0.622 * ps / std::max(1.0, pa_ - ps);
            iceKg_ += kCapture * maKgs * std::max(0.0, wA - wS) * dt;
        } else iceKg_ -= iceKg_ * std::min(1.0, dt * (0.05 + 0.02 * sC));
        // ~1 mm of ice round 5 mm of the throttle bore's edge closes most of a part-open throttle (chosen)
        const double d = std::max(10.0, (double)p.throttleBore_mm) * 1e-3;
        const double full = std::max(1, (int)(p.itb ? p.cylinders : p.carbBarrels)) * 917.0 * kPi * d * 0.005 * 0.001;
        tel.ice = clampv(iceKg_ / full, 0.0, 0.9);
    }
    maTot_ = fIdle_ = fMain_ = 0;
}

double Carburetor::percolation(const EngineParams& p, double bowlC, double alcoholPct, double rpm) {
    (void)p;
    // hot soak: with the engine stopped the bowl / main well boils; the vapour pushes fuel out of the nozzle into the
    // venturi - a flooded hot start. Onset (chosen): gasoline ~55 C, alcohol blends boil later
    const double onset = 55.0 + 0.15 * clampv(alcoholPct, 0.0, 100.0);
    const double r = rpm < 50.0 ? 2.5e-6 * std::max(0.0, bowlC - onset) : 0.0;   // kg/s per K (chosen: ~2 mL/min per 10 K)
    tel.percolationGs = r * 1e3;
    return r;
}

} // namespace es
