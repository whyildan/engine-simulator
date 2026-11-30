#include "sim/Breathing.h"
#include <algorithm>
#include <cmath>

namespace es {

const char* pcvTypeNames() { return "Road draft tube (vented to air)\0PCV valve into the manifold\0Breather into the intake (no valve)\0"; }
const char* pcvFaultNames() { return "None\0PCV valve stuck open\0Cracked PCV hose (vacuum leak)\0Breather blocked\0"; }
const char* evapFaultNames() { return "None\0Purge valve stuck open\0Purge valve stuck shut\0"; }

void breathingDefaults(EngineParams& p, bool pcv, bool evap) {
    if (pcv) {
        const bool bike = p.cylinders <= 2 && ratedDisplacementL(p) < 1.3;
        p.pcvType = (int32_t)(isDiesel(p) || bike ? PcvType::Breather : PcvType::Valve);
    }
    if (evap) p.canister_L = p.fuelSystem == FuelSystem::EFI && !isTwoStroke(p) && !isDiesel(p) ? 1.5f : 0.0f;
}

double purgeFlowShape(double duty, double pr) {
    const double e = purgeDutyEff(duty);
    if (e <= 0 || pr >= 1.0) return 0.0;
    const double full = orificeFlow(1.0, 1e5, 300.0, 0.1e5);
    return e * orificeFlow(1.0, 1e5, 300.0, std::max(0.0, pr) * 1e5) / full;
}

double fuelRvpPsi(double alcoholPct) {
    const double a = clampv(alcoholPct, 0.0, 100.0);
    // 9 psi, +1 psi by ~10 % alcohol, back to 9 by ~40 %, ~6 at 85 %, ~4.6 neat (chosen piecewise, see the header)
    if (a <= 10.0) return 9.0 + 0.1 * a;
    if (a <= 40.0) return 10.0 - (a - 10.0) / 30.0;
    if (a <= 85.0) return 9.0 - 3.0 * (a - 40.0) / 45.0;
    return 6.0 - 1.4 * (a - 85.0) / 15.0;
}

// ---- sizes (all chosen, scaled with the displacement):
//  crankcase gas volume: 1 L per litre of displacement + 1 L (crank throws, sump air space, valve covers)
//  oil: 0.8 L per litre + 1.5 L (a 2 L four ~3 L, a V8 ~6 L, a big single ~1.8 L), 0.87 kg/L
//  PCV valve: ~1.5 cfm at idle vacuum for a 5.2 L V8 (an engineer's description of PCV flow; flow bands in US 4056085)
//  -> per litre: 0.33 g/s at idle for a 2 L. Open area at low vacuum 4x the metering area at high vacuum (shape:
//  most flow near 5-10 inHg, little at 18-20 inHg, and falling at the lowest vacuum because the pressure difference
//  goes). The plunger closes between 5 inHg (17 kPa) and 15 inHg (51 kPa); below 5 inHg its spring seats it.
//  breather: 8 mm2 per litre (oil separator restriction: the crankcase sits a few hundred Pa below the air at idle and
//  rises above it at full load)
//  road draft tube: 150 mm2; cracked PCV hose: 1 mm2 (~0.24 g/s at idle - ~7 % of a 2 L engine's idle air; a
//  bigger leak leans a MAF engine into misfire and a stall)
static double pcvArea(double dispL, double vacKPa, bool stuckOpen) {
    const double amax = 6.1e-6 * dispL / 2.0;
    if (stuckOpen) return amax;
    // (with no vacuum the spring holds the plunger on its inlet seat - the backfire check: it opens over 1-5 inHg,
    //  3.4-17 kPa - chosen; so a cranking engine or one at full load passes little and the blow-by leaves through the
    //  breather)
    return amax * smoothstep(3.4, 17.0, vacKPa) * (1.0 - 0.75 * smoothstep(17.0, 51.0, vacKPa));
}

void Breathing::reset(const EngineParams& p, double dispL) {
    dispL_ = std::max(0.05, dispL);
    cc_ = GasNode();
    cc_.V = (1.0 * dispL_ + 1.0) * 1e-3;
    cc_.T = 273.15 + (p.coldStart ? p.ambientTemp_C : 85.0);
    cc_.setPressure(kPatm);
    oilKg_ = 0.87 * (0.8 * dispL_ + 1.5);
    oilFuelKg_ = oilKg_ * clampv((double)p.oilFuel_pct, 0.0, 20.0) * 0.01;
    // canister: butane working capacity 11 g/dL (middle of 8-15) = 110 g per litre of canister
    canL_ = std::max(0.0, (double)p.canister_L);
    canCapKg_ = std::max(1e-6, 0.110 * canL_);
    canKg_ = canCapKg_ * clampv((double)p.canisterLoad_pct, 0.0, 100.0) * 0.01;
    tankC_ = p.ambientTemp_C;
    lossKg_ = 0;
    oilReqSeen_ = p.oilFuelRequest; canReqSeen_ = p.canisterRequest;
    bbAvg_ = pcvAvg_ = brAvg_ = leakAvg_ = oilEvAvg_ = ccHcAvg_ = purgeAvg_ = purgeHcAvg_ = 0;
    dutyNow_ = 0;
}

void Breathing::apply(const EngineParams& p) {
    if (p.oilFuelRequest != oilReqSeen_) {   // an oil change / a dilution set on the bench
        oilReqSeen_ = p.oilFuelRequest;
        oilFuelKg_ = oilKg_ * clampv((double)p.oilFuel_pct, 0.0, 20.0) * 0.01;
    }
    const double l = std::max(0.0, (double)p.canister_L);
    if (std::fabs(l - canL_) > 1e-6) {       // a bigger / smaller canister keeps its share of load
        const double f = canKg_ / std::max(1e-9, canCapKg_);
        canL_ = l; canCapKg_ = std::max(1e-6, 0.110 * canL_); canKg_ = f * canCapKg_;
    }
    if (p.canisterRequest != canReqSeen_) {
        canReqSeen_ = p.canisterRequest;
        canKg_ = canCapKg_ * clampv((double)p.canisterLoad_pct, 0.0, 100.0) * 0.01;
    }
}

// refuelling: the vapour in the tank's space is pushed out as it fills - into the canister (onboard refuelling vapour
// recovery). Uncontrolled displacement loss (AP-42 / MOBILE refuelling equation, mg per litre dispensed):
// 264.2 (-5.909 - 0.0949 dT + 0.0884 Td + 0.485 RVP), Td the dispensed fuel's temperature (F), dT tank - dispensed (F)
void Breathing::refuel(double litres, double rvp, double dispensedC) {
    if (litres <= 0 || canL_ <= 0) return;
    const double td = dispensedC * 1.8 + 32.0, dT = (tankC_ - dispensedC) * 1.8;
    const double mgPerL = std::max(0.0, 264.2 * (-5.909 - 0.0949 * dT + 0.0884 * td + 0.485 * rvp));
    canKg_ += litres * mgPerL * 1e-6;
    if (canKg_ > canCapKg_) { lossKg_ += canKg_ - canCapKg_; canKg_ = canCapKg_; }
}

double Breathing::blowbyLpm() const {
    const double rho = std::max(0.1, cc_.p() / (kR * cc_.T));
    return bbAvg_ / rho * 1e3 * 60.0;
}

BreathOut Breathing::step(const EngineParams& p, const BreathIn& in) {
    BreathOut o;
    const double dt = in.dt;
    if (dt <= 0) return o;
    const double avg = std::min(1.0, dt / 0.5);   // telemetry averaging (over the firing pulses)

    // ================= crankcase
    if (hasCrankcaseVent(p)) {
        GasNode& g = cc_;
        // the gas takes the oil temperature at constant pressure
        {
            const double t = 273.15 + in.oilC;
            if (std::fabs(t - g.T) > 0.01) {
                const double pr = g.p(), m0 = g.m;
                g.T = t; g.setPressure(pr);
                if (m0 > 1e-12) { const double s = g.m / m0; g.mf *= s; g.mb *= s; }
            }
        }
        // blow-by in. Its fuel partly condenses in cold oil (share 0.5 cold, none above 90 C - chosen)
        const double cond = in.blowMf * 0.5 * (1.0 - smoothstep(40.0, 90.0, in.oilC));
        g.m += in.blowM - cond; g.mf += in.blowMf - cond; g.mb += in.blowMb;
        oilFuelKg_ += cond + std::max(0.0, in.linerFuel);
        // the oil gives its fuel back as it gets hot: time constant 30 min at 95 C, x e per 10 K colder (chosen - a
        // drive of an hour or so at operating temperature clears a short-trip dilution; cold oil keeps it)
        const double tau = std::max(300.0, 1800.0 * std::exp((95.0 - in.oilC) / 10.0));
        const double ev = oilFuelKg_ * (1.0 - std::exp(-dt / tau));
        oilFuelKg_ -= ev; g.m += ev; g.mf += ev;
        oilEvAvg_ += (ev / dt - oilEvAvg_) * avg;

        const PcvType type = (PcvType)clampv((int)p.pcvType, 0, (int)PcvType::Count - 1);
        const int fault = clampv((int)p.pcvFault, 0, kPcvFaultCount - 1);
        const double ff = g.fuelFrac(), bf = g.burnedFrac();
        double pcv = 0, br = 0, hc = 0;
        // PCV valve: crankcase -> manifold, one way (the check valve shuts under boost / a backfire)
        if (type == PcvType::Valve) {
            const double vac = std::max(0.0, in.pAir - in.pPlenum) * 1e-3;
            const double a = pcvArea(dispL_, vac, fault == kPcvStuckOpen);
            const double f = limitedFlow(a, g.p(), g.T, g.V, in.pPlenum, in.tPlenum, 1e3, dt, 0.4);
            if (f > 0) {
                pcv = std::min(f * dt, 0.3 * g.m);
                g.m -= pcv; g.mf -= pcv * ff; g.mb -= pcv * bf;
                o.m += pcv; o.mf += pcv * ff; o.mb += pcv * bf;
                hc += pcv * ff;
            }
            // a cracked hose: the manifold draws air from outside, past the MAF
            if (fault == kPcvHoseLeak) {
                const double lk = orificeFlow(1.0e-6, kPatm, in.tAmb, in.pPlenum) * dt;
                o.m += lk;
                leakAvg_ += (lk / dt - leakAvg_) * avg;
            } else leakAvg_ += (0.0 - leakAvg_) * avg;
        } else leakAvg_ += (0.0 - leakAvg_) * avg;
        // breather (two way) / road draft tube
        {
            double a = type == PcvType::DraftTube ? 150e-6 : 8.0e-6 * dispL_;
            if (fault == kPcvBreatherBlocked) a = 0.0;
            const double pOut = type == PcvType::DraftTube ? kPatm : in.pAir;
            const double f = a > 0 ? limitedFlow(a, g.p(), g.T, g.V, pOut, in.tAmb, 1e3, dt, 0.4) : 0.0;
            if (f > 0) {           // crankcase gas out
                br = std::min(f * dt, 0.3 * g.m);
                g.m -= br; g.mf -= br * ff; g.mb -= br * bf;
                if (type != PcvType::DraftTube) {   // into the intake ahead of the throttle (lost to the air with a draft tube)
                    o.upM += br; o.upMf += br * ff; o.upMb += br * bf;
                    hc += br * ff;
                }
            } else if (f < 0) {    // fresh air in (from behind the MAF; a draft tube from outside)
                br = f * dt;
                g.m -= br;
                if (type != PcvType::DraftTube) o.mafAirKgs = -f;
            }
        }
        g.m = std::max(1e-9, g.m);
        g.mf = clampv(g.mf, 0.0, g.m); g.mb = clampv(g.mb, 0.0, g.m - g.mf);
        bbAvg_ += (in.blowM / dt - bbAvg_) * avg;
        pcvAvg_ += (pcv / dt - pcvAvg_) * avg;
        brAvg_ += (br / dt - brAvg_) * avg;
        ccHcAvg_ += (hc / dt - ccHcAvg_) * avg;
    }

    // ================= EVAP
    if (hasEvap(p)) {
        // the tank warms towards ambient + 8 K while the pump circulates hot fuel back into it (chosen), 30 min; as it
        // warms the vapour space breathes out into the canister (Reddy); cooling draws air back in (no vapour)
        const double tgt = p.ambientTemp_C + (in.engineOn && !in.carb ? 8.0 : 0.0);
        const double t1 = tankC_;
        tankC_ += (tgt - tankC_) * (1.0 - std::exp(-dt / 1800.0));
        if (tankC_ > t1) {
            const double f1 = t1 * 1.8 + 32.0, f2 = tankC_ * 1.8 + 32.0;
            const double gPerGal = 0.00817 * std::exp(0.2357 * in.rvp) * (std::exp(0.0409 * f2) - std::exp(0.0409 * f1));
            const double gal = std::max(0.0, in.tankCapL - in.tankL) / 3.785;
            canKg_ += gPerGal * gal * 1e-3;
        }
        if (canKg_ > canCapKg_) { lossKg_ += canKg_ - canCapKg_; canKg_ = canCapKg_; }
        // purge: the ECU's duty (stuck valve: open / shut); a carburettor's canister purges through a fixed port that
        // the throttle plate uncovers off idle (ported vacuum - chosen: half the valve's flow)
        double duty = in.purgeDuty;
        if (in.carb) duty = in.throttle > 0.03 ? kPurgeDeadDuty + (1.0 - kPurgeDeadDuty) * 0.5 * smoothstep(0.03, 0.12, in.throttle) : 0.0;
        const int ef = clampv((int)p.evapFault, 0, kEvapFaultCount - 1);
        if (ef == kEvapPurgeOpen) duty = 1.0;
        else if (ef == kEvapPurgeShut) duty = 0.0;
        dutyNow_ = duty;
        double air = 0, hcKg = 0;
        const double e = purgeDutyEff(duty);
        if (e > 0 && in.pPlenum < kPatm) {
            air = e * orificeFlow(kPurgeCdA, kPatm, in.tAmb, in.pPlenum) * dt;
            // desorption: conventional canisters are cleaned by 300-400 bed volumes of purge air -> the vapour per kg
            // of air ~ load / (100 bed volumes of air), at most 1 kg per kg (chosen cap: a saturated canister's
            // first purge gas is mostly vapour)
            const double rhoAir = kPatm / (kR * in.tAmb);
            const double r = std::min(1.0, canKg_ / std::max(1e-9, 100.0 * canL_ * 1e-3 * rhoAir));
            hcKg = std::min(canKg_, air * r);
            canKg_ -= hcKg;
            o.m += air + hcKg; o.mf += hcKg;
        }
        purgeAvg_ += (air / dt - purgeAvg_) * avg;
        purgeHcAvg_ += (hcKg / dt - purgeHcAvg_) * avg;
    } else { dutyNow_ = 0; purgeAvg_ = purgeHcAvg_ = 0; }
    return o;
}

} // namespace es
