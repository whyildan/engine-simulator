#include "sim/Auxiliary.h"
#include "sim/Thermal.h"
#include "core/MathUtil.h"
#include <algorithm>
#include <cmath>

namespace es {

double wetBulbC(double t, double rh) {
    rh = clampv(rh, 1.0, 100.0);
    return t * std::atan(0.151977 * std::sqrt(rh + 8.313659)) + std::atan(t + rh) - std::atan(rh - 1.676331) +
           0.00391838 * std::pow(rh, 1.5) * std::atan(0.023101 * rh) - 4.686035;
}

double fanRatedW(const EngineParams& p) {
    if (p.fanW > 1.0f) return p.fanW;
    return clampv(120.0 + 90.0 * ratedDisplacementL(p), 150.0, 600.0);
}

double fuelPumpRatedW(const EngineParams& p) { return 0.6 * std::max(10.0f, p.comp.fuelPumpLph); }

double wmiNozzleCcMin(const EngineParams& p) {
    if (p.wmiNozzleCcMin > 1.0f) return p.wmiNozzleCcMin;
    // 20 % of the rated fuel flow by volume (petrol 43 MJ/kg, 745 kg/m3), to 25 cc/min
    const double fuelCcMin = ThermalModel::ratedFuelPowerW(p) / 43e6 / 0.745 * 60.0 * 1000.0;
    return std::max(25.0, std::round(0.2 * fuelCcMin / 5.0) * 5.0);
}

void Auxiliary::setup(const EngineParams& p) {
    pumpFullW_ = fuelPumpRatedW(p);
    wmiLevelL = p.wmiTankL;
    sprayLevelL = p.icSprayTankL;
    acPull = 1; acOnT = 0;
}

void Auxiliary::step(double dt, const AuxCommands& c, const EngineParams& p, double rpm, double volts, double fanDutyNow,
                     double boostBar, double airKgs, bool ignition) {
    const double omega = std::max(30.0, rpm * 2.0 * kPi / 60.0);
    const double vf = clampv(volts / 13.5, 0.0, 1.1);

    // ---- radiator fan: power with the cube of its speed (the duty), and the voltage
    const double fd = clampv(fanDutyNow, 0.0, 1.0);
    fanW = fanRatedW(p) * fd * fd * fd * vf * vf;

    // ---- fuel pump: speed from the duty and the battery
    pumpSpeed = ignition ? clampv(c.pumpDuty, 0.0, 1.0) * vf : 0.0;
    pumpW = pumpFullW_ * pumpSpeed * pumpSpeed;

    // ---- A/C compressor: clutch in -> torque at the crank; cabin pull-down: the demand falls as the cabin cools
    //      and comes back while it is off
    const bool comp = p.acFitted && c.acClutch && rpm > 200.0;
    if (comp) { acOnT += dt; acPull += (0.0 - acPull) * (1.0 - std::exp(-dt / 300.0)); }
    else { acOnT = 0; acPull += (1.0 - acPull) * (1.0 - std::exp(-dt / 600.0)); }
    if (comp) {
        const double amb = clampv((p.ambientTemp_C - 5.0) / 30.0, 0.3, 1.3);
        const double demand = kAcSteadyW * (1.0 + kAcPullExtra * acPull) * amb;
        const double kick = acOnT < 0.3 ? 1.3 : 1.0;
        acTorque = std::min(demand / omega, kAcMaxTorque) * kick;
        acPowerW = acTorque * omega;
    } else { acTorque = 0; acPowerW = 0; }
    condenserW = 3.0 * acPowerW;

    // ---- water / methanol: the nozzle sprays against the charge pressure; the tank runs dry
    wmiCcMin = wmiExpectCcMin = 0; wmiWaterKgs = wmiMethKgs = 0;
    const double nozzle = wmiNozzleCcMin(p);
    const double duty = (p.wmiFitted && ignition) ? clampv(c.wmiDuty, 0.0, 1.0) : 0.0;
    if (duty > 0.0) {
        const double pump = std::max(1.0f, p.wmiPumpBar);
        wmiExpectCcMin = nozzle * duty * std::sqrt(std::max(0.0, pump - std::max(0.0, boostBar)) / pump);
        const double left = p.wmiTankL > 0 ? wmiLevelL / p.wmiTankL : 0.0;
        wmiCcMin = wmiExpectCcMin * clampv(left / 0.05, 0.0, 1.0) * std::min(1.0, vf);   // (sucks air in the last 5 %)
        const double ls = wmiCcMin * 1e-3 / 60.0;                                       // litres / s
        wmiLevelL = std::max(0.0, wmiLevelL - ls * dt);
        const double m = clampv(p.wmiMethPct * 0.01, 0.0, 1.0);
        wmiWaterKgs = ls * (1.0 - m) * 1.000;
        wmiMethKgs = ls * m * 0.791;
    }
    wmiFlowPct = wmiExpectCcMin > 1.0 ? 100.0 * wmiCcMin / wmiExpectCcMin : 100.0;
    const double evapW = 0.5 * wmiWaterKgs * kHvapWater + 0.6 * wmiMethKgs * kHvapMethanol;
    const double tgt = evapW / (std::max(1e-3, airKgs) * 1005.0);
    wmiCoolK += (tgt - wmiCoolK) * std::min(1.0, dt / 0.15);

    // ---- intercooler spray
    sprayKgs = 0;
    if (p.icSprayFitted && c.spray && sprayLevelL > 0.0 && ignition) {
        const double ls = std::max(0.0f, p.icSprayLmin) / 60.0;
        sprayKgs = ls;
        sprayLevelL = std::max(0.0, sprayLevelL - ls * dt);
    }

    // ---- electrical balance: the alternator gives about half its rating at idle, all of it by ~2500 rpm; what it
    //      cannot give comes out of the battery (the voltage sags - Electrical)
    // (the pump on its relay is part of the base load; only a pump the ECU slows changes it)
    const double pumpExtra = c.pumpDuty < 0.999 ? pumpW - pumpFullW_ : 0.0;
    const double ext = fanW + pumpExtra +(duty > 0.0 ? kWmiPumpW : 0.0) + (p.acFitted && c.acBlower ? kAcBlowerW : 0.0) +
                       (sprayKgs > 0.0 ? 40.0 : 0.0);
    extraW = ext;
    altMaxW = std::max(0.0, (double)p.altAmps) * 14.0 * (0.55 * smoothstep(350.0, 800.0, rpm) + 0.45 * smoothstep(800.0, 2500.0, rpm));
    const double want = baseW_ + pumpFullW_ + ext;
    demandW = want;
    altW = std::min(want, altMaxW);
    // the torque for the loads beyond the base (the base is in the engine's constant accessory drag)
    const double extraGiven = altW - std::min(want - ext, altMaxW);
    // (never negative: a slowed fuel pump only takes less of the base load, which the constant accessory drag stands for;
    //  with the key off the alternator is not excited)
    altTorque = ignition ? clampv(extraGiven / (kAltEff * omega), 0.0, 40.0) : 0.0;
}

} // namespace es
