#pragma once
// Crankcase ventilation and evaporative emissions (package S7).
//
// Crankcase: the gas that leaks past the piston rings (blow-by, Engine::stepCylinder) fills the crankcase - a gas node
// at the oil temperature. A PCV valve (a spring-loaded tapered plunger: high manifold vacuum pulls it towards its seat,
// so it meters little at idle and most at light load) draws it into the manifold; fresh air comes in through the
// breather from the intake behind the air filter / MAF. When the blow-by is more than the valve passes (full load, or
// boost - the check valve shuts) it goes out the breather into the intake ahead of the throttle / compressor. A road
// draft tube vents it to the air instead; a breather without a valve (diesel closed crankcase ventilation, bikes)
// sends it into the intake.
// The oil holds fuel: fuel in the blow-by condenses in cold oil, and a cold engine's rich mixture wets the cylinder
// walls and is scraped into the sump. Hot oil gives it back as vapour through the PCV - a rich mixture the closed loop
// has to take out (Mazda / NHTSA service bulletins: after many short trips the evaporating fuel sets P0172 "too rich").
//
// EVAP: fuel vapour from the tank (as it warms: Reddy, SAE 892089; and pushed out of it by refuelling: AP-42 / MOBILE
// displacement loss equation) is held in a charcoal canister. A purge valve (PWM solenoid, the ECU's duty) lets the
// manifold vacuum draw air through the canister; the air carries the vapour - fuel the injectors were not told about.
//
// References: DieselNet "Crankcase ventilation" (maximum blow-by: rated kW / 180 dm3/s new, / 90 worn); US 4056085
// (PCV flow bands); PCV flow vs vacuum shape (industry description: low flow at 18-20 inHg, most near 10, falling below
// 7); US 8864877 / US 10323553 (canister butane working capacity 8-15 g/dL, conventional canisters purged with 300-400
// bed volumes); US 5353770 (purge valve not properly open below ~20 % duty); Reddy SAE 892089 (tank vapour generation
// VG = A exp(B RVP) (exp(C T2) - exp(C T1)), g per gallon of vapour space, T in F, RVP in psi; A 0.00817, B 0.2357,
// C 0.0409 for gasoline at sea level).
#include "sim/EngineParams.h"
#include "sim/Gas.h"

namespace es {

enum class PcvType : int32_t { DraftTube = 0, Valve = 1, Breather = 2, Count };
enum PcvFault : int { kPcvOk, kPcvStuckOpen, kPcvHoseLeak, kPcvBreatherBlocked, kPcvFaultCount };
enum EvapFault : int { kEvapOk, kEvapPurgeOpen, kEvapPurgeShut, kEvapFaultCount };
const char* pcvTypeNames();
const char* pcvFaultNames();
const char* evapFaultNames();

// blow-by and a crankcase to ventilate: piston four-strokes (a two-stroke's crankcase is its scavenging pump; the
// rotary's seals are modelled as apex leakage between its chambers)
inline bool hasCrankcaseVent(const EngineParams& p) { return !isTwoStroke(p) && !isRotary(p); }
// an evaporative system: a canister, on an engine that burns gasoline (a diesel's fuel barely evaporates)
inline bool hasEvap(const EngineParams& p) { return p.canister_L > 0.01f && !isDiesel(p); }

// what an engine of this kind has (presets, the engine builder, older engine files): PCV valve on a petrol car
// engine, a breather into the intake on a diesel (closed crankcase ventilation) and on a motorcycle-size engine (one
// or two cylinders under 1.3 L - chosen rule); a 1.5 L canister with fuel injection, none on a carburettor (the
// classic engines here) or a two-stroke
void breathingDefaults(EngineParams& p, bool pcv = true, bool evap = true);

// effective leakage area past the rings per cylinder (m2) per metre of bore (~0.15 mm2 at 86 mm: the order of a top
// ring gap's open area). Calibrated between two yardsticks: DieselNet's maximum blow-by of a new engine, rated kW / 180
// dm3/s (a diesel rule) - the petrol presets come out at ~0.8 of it at 85 % of their rev limit, the diesels (higher
// cylinder pressures) at ~1.5-2x - and the usual "well under 1 % of the intake flow" for a new engine (here ~0.4 % on
// petrol, ~0.7 % on diesel at full load)
constexpr double kRingCdAPerBore = 1.8e-6;

// purge valve: effective area at full duty (chosen: ~0.7 g/s choked, ~35 L/min - the order of a passenger car's
// purge flow; no published valve data found) and its duty dead band (US 5353770: below ~20 % the valve is not properly
// open - chosen 15 %, then linear)
constexpr double kPurgeCdA = 3.0e-6;
constexpr double kPurgeDeadDuty = 0.15;
inline double purgeDutyEff(double duty) { return clampv((duty - kPurgeDeadDuty) / (1.0 - kPurgeDeadDuty), 0.0, 1.0); }
// share of the full-duty, choked flow at a duty and manifold / ambient pressure ratio (the ECU's model of its valve
// uses the same shape with its own flow figure)
double purgeFlowShape(double duty, double pr);

// Reid vapour pressure (psi) of the fuel by its alcohol share - chosen: summer gasoline 9 psi; small ethanol shares
// raise it (azeotropes: E10 ~ +1 psi), high ones lower it (E85 ~6, methanol blends lower still)
double fuelRvpPsi(double alcoholPct);

struct BreathIn {
    double dt = 0;
    double pPlenum = 101325, tPlenum = 300;   // manifold (after the throttle)
    double pAir = 101325;                     // the intake ahead of the throttle / compressor (breather, canister vent)
    double tAmb = 298;                        // K
    double oilC = 85;
    double blowM = 0, blowMf = 0, blowMb = 0; // blow-by this step (kg: total, unburned fuel, burned gas)
    double linerFuel = 0;                     // fuel scraped off cold cylinder walls into the oil this step (kg)
    double purgeDuty = 0;                     // ECU purge valve duty 0..1
    double throttle = 0;                      // carburettor: ported-vacuum purge opens off idle
    bool carb = false;
    bool engineOn = false;                    // ignition on (the fuel pump returns warm fuel to the tank)
    double tankL = 30, tankCapL = 50, rvp = 9;
};
// what goes into the intake this step (kg): into the manifold, and into the intake ahead of the throttle (boosted:
// ahead of the compressor); fresh air drawn through the breather from behind the MAF (kg/s - it reads it)
struct BreathOut {
    double m = 0, mf = 0, mb = 0;
    double upM = 0, upMf = 0, upMb = 0;
    double mafAirKgs = 0;
};

class Breathing {
public:
    void reset(const EngineParams& p, double dispL);     // a new engine (bench state from the parameters)
    void apply(const EngineParams& p);                    // live parameters / bench requests
    BreathOut step(const EngineParams& p, const BreathIn& in);
    void refuel(double litres, double rvp, double dispensedC);   // vapour pushed out of the tank into the canister
    // a rebuild while running keeps the oil's fuel share, the canister's load and the tank temperature
    void carry(const Breathing& o) {
        oilFuelKg_ = o.oilFuelKg_ / std::max(1e-9, o.oilKg_) * oilKg_;
        canKg_ = std::min(canCapKg_, o.canKg_); tankC_ = o.tankC_; lossKg_ = o.lossKg_;
        oilReqSeen_ = o.oilReqSeen_; canReqSeen_ = o.canReqSeen_;
    }

    double pressure() const { return cc_.p(); }           // crankcase, Pa
    // telemetry
    double crankcaseKPaG() const { return (cc_.p() - kPatm) * 1e-3; }   // gauge
    double blowbyLpm() const;                             // at the crankcase's temperature / pressure
    double blowbyGs() const { return bbAvg_ * 1e3; }
    double pcvGs() const { return pcvAvg_ * 1e3; }        // crankcase -> manifold through the PCV valve
    double breatherGs() const { return brAvg_ * 1e3; }    // + out of the crankcase into the intake / air, - fresh air in
    double leakGs() const { return leakAvg_ * 1e3; }      // cracked PCV hose: unmetered air into the manifold
    double oilFuelPct() const { return 100.0 * oilFuelKg_ / std::max(1e-6, oilKg_ + oilFuelKg_); }
    double oilFuelGs() const { return oilEvAvg_ * 1e3; }  // fuel evaporating out of the oil
    double ccFuelGs() const { return ccHcAvg_ * 1e3; }    // fuel vapour into the intake from the crankcase
    double canisterG() const { return canKg_ * 1e3; }
    double canisterPct() const { return 100.0 * canKg_ / std::max(1e-9, canCapKg_); }
    double purgeGs() const { return purgeAvg_ * 1e3; }    // air drawn through the canister
    double purgeHcGs() const { return purgeHcAvg_ * 1e3; }// fuel vapour it carries into the manifold
    double purgeDutyNow() const { return dutyNow_; }      // what the valve does (faults / carburettor port included)
    double tankC() const { return tankC_; }
    double evapLossG() const { return lossKg_ * 1e3; }    // vapour lost to the air (full canister)

private:
    GasNode cc_;
    double dispL_ = 2.0;
    double oilKg_ = 3, oilFuelKg_ = 0;
    double canKg_ = 0, canCapKg_ = 0.165, canL_ = 1.5;
    double tankC_ = 25, lossKg_ = 0;
    int oilReqSeen_ = 0, canReqSeen_ = 0;
    double dutyNow_ = 0;
    double bbAvg_ = 0, pcvAvg_ = 0, brAvg_ = 0, leakAvg_ = 0, oilEvAvg_ = 0, ccHcAvg_ = 0, purgeAvg_ = 0, purgeHcAvg_ = 0;
};

} // namespace es
