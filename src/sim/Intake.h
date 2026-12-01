#pragma once
#include "sim/Fuel.h"
#include "sim/EngineParams.h"
#include "sim/Waveguide.h"
#include "sim/Duct.h"
#include "sim/Carburetor.h"
#include <vector>

namespace es {

// Air path (filter -> throttle(s) -> plenum / ITB stacks -> runners -> ports) and the
// fuel system (EFI or carburetor) that meters fuel into it.
class IntakeSystem {
public:
    void build(const EngineParams& p, double fs, double displacement_m3);
    void apply(const EngineParams& p) {
        if (p.carbType != p_.carbType || p.carbBarrels != p_.carbBarrels) carb_.reset(p, (int)inlets_.size());
        p_ = p; applyGeometry();
    }

    // per sim step, before cylinders: throttle airflow, carb fuel, film evaporation
    void stepAir(double dt, double pedal, double rpm, bool fuelEnabled);
    void stepWaves(double dt) { net.step(dt); stepDucts(dt); }
    // ... split around the two-stroke intake ducts' own steps (parallel: DuctPool): pre, step(dt, ambientK()), post
    void stepWavesPre(double dt) { net.step(dt); stepDuctsPre(dt); }
    void stepWavesPost() { stepDuctsPost(); }
    double ambientK() const { return ambT_; }

    // EFI actuators (commanded by the ECU)
    void setIac(double v) { iac_ = clampv(v, 0.0, 1.0); }
    // one injector pulse: pw (s) including the dead time, delivered at the actual flow (kg/s)
    void injectPulse(int cyl, double pw, double cycleTime, double flowKgs, double deadS);
    void setSprayRate(double kgs) { sprayRate_ = kgs; }
    // carburettor: the share of its normal fuel the jets still get (a float bowl running dry - Engine::fuelStep)
    void setCarbSupply(double f) { carbSupply_ = clampv(f, 0.0, 1.0); }
    // thermal state from the engine: inlet air temperature (K) and how cold the port walls are (0..1)
    void setInletTemp(double K) { inletT_ = K; }
    void setColdWalls(double cold) { cold_ = clampv(cold, 0.0, 1.0); }
    // runner / port wall temperature (K): the head and the manifold run at about the coolant temperature
    void setWallTemp(double K) { wallT_ = K; }
    // the fuel in the line: a carburettor meters it by volume through its jets, and alcohols evaporate off cold
    // walls far more slowly
    void setFuel(const FuelProps& f) { fuel_ = f; }
    // what the fuel temperature does to a jet's / an injector's mass flow (sqrt of the relative density; 1 at 20 C)
    void setFuelFlowScale(double s) { fuelFlowScale_ = s; }
    // carburettor: float bowl temperature (C; hot soak percolation) and the vehicle's acceleration (m/s^2; fuel slosh)
    void setBowlTemp(double c) { bowlC_ = c; }
    void setAccel(double a) { accel_ = a; }
    const CarbTelemetry& carbTel() const { return carb_.tel; }
    // mechanical injection (E2, MechInjection): continuous spray per port (kg/s), the cold start valve into the plenum,
    // the auxiliary air device's extra idle air (0..1), a timed plunger delivery (Kugelfischer: kg over durS)
    void setMechRates(const std::vector<double>& r) { mechRate_ = r; }
    void setMechColdStart(double kgs) { mechCold_ = std::max(0.0, kgs); }
    void setMechAuxAir(double a) { mechAux_ = clampv(a, 0.0, 1.0); }
    void mechPulse(int port, double kg, double durS) {
        if (port < 0 || port >= (int)mechPend_.size() || kg <= 0) return;
        mechPend_[port] += kg; mechPulseRate_[port] = mechPend_[port] / std::max(1e-4, durS);
    }
    // fresh air through the throttle(s) averaged since the last call (kg/s) - a K-Jetronic's sensor plate meters it
    double takeFreshAir() { const double a = freshT_ > 0 ? freshAcc_ / freshT_ : 0.0; freshAcc_ = freshT_ = 0; return a; }

    GasNode& port(int i) { return ports_[i]; }
    // two-stroke: the intake tract from the reed / inlet port to the air box is 1D gas dynamics (Duct.h), one per
    // cylinder - its port end is the crankcase's inlet (Engine::crankcaseStep), its far end the plenum / air box
    bool ductPorts() const { return !ducts_.empty(); }
    Duct& duct(int i) { return ducts_[i]; }
    // nitrous: air-equivalent charge and fuel fed straight into a port, and the charge cooling it causes
    void addPortCharge(int i, double airKg, double fuelKg) { GasNode& g = ports_[i]; g.m += airKg + fuelKg; g.mf += fuelKg; }
    // S4 water / methanol: fuel and inert vapour into a port
    void addPortGas(int i, double fuelKg, double inertKg) { GasNode& g = ports_[i]; g.m += fuelKg + inertKg; g.mf += fuelKg; g.mb += inertKg; }
    void setPortCooling(double dK) { portCool_ = clampv(dK, 0.0, 150.0); }
    GasNode& chargeNode() { return charge_; }        // compressor outlet / throttle inlet (boost)
    double throttlePosition() const { return throttlePos_; }
    int inletCount() const { return (int)inlets_.size(); }
    const GasNode& inlet(int i) const { return inlets_[i]; }
    GasNode& inletNode(int i) { return inlets_[i]; }   // (EGR enters the plenum)
    // crankcase ventilation / canister purge (S7): gas into the manifold (shared over individual throttle bodies), or
    // into the intake ahead of the throttle - with boost the charge pipe (it goes through the compressor), without it
    // the manifold (it goes through the throttle)
    void addManifoldGas(double kg, double fuelKg, double burnedKg) {
        if (kg <= 0 || inlets_.empty()) return;
        const double s = 1.0 / inlets_.size();
        for (GasNode& g : inlets_) { g.m += kg * s; g.mf += fuelKg * s; g.mb += burnedKg * s; }
    }
    void addUpstreamGas(double kg, double fuelKg, double burnedKg) {
        if (kg <= 0) return;
        if (boosted_) { charge_.m += kg; charge_.mf += fuelKg; charge_.mb += burnedKg; }
        else addManifoldGas(kg, fuelKg, burnedKg);
    }
    // EGR: share of the gas entering the plenum that is recirculated exhaust, and its temperature (K)
    void setEgr(double share, double tK) { egrShare_ = std::max(0.0, std::min(1.0, share)); egrT_ = tK; }

    // telemetry
    double map() const;                  // Pa, mean inlet pressure
    double airFlow() const { return airFlow_; }   // kg/s through throttle(s)
    // the throttle flow of the last step split into forward (into the plenum) and reverse (pushed back out), kg/s
    void throttleFlows(double& fwd, double& back) const {
        fwd = back = 0;
        for (double f : inletFlow_) { if (f > 0) fwd += f; else back -= f; }
    }
    double plenumTemp() const { double s = 0; for (const GasNode& g : inlets_) s += g.T; return inlets_.empty() ? inletT_ : s / (double)inlets_.size(); }
    // the charge in the ports (mean, K): the plenum air plus what the runner / port walls gave it
    double portTemp() const { double s = 0; for (const GasNode& g : ports_) s += g.T; return ports_.empty() ? inletT_ : s / (double)ports_.size(); }
    double portHeatShare() const { return heatShare_; }   // share of (wall - plenum) the charge picks up (0..1)
    double fuelFlow() const { return fuelFlowAvg_; }
    double iacPct() const { return iac_ * 100.0; }
    double radiated() const { return radiated_; } // induction noise (Pa @1m)

    WaveNetwork net;

private:
    void applyGeometry();
    void addFuel(GasNode& n, double& film, double kg, double filmFrac);

    EngineParams p_{};
    double fs_ = 96000;
    double vdCyl_ = 5e-4;
    double revsPerEvent_ = 2.0;   // shaft revs between intake events of one port
    double ambT_ = 298;
    std::vector<GasNode> inlets_;    // plenum (1) or ITB stacks (n)
    GasNode charge_;                 // boost: charge piping + intercooler volume
    double egrShare_ = 0, egrT_ = 600, plenumT0_ = 300;   // EGR mix into the plenum; NA plenum temperature without it
    bool boosted_ = false;
    std::vector<GasNode> ports_;
    std::vector<Duct> ducts_;
    void stepDucts(double dt);
    void stepDuctsPre(double dt);
    void stepDuctsPost();
    std::vector<double> inletFilm_, portFilm_;
    std::vector<double> backM_, backMf_, backMb_;   // standoff: gas pushed back out in front of each throttle
    std::vector<double> inletFlow_;  // kg/s per inlet (last step)
    std::vector<double> pending_;    // EFI fuel waiting to be sprayed per cylinder (kg)
    std::vector<double> injSpread_;
    double throttlePos_ = 0, prevThrottle_ = 0;
    double airFlow_ = 0, fuelFlow_ = 0, fuelFlowAvg_ = 0;
    double pumpFuel_ = 0;
    double iac_ = 0.35;
    double sprayRate_ = 1e-3;          // kg/s an open injector delivers right now
    double carbSupply_ = 1.0;
    std::vector<double> mechRate_, mechPend_, mechPulseRate_;
    double mechCold_ = 0, mechAux_ = 0, freshAcc_ = 0, freshT_ = 0;
    Carburetor carb_;
    double bowlC_ = 25, accel_ = 0, prevSec_ = 0;
    double inletT_ = 298, cold_ = 0;
    double wallT_ = 350, portCool_ = 0, airAvg_ = 0, heatShare_ = 0, fuelFlowScale_ = 1.0;
    FuelProps fuel_;
    // wall film evaporation time: longer when cold, and much longer for alcohols when cold
    double filmSlow() const { return 1.0 + 1.5 * cold_ * (fuel_.coldVap / 0.25); }
    double radiated_ = 0, prevFlow_ = 0, radLp_ = 0;
    double filtA_ = 0.5;
};

// Charge heating in the runner and the port (S1): the share of the wall-to-air temperature difference a port's air
// picks up on its way to the valve, at a total engine air flow (kg/s). Heat exchanger effectiveness 1 - exp(-NTU),
// NTU = h A / (m cp); h from the Dittus-Boelter pipe correlation Nu = 0.023 Re^0.8 Pr^0.4 (Incropera & DeWitt,
// Fundamentals of Heat and Mass Transfer, eq. 8.60), never below Nu = 12 (chosen: the pulsating intake flow keeps the
// boundary layer from settling at idle). Wall area: the runner (length x bore) plus ~80 mm of port (chosen). Large at
// low flow (the air lingers - "heat soak"), small at full load: the IAT / ECT blend standalone ECUs estimate (Link
// "charge temperature estimate", Adaptronic "heat soak %": 0 % = IAT, 100 % = ECT).
double chargeHeatShare(const EngineParams& p, double airKgs);

// Port injector needle (S2), in the terms of SAE J1832 (opening / closing time, time offset, linear flow range):
// after the electrical delay the needle lifts over kInjRampOpen; when the drive switches off it keeps its lift for
// kInjCloseDelay (the magnetic field decays) and seats over kInjRampClose. A long pulse sprays pw - dead at full
// flow (dead = the time offset of the linear range); a pulse too short for full lift ("ballistic") turns back part
// way up and sprays less than that straight line says - below dead - 0.1 ms nothing at all. Ramps and delay chosen
// (typical port injector: opening time ~1.5 ms, closing ~0.7 ms at 14 V / 3 bar). Returns the full-flow seconds.
constexpr double kInjRampOpen = 0.5e-3, kInjRampClose = 0.3e-3, kInjCloseDelay = 0.4e-3;
double injectorOpenTime(double pw, double dead);
// the pulse (s) that sprays `open` full-flow seconds: the inverse of injectorOpenTime (ECU base map: the short pulse
// adder a calibrator measures on the flow bench)
double injectorPulseFor(double open, double dead);
// dead time (time offset) against the pressure across the injector: the needle has to lift against it - ~0.03 ms per
// bar about 3 bar (chosen, within published injector characterisation data)
constexpr double kInjDeadPerBar = 0.03e-3;

} // namespace es
