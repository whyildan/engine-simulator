#include "sim/Engine.h"
#include "sim/Injector.h"
#include "sim/Scavenge.h"
#include "sim/Flame.h"
#include "sim/Squish.h"
#include <cstdlib>
#include <cstdio>
#include <algorithm>

namespace es {

static inline bool crossed(double prev, double cur, double target) {
    // angles in [0,720), motion forward by less than 360 deg per step
    if (cur >= prev) return prev < target && target <= cur;
    return target > prev || target <= cur; // wrapped through 720 -> 0
}

Engine::Engine(const EngineParams& p, double fs) : p_(p), fs_(fs) {
    diesel_ = isDiesel(p_);
    twoStroke_ = isTwoStroke(p_);
    ambT_ = 273.15 + p.ambientTemp_C;
    baroPa_ = ambientPressurePa(p_);
    kPatm = baroPa_;
    geom_.set(p_);
    cycle_ = cycleDeg(p_);
    const int n = clampv(p_.cylinders, 1, geom_.rotary ? 4 : kMaxCyl);
    p_.cylinders = nPorts_ = n;
    computePhases(p_, phase_);
    updateValves();
    comp_.build(p_);
    vib.setup(p_, comp_);
    vtIn_ = valvetrainSpec(p_, true); vtEx_ = valvetrainSpec(p_, false);
    repairSeen_ = p_.comp.repairCount;
    cyls_.assign(geom_.rotary ? 3 * n : n, Cylinder());
    setupChambers();
    {
        const thermo::Burn st = thermo::burn(fuel_.molC, fuel_.molH, fuel_.molO, fuel_.stoich);
        for (Cylinder& c : cyls_) c.init(geom_, wrapPos(theta_ - c.phase, cycle_), ambT_, st.products);
    }
    intake.build(p_, fs, geom_.Vd * n);
    fuelSetup(true);
    crankcaseInit();
    breath.reset(p_, ratedDisplacementL(p_));
    breathSetup();
    knock.setup(p_, nPorts_, geom_.boreEq * 1e3, fs);
    aux.setup(p_);
    mech.setup(p_, nPorts_, geom_.Vd);
    pvPos_ = twoStroke_ && p_.tsPowerValve ? 0.0 : 1.0;
    exhaust.build(p_, phase_, fs);
    boost.init(p_, fs);
    thermal.init(p_);
    mech.reset(p_, thermal.coolantC);   // (a warm start: the warm-up regulator and the air device warm too)
    // EGT probe and header wall: at ambient on a cold start, still warm on a warm one
    egtWall_ = egtProbe_ = ambT_ + (p_.coldStart ? 0.0 : 250.0);
    egtPost_ = egtPostWall_ = egtProbe_;
    for (int i = 0; i < kMaxCyl; ++i) egtCylProbe_[i] = egtCylWall_[i] = egtProbe_;
    emapKPa_ = baroPa_ * 1e-3;
    elec.volts = 12.6;
    rail.pressureBar = 0.5;
    sensors.reset(p_);
    ecu.init(p_, geom_.Vd, n, revsPerFiring(p_));
    {
        // mode frequencies scale inversely with size (reference: 86 mm bore)
        const double sc = clampv(0.086 / std::max(0.03, geom_.boreEq), 0.55, 1.8);
        cnStruct_.init(fs);   // diesel combustion noise: structure attenuation (CombustionNoise.h)
        block_.clear();
        //            f (Hz)        Q    gain
        block_.add( 380 * sc,  5.0, 1.00, fs);   // sump / oil pan "boom": body
        block_.add( 640 * sc,  7.0, 0.80, fs);   // block bending
        block_.add(1050 * sc,  9.0, 0.70, fs);
        block_.add(1700 * sc, 11.0, 0.55, fs);   // block / cover panels
        block_.add(2600 * sc, 12.0, 0.40, fs);
        block_.add(3900 * sc, 14.0, 0.25, fs);
        head_.clear();
        head_.add(2100 * sc,  8.0, 0.50, fs);    // valve cover
        head_.add(3300 * sc, 10.0, 0.80, fs);    // valve seat / tappet tick
        head_.add(4800 * sc, 12.0, 0.50, fs);
        head_.add(6800 * sc, 14.0, 0.25, fs);
        // knock: first transverse acoustic mode of the combustion chamber (c ~ 950 m/s)
        double fk = clampv(1.841 * 950.0 / (kPi * std::max(0.03, geom_.boreEq)), 3000.0, 14000.0);
        ping_.bandpass(fk, 40, fs);
    }
    starterBp_.bandpass(900, 2, fs);
}

// chamber phases: piston = one chamber per cylinder; rotary = 3 faces per rotor, each face
// firing 360 shaft degrees after the previous one (one power stroke per rotor per revolution)
void Engine::setupChambers() {
    const int nc = (int)cyls_.size();
    for (int i = 0; i < kMaxCyl; ++i) {
        sprPort_[0][i] = cylSpread(i, nPorts_, 11);
        sprPort_[1][i] = cylSpread(i, nPorts_, 12);
        for (int k = 0; k < 3; ++k) sprCyl_[k][i] = i < nc ? cylSpread(i, nc, 13 + k) : 0.0;
    }
    for (int i = 0; i < (int)cyls_.size(); ++i) {
        if (geom_.rotary) {
            int r = i / 3, face = i % 3;
            portOf_[i] = r;
            cyls_[i].phase = wrapPos(phase_[r] + 360.0 * face, cycle_);
        } else {
            portOf_[i] = i;
            cyls_[i].phase = phase_[i];
        }
    }
}

void Engine::updateValves() {
    // rotary ports: intake around the intake BDC (810), exhaust around the exhaust stroke
    pin_.open = wrapPos(540.0 + p_.rIntakeOpen, 1080.0);
    pin_.close = wrapPos(810.0 + p_.rIntakeClose, 1080.0);
    pin_.area = std::max(0.0, (double)p_.rIntakeArea_cm2) * 1e-4 * 0.72;
    pin_.ramp = 30;
    pex_.open = wrapPos(270.0 - p_.rExhaustOpen, 1080.0);
    pex_.close = wrapPos(540.0 + p_.rExhaustClose, 1080.0);
    pex_.area = std::max(0.0, (double)p_.rExhaustArea_cm2) * 1e-4 * 0.72;
    pex_.ramp = 18;
    vin_.n = std::max(1, (int)p_.intakeValves);
    vin_.dia = p_.intakeValveDia_mm * 1e-3;
    vin_.lift = p_.intakeLift_mm * 1e-3;
    vin_.dur = clampv((double)p_.intakeDuration, 120.0, 400.0);
    vin_.center = 360.0 + p_.intakeCenterline - p_.intakeCamAdvance;
    vin_.lash = p_.valveLash_mm * 1e-3;
    vex_.n = std::max(1, (int)p_.exhaustValves);
    vex_.dia = p_.exhaustValveDia_mm * 1e-3;
    vex_.lift = p_.exhaustLift_mm * 1e-3;
    vex_.dur = clampv((double)p_.exhaustDuration, 120.0, 400.0);
    vex_.center = 360.0 - p_.exhaustCenterline - p_.exhaustCamAdvance;
    vex_.lash = p_.valveLash_mm * 1e-3;
    // VTEC high cam: same valves and centerlines, longer and higher
    vinHi_ = vin_; vexHi_ = vex_;
    vinHi_.lift = p_.vtecInLift_mm * 1e-3; vinHi_.dur = clampv((double)p_.vtecInDuration, 120.0, 400.0);
    vexHi_.lift = p_.vtecExLift_mm * 1e-3; vexHi_.dur = clampv((double)p_.vtecExDuration, 120.0, 400.0);
    vin_.center = vinHi_.center = vin_.center - vtcNow_;
}

// lift with VTEC: once the rockers are locked onto the high cam it sets the lift (it encloses the low profile);
// while the pin slides the two are blended
double Engine::camLift(const ValveSpec& lo, const ValveSpec& hi, double phi, bool intake) const {
    double L = valveLift(lo, phi, intake ? vdIn_ : vdEx_);
    if (vtecBlend_ > 0) {
        // locked onto the high cam: the high rocker drives the valve (its dynamics); the low lobe only matters
        // where its profile is above the high one (kinematically)
        const double H = std::max(valveLift(hi, phi, intake ? vdInHi_ : vdExHi_), lo.liftAt(phi));
        L += vtecBlend_ * (H - L);
    }
    return L;
}

// trigger decoder: the crank wheel's teeth give the speed (one reading per tooth); the angle is only known once
// a missing-tooth gap has passed (a few teeth after it), the cycle phase once the cam tooth has passed after that.
// The gaps sit 90 deg before TDC of cylinder 1 (+ every 360 / gaps), the cam tooth at 600 deg of the 720 deg cycle.
void Engine::triggerStep(double dTheta, double dt) {
    const TriggerInfo& tr = triggerInfo(p_.cal.triggerPattern);
    const double spacing = 360.0 / std::max(1, tr.teeth);
    const double rpmNow = omega_ * 60.0 / (2.0 * kPi);
    // speed from the tooth period
    toothAcc_ += std::fabs(dTheta);
    toothT_ += dt;
    if (toothAcc_ >= spacing) { ckpRpm_ = toothAcc_ / std::max(1e-6, toothT_) / 6.0; toothAcc_ = 0; toothT_ = 0; }
    else if (toothT_ > 0.25) ckpRpm_ = std::min(ckpRpm_, toothAcc_ / toothT_ / 6.0);   // stopping: no more teeth
    if (rpmNow < 15.0) {   // stopped: the decoder starts over
        syncArmed_ = crankSync_ = camSync_ = false;
        return;
    }
    if (!syncArmed_) {
        syncArmed_ = true; syncTravel_ = 0;
        const double confirm = 2.0 * spacing;                // a couple of teeth to recognise the gap
        constexpr double kCamTooth = 600.0;
        const double toCam = wrapPos(kCamTooth - theta_, 720.0);
        if (tr.camRef) syncNeedCrank_ = toCam + confirm;
        else syncNeedCrank_ = wrapPos(270.0 - theta_, 360.0 / std::max(1, tr.gaps)) + confirm;
        syncNeedCam_ = toCam + confirm;
        while (syncNeedCam_ < syncNeedCrank_) syncNeedCam_ += 720.0;
        if (tr.camRef) syncNeedCam_ = syncNeedCrank_;
    }
    syncTravel_ += std::fabs(dTheta);
    if (!crankSync_ && syncTravel_ >= syncNeedCrank_) { crankSync_ = true; lastSyncDeg = syncTravel_; }
    // the cycle phase: from the cam tooth (a rotor's eccentric shaft carries the whole cycle per wheel turn)
    camSync_ = crankSync_ && (geom_.rotary || twoStroke_ || (p_.cal.camSensor && syncTravel_ >= syncNeedCam_));
}

// valvetrain dynamics: the valve motion of each cam profile at the current speed, recomputed when the speed
// (or the profile) has moved on. Below ~1500 rpm every valvetrain follows its cam.
void Engine::updateValveDynamics(double rpm) {
    if (geom_.rotary || twoStroke_ || rpm < 1500.0) {
        vdIn_.clear(); vdEx_.clear(); vdInHi_.clear(); vdExHi_.clear();
        floatIn = floatEx = 0;
        return;
    }
    auto upd = [rpm](ValveDynamics& d, const ValvetrainSpec& s, const ValveSpec& v) {
        if (!d.active() || std::fabs(rpm - d.rpmKey) > 0.015 * rpm || d.liftKey != v.lift || d.durKey != v.dur)
            d.compute(s, v.lift, v.dur, rpm);
    };
    upd(vdIn_, vtIn_, vin_);
    upd(vdEx_, vtEx_, vex_);
    if (p_.vtec) { upd(vdInHi_, vtIn_, vinHi_); upd(vdExHi_, vtEx_, vexHi_); }
    else { vdInHi_.clear(); vdExHi_.clear(); }
    const double b = p_.vtec ? vtecBlend_ : 0.0;
    floatIn = (1.0 - b) * vdIn_.severity(vin_.lift) + b * vdInHi_.severity(vinHi_.lift);
    floatEx = (1.0 - b) * vdEx_.severity(vex_.lift) + b * vdExHi_.severity(vexHi_.lift);
}

// two-stroke with two or more cylinders: step its ducts on `workers` extra threads (0: off - tests, base map)
void Engine::setParallel(int workers) {
    pool_.reset();
    if (workers > 0 && twoStroke_ && nPorts_ >= 2 && (exhaust.ductCount() > 0 || intake.ductPorts()))
        pool_ = std::make_unique<DuctPool>(workers);
}

void Engine::apply(const EngineParams& p) {
    p_ = p;
    p_.cylinders = nPorts_;
    diesel_ = isDiesel(p_);
    CylGeom old = geom_;
    geom_.set(p_);
    if (twoStroke_) {   // a new primary compression ratio / bore: the crankcases keep their pressure
        const double vmin = geom_.Vd / std::max(0.05, (double)p_.tsCrankcaseCR - 1.0);
        if (std::fabs(vmin - ccVmin_) > 1e-12 || old.Vd != geom_.Vd)
            for (int i = 0; i < (int)cc_.size(); ++i) {
                Crankcase& k = cc_[i];
                const double pr = k.g.p();
                k.g.V = std::max(1e-6, k.g.V - ccVmin_ + vmin + (geom_.Vd - old.Vd));
                k.g.setPressure(pr);
                k.U = k.g.m * kCv * k.g.T;
            }
        ccVmin_ = vmin;
    }
    computePhases(p_, phase_);
    updateValves();
    comp_.build(p_);
    vib.setup(p_, comp_);
    vtIn_ = valvetrainSpec(p_, true); vtEx_ = valvetrainSpec(p_, false);
    vdIn_.clear(); vdEx_.clear(); vdInHi_.clear(); vdExHi_.clear();
    baroPa_ = ambientPressurePa(p_);
    if (p_.comp.repairCount != repairSeen_) { repairSeen_ = p_.comp.repairCount; damage = 0; failure = 0; }
    setupChambers();
    for (Cylinder& c : cyls_) {
        double phi = wrapPos(theta_ - c.phase, cycle_);
        c.prevPhi = phi;
        if (old.Vd != geom_.Vd || old.Vc != geom_.Vc || old.rod != geom_.rod) {
            double dv, wall;
            geom_.chamber(phi, c.V, dv, wall);
            // re-derive pressure for the new volume (isothermal snap) to avoid a p dV spike
            c.p = c.m * kR * c.T / c.V;
        }
    }
    intake.apply(p_);
    exhaust.apply(p_);
    boost.apply(p_);
    ecu.apply(p_);
    fuelSetup(false);
    breath.apply(p_);
    breathSetup();
    mech.setup(p_, nPorts_, geom_.Vd);
    if (knockSensorCount(p_) != knock.sensors() || old.Vd != geom_.Vd) knock.setup(p_, nPorts_, geom_.boreEq * 1e3, fs_);
}

// S7: the leakage area past the rings of each cylinder - scaled with the bore (the ring gaps grow with it), doubled
// by worn rings, three times by a broken / stuck one (DieselNet: a worn engine's blow-by is about twice a new one's)
void Engine::breathSetup() {
    // (ringWear < 0: sealed rings - a test rig checking the cylinder's own mass balance; not offered in the UI)
    bbCdA_ = hasCrankcaseVent(p_) && p_.ringWear >= 0.0f ? kRingCdAPerBore * geom_.boreEq * (1.0 + clampv((double)p_.ringWear, 0.0, 2.0)) : 0.0;
}

// the tank: filled with the chosen fuel on a new engine; choosing another fuel drains and refills it; a refuel
// request adds litres of a fuel to what is in it (mixing by volume)
void Engine::fuelSetup(bool fresh) {
    const int type = clampv((int)p_.fuelType, 0, kFuelTypeCount - 1);
    if (fresh) {
        tank_ = line_ = fuelTypeBlend(type);
        tankL_ = 30.0;
        fuelTypeSeen_ = type; refuelSeen_ = p_.refuelRequest; drainSeen_ = p_.drainRequest;
        pickup_ = 1.0; bowlL_ = kBowlL; prime_ = 1.0;
        fuelTempC_ = p_.ambientTemp_C;
    } else {
        if (type != fuelTypeSeen_) { tank_ = fuelTypeBlend(type); fuelTypeSeen_ = type; }
        if (p_.drainRequest != drainSeen_) { drainSeen_ = p_.drainRequest; tankL_ = 0.0; }   // the tank drained
        if (p_.refuelRequest != refuelSeen_) {
            refuelSeen_ = p_.refuelRequest;
            const double add = clampv((double)p_.refuelLitres, 0.0, kTankCapL - tankL_);
            tank_ = mixBlends(tank_, tankL_, fuelTypeBlend(p_.refuelType), add);
            tankL_ += add;
            // the vapour it pushes out of the tank goes into the EVAP canister (S7)
            if (hasEvap(p_)) breath.refuel(add, fuelRvpPsi(fuelProps(fuelTypeBlend(p_.refuelType)).alcoholPct), p_.ambientTemp_C);
        }
    }
    tankProps_ = fuelProps(tank_);
    fuel_ = lineFuel();
    intake.setFuel(fuel_);
}

// what the engine burns: the fuel in the line - a two-stroke's premix with its oil (Fuel.h, premixed)
FuelProps Engine::lineFuel() const {
    const FuelProps f = fuelProps(line_);
    return twoStroke_ && !f.diesel ? premixed(f, p_.tsOilRatio) : f;
}

// a liquid fuel expands as it warms: volumetric expansion ~0.95e-3 /K for gasoline, ~1.1e-3 for ethanol and ~1.2e-3
// for methanol (CRC Handbook of Chemistry and Physics; gasoline: API / ASTM D1250 tables) - blended by the alcohol
// share. The injectors' rated flow is for 20 C fuel.
double Engine::fuelDensityFlow() const {
    const double beta = 0.95e-3 + 0.2e-3 * clampv(fuel_.alcoholPct / 100.0, 0.0, 1.0);
    const double rel = (1.0 - beta * (fuelTempC_ - 15.0)) / (1.0 - beta * (20.0 - 15.0));
    return std::sqrt(clampv(rel, 0.8, 1.1));
}

// fuel line + rail (~1 L): the pump circulates it through the return line, so a new fuel in the tank reaches the
// injectors over about half a minute; the engine draws from the tank
// Running dry: the pickup sock sits a little above the tank floor - below about half a litre it starts to gulp air
// (sloshing), and the last ~0.15 L cannot be drawn at all (both chosen; "unusable fuel"). An electric pump then
// delivers less and less, so the rail pressure sags (lean stumble) and falls away - the engine dies. A carburettor
// runs on what is left in its float bowl (~0.1 L - chosen; the jets lean out as its level falls below half) until
// its mechanical pump stops refilling it - at idle that takes a minute or two, under load seconds. A diesel's
// injection pump loses its prime once air reaches it (it fills with air in about a second - chosen) and does not
// pump again until the electric lift pump has pushed the air out after refuelling (~5 s with the ignition on -
// chosen; older engines without one need bleeding by hand).
double Engine::fuelSupply() const {
    if (p_.fuelSystem == FuelSystem::Carburetor && !diesel_) return clampv(bowlL_ / (0.5 * kBowlL), 0.0, 1.0);
    return prime_;
}

void Engine::fuelStep(double dt, double fuelKgs, double rpm) {
    const double usedL = std::max(0.0, fuelKgs) / std::max(0.5, fuel_.density) * dt;
    pickup_ = clampv((tankL_ - 0.15) / 0.35, 0.0, 1.0);
    const bool carb = p_.fuelSystem == FuelSystem::Carburetor && !diesel_;
    if (carb) {
        // the jets drink from the bowl; the mechanical pump (turned by the engine) tops it up from the tank
        bowlL_ = std::max(0.0, bowlL_ - usedL);
        const double pumpLs = rpm > 50.0 ? 90.0 / 3600.0 * clampv(rpm / 800.0, 0.2, 1.0) * pickup_ : 0.0;   // (chosen)
        const double refill = std::min({kBowlL - bowlL_, pumpLs * dt, std::max(0.0, tankL_)});
        bowlL_ += refill;
        tankL_ = std::max(0.0, tankL_ - refill);
        intake.setCarbSupply(fuelSupply());
    } else {
        tankL_ = std::max(0.0, tankL_ - usedL);
        // the liquid share in the line / rail (EFI) or the injection pump (diesel): air drawn in displaces it within
        // about a second; with fuel back at the pickup the pump (on with the ignition) pushes the air out again -
        // an EFI pump through the return line in ~1 s, a diesel's lift pump through its filter in ~5 s (chosen)
        const bool pumpOn = p_.ignition != 0;
        if (pickup_ < prime_) prime_ += (pickup_ - prime_) * std::min(1.0, dt / 1.0);
        else if (pumpOn) prime_ += (pickup_ - prime_) * std::min(1.0, dt / (diesel_ ? 5.0 : 1.0));
    }
    // fuel temperature (S1): the rail (or a carburettor's bowl) sits on the hot head / manifold. A return-type system
    // circulates the pump's whole flow back to the tank and stays near it; a returnless rail only loses fuel through
    // the injectors, so it runs hotter, the more so the less the engine burns; standing still with the pump off
    // (hot soak) the fuel climbs towards the head temperature. Shares of (coolant - ambient) and the 90 s time
    // constant chosen.
    {
        const double amb = p_.ambientTemp_C, rise = std::max(0.0, thermal.coolantC - amb);
        const bool pumpOn = p_.ignition != 0 && !diesel_;
        const bool returnless = p_.comp.fuelRegulator == FuelRegulator::Returnless;
        const double usedLh = usedL / std::max(1e-6, dt) * 3600.0;
        double share = 0.7;                                                  // hot soak
        if (carb) share = 0.45 / (1.0 + usedLh / 15.0) + 0.1;               // the bowl on the manifold, refilled cold
        else if (pumpOn) share = returnless ? 0.55 / (1.0 + usedLh / 25.0) + 0.05
                                            : 0.22 + 0.25 * (1.0 - clampv(ecu.cal().pumpMode ? aux.pumpSpeed : 1.0, 0.0, 1.0));   // (S4: a slowed pump returns less: hotter)
        fuelTempC_ += (amb + share * rise - fuelTempC_) * std::min(1.0, dt / 90.0);
    }
    const double lineL = 1.0;
    // circulation (pump on) + consumption: only liquid reaches the line
    const double flowL = ((p_.ignition ? 120.0 / 3600.0 * dt : 0.0) + usedL) * (tankL_ > 0.0 ? pickup_ : 0.0);
    if (flowL > 0) {
        line_ = mixBlends(line_, std::max(0.0, lineL - flowL), tank_, std::min(flowL, lineL));
        fuel_ = lineFuel();
        intake.setFuel(fuel_);
    }
}

// one ECU loop: electrical / fuel / thermal physics at this rate, sensors, then the controller
void Engine::ecuTick(double h, double pedal, double rpm) {
    const double mapPa = intake.map();
    // fuel flow: through the intake (port / throttle-body injection, carburettor); a diesel injects straight into the
    // cylinders - its flow from the ECU's commanded quantities (pilots, main, post) per stroke (the intake carried none:
    // its tank never drained and its cooling got no heat)
    double fuelKgs = intake.fuelFlow();
    if (diesel_) {
        const ActuatorCommands& k = ecu.cmd;
        const double mg = k.pilot2Mg + k.pilotMg + k.dieselFuelMg + k.postMg;
        const bool on = p_.ignition && !failure && !k.syncLost && rpm > 50.0;
        fuelKgs = on ? std::max(0.0, mg) * prime_ * 1e-6 * (double)cyls_.size() * rpm / 60.0 / revsPerFiring(p_) : 0.0;
    }
    fuelFlowKgs_ = fuelKgs;
    // S4: refills of the water / methanol and spray tanks (UI counters)
    if (p_.wmiRefill != wmiRefillSeen_) { wmiRefillSeen_ = p_.wmiRefill; aux.wmiLevelL = p_.wmiTankL; }
    if (p_.icSprayRefill != sprayRefillSeen_) { sprayRefillSeen_ = p_.icSprayRefill; aux.sprayLevelL = p_.icSprayTankL; }
    elec.step(h, rpm, p_.ignition != 0, p_.starter != 0, aux.demandW, aux.altMaxW);
    {
        // the pump's speed: relay (full) or the ECU's PWM; closed loop on the pressure sensor = no regulator (S4)
        const int pm = ecu.cal().pumpMode;
        rail.step(h, fuelKgs / fuel_.density * 3600.0, (mapPa - kPatm) / 1e5, p_.ignition != 0, p_, pickup_,
                  pm == 0 ? 1.0 : aux.pumpSpeed, pm != 2);
    }
    fuelStep(h, fuelKgs, rpm);
    // mechanical injection (E2): the hardware meters the fuel - the ECU only drives a Lambda-K frequency valve or a KE
    // actuator; the Kugelfischer cam is read at the governor's speed
    if (p_.fuelSystem == FuelSystem::Mechanical) {
        MechIn mi;
        mi.rpm = rpm; mi.thr = intake.throttlePosition();
        mi.ectC = thermal.coolantC; mi.ambientC = p_.ambientTemp_C; mi.iatC = thermal.iatC; mi.fuelTempC = fuelTempC_;
        mi.baroPa = ambientPressurePa(p_); mi.mapPa = mapPa; mi.airKgs = intake.takeFreshAir();
        mi.ignition = p_.ignition != 0 && !failure; mi.starter = p_.starter != 0;
        mi.supply = prime_; mi.rhoF = fuel_.density * 1000.0; mi.flowScale = fuelDensityFlow();
        mi.freqDuty = ecu.cmd.freqDuty; mi.ehaMa = ecu.cmd.ehaMa;
        mi.camMm3 = tableLookup(ecu.cal().mechCam, mech.governorRpm(), mi.thr * 100.0);
        mech.step(h, p_, mi);
        std::vector<double> r(nPorts_);
        for (int i = 0; i < nPorts_; ++i) r[i] = mech.portRate(i);
        intake.setMechRates(r);
        intake.setMechColdStart(mech.coldStartKgs());
        intake.setMechAuxAir(mech.auxAir());
    }
    // power valve: a servo lifts it with engine speed (Yamaha's YPVS: the CDI drives a servo motor) - linear from
    // tsPvRpmLow to tsPvRpmHigh, first-order with a 0.12 s time constant (chosen; Blair's 125: fully lifted by 9500)
    if (twoStroke_ && p_.tsPowerValve) {
        const double lo = p_.tsPvRpmLow, hi = p_.tsPvRpmHigh;
        const double tgt = hi > lo + 1.0 ? clampv((rpm - lo) / (hi - lo), 0.0, 1.0) : (rpm >= hi ? 1.0 : 0.0);
        pvPos_ += (tgt - pvPos_) * (1.0 - std::exp(-h / 0.12));
    } else pvPos_ = 1.0;
    ThermalInputs ti;
    ti.fuelPowerW = fuelKgs * fuel_.lhv;
    // what can burn: a rich mixture's excess fuel finds no air (it leaves unburned - no heat into the walls)
    ti.releasedPowerW = std::min(fuelKgs, std::max(0.0, intake.airFlow()) / std::max(1.0, fuel_.stoich)) * fuel_.lhv;
    // a turbo's bearings and the heat soaking from its turbine housing into its oil: ~1.2 kW per turbo at full speed,
    // with the square of the speed (chosen: journal-bearing friction of a small automotive turbo is of the order of
    // a kilowatt near its top speed)
    if (p_.induction == Induction::Turbo)
        ti.turboOilW = 1200.0 * (boost.speedFrac * boost.speedFrac + (boost.units > 1 ? boost.speedFrac2 * boost.speedFrac2 : 0.0));
    ti.frictionPowerW = lastFricW_;
    ti.airflowKgs = std::max(0.0, intake.airFlow());
    ti.speedMs = coolingAirMs();
    ti.rpm = rpm;
    ti.ambientC = p_.ambientTemp_C;
    ti.fanCmd = ecu.cmd.fanDuty;          // (S4: the ECU's fan, or -1 for the radiator's thermal switch)
    ti.condenserW = aux.condenserW;
    thermalIn = ti;
    thermal.step(h, ti, p_);
    boost.setCoolingAir(coolingAirMs());
    boost.setSpray(aux.sprayKgs, wetBulbC(p_.ambientTemp_C, p_.humidity_pct) + 273.15);
    updateValveDynamics(rpm);
    intake.setInletTemp(thermal.iatC + 273.15);
    intake.setColdWalls(thermal.coldFactor());
    intake.setWallTemp(thermal.coolantC + 273.15);
    intake.setFuelFlowScale(fuelDensityFlow());
    // carburettor: the bowl's temperature (hot soak) and the fuel sloshing in it as the car accelerates
    intake.setBowlTemp(fuelTempC_);
    if (h > 0) {
        const double acc = (vehSpeed_ - vehSpeedPrev_) / h;
        vehSpeedPrev_ = vehSpeed_;
        vehAccel_ += (clampv(acc, -30.0, 30.0) - vehAccel_) * std::min(1.0, h / 0.1);
        intake.setAccel(p_.vehicle ? vehAccel_ : 0.0);
    }
    // the actual injector flow / dead time follow the rail pressure and battery voltage
    // an injector flows about the same volume of any of these fuels (the mass follows the density)
    const double rated = p_.injector_ccmin * fuel_.density * 1e-3 / 60.0 * fuelDensityFlow();
    intake.setSprayRate(prime_ * rated * std::sqrt(std::max(0.0, rail.deltaBar((mapPa - kPatm) / 1e5)) / 3.0));

    SensorTruth t;
    t.v[kSnsTPS] = intake.throttlePosition() * 100.0;
    t.v[kSnsAPP] = clampv(pedal, 0.0, 1.0) * 100.0;
    t.v[kSnsMAP] = mapPa / 1000.0;
    t.v[kSnsMAF] = (intake.airFlow() + mafExtra_) * 1000.0;   // (+ the breather's air, S7) (signed: a hot-film meter that senses reverse flow - clipping the
                                                 //  backflow of the pulses at zero made it read ~8 % high at low rpm)
    t.v[kSnsIAT] = isBoosted(p_) ? intake.inlet(0).T - 273.15 : thermal.iatC;
    t.v[kSnsECT] = thermal.coolantC;
    // the lambda sensors read the gas in the pipe (collector, or downpipe after a turbo): misfires, fresh air
    // blown through on the overlap and rich-burn products all show up as they would on a real sensor
    t.v[kSnsO2] = t.v[kSnsWideband] = lamPipe_;
    {
        const double base = 0.015 + 25.0 / std::max(300.0, rpm);
        t.lamDelay = (p_.widebandPos && exhaust.hasTurbine()) ? 1.5 * base + 0.02 : base;
    }
    // EMAP: the exhaust manifold before the turbine; without a turbo the mean of the exhaust ports
    if (exhaust.hasTurbine()) emapKPa_ = exhaust.turbineIn().p() * 1e-3;
    else {
        double s = 0;
        for (int i = 0; i < exhaust.portCount(); ++i) s += exhaust.portPressure(i);
        emapKPa_ = s / std::max(1, exhaust.portCount()) * 1e-3;
    }
    t.v[kSnsEMAP] = emapKPa_;
    t.v[kSnsEGT2] = egtPost_ - 273.15;
    t.v[kSnsRail] = railBar_;
    t.v[kSnsFuelT] = fuelTempC_;
    for (int i = 0; i < nPorts_ && i < kMaxCyl; ++i) t.egtCyl[i] = egtCylProbe_[i] - 273.15;
    t.v[kSnsCKP] = ckpRpm_;
    t.in.crankSync = crankSync_;
    t.in.camSync = camSync_;
    t.v[kSnsCMP] = 1.0;
    // knock sensor (S3): what the interface chip reports - the recent highest level, and per cylinder its last level
    // with a counter for each new one
    t.v[kSnsKnock] = knock.levelMax();
    for (int port = 0; port < nPorts_ && port < kMaxCyl; ++port) { t.knockCyl[port] = knock.level(port); t.knockSeq[port] = knock.seq(port); }
    t.v[kSnsEGT] = egtProbe_ - 273.15;
    t.v[kSnsOilP] = oilBar;
    t.v[kSnsOilT] = thermal.oilC;
    t.v[kSnsFuelP] = rail.pressureBar;
    t.v[kSnsVSS] = vehSpeed_ * 3.6;
    t.v[kSnsGear] = vehGear_;
    t.v[kSnsBattery] = elec.volts;
    t.v[kSnsFlex] = fuel_.alcoholPct;
    t.in.clutch = p_.clutchPedal > 0.5f;
    t.in.transbrake = p_.transbrake != 0 && p_.transMode != TransMode::Manual;
    t.in.n2oArm = p_.n2oArm != 0;
    t.in.rollingAls = p_.rollingAlsButton != 0;
    t.in.shift = shifting_;
    t.in.misfireCount = misfires;
    t.in.wheelKmh = wheelSpeed_ * 3.6;
    t.in.keyOn = p_.ignition != 0;
    t.in.acRequest = p_.acFitted && p_.acSwitch;
    t.in.pitButton = p_.pitButton != 0;
    t.in.sprayButton = p_.icSprayButton != 0;
    t.in.wmiFlowPct = aux.wmiFlowPct;
    sensors.update(h, t, p_);
    ecu.update(h, sensors.r, p_.starter != 0);
    {   // S4: the auxiliaries follow the ECU's outputs
        AuxCommands ac;
        ac.fanDuty = thermal.fanDuty; ac.pumpDuty = ecu.cmd.pumpDuty; ac.acClutch = ecu.cmd.acClutch;
        ac.acBlower = p_.ignition && p_.acSwitch; ac.wmiDuty = ecu.cmd.wmiDuty; ac.spray = ecu.cmd.icSpray;
        const double chargeP = isBoosted(p_) ? intake.chargeNode().p() : ambientPressurePa(p_);
        aux.step(h, ac, p_, rpm, elec.volts, thermal.fanDuty, (chargeP - ambientPressurePa(p_)) / 1e5, std::max(0.0, intake.airFlow()),
                 p_.ignition != 0);
    }
    intake.setIac(ecu.cmd.iac);
    // asynchronous tip-in pulses
    if (p_.fuelSystem == FuelSystem::EFI && p_.ignition && !fuelCutNow_) {
        const double cycT = rpm > 30 ? 60.0 * revsPerFiring(p_) / rpm : 1.0;
        const double ratedA = p_.injector_ccmin * fuel_.density * 1e-3 / 60.0 * fuelDensityFlow();
        const double flowA = prime_ * ratedA * std::sqrt(std::max(0.0, rail.deltaBar((mapPa - kPatm) / 1e5)) / 3.0);
        const double deadA = injDeadS(mapPa);
        for (int i = 0; i < (int)ecu.asyncFuel.size(); ++i)
            if (ecu.asyncFuel[i] > 0) intake.injectPulse(i, ecu.pulseFor(ecu.asyncFuel[i], sensors.r), cycT, flowA, deadA);
    }
}

// nitrous: the solenoid (ECU duty) lets N2O from the bottle into the ports - modelled as air-equivalent charge
// (oxygen + decomposition heat, kN2oAirEquiv), a wet kit's own fuel, and charge cooling from the liquid flashing
void Engine::nitrousStep(double dt) {
    if (p_.n2oRefill != n2oRefillSeen_) { n2oRefillSeen_ = p_.n2oRefill; n2oBottle = std::max(0.0f, p_.n2oBottleKg); }
    n2oFlow = 0;
    double coolTarget = 0;
    if (p_.nitrous && p_.ignition && ecu.cmd.n2oDuty > 0 && n2oBottle > 0) {
        // the bottle delivers liquid at full pressure until the last ~15 %, then the flow falls off
        const double left = n2oBottle / std::max(0.1, (double)p_.n2oBottleKg);
        n2oFlow = n2oFullFlowKgs(p_) * ecu.cmd.n2oDuty * clampv(left / 0.15, 0.0, 1.0);
        n2oBottle = std::max(0.0, n2oBottle - n2oFlow * dt);
        const double airEq = n2oFlow * kN2oAirEquiv * dt / nPorts_;
        const double fuel = p_.n2oWet ? airEq / 12.5 : 0.0;   // wet kit: jetted a little rich of stoichiometric
        for (int i = 0; i < nPorts_; ++i) intake.addPortCharge(i, airEq, fuel);
        const double air = std::max(1e-4, intake.airFlow());
        coolTarget = 250.0 * n2oFlow / (air + n2oFlow);
    }
    n2oCool_ += (coolTarget - n2oCool_) * std::min(1.0, dt / 0.15);
    // S4: water / methanol into the ports - methanol as fuel (its petrol-equivalent share), the water and the rest of the
    // methanol as inert vapour; their evaporation cools the port charge together with the nitrous
    if (aux.wmiWaterKgs + aux.wmiMethKgs > 0.0) {
        const double fuel = kMethFuelEquiv * aux.wmiMethKgs * dt / nPorts_;
        const double inert = (aux.wmiWaterKgs + (1.0 - kMethFuelEquiv) * aux.wmiMethKgs) * dt / nPorts_;
        for (int i = 0; i < nPorts_; ++i) intake.addPortGas(i, fuel, inert);
    }
    const double cool = n2oCool_ + aux.wmiCoolK;
    if (cool > 1e-3 || coolTarget > 0 || aux.wmiCoolK > 0) intake.setPortCooling(cool);
}

// injection event of a port: the ECU decides the pulse, the injector delivers what physics allows
void Engine::injectPort(int port, double rpm, double share) {
    if (p_.fuelSystem != FuelSystem::EFI) return;
    if (fuelCutNow_ || !p_.ignition) { ecu.targetAfr = 0; return; }
    double pw = ecu.injectionPulse(port, sensors.r, share);
    double cyc = rpm > 30 ? 60.0 * revsPerFiring(p_) / rpm : 1.0;
    const double rated = p_.injector_ccmin * fuel_.density * 1e-3 / 60.0 * fuelDensityFlow();
    double flow = prime_ * rated * std::sqrt(std::max(0.0, rail.deltaBar((intake.map() - kPatm) / 1e5)) / 3.0);
    intake.injectPulse(port, pw, cyc, flow, injDeadS(intake.map()));
}

// the injector's time offset: longer as the battery sags (the coil current builds slower) and with more pressure
// across the nozzle (the needle lifts against it - Intake.h kInjDeadPerBar)
double Engine::injDeadS(double mapPa) const {
    const double dp = rail.deltaBar((mapPa - kPatm) / 1e5);
    return std::max(0.0, std::max(0.0, (double)p_.comp.injDeadTime_ms) * 1e-3 * (1.0 + 0.12 * (14.0 - elec.volts)) + kInjDeadPerBar * (dp - 3.0));
}

// diesel (Package 4, D1 / D2): the ECU's injections - pilots, main, post - go straight into the cylinder, each from
// its own start: a cam-driven pump at its constant rate, a common rail injector at the orifice flow of its nozzle
// holes for the rail pressure against the chamber pressure, with its needle ramps (Injector.h). The fuel lights after
// the ignition delay (Assanis, integrated over the changing charge state - Fuel.h). Pulses that start before any of
// the cycle's fuel has lit share one delay (a group); a pulse that starts into a burning chamber gets its own, shorter
// one (Fuel.h kPilotMainDelayDiv). Each group burns what was injected during its delay premixed, the rest in the
// mixing-controlled diffusion and tail phases (Watson-type shapes), never faster than it is injected. A first charge
// that has not lit by exhaust opening leaves unburned (a misfire: white smoke).
void Engine::dieselStep(Cylinder& c, double dt, double phiPrev, double phi, double rpm, bool exOpen, bool fuelCut,
                        double& dm, double& dmf, double& dmb, double& dmbNew, double& dU) {
    if (exOpen) {
        c.injStarted = false;
        if (c.emisOpen) {   // the cycle's NO and soot leave with the exhaust (D3)
            c.emisOpen = false;
            emisNoMol_ += c.noMol; emisSoot_ += c.soot; emisGasKg_ += c.m;
            c.noMol = 0; c.soot = 0;
        }
    }
    const ActuatorCommands& k = ecu.cmd;
    // ---- the cycle's schedule is taken at the first start angle passed (pulses whose angle had already gone by when
    //      the ECU added them are left out: e.g. a pilot switched on late - the cycle starts at the main)
    if (!c.injStarted) {
        Cylinder::DieselPulse sched[Cylinder::kMaxPulses];
        int n = 0;
        auto add = [&](double soi, double mg, bool main) {
            if (mg > 0 && n < Cylinder::kMaxPulses) { sched[n] = Cylinder::DieselPulse{}; sched[n].soi = soi; sched[n].q = mg * 1e-6; sched[n].main = main; ++n; }
        };
        add(k.pilot2Soi, k.pilot2Mg, false);
        add(k.pilotSoi, k.pilotMg, false);
        add(k.soi, k.dieselFuelMg, true);
        add(k.postSoi, k.postMg, false);
        int first = -1;
        for (int i = 0; i < n && first < 0; ++i)
            if (crossed(phiPrev, phi, wrapPos(-sched[i].soi, cycle_))) first = i;
        if (n == 0 && crossed(phiPrev, phi, wrapPos(-k.soi, cycle_))) first = 0;   // (no fuel: the cycle still starts)
        if (first >= 0) {
            c.injStarted = true;
            const bool on = p_.ignition && !fuelCut && !failure && !ecu.cmd.syncLost;
            c.nPulse = 0;
            if (on) for (int i = first; i < n; ++i) { c.dPulse[c.nPulse] = sched[i]; c.dPulse[c.nPulse++].q *= prime_; }
            c.nGroup = 0; c.injDone = 0; c.injPlanned = 0;
            for (int i = 0; i < c.nPulse; ++i) c.injPlanned += c.dPulse[i].q;
            c.dBurning = false; c.dBurned = 0; c.soiPhi = phi; c.ringKickPeak = 0; c.dpStep = 0; c.mainOwnDelay = false;
            c.emisOpen = true; c.noMol = 0; c.soot = 0;
            const double air = std::max(1e-9, c.m - c.mf - c.mb);
            c.dPhiNow = c.injPlanned * fuel_.stoich / air;
        }
    }
    // ---- pulses start at their angles and inject
    const bool cr = p_.dieselInjSystem == 1;
    const double fullFlow = cr ? nozzleFlow(p_, fuel_.density * 1000.0, railBar_ * 1e5, c.p) : 0.0;
    for (int i = 0; i < c.nPulse; ++i) {
        Cylinder::DieselPulse& u = c.dPulse[i];
        if (!u.started) {
            const bool first = i == 0;   // (the first pulse starts with the cycle, at the angle that started it)
            if (!first && !crossed(phiPrev, phi, wrapPos(-u.soi, cycle_))) continue;
            if (first && c.nGroup > 0) continue;
            u.started = true; u.t = 0;
            if (cr) u.dur = energizingFor(u.q, nozzleFlow(p_, kDieselDensityEcu, railBar_ * 1e5, kInjAssumedCylBar * 1e5));
            // into a group still waiting to light, or a new one (after a burning group: its own, shorter delay)
            int g = -1;
            for (int j = c.nGroup - 1; j >= 0 && g < 0; --j) if (!c.dGroup[j].lit && c.dGroup[j].open) g = j;
            if (g < 0 && c.nGroup < Cylinder::kMaxPulses) {
                g = c.nGroup++;
                c.dGroup[g] = Cylinder::DieselGroup{};
                c.dGroup[g].startPhi = phi;
                c.dGroup[g].afterBurn = c.dBurning;
            }
            u.group = g;
            if (g >= 0) { c.dGroup[g].planned += u.q; c.dGroup[g].hasMain = c.dGroup[g].hasMain || u.main; }
        }
        // delivery
        double q;
        if (cr) {
            q = fullFlow * needleOpen(u.t, u.dur) * dt;
            if (needleClosed(u.t, u.dur)) q = 0;
        } else q = std::min(std::max(0.0, u.q - u.done), std::max(1.0, (double)p_.dieselInjRate) * 1e-3 * dt);
        u.t += dt;
        if (q <= 0) continue;
        u.done += q; c.injDone += q; injStepKg_ += q;
        if (u.group >= 0) c.dGroup[u.group].done += q;
        dm += q; dmf += q;
        // the spray evaporates in the hot air: its latent heat comes out of the charge (rail fuel taken at 330 K)
        dU += q * (thermo::enthalpy(0.0, c.yb, 330.0) - fuel_.hvap);
    }
    // ---- ignition delays: one integral of dt / tau per group waiting to light
    for (int g = 0; g < c.nGroup; ++g) {
        Cylinder::DieselGroup& G = c.dGroup[g];
        if (G.lit || !G.open || G.done <= 0) continue;
        if (exOpen) {   // never lit: its fuel leaves unburned (the cycle's first charge: a misfire)
            G.open = false;
            if (g == 0) { c.misfired = true; c.burnEta = 0; ++misfires; ++misfireCause[kMisLean]; }
            continue;
        }
        // (Assanis with the cetane factor - Fuel.h; a pulse into a burning chamber enters the burning zone: shorter)
        double tauS = dieselDelayMs(c.dPhiNow, c.p * 1e-5, c.T, fuel_.cetane) * 1e-3;
        if (G.afterBurn) tauS /= kPilotMainDelayDiv;
        // (cold: the charge alone lights only above the cold limit - Fuel.h. D8: a hot glow plug lights the spray that
        //  reaches it in parallel - its own delay at the tip temperature, capped at 1200 K (no shorter chemistry above),
        //  and never under the ~1.5 ms the fuel takes to get there (Pastor et al., CMT-UPV) - Fuel.h glowPlugDelayS)
        if (c.T >= kDieselColdIgnK) G.idI += dt / tauS;
        if (glowC_ >= kGlowIgnC) G.idI += dt / glowPlugDelayS(c.dPhiNow, c.p * 1e-5, glowC_ + 273.15, fuel_.cetane);
        if (G.idI < 1.0) continue;
        G.lit = true; G.litPhi = phi;
        if (!c.dBurning) {   // the cycle's first ignition: the burn's composition and energy for all its fuel
            c.dBurning = true; c.socPhi = phi;
            c.idDeg = wrapPos(phi - c.soiPhi, cycle_);
            const double total = std::max(1e-12, c.injPlanned);
            const double air = std::max(0.0, c.m + dm - (c.mf + dmf) - (c.mb + dmb));
            c.dPhi = std::min(0.85, total * fuel_.stoich / std::max(1e-12, air));
            const thermo::Burn bp = thermo::burn(fuel_.molC, fuel_.molH, fuel_.molO, air / total);
            c.airPerFuel = bp.airUsed;
            c.yNew = bp.products;
            c.qTotal = std::max(0.0, fuel_.lhv - bp.energyLeft) * 0.97;   // J per kg of fuel burned (as the SI burn)
            c.lambda = air / (total * fuel_.stoich);
            c.fired = true; c.misfired = false; c.burnEta = 1.0;
            fireTimer_ = 0;
        } else if (G.hasMain && G.afterBurn) {
            c.idDegMain = wrapPos(phi - G.startPhi, cycle_); c.mainOwnDelay = true;
        }
        G.pre = G.done;                                    // injected during the delay: premixed
        const double rest = std::max(0.0, G.planned - G.done);   // still to come: diffusion and tail
        G.tail = rest * 0.6 * c.dPhi * c.dPhi;
        G.diff = rest - G.tail;
    }
    // ---- the burn: every lit group on its own clock
    if (c.dBurning) {
        const double cd3 = 0.055 / (1.0 + 0.5 * c.dPhi), ct3 = 3.7 * cd3 / (1.0 + 1.12 * c.dPhi);
        double target = 0;
        bool burning = false;
        for (int g = 0; g < c.nGroup; ++g) {
            const Cylinder::DieselGroup& G = c.dGroup[g];
            if (!G.lit) { if (G.open && G.done > 0) burning = true; continue; }
            const double d = wrapPos(phi - G.litPhi, cycle_), t = d / 125.0;
            target += std::min(G.done, G.pre * wiebeWave(0.75, 2.0, t) + G.diff * wiebeWave(cd3, 1.75, t) + G.tail * wiebeWave(ct3, 2.5, t));
            if (d < 170.0) burning = true;
        }
        for (int i = 0; i < c.nPulse; ++i) if (!c.dPulse[i].started) burning = true;   // (a post injection still to come)
        target = std::min(target, c.injDone);                       // nothing burns before it is injected
        double fb = std::min(std::max(0.0, target - c.dBurned), std::max(0.0, c.mf + dmf));
        c.dBurned += fb;
        dU += fb * c.qTotal;
        dmf -= fb;
        dmb += fb * (1.0 + c.airPerFuel);
        dmbNew += fb * (1.0 + c.airPerFuel);
        if (exOpen || !burning) c.dBurning = false;   // what is left goes out with the exhaust
    }
    emissionsStep(c, dt, dm, dmf, dmb);
}

// diesel emissions (D3), for the readouts - the thermodynamics are not changed by them.
// NO: Zeldovich, Heywood's initial formation rate d[NO]/dt = 6e16 / T^0.5 exp(-69090 / T) [O2]^0.5 [N2] (mol/cm3 s),
// in the burned gas of this cycle as one zone: the mixing-controlled flame's products at a near-stoichiometric local
// lambda (kNoZoneLambda, chosen), at the adiabatic flame temperature over the unburned charge (isentropic from intake
// closing - so it cools as the piston expands it), diluted by the EGR / residual gas in the charge.
// Soot: Hiroyasu's two-step model as in Tao et al. (JSME Int. J. B 48(4), 2005, eqs. 2-3): formation
// A_f m_fuel p^0.5 exp(-E_f / R T), oxidation A_o m_soot X_O2 p^1.8 exp(-E_o / R T), E_f 80 kJ/mol, E_o 120 kJ/mol (the
// original values); A_f, A_o are calibration constants by nature (Fuel.h). Both leave with the exhaust at its opening.
void Engine::emissionsStep(Cylinder& c, double dt, double dm, double dmf, double dmb) {
    (void)dm; (void)dmb;
    if (!c.emisOpen) return;
    const double air = std::max(1e-9, c.m - c.mf - c.mb);
    const double pBar = std::max(1e-3, c.p * 1e-5);
    // unburned (air) zone: isentropic from intake closing; the burned zone above it by the flame's temperature rise
    const double tu = std::max(300.0, c.tIvc * std::pow(std::max(1e-3, c.p / std::max(1.0, c.pIvc)), (kZoneGamma - 1.0) / kZoneGamma));
    const double dil = c.dilIvc;   // EGR + residual gas per kg of air (at intake closing)
    const double f = 1.0 / (kNoZoneLambda * fuel_.stoich);
    const double tz = tu + f * fuel_.lhv * 0.97 / ((1.0 + f + dil) * kZoneCp);
    c.tZone = tz;
    // zone composition (per kg of air: 34.5 mol, O2 7.25, N2 27.3; the diluent ~29 g/mol, 3/4 of it N2)
    const double nDil = dil / 0.029, nTot = 34.5 + nDil;
    const double xO2 = 7.25 * (1.0 - 1.0 / kNoZoneLambda) / nTot, xN2 = (27.3 + 0.75 * nDil) / nTot;
    const double conc = c.p / (8.314 * tz) * 1e-6;   // mol/cm3
    const double burnedGas = c.dBurned * (1.0 + kNoZoneLambda * fuel_.stoich);   // kg in the zone
    if (burnedGas > 0) {
        const double rate = 6e16 / std::sqrt(tz) * std::exp(-69090.0 / tz) * std::sqrt(xO2 * conc) * (xN2 * conc);   // mol/cm3 s
        const double vz = burnedGas * kR * tz / std::max(1.0, c.p) * 1e6;   // cm3
        c.noMol += rate * vz * dt;
    }
    // soot: formed from the fuel vapour not yet burned at the flame zone's temperature, oxidised by the charge's oxygen
    // as it mixes out into the hot bulk gas - at the bulk temperature (what a late post injection's heat raises)
    const double bulkO2 = 0.21 * air / std::max(1e-9, c.m);   // (oxygen of the air still unburned, mole share ~ mass share)
    const double form = kSootAf * std::max(0.0, c.mf) * std::sqrt(pBar) * std::exp(-80000.0 / (8.314 * std::max(300.0, c.T)));
    const double oxid = kSootAo * c.soot * bulkO2 * std::pow(pBar, 1.8) * std::exp(-120000.0 / (8.314 * std::max(300.0, c.T)));
    c.soot = std::max(0.0, c.soot + (form - oxid) * dt);
    (void)dmf;
}

// reed petal (crankcaseStep): first mode (Collins 1994), and calibrated static stiffness / flow damping
constexpr double kReedHz = 150.0, kReedDpFull = 12e3, kReedZeta = 0.3;

// two-stroke crankcase: the volume under the piston, largest with the piston at TDC. Its smallest volume (piston at
// BDC) follows from the primary compression ratio: (Vmin + Vd) / Vmin.
void Engine::crankcaseInit() {
    cc_.clear();
    if (!twoStroke_) return;
    ccVmin_ = geom_.Vd / std::max(0.05, (double)p_.tsCrankcaseCR - 1.0);
    cc_.resize(cyls_.size());
    for (int i = 0; i < (int)cyls_.size(); ++i) {
        Crankcase& k = cc_[i];
        k.g.V = ccVmin_ + (geom_.Vc + geom_.Vd - cyls_[i].V);
        k.g.T = ambT_ + (p_.coldStart ? 0.0 : 30.0);
        k.g.setPressure(kPatm);
        // a stopped two-stroke keeps fuel in its crankcase from its last run (the film / puddle there evaporates into
        // it): a rich mixture to start with, lambda 0.8 (chosen) - the first revolutions draw unfuelled air from the
        // intake behind it while the trigger decoder syncs
        k.g.mf = k.g.m / (1.0 + 0.8 * fuel_.stoich); k.g.mb = 0;
        k.U = k.g.m * kCv * k.g.T;
        k.reed = 0;
    }
}

// one step of a crankcase: the piston's underside changes its volume (compression work on the gas), the reed valve
// lets the charge in from the intake port while the crankcase is below the port pressure (one way: the petals close
// on the seat when it is higher), and the gas exchanges heat with the warm crankcase walls
// two-stroke squish band (Squish.h): the trapped compression ratio from the exhaust's top edge (valve lifted)
SquishResult Engine::squish(double rpm) const {
    if (!twoStroke_) return SquishResult{};
    const double crT = (geom_.Vc + geom_.A * geom_.sEx) / geom_.Vc;
    return squishVelocity(geom_.bore, geom_.stroke, geom_.rod, clampv((double)p_.tsExhaustOpen, 45.0, 150.0), crT,
                          clampv((double)p_.tsSquishArea, 0.0, 0.9), clampv((double)p_.tsSquishClear_mm, 0.5, 6.0) * 1e-3, rpm);
}
// burn period: the chamber parameter, or from the squish band (Squish.h - one engine's calibration)
double Engine::burnDeg2T() const {
    if (!p_.tsBurnFromSquish) return p_.tsBurnDeg;
    const double crT = (geom_.Vc + geom_.A * geom_.sEx) / geom_.Vc;
    return squishBurnDeg(geom_.bore, geom_.stroke, geom_.rod, clampv((double)p_.tsExhaustOpen, 45.0, 150.0), crT,
                         clampv((double)p_.tsSquishArea, 0.0, 0.9), clampv((double)p_.tsSquishClear_mm, 0.5, 6.0) * 1e-3);
}

double Engine::oilSmokeGh() const {
    if (!twoStroke_ || p_.tsOilRatio <= 0) return 0.0;
    const FuelProps f = fuelProps(line_);
    if (f.diesel) return 0.0;
    return std::max(0.0, intake.fuelFlow()) * premixOilShare(p_.tsOilRatio, f.density) * (1.0 - kOilBurned) * 3.6e6;
}

// disc (rotary) valve port: the disc's cutaway sweeps over the port window - its area rises linearly over the port
// angle phi_p, stays full, and falls again (Blair eqs. 5.2.8-5.2.10, Fig. 6.28). phi_p 56 deg: Blair's design example
// for a 125 cc GP engine (Fig. 6.29), used for any engine (chosen). Piston port: the skirt (CylGeom::inletPortArea).
double Engine::inletArea(double phi) const {
    if (p_.tsInlet == 1) return geom_.inletPortArea(phi);
    if (p_.tsInlet != 2) return 0.0;
    const double open = clampv((double)p_.tsInletOpen, 30.0, 180.0), close = clampv((double)p_.tsInletClose, 0.0, 150.0);
    const double period = open + close;
    const double d = wrapPos(phi + open, 360.0);   // deg since it opened
    if (d >= period) return 0.0;
    const double ramp = std::min(56.0, 0.5 * period);
    return clampv((double)p_.tsInletArea_cm2, 1.0, 80.0) * 1e-4 * std::min(1.0, std::min(d, period - d) / ramp);
}

double Engine::inletOpen(int i) const {
    if (!twoStroke_ || i >= (int)cc_.size()) return 0.0;
    if (p_.tsInlet == 0) return cc_[i].reed;
    const double full = p_.tsInlet == 1 ? geom_.wIn * geom_.sIn : clampv((double)p_.tsInletArea_cm2, 1.0, 80.0) * 1e-4;
    return full > 0 ? inletArea(cyls_[i].prevPhi) / full : 0.0;
}

void Engine::crankcaseStep(int idx, GasNode& ip, double vCyl, double phi, double dt) {
    Crankcase& k = cc_[idx];
    const double vNew = ccVmin_ + (geom_.Vc + geom_.Vd - vCyl);
    const double p0 = k.g.p();
    k.U -= p0 * (vNew - k.g.V);
    k.g.V = vNew;
    // reed petals: a spring-mass-damper (Dave et al., SAE 2004-01-1455: adequate against CFD) - first bending mode
    // 150 Hz (Collins, Oxford Brookes 1994, measured on a 125 cc engine: 120-183 Hz), driven by the pressure difference
    // across the petal; the force falls as the tip lifts away from the flow, (15 - lift mm) / 15 (Collins: 1/3 at
    // 10 mm). Stop plate at 10 mm (= lift 1, chosen); the petal rests on its seat when pushed shut. Static stiffness
    // kReedDpFull and the flow damping are calibrated: peak lift 6.3-8.2 mm at full throttle, 5000 rpm (Collins).
    // two-stroke intake as 1D gas dynamics (T1, IntakeSystem::ductPorts): the inlet (reed petals' area, or the uncovered
    // port) is the duct's port end - the flow through it solved against the wave arriving from the tract, both ways
    if (intake.ductPorts()) {
        Duct& d = intake.duct(idx);
        const double dpd = d.cellP(0) - p0;
        double a = 0.0;
        if (p_.tsInlet == 0) {
            const double w = 2.0 * kPi * kReedHz;
            const double force = dpd / kReedDpFull * (1.0 - k.reed * 10.0 / 15.0);
            k.reedV += (w * w * (force - k.reed) - 2.0 * kReedZeta * w * k.reedV) * dt;
            k.reed += k.reedV * dt;
            if (k.reed <= 0.0) { k.reed = 0.0; k.reedV = std::max(0.0, k.reedV); }
            if (k.reed >= 1.0) { k.reed = 1.0; k.reedV = std::min(0.0, k.reedV); }
            a = 0.7 * k.reed * std::max(0.0, (double)p_.tsReedArea_cm2) * 1e-4;
        } else { k.reed = 0; k.reedV = 0; a = 0.7 * inletArea(phi); }
        const double md = d.solvePort(a > 1e-9 ? a : 0.0, p0, k.g.T);   // + out of the crankcase
        if (md > 0) {
            const double q = std::min(md * dt, k.g.m * 0.3);
            const double ff = k.g.fuelFrac(), bf = k.g.burnedFrac();
            d.setPortGas(q / dt, ff, bf, k.g.T);
            k.g.m -= q; k.g.mf -= q * ff; k.g.mb -= q * bf;
            k.U -= q * kCp * k.g.T;
        } else if (md < 0) {
            double ff, bf, t0; d.backGas(ff, bf, t0);
            const double q = -md * dt;
            d.setPortGas(-q / dt, ff, bf, t0);
            k.g.m += q; k.g.mf += q * ff; k.g.mb += q * bf;
            k.U += q * kCp * t0;
        }
    } else {
    const double dp = ip.p() - p0;
    if (p_.tsInlet != 0) {
        // piston port / disc valve: an open window both ways - the crankcase spits charge back out into the intake
        // when its pressure rises while the port is still open (Cd 0.7, as the reed's flow area: chosen)
        k.reed = 0; k.reedV = 0;
        const double a = 0.7 * inletArea(phi);
        if (a > 0) {
            const double f = limitedFlow(a, ip.p(), ip.T, ip.V, p0, k.g.T, k.g.V, dt, 0.35);
            if (f > 0) {
                const double q = std::min(f * dt, ip.m * 0.5);
                const double ff = ip.fuelFrac(), bf = ip.burnedFrac();
                ip.m -= q; ip.mf -= q * ff; ip.mb -= q * bf;
                k.g.m += q; k.g.mf += q * ff; k.g.mb += q * bf;
                k.U += q * kCp * ip.T;
            } else if (f < 0) {
                const double q = std::min(-f * dt, k.g.m * 0.3);
                const double ff = k.g.fuelFrac(), bf = k.g.burnedFrac();
                k.g.m -= q; k.g.mf -= q * ff; k.g.mb -= q * bf;
                k.U -= q * kCp * k.g.T;
                ip.m += q; ip.mf += q * ff; ip.mb += q * bf;
            }
        }
    } else {
        const double w = 2.0 * kPi * kReedHz;
        const double force = dp / kReedDpFull * (1.0 - k.reed * 10.0 / 15.0);
        k.reedV += (w * w * (force - k.reed) - 2.0 * kReedZeta * w * k.reedV) * dt;
        k.reed += k.reedV * dt;
        if (k.reed <= 0.0) { k.reed = 0.0; k.reedV = std::max(0.0, k.reedV); }
        if (k.reed >= 1.0) { k.reed = 1.0; k.reedV = std::min(0.0, k.reedV); }
        if (k.reed > 1e-4 && dp > 0) {
            const double a = 0.7 * k.reed * std::max(0.0, (double)p_.tsReedArea_cm2) * 1e-4;
            const double f = limitedFlow(a, ip.p(), ip.T, ip.V, p0, k.g.T, k.g.V, dt, 0.35);
            if (f > 0) {
                const double q = std::min(f * dt, ip.m * 0.5);
                const double ff = ip.fuelFrac(), bf = ip.burnedFrac();
                ip.m -= q; ip.mf -= q * ff; ip.mb -= q * bf;
                k.g.m += q; k.g.mf += q * ff; k.g.mb += q * bf;
                k.U += q * kCp * ip.T;
            }
        }
    }
    }
    // crankcase walls at about the oil temperature (h ~ 100 W/m2K over ~6 V^(2/3): chosen)
    const double area = 6.0 * std::pow(std::max(1e-6, k.g.V), 2.0 / 3.0);
    k.U -= 100.0 * area * (k.g.T - (thermal.oilC + 273.15)) * dt;
    ccSync(k);
}

// worn apex seals let gas blow past into the neighbouring chamber of the same rotor
void Engine::apexLeakage(double dt) {
    double cda = (0.15 + 6.0 * clampv((double)p_.apexLeak, 0.0, 1.0)) * 1e-6 * (geom_.width / 0.08);
    for (int r = 0; r < nPorts_; ++r) {
        for (int k = 0; k < 3; ++k) {
            Cylinder& a = cyls_[r * 3 + k];
            Cylinder& b = cyls_[r * 3 + (k + 1) % 3];
            double f = limitedFlow(cda, a.p, a.T, a.V, b.p, b.T, b.V, dt, 0.2);
            Cylinder& src = f > 0 ? a : b;
            Cylinder& dst = f > 0 ? b : a;
            double q = std::min(std::fabs(f) * dt, src.m * 0.2);
            if (q <= 0) continue;
            double ff = src.mf / src.m, bf = src.mb / src.m, h = q * thermo::enthalpy(bf, src.yb, src.T);
            src.m -= q; src.mf -= q * ff; src.mb -= q * bf; src.U -= h;
            dst.m += q; dst.mf += q * ff; dst.mb += q * bf; dst.U += h;
            for (Cylinder* cc : {&src, &dst}) {
                cc->solveT();
                cc->p = cc->m * kR * cc->T / cc->V;
            }
        }
    }
}

// valve lift including the valvetrain dynamics: past the float rpm the spring can't keep the follower on the
// cam - the valve lofts, closes late and bounces off its seat (see Valvetrain.h)
double Engine::valveLift(const ValveSpec& v, double phi, const ValveDynamics& dyn) const {
    const double L = v.liftAt(phi);
    if (!dyn.active()) return L;
    return std::max(0.0, L + dyn.dev(wrapSym(phi - v.center, 720.0)));
}

// Two-stroke transfer passages: the gas in them has mass, so the flow does not follow the pressure difference at
// once - it builds up as the crankcase pressure rises over the cylinder's, and keeps going on its momentum when the
// cylinder pressure comes back up (the plugging pulse) - (Blair models the passages as pipes). Lumped: a column of
// length L and the passages' area A, the port an orifice of effective area cdA:
//   dm/dt = (A / L) (dp - m |m| / (2 rho cdA^2)),
// integrated implicitly (stable while the port is barely open), capped at the choked flow. A: the transfer ports'
// full area; L = tsTransferLen x stroke (chosen: 1.5 - the passage from the crankcase mouth past the skirt up to the
// port window). Blair 125 check: delivery ratio 0.86-0.91 without the inertia, 1.12 / 1.03 at 8780 / 11,740 rpm with
// 1.5 strokes (measured 1.26 / 1.15; Blair's own simulation with pipes for the passages ~1.1).
double Engine::transferFlow(Cylinder& c, Crankcase& cc, double cdA, double dt) {
    const double pc = cc.g.p(), dp = pc - c.p;
    const double aDuct = std::max(1e-6, geom_.wTr * (geom_.stroke - geom_.sTr));
    const double len = clampv((double)p_.tsTransferLen, 0.05, 4.0) * geom_.stroke;
    const double k1 = dt * aDuct / len;
    const double b = c.mdotTr + k1 * dp;
    const double rho = b >= 0 ? pc / (kR * cc.g.T) : c.p / (kR * c.T);
    const double k = k1 / (2.0 * rho * cdA * cdA);
    double m = (std::sqrt(1.0 + 4.0 * k * std::fabs(b)) - 1.0) / (2.0 * k);
    m = std::min(m, b >= 0 ? orificeFlow(cdA, pc, cc.g.T, 0.0) : orificeFlow(cdA, c.p, c.T, 0.0));
    c.mdotTr = b >= 0 ? m : -m;
    return c.mdotTr;
}

// Two-stroke exhaust port discharge coefficient: measured at the exhaust port of a 125 cc Grand Prix engine on a
// steady-flow rig and reduced for use in a simulation ("actual" Cda) - Blair, Design and Simulation of Two-Stroke
// Engines (SAE 1996), App. A2.3, Figs. A2.4-A2.7, read off the graphs (+-0.01). k: geometric port area / pipe area;
// pr: cylinder / pipe pressure (> 1 outflow, < 1 back flow into the cylinder). Bilinear in k and pr; held at the
// ends of the measured ranges.
static double exhaustPortCd(double k, double pr) {
    static const double ks[4] = {0.127, 0.437, 0.716, 0.824};
    if (pr < 1.0) {   // back flow (the curves vary little with pr: their middles)
        static const double cin[4] = {0.81, 0.74, 0.725, 0.64};
        if (k <= ks[0]) return cin[0];
        for (int j = 0; j < 3; ++j)
            if (k <= ks[j + 1]) return cin[j] + (cin[j + 1] - cin[j]) * (k - ks[j]) / (ks[j + 1] - ks[j]);
        return cin[3];
    }
    // outflow: Cda at pr = 1.0, 1.1, 1.2, 1.4, 1.6, 2.0
    static const double prs[6] = {1.0, 1.1, 1.2, 1.4, 1.6, 2.0};
    static const double cout[4][6] = {{0.82, 0.88, 0.90, 0.925, 0.94, 0.96},
                                      {0.68, 0.70, 0.72, 0.76, 0.80, 0.83},
                                      {0.60, 0.615, 0.64, 0.667, 0.667, 0.667},
                                      {0.59, 0.61, 0.627, 0.635, 0.635, 0.635}};
    auto row = [&](int j) {
        if (pr <= prs[0]) return cout[j][0];
        for (int q = 0; q < 5; ++q)
            if (pr <= prs[q + 1]) return cout[j][q] + (cout[j][q + 1] - cout[j][q]) * (pr - prs[q]) / (prs[q + 1] - prs[q]);
        return cout[j][5];
    };
    if (k <= ks[0]) return row(0);
    for (int j = 0; j < 3; ++j)
        if (k <= ks[j + 1]) return row(j) + (row(j + 1) - row(j)) * (k - ks[j]) / (ks[j + 1] - ks[j]);
    return row(3);
}

// Two-stroke exhaust port into its pipe (Blair's port boundary, with linear waves): the mass flow through the port
// (orifice CdA, cylinder pc / Tc) and the pipe-end pressure pe = pA + zr mdot (pA: the arriving wave doubled - the
// pressure with no flow; zr = Z / rho) must agree. pe - pA rises with the flow, the orifice flow falls with pe: one
// root, between pA and pc. Back flow (pe > pc) comes from the pipe at tBack. Returns kg/s out of the cylinder.
static double portFlow(double cdA, double pc, double tc, double pA, double zr, double tBack) {
    auto h = [&](double pe) {
        const double f = pc >= pe ? orificeFlow(cdA, pc, tc, pe) : -orificeFlow(cdA, pe, tBack, pc);
        return (pe - pA) / zr - f;
    };
    double a = std::min(pA, pc), b = std::max(pA, pc);
    if (b - a < 1e-3 || cdA <= 0) return 0.0;
    double ha = h(a), hb = h(b);
    if (ha >= 0) return (a - pA) / zr;   // (end points already a root)
    if (hb <= 0) return (b - pA) / zr;
    int side = 0;
    for (int it = 0; it < 60 && b - a > 0.5; ++it) {   // Illinois (regula falsi that does not stall)
        const double x = (a * hb - b * ha) / (hb - ha);
        const double hx = h(x);
        if ((hx > 0) == (hb > 0)) { b = x; hb = hx; if (side == -1) ha *= 0.5; side = -1; }
        else { a = x; ha = hx; if (side == 1) hb *= 0.5; side = 1; }
    }
    const double pe = (a * hb - b * ha) / (hb - ha);
    return (pe - pA) / zr;
}

// Two-stroke combustion, after Blair (Design and Simulation of Two-Stroke Engines, SAE 1996, sec. 4.3.6): an ignition
// delay, then a Vibe burn x = 1 - exp(-a (t / b)^(m+1)). Measured: 125 cc GP engine, 10,350 rpm, SE 0.96 - delay 12
// deg, b 41 deg, a 5.25, m 1.25 (Cartwright); QUB LS400, 3000 rpm WOT - delay 10, b 60; Reid, 3000 rpm at 100 / 25 /
// 10 % throttle (SE 0.80 / 0.75 / 0.65) - delay 13 / 14 / 23, b 49 / 43 / 45; chainsaw 9600 rpm SE 0.75 - b 64, the
// mixture strength having "little effect". The burn period is "rarely less than 45 deg, nor greater than 65 deg,
// irrespective of speed and load" (Blair, The Basic Design of Two-Stroke Engines, 1990): it is the chamber's (squish)
// - a parameter, tsBurnDeg - with no rpm, load or mixture term. The dilution and the low pressure of part load show
// in the delay instead: it follows the flame kernel (~ 1 / S_L, Flame.h), scaled so the GP engine's 12 deg comes out
// on its rig (kernel factor 1.00 at 10,350 rpm). Check on an LS400-sized engine at 3000 rpm (scratch rig): 10.4 /
// 13.6 / 21.3 deg at SE 0.98 / 0.91 / 0.68 against Reid's 13 / 14 / 23 and Kee's 10.
constexpr double k2tVibeA = 5.25, k2tVibeExp = 2.25;
constexpr double k2tDelayPerKernel = 12.0;   // deg at a kernel factor of 1 (calibrated)

double Engine::burnDuration(Cylinder& c, double rpm, double lambda) {
    if (twoStroke_) {
        const double resid = c.m > 0 ? c.mb / c.m : 0;
        c.slSpark = laminarFlameSpeed(fuel_, 1.0 / std::max(0.2, lambda), c.tEnd, c.p, resid);
        c.tuSpark = c.tEnd; c.pSpark = c.p;
        const double cov = 0.05 + 0.10 * clampv(1.0 - c.pIvc / kPatm, 0.0, 0.8);
        c.sparkDelay = clampv(k2tDelayPerKernel * flameKernelFactor(c.slSpark) * (1.0 + 0.5 * cov * rng_.gauss()), 4.0, 40.0);
        const double b = clampv(burnDeg2T(), 25.0, 90.0) * (1.0 + cov * rng_.gauss());
        return clampv(b, 22.0, 120.0);
    }
    // base: the turbulence (u' grows with the piston speed) - burn angle rises slowly with rpm (x 1.12: the base was
    // set together with the old lambda / residual factors, which came to 1.12 at the full-load reference state)
    double D = 1.12 * (47.0 + 18.0 * clampv(rpm / 7000.0, 0.0, 1.3));
    // the mixture: laminar burning velocity at the spark (unburned gas, cylinder pressure, burned-gas dilution) sets
    // the kernel and the turbulent flame speed (Flame.h) - lean, rich, diluted (residual at low load), hot, cold,
    // high pressure and the fuel all act through it
    const double resid = c.m > 0 ? c.mb / c.m : 0;
    c.slSpark = laminarFlameSpeed(fuel_, 1.0 / std::max(0.2, lambda), c.tEnd, c.p, resid);
    c.tuSpark = c.tEnd; c.pSpark = c.p;
    D *= flameDurationFactor(c.slSpark, c.tEnd, c.p);
    // cycle-to-cycle variation: larger in a diluted, slow-burning charge
    const double cov = 0.05 + 0.10 * clampv(1.0 - c.pIvc / kPatm, 0.0, 0.8);
    D *= 1.0 + cov * rng_.gauss();
    // rotary: long, thin, moving combustion chamber burns slowly (in shaft degrees)
    if (geom_.rotary) D *= 1.2;
    return clampv(D, 22.0, 220.0);
}

void Engine::stepCylinder(int i, double dt, double phiPrev, double phi, double rpm, bool spark, bool fuelCut) {
    Cylinder& c = cyls_[i];
    const int port = portOf_[i];
    GasNode& ip = intake.port(port);
    GasNode& ep = exhaust.port(port);

    double Vn, dVdth, wallArea;
    geom_.chamber(phi, Vn, dVdth, wallArea);
    const double dV = Vn - c.V;
    // two-stroke: the crankcase below this piston (pumped by its underside, filled through the reed valve)
    Crankcase* cc = twoStroke_ ? &cc_[i] : nullptr;
    if (cc) crankcaseStep(i, ip, Vn, phi, dt);

    double dU = -c.p * dV;
    double dm = 0, dmf = 0, dmb = 0, dmbNew = 0;   // dmbNew: products made by the burn this step
    c.work += c.p * dV;

    // ---- valves
    double Ai, Ae;
    if (geom_.rotary) { Ai = pin_.areaAt(phi); Ae = pex_.areaAt(phi); }
    // two-stroke: the ports the crown has uncovered (discharge coefficients chosen: 0.7 exhaust, 0.65 transfer - the
    // transfer passages turn the flow up into the cylinder)
    else if (cc) {
        // (transfer ports: flow from a duct into the cylinder - Blair's measured inflow coefficient at a middle port /
        //  duct area ratio, 0.72-0.79 at k 0.44 (App. A2.3, Fig. A2.5, measured on an exhaust port: the nearest
        //  measured case, borrowed); the transfer ducts themselves are not modelled)
        Ai = 0.75 * geom_.portArea(phi, geom_.sTr, geom_.wTr);
        const double aGeo = p_.tsPowerValve ? geom_.exhaustArea(phi, pvPos_) : geom_.portArea(phi, geom_.sEx, geom_.wEx);
        Ae = aGeo > 0 ? exhaustPortCd(aGeo / exhaust.portPipeArea(port), c.p / std::max(1.0, ep.p())) * aGeo : 0.0;
    }
    else { Ai = vin_.area(camLift(vin_, vinHi_, phi, true)); Ae = vex_.area(camLift(vex_, vexHi_, phi, false)); }
    // no two ports flow the same (casting, seat, valve-to-guide spread)
    const double imp = effImperfection(p_);
    Ai *= 1.0 + 0.02 * imp * sprPort_[0][port];
    Ae *= 1.0 + 0.02 * imp * sprPort_[1][port];
    bool inOpen = Ai > 0, exOpen = Ae > 0;
    if (cc && !inOpen) c.mdotTr = 0;   // (transfer ports shut: the gas in the passages stops)
    if (exOpen && !c.prevExhaustOpen) {
        c.tEvo = c.T; c.fired = false;
        // two-stroke: a new scavenging event
        if (cc) { c.scDelivered = 0; c.scFreshEvo = c.m - c.mb - c.mf; }
    }
    double ffC = c.m > 0 ? c.mf / c.m : 0, bfC = c.m > 0 ? c.mb / c.m : 0;
    double trInT = 0;   // two-stroke: transfer gas that came in this step, kg x K

    if (Ai > 0) {
        // (two-stroke: the transfer ports, fed by the crankcase)
        GasNode& src = cc ? cc->g : ip;
        double f = cc ? transferFlow(c, *cc, Ai, dt) : limitedFlow(Ai, src.p(), src.T, src.V, c.p, c.T, c.V, dt, 0.35);
        double q = f * dt;
        if (q > 0) {
            q = std::min(q, src.m * 0.5);
            flInF_ += q;
            double ff = src.fuelFrac(), bf = src.burnedFrac();
            src.m -= q; src.mf -= q * ff; src.mb -= q * bf;
            if (cc) {
                cc->U -= q * kCp * src.T;
                c.scDelivered += q * (1.0 - bf - ff);   // (air: the scavenging ratios are defined on the air delivered)
            }
            dm += q; dmf += q * ff; dmb += q * bf;
            trInT += q * src.T;
            dU += q * thermo::enthalpy(bf, c.yb, src.T);
            // charge cooling: the fuel evaporating on the way in takes part of its latent heat from the air (the
            // rest from the port walls / valve) - small for gasoline (~9 K), large for alcohols (E85 ~25 K, methanol
            // ~60 K): a denser, cooler charge that resists knock. Liquid that stays on cold walls takes nothing.
            dU -= kChargeCoolShare * fuel_.hvap * q * ff * (1.0 - fuel_.coldVap * thermal.coldFactor());
        } else if (q < 0) {
            q = std::min(-q, c.m * 0.3);
            flInB_ += q;
            src.m += q; src.mf += q * ffC; src.mb += q * bfC;
            dm -= q; dmf -= q * ffC; dmb -= q * bfC;
            dU -= q * thermo::enthalpy(bfC, c.yb, c.T);
            if (cc) cc->U += q * kCp * c.T;
        }
    }
    // two-stroke: what leaves through the exhaust is not the cylinder's mean gas - Blair's scavenging model for the
    // chosen measured cylinder gives the fresh share and the temperature of the gas at the exhaust port (Scavenge.h)
    double ffE = ffC, bfE = bfC, tE = c.T;
    if (cc) {
        const double mNow = c.m + dm, mfNow = c.mf + dmf, mbNow = c.mb + dmb;
        const double tNow = (c.m * c.T + trInT) / std::max(1e-12, mNow);   // (the transfer gas mixed in this step)
        const double se = clampv(1.0 - mbNow / std::max(1e-12, mNow), 0.0, 1.0);
        double purity, tx;
        scavExit(kScavCylinders[clampv((int)p_.tsScavenge, 0, 9)], se, tNow, c.se, 2.0 * geom_.strokeEq * rpm / 60.0, purity, tx);
        const double freshFuel = mNow - mbNow > 1e-12 ? clampv(mfNow / (mNow - mbNow), 0.0, 1.0) : 0.0;
        ffE = purity * freshFuel; bfE = 1.0 - purity; tE = tx;
    }
    const bool direct = cc && exhaust.directPorts();
    const bool duct = direct && exhaust.ductPorts();
    // (the gas that crosses the port: into the tuned pipe's gas dynamics, or as a flow into the acoustic pipe)
    auto setPort = [&](double mdot, double ff, double bf, double t0) {
        if (duct) exhaust.duct(port).setPortGas(mdot, ff, bf, t0); else exhaust.setPortFlow(port, mdot, ff, bf);
    };
    if (direct) {   // (port shut: a closed pipe end)
        if (duct) exhaust.duct(port).solvePort(0.0, c.p, c.T); else exhaust.setPortFlow(port, 0.0, 0.0, 1.0);
    }
    if (Ae > 0) {
        double q;
        double ffB = ep.fuelFrac(), bfB = ep.burnedFrac(), tB = ep.T;   // gas that flows back in
        if (duct) {
            // the port window opens into the tuned pipe's gas dynamics (Duct: orifice and the arriving characteristic)
            Duct& d = exhaust.duct(port);
            q = d.solvePort(Ae, c.p, c.T) * dt;
            d.backGas(ffB, bfB, tB);
        } else if (direct) {
            // the port window feeds its pipe directly: the flow through the port (orifice, Cd x area) and the wave
            // it sends into the pipe solved together - the pipe end's pressure is the arriving wave doubled plus the
            // flow's own wave, p = p0 + 2 in + Z u (Blair's port boundary, with linear waves)
            const ExhaustSystem::PortWave w = exhaust.portWave(port);
            ffB = w.ff; bfB = w.bf;
            // (what comes back is the pipe's gas: burned gas at the pipe's temperature, and the fresh charge that ran
            //  out, still about as cool as it came in - chosen approximation: the pipe does not track temperature)
            tB = bfB * w.T + (1.0 - bfB) * std::max(ambT_, cc->g.T);
            q = portFlow(Ae, c.p, c.T, std::max(0.05 * kPatm, kPatm + 2.0 * w.in), w.Z / w.rho, tB) * dt;
        } else {
            q = limitedFlow(Ae, c.p, c.T, c.V, ep.p(), ep.T, ep.V, dt, 0.35) * dt;
        }
        if (q > 0) {
            q = std::min(q, c.m * 0.3);
            const double ffC = ffE, bfC = bfE, tO = tE;
            if (direct) setPort(q / dt, ffC, bfC, tO);
            else { ep.m += q; ep.mf += q * ffC; ep.mb += q * bfC; }
            dm -= q; dmf -= q * ffC; dmb -= q * bfC;
            exhOutKg_ += q;
            flExF_ += q;
            dU -= q * thermo::enthalpy(bfC, c.yb, tO);
            // mass-weighted over the whole exhaust event (weighting by what is left in the cylinder made the last,
            // cool overlap gas count most: a full-load EGT came out hundreds of K too low)
            c.exhH += q * tO; c.exhM += q;
            const double airOut = q * std::max(0.0, 1.0 - ffC - bfC);
            // what the wideband will see of this gas: oxygen (free air, and the air bound in the combustion products)
            // against fuel (the fuel bound in the products, and unburned fuel - which diffuses through the sensor's
            // barrier more slowly than oxygen, so a misfire reads lean). The products carry the mixture they came
            // from: a rich charge leaves CO / H2 that still lack their oxygen (lean: the excess air is free air)
            {
                const double lp = clampv(c.lambda, 0.4, 1.0), st = fuel_.stoich;
                const double mbOut = q * bfC;
                wbAirKg_ += airOut + mbOut * lp * st / (1.0 + lp * st);
                wbFuelKg_ += kHcSensed * q * ffC + mbOut / (1.0 + lp * st);
            }
            if (c.burning) {
                // the flame is still going when the exhaust valve opens (late / slow burn at high rpm): the mixture
                // that leaves keeps burning in the port as a continuous flame - heat for the exhaust, not a pop
                const double b = std::min(q * ffC, airOut / fuel_.stoich);
                afHeatJ_ += b * fuel_.lhv * 0.9;
                c.afterfireFuel += q * ffC - b;
                c.afterfireAir += airOut - b * fuel_.stoich;
            } else if (!cc || c.misfired) {
                // (two-stroke: the fresh charge that short-circuits a fired cycle's scavenging leaves unburned - the
                //  crankcase-scavenged engine's high HC emissions; only a misfired charge can light in the pipe)
                c.afterfireFuel += q * ffC;
                c.afterfireAir += airOut;   // fresh air (misfired / lean / cut charge)
            }
        } else if (q < 0) {
            if (direct) {
                q = std::min(-q, c.m * 0.3);
                setPort(-q / dt, ffB, bfB, tB);
            } else {
                q = std::min(-q, ep.m * 0.5);
                ep.m -= q; ep.mf -= q * ffB; ep.mb -= q * bfB;
            }
            dm += q; dmf += q * ffB; dmb += q * bfB;
            exhOutKg_ -= q;   // (net flow out of the cylinders)
            flExB_ += q;
            dU += q * thermo::enthalpy(bfB, c.yb, tB);
        }
    }
    if (ip.mf < 0) ip.mf = 0;
    if (ep.mf < 0) ep.mf = 0;
    if (cc) {
        if (cc->g.mf < 0) cc->g.mf = 0;
        cc->g.m = std::max(1e-9, cc->g.m);
        ccSync(*cc);
    }
    // ---- blow-by (S7): gas leaks past the rings into the crankcase while the cylinder pressure is above it - choked
    //      through the ring gaps for most of compression and expansion. (The ring pack's crevices and inter-ring
    //      volumes, which delay and smooth it - Namazian & Heywood, SAE 820088 - are not modelled: one orifice.)
    if (bbCdA_ > 0 && c.p > breath.pressure()) {
        const double f = orificeFlow(bbCdA_ * (1.0 + 0.05 * imp * sprCyl_[2][i]), c.p, c.T, breath.pressure());
        const double q = std::min(f * dt, 0.01 * c.m);
        if (q > 0) {
            dm -= q; dmf -= q * ffC; dmb -= q * bfC;
            dU -= q * thermo::enthalpy(bfC, c.yb, c.T);
            bbM_ += q; bbMf_ += q * ffC; bbMb_ += q * bfC;
        }
    }

    // ---- valve closing events (IVC: trapped charge, mechanical tick). Two-stroke: the charge is trapped when the
    //      last port closes (the exhaust, after the transfers)
    c.valveSeatEvent = !geom_.rotary && !cc && ((c.prevIntakeOpen && !inOpen) || (c.prevExhaustOpen && !exOpen));
    if (c.valveSeatEvent) knock.valveImpact(port, rpm);
    const bool trapOpen = cc ? (inOpen || exOpen) : inOpen;
    if (c.prevIntakeOpen && !trapOpen) {
        if (cc) {   // this cycle's scavenging: delivery ratio (reference: the swept volume at ambient density),
                    // trapping efficiency, scavenging efficiency
            const double ref = kPatm / (kR * ambT_) * geom_.Vd;
            const double fresh = std::max(0.0, c.m + dm - c.mb - dmb - c.mf - dmf);   // fresh air trapped
            c.dr = c.scDelivered / ref;
            c.se = clampv(std::max(0.0, c.m + dm - c.mb - dmb) / std::max(1e-12, c.m + dm), 0.0, 1.0);   // (fresh charge / all)
            // (the fresh gas already in the cylinder before this delivery - air left over by a lean or misfired
            //  cycle - is taken out at the share of it that stayed)
            c.te = c.scDelivered > 1e-12 ? clampv((fresh - std::max(0.0, c.scFreshEvo) * c.se) / c.scDelivered, 0.0, 1.0) : 0.0;
            c.ce = fresh / ref;   // charging efficiency (Blair): fresh air trapped / the swept volume's worth at ambient
        }
        // a cold engine's mixture wets the cylinder walls; the rings scrape part of that fuel into the sump (oil
        // dilution, S7): 1 % of the trapped fuel on a stone-cold engine, none when warm (chosen)
        if (bbCdA_ > 0 && !diesel_) {
            const double wet = c.mf * 0.01 * thermal.coldFactor();
            if (wet > 0 && c.m > wet) { c.U *= (c.m - wet) / c.m; c.mf -= wet; c.m -= wet; linerKg_ += wet; }
        }
        double air = std::max(0.0, c.m - c.mf - c.mb);
        c.trappedAir = air;
        c.trappedFuel = c.mf;
        if (!diesel_) c.lambda = c.mf > 1e-9 ? air / (c.mf * fuel_.stoich) : 9.99;   // (diesel: set at the start of combustion)
        double rho = kPatm / (kR * ambT_);
        c.ve = air / (rho * geom_.Vd);
        c.pIvc = c.p; c.tIvc = c.T; c.vIvc = c.V;
        c.dilIvc = air > 0 ? c.mb / air : 0.0;
        c.lwI = 0; c.lwOpen = true; c.tEnd = c.T; c.knockCycle = 0; c.knockPCycle = 0;
    }
    c.prevIntakeOpen = trapOpen;
    if (!exOpen && c.prevExhaustOpen && c.exhM > 1e-9) {   // exhaust valve closed: this cycle's exhaust temperature
        c.egt += (c.exhH / c.exhM - c.egt) * 0.6;
        c.exhH = c.exhM = 0;
    }
    c.prevExhaustOpen = exOpen;

    // ---- diesel: direct injection, ignition delay, premixed / diffusion / tail burn (Package 4; Fuel.h)
    if (diesel_) dieselStep(c, dt, phiPrev, phi, rpm, exOpen, fuelCut, dm, dmf, dmb, dmbNew, dU);

    // ---- injection event (EFI)
    // The ECU's injection timing table (S2) gives an angle and what it marks (start / centre / end of the pulse): the
    // pulse starts that share of its width (the width it had last time - the new one is calculated as it starts) ahead
    // of the angle. As the angle moves with the load (and with the pulse just calculated) a fixed crossing could be
    // jumped over (a cycle without fuel) or crossed twice: each port injects when its start is due - late by up to a
    // quarter period if the start moved back past the crank - and not again until the crank has turned half a period
    // on from that injection.
    if (!diesel_ && i >= 0 && i < kMaxCyl) {
        const int mode = geom_.rotary || twoStroke_ ? kInjSequential : ecu.cmd.injMode;
        const double period = mode == kInjSequential ? cycle_ : 360.0;
        const double pwDeg = ecu.lastPulseS(port) * std::max(0.0, rpm) * 6.0;
        const double start = ecu.injAngle - ecu.injRefFrac * std::min(pwDeg, 0.9 * period);
        // semi-sequential: each port at its own angle, twice per cycle (half each - the ECU doesn't know which
        // revolution is the intake one); batch: every injector at once, at an angle of cylinder 1's cycle
        const double sh = mode == kInjBatch ? c.phase - cyls_[0].phase : 0.0;
        const double d = wrapPos(phi + sh - start, period);
        if (!injArmed_[i] && (injPhi_[i] < 0 || wrapPos(phi - injPhi_[i], cycle_) >= 0.5 * period)) injArmed_[i] = 1;
        if (injArmed_[i] && d < 0.25 * period && phi != phiPrev) {
            injArmed_[i] = 0; injPhi_[i] = phi;
            injectPort(port, rpm, mode == kInjSequential ? 1.0 : 0.5);
        }
    }

    // ---- Kugelfischer (E2): each pump element delivers once per cycle, starting at the injection angle
    if (!diesel_ && i >= 0 && p_.fuelSystem == FuelSystem::Mechanical && p_.mechType == (int)MechType::Kugelfischer &&
        crossed(phiPrev, phi, wrapPos(p_.injectionAngle, cycle_)) && rpm > 30.0)
        intake.mechPulse(port, mech.strokeKg(port), kKugelPulseDeg / (6.0 * rpm));

    // ---- spark
    const double sparkAt = wrapPos(-(advance_ + ecu.cylSpark(port) - ecu.cmd.cylRetard[clampv(port, 0, kMaxCyl - 1)]) + 0.5 * imp * sprCyl_[0][i], cycle_);
    if (!diesel_ && crossed(phiPrev, phi, sparkAt) && !c.burning) {
        // soft limiter: the ECU drops a share of the sparks
        if (spark && !(ecu.cmd.cutFraction > 0 && rng_.uniform() < ecu.cmd.cutFraction)) {
            double air = std::max(0.0, c.m - c.mf - c.mb);
            // only the vaporised fuel takes part (cold: part of it is still liquid on the walls)
            // (alcohols: single boiling point and a large heat of vaporisation - far more stays liquid when cold)
            const double vapF = 1.0 - fuel_.coldVap * thermal.coldFactor();
            double lam = c.mf > 1e-10 ? air / (c.mf * vapF * fuel_.stoich) : 99.0;
            double resid = c.m > 0 ? c.mb / c.m : 1;
            // misfire probability per cause; the largest one decides (and is counted for diagnostics)
            double pc[kMisCauseCount] = {};
            // wider plug gap lights leaner mixtures (bigger kernel)
            const double leanLim = 1.35 + 0.15 * clampv((double)p_.comp.plugGap_mm - 0.8, -0.4, 0.6);
            if (lam > leanLim) pc[kMisLean] = clampv((lam - leanLim) / 0.3, 0.0, 1.0);
            // ignition energy: a coil that had too little dwell (or high cylinder pressure / wide gap) can't fire
            if (c.mf > 1e-9) {
                double need = ComponentModel::sparkNeeded(p_, c.p, lam);
                double ratio = sparkAvail / std::max(1e-3, need);
                sparkMargin = std::min(sparkMargin, ratio);
                if (ratio < 1.0) pc[kMisSpark] = clampv((1.0 - ratio) / 0.4, 0.0, 1.0);
            }
            pc[kMisFouled] = clampv(fouling, 0.0, 1.0) * 0.6;   // fouled plug
            if (lam < 0.62) pc[kMisRich] = clampv((0.62 - lam) / 0.15, 0.0, 1.0);
            // dilution: burned gas in the charge (residual, exhaust reverted through a big overlap). Past the dilution
            // limit the flame kernel fails. This is a threshold with a small cycle-to-cycle scatter (mixing at the
            // plug), not a coin toss: near the limit the cycles couple through the residual they leave - a misfire
            // leaves fresh mixture (the next charge is less diluted and fires hard), a strong burn leaves hot
            // products (the next one misfires). That deterministic feedback with a little noise (Daw, Finney et al.,
            // ORNL, SAE 962086; the same mechanism as a two-stroke's "four-stroking") gives the rhythmic lope of
            // big-overlap engines - the bridge / peripheral port rotary "brap" - instead of a random sputter. (Limit
            // 0.475 = the middle of the earlier 0.35-0.60 probability ramp, so the average dilution tolerance is
            // unchanged.) Tried and left out (ECU_PLAN, "Brap tahap 2"): the paper's continuous combustion efficiency
            // (partial burns) broke up the long misfire runs whose rpm swings make the slow brap, and popping the
            // misfire pocket on the next firing - both sounded worse than this.
            c.dilution = resid;
            if (resid + 0.03 * rng_.gauss() > 0.475) pc[kMisDilution] = 1.0;
            // fuel cut: nothing (or only the trace evaporating off the port walls) to light - not a misfire
            // (a charge inducted during the cut - up to one cycle after it ended - counts as cut, too)
            const bool noFuel = c.mf < 1e-9 || (sinceCutS_ < 1.5 * 60.0 * (cycle_ / 360.0) / std::max(rpm, 300.0) && lam > 1.3);
            int cause = 0;
            for (int k = 1; k < kMisCauseCount; ++k) if (pc[k] > pc[cause]) cause = k;
            const double pMis = noFuel ? 1.0 : (cause == kMisRich ? pc[kMisRich] : pc[cause]);
            if (rng_.uniform() < pMis) {
                c.misfired = true;
                if (!noFuel) { ++misfires; ++misfireCause[cause]; }
                c.burnEta = 0;
            } else {
                c.misfired = false;
                // the vaporised fuel burns (cold: part of it is still liquid on the walls); a rich charge uses all its
                // oxygen and leaves CO and H2, whose chemical energy is not released (Thermo.h)
                const double full = c.mf * vapF;
                const thermo::Burn bp = thermo::burn(fuel_.molC, fuel_.molH, fuel_.molO, full > 1e-12 ? air / full : 99.0);
                c.burnEta = 1.0;
                c.fuelBurn = full;
                c.airPerFuel = bp.airUsed;
                c.yNew = bp.products;
                // combustion efficiency 0.97: unburned hydrocarbons (crevices, quench layers) - Heywood gives 95-98 %
                // for lambda >= 1; the rich-mixture losses (CO / H2) are counted separately above
                c.qTotal = c.fuelBurn * std::max(0.0, fuel_.lhv - bp.energyLeft) * 0.97 *
                           (1.0 + 0.015 * imp * sprCyl_[1][i]); // efficiency spread
                c.burnDur = burnDuration(c, rpm, lam) * (1.0 - 0.06 * clampv(((double)p_.comp.plugGap_mm - 0.8) / 0.3, -1.0, 1.5)) *
                            (1.0 + 0.03 * imp * sprCyl_[2][i]) *
                            (1.0 + 0.01 * imp * rng_.gauss());                    // extra cycle-to-cycle variation
                c.burnStart = wrapPos(sparkAt + (twoStroke_ ? c.sparkDelay : 0.0) + 0.25 * imp * rng_.gauss(), cycle_);
                c.xPrev = 0;
                c.burning = true;
                c.fired = true;
                fireTimer_ = 0;
            }
        } else c.misfired = true;   // spark cut (limiter / launch / shift / traction control) or ignition off: the charge stays unburned
    }
    if (c.burning) {
        // signed angle since the start of the burn: the cycle-to-cycle jitter can put the start a
        // fraction of a degree after the spark step - that is "not yet", not "720 deg ago"
        double d = wrapSym(phi - c.burnStart, cycle_);
        double x;
        if (d < 0 && d > -45.0) x = 0.0;      // (not yet: jitter, or a two-stroke's ignition delay)
        else if (d < 0 || d >= c.burnDur) {   // (d < -45: a stale burn more than half a cycle old - finish it)
            x = 1.0; c.burning = false;
            c.burnEnded = true;
        }
        else {
            const double y = d / c.burnDur;
            x = twoStroke_ ? 1.0 - std::exp(-k2tVibeA * std::pow(y, k2tVibeExp)) : 1.0 - std::exp(-5.0 * y * y * y);
        }
        double dx = std::max(0.0, x - c.xPrev);
        c.xPrev = x;
        dU += c.qTotal * dx;
        double fb = c.fuelBurn * dx;
        dmf -= fb;
        dmb += fb * (1.0 + c.airPerFuel);
        dmbNew += fb * (1.0 + c.airPerFuel);
        if (c.burnEnded) {
            // fuel left over after a rich burn ends up as CO/HC products, not as fuel
            // for the next cycle (no rich run-away through the residual gas)
            c.burnEnded = false;
            // fuel left over after a rich burn ends up as CO/HC products, not as fuel
            // for the next cycle (no rich run-away through the residual gas)
            double left = std::max(0.0, c.mf + dmf);
            dmf -= left * 0.9;
            dmb += left * 0.9;
            dmbNew += left * 0.9;
        }
        if (x >= 0.9) closeKnockWindow(c);   // the end gas is consumed
    }

    // ---- end-gas autoignition (Livengood-Wu, Douaud-Eyzat delay): the unburned charge compressed isentropically
    //      from intake closing (variable cp), heated by a glowing plug tip and hot coolant / walls
    if (c.lwOpen && c.pIvc > 0 && !diesel_) {
        c.tEnd = thermo::isentropicAir(c.tIvc, std::max(1.0, c.p / c.pIvc), c.tEnd);
        double tu = c.tEnd;
        tu += 3.0 * std::max(0.0, plugTempC - 850.0);    // surface ignition from a too-hot plug (pre-ignition)
        tu += 0.6 * (thermal.coolantC - 90.0);           // hot coolant / walls
        if (tu > 650.0) {
            const double on = fuel_.octaneIndex(knockOnK(c.pIvc / 101325.0));
            const double before = c.lwI;
            c.lwI += dt / knockDelayS(on, c.p, tu);
            // the end gas autoignites now: the chamber rings (S3) - harder the more end gas is left
            if (before < 1.0 && c.lwI >= 1.0)
                knock.kick(i, port, kKnockMapoPerP * (1.0 - (c.burning ? clampv(c.xPrev, 0.0, 1.0) : 0.0)) * c.p, c.T);
        }
        if (tu > c.knockCycle) { c.knockCycle = tu; c.knockPCycle = c.p; }
        if (exOpen) closeKnockWindow(c);   // no burn this cycle (misfire / cut): closes at exhaust opening
    }

    // ---- wall heat transfer: Woschni (SAE 670931), h = 3.26 B^-0.2 p^0.8 T^-0.55 w^0.8 (B m, p kPa, T K, w m/s),
    //      w = C1 Sp + C2 (Vd Tr) / (pr Vr) (p - pm): C1 = 6.18 while a valve is open (gas exchange), 2.28 with the
    //      valves shut; C2 = 3.24e-3 m/(s K) from combustion to exhaust opening (0 during compression). pm = motored
    //      pressure from the state at intake closing (polytropic n = 1.32). (+0.5 m/s: an engine at rest still
    //      exchanges some heat.)
    {
        const double Sp = 2.0 * geom_.strokeEq * rpm / 60.0;
        double w = (inOpen || exOpen ? 6.18 : 2.28) * Sp + 0.5;
        if (c.fired && !inOpen && !exOpen && c.vIvc > 0 && c.pIvc > 0) {
            const double pm = c.pIvc * std::pow(c.vIvc / c.V, 1.32);
            w += 3.24e-3 * geom_.Vd * c.tIvc / (c.pIvc * c.vIvc) * std::max(0.0, c.p - pm);
        }
        double h = 3.26 * std::pow(geom_.boreEq, -0.2) * std::pow(std::max(1.0, c.p / 1000.0), 0.8) *
                   std::pow(std::max(200.0, c.T), -0.55) * std::pow(w, 0.8);
        dU -= h * wallArea * (c.T - (thermal.coolantC + 273.15 + 87.0)) * dt;
    }

    // ---- integrate
    // burned-gas composition: the new products mix with the burned gas already there (residual / reverted exhaust)
    if (dmbNew > 0) {
        const double w = dmbNew / std::max(1e-12, c.mb + dmbNew);
        for (int k = 0; k < kSpCount; ++k) c.yb.y[k] += (c.yNew.y[k] - c.yb.y[k]) * w;
    }
    c.U += dU;
    c.m = std::max(1e-8, c.m + dm);
    c.mf = clampv(c.mf + dmf, 0.0, c.m);
    c.mb = clampv(c.mb + dmb, 0.0, c.m - c.mf);
    c.V = Vn;
    c.solveT();
    if (c.T <= thermo::kTmin + 1e-6 || c.T >= thermo::kTmax - 1e-6) c.setT(c.T);   // (out of the table range)
    double pPrev = c.p;
    c.p = c.m * kR * c.T / c.V;
    c.pmax = std::max(c.pmax, c.p);
    {
        const double dTh = wrapPos(phi - phiPrev, cycle_);
        const double dp = dTh > 1e-6 && dTh < 10.0 ? (c.p - pPrev) / dTh : 0.0;
        c.dpMax = std::max(c.dpMax, dp);
        // diesel: the sudden premixed burn excites the gas in the chamber at its acoustic modes (ringing): peak-to-peak
        // amplitude beta (dP/dt)max at the first tangential mode (CombustionNoise.h). Only for the sound - the 0-D
        // thermodynamics stay as they are.
        // (a peak is the highest rate since the start of combustion, once the rate has fallen to half of it - step-to-
        //  step jitter right at ignition must not count as the peak. With a pilot the main injection can burn later
        //  and steeper than the pilot: a later, higher peak excites the chamber again)
        if (diesel_ && c.dBurning) {
            c.dpStep = std::max(c.dpStep, dp);
            if (c.dpStep > c.ringKickPeak && dp < 0.5 * c.dpStep) {
                c.ringA = std::max(c.ringA, 0.5 * kRingBeta * c.dpStep * 6.0 * std::max(rpm, 60.0));   // half the peak-to-peak, Pa
                c.ringKickA = c.ringA;
                c.ringKickPeak = c.dpStep;
                c.dpStep = dp;
            }
        }
    }
    if (c.ringA > 1.0) {
        c.ringPh += 2.0 * kPi * ringFrequency(geom_.boreEq, c.T, kR) * dt;
        c.ringA *= std::exp(-dt / kRingDecay);
    } else c.ringA = 0;

    // ---- per-cycle bookkeeping (at the cycle's wrap: 0 deg = firing TDC). The peaks are taken over the half cycle
    //      either side of the wrap (combustion straddles firing TDC): read at bottom dead centre of the power stroke
    if (phi < phiPrev) {
        c.imep = c.work / geom_.Vd;
        c.work = 0;
    }
    if (crossed(phiPrev, phi, 0.5 * cycle_)) {
        c.pmaxCycle = c.pmax; c.pmax = 0;
        c.dpMaxCycle = c.dpMax; c.dpMax = 0;
    }

    // torque on the crank (two-stroke: the crankcase pressure acts on the underside of the piston - its pumping work)
    torqueInst_ += (c.p - (cc ? cc->g.p() : kPatm)) * dVdth;
    // structure-borne combustion noise
    blockIn_ += (c.p - pPrev) * 1.0e-6;          // combustion pressure rise shakes the block
    if (c.valveSeatEvent) tickIn_ += 0.6 * (0.3 + rpm / 3000.0);
}

void Engine::step(double dt, double pedal, double loadTorque, bool signedLoad) {
    kPatm = baroPa_;   // ambient pressure of this engine (per thread)
    const double rpm = this->rpm();
    const int n = (int)cyls_.size();

    // ---- ECU loop (sensors -> controller) at its own rate
    {
        const double ecuDt = 1.0 / clampv((double)p_.ecuRateHz, 100.0, 5000.0);
        ecuAcc_ += dt;
        if (ecuAcc_ >= ecuDt) { ecuTick(std::min(ecuAcc_, 0.05), pedal, rpm); ecuAcc_ = 0; }
    }
    double mapPa = intake.map();
    const ActuatorCommands& cmd = ecu.cmd;
    bool fuelCut = cmd.fuelCut || cmd.syncLost;
    fuelCutNow_ = fuelCut;
    sinceCutS_ = (fuelCut || (p_.fuelSystem == FuelSystem::EFI && ecu.targetAfr <= 0)) ? 0.0 : sinceCutS_ + dt;
    bool spark = p_.ignition && !cmd.sparkCut && !cmd.syncLost;
    advance_ = cmd.sparkAdvance;
    antiLagActive = cmd.antiLag;
    if (cmd.throttleTarget >= 0) pedal = cmd.throttleTarget;   // drive-by-wire: the ECU positions the throttle
    pedal = std::max(pedal, cmd.throttleCrack);

    // ---- hardware components: valve float, spark energy, plug temperature, health
    sparkAvail = comp_.sparkEnergy(p_, rpm, ecu.cmd.dwellMs, elec.volts);
    sparkMargin = std::min(9.0, sparkMargin + dt * 0.5);      // recovers slowly, dips on weak sparks
    updateHealth(dt, rpm, mapPa);
    if (failure) spark = false;

    fireTimer_ += dt;
    running_ = rpm > 300 && fireTimer_ < 0.3;
    boost.setWgDuty(ecu.cmd.wgDuty);
    nitrousStep(dt);
    // ---- cam actuators: the VTEC spool valve locks / unlocks the rockers in ~80 ms, the VTC phaser moves at
    //      ~200 crank deg/s; both need oil pressure (a phaser without it rests at its base position)
    if (p_.vtec || p_.vtc) {
        const double tgt = (p_.vtec && ecu.cmd.vtec && oilBar > 1.0) ? 1.0 : 0.0;
        vtecBlend_ = tgt > vtecBlend_ ? std::min(tgt, vtecBlend_ + dt / 0.08) : std::max(tgt, vtecBlend_ - dt / 0.08);
        const double vt = (p_.vtc && oilBar > 0.5) ? ecu.cmd.vtcAdvance : 0.0;
        vtcNow_ += clampv(vt - vtcNow_, -200.0 * dt, 200.0 * dt);
        vin_.center = vinHi_.center = 360.0 + p_.intakeCenterline - p_.intakeCamAdvance - vtcNow_;
    }
    // glow plug tip (Bosch glow plug brochure: metal 850 C in under 5 s, max 1150 C; ceramic 1000 C in under 2 s, max
    // 1300 C): first order towards its maximum while powered (time constants from those heat-up figures from 20 C),
    // back towards the coolant temperature when off
    if (diesel_ && p_.glowPlugs) {
        const bool ceramic = p_.glowPlugs == 2;
        const double tMax = ceramic ? 1300.0 : 1150.0, tau = ceramic ? 1.38 : 3.77;
        const double tgt = (ecu.cmd.glow && elec.volts > 8.0) ? tMax : thermal.coolantC;
        glowC_ += (tgt - glowC_) * (1.0 - std::exp(-dt / tau));
    } else glowC_ = thermal.coolantC;
    double scTorque = isBoosted(p_) ? boost.step(dt, omega_, egtAvg, intake, exhaust) : 0.0;
    // ---- exhaust gas recirculation (Package 4b): a valve from the exhaust manifold (before the turbine) into the
    //      plenum. Compressible orifice flow, one way only - Wahlstrom & Eriksson (LiTH-ISY-R-2882 eq. 31-34) clip
    //      the pressure ratio at 1, so no reverse flow; the gas carries its burned share (it dilutes the charge and
    //      takes the place of fresh air the MAF sensor no longer sees). Uncooled: it arrives at the exhaust
    //      temperature and warms the plenum (mass-weighted). Valve area = its open share of the bore; actuator 0.1 s.
    double egrNow = 0;
    if (p_.egrValveDia_mm > 0 && intake.inletCount() > 0) {
        egrPos_ += (ecu.cmd.egr - egrPos_) * std::min(1.0, dt / 0.1);
        GasNode& src = exhaust.hasTurbine() ? exhaust.turbineIn() : exhaust.port(0);
        GasNode& dst = intake.inletNode(0);
        const double d = p_.egrValveDia_mm * 1e-3;
        const double a = clampv(egrPos_, 0.0, 1.0) * 0.25 * kPi * d * d;
        double f = a > 0 ? limitedFlow(a, src.p(), src.T, src.V, dst.p(), dst.T, dst.V, dt, 0.35) : 0.0;
        if (f > 0) {
            const double q = std::min(f * dt, src.m * 0.3);
            const double ff = src.fuelFrac(), bf = src.burnedFrac();
            src.m -= q; src.mf -= q * ff; src.mb -= q * bf;
            dst.m += q; dst.mf += q * ff; dst.mb += q * bf;
            egrNow = q / dt;
        }
    } else egrPos_ = 0;
    egrFlow_ += (egrNow - egrFlow_) * std::min(1.0, dt / 0.1);   // (averaged over the exhaust pulses)
    // (the fresh air averaged the same way: the instantaneous flow stops between intake pulses, and a share taken
    // from it read 100 % EGR there - overheating the plenum and inflating the reported rate)
    egrAir_ += (std::max(0.0, intake.airFlow()) - egrAir_) * std::min(1.0, dt / 0.1);
    // the plenum takes the flow-weighted mix of the fresh charge and the EGR gas: at the exhaust temperature, or out of
    // a water-cooled EGR cooler at T_in - eff (T_in - T_coolant) (D4: the effectiveness definition of US 8725386 eq. 2;
    // clean coolers measure ~0.87-0.97 - US 7281529 - and fouling takes 20-30 % off - Hoard et al., SAE 2008-01-2475)
    {
        const double tIn = std::max(400.0, egtAvg), tCool = thermal.coolantC + 273.15;
        egrGasT_ = p_.egrCooler ? tIn - clampv((double)p_.egrCoolerEff, 0.0, 0.98) * std::max(0.0, tIn - tCool) : tIn;
        intake.setEgr(egrRate(), egrGasT_);
    }
    // ---- common rail (D2): the rail pressure follows the ECU's target through the pressure control (first order,
    //      0.05 s - chosen); the high-pressure pump builds pressure only as it turns (full from ~600 rpm - chosen: a
    //      cranking engine reaches part of the full pressure). Pump drive power: hydraulic power of what it delivers
    //      (the injected fuel x 1.3 for leakage and the control's spill - chosen) over a pump efficiency of 0.6
    //      (chosen) - a few kW at full load, as a three-piston pump at ~1600 bar takes "up to 5 kW" (kfz-tech.de)
    if (diesel_ && p_.dieselInjSystem == 1) {
        const double cap = p_.railMaxBar * clampv(rpm / 600.0, 0.0, 1.0);
        railBar_ += (std::min(ecu.cmd.railBar, cap) - railBar_) * std::min(1.0, dt / 0.05);
        const double hyd = injStepKg_ / std::max(1e-9, dt) / (fuel_.density * 1000.0) * railBar_ * 1e5 * 1.3 / 0.6;
        pumpKw_ += (hyd * 1e-3 - pumpKw_) * std::min(1.0, dt / 0.05);
    } else { railBar_ = 0; pumpKw_ = 0; }
    injStepKg_ = 0;
    // ---- diesel emissions (D3): what the cylinders let out over the last ~0.5 s
    if (diesel_) {
        emisT_ += dt;
        if (emisT_ >= 0.5) {
            if (emisGasKg_ > 0) {
                noxPpm_ = emisNoMol_ / (emisGasKg_ / 0.0289) * 1e6;
                sootMgM3_ = emisSoot_ * 1e6 / (emisGasKg_ * 287.0 * 298.15 / 1e5);
                fsn_ = fsnFromSootMgM3(sootMgM3_);
            } else { noxPpm_ = 0; sootMgM3_ = 0; fsn_ = 0; }
            noxGs_ = emisNoMol_ * 46.0 / emisT_;   // NOx counted as NO2 (the regulations' convention), g/s
            emisNoMol_ = emisSoot_ = emisGasKg_ = 0; emisT_ = 0;
        }
    }
    intake.stepAir(dt, diesel_ ? 1.0 : pedal, rpm, p_.ignition && !fuelCut);   // a diesel has no throttle

    // ---- cylinders
    const double dTheta = omega_ * dt / kDeg;
    triggerStep(dTheta, dt);
    const double thetaNew = theta_ + dTheta;
    torqueInst_ = 0;
    if (exhaust.directPorts()) { exhaust.setAmbient(ambT_); exhaust.arrive(); }   // (two-stroke: the cylinders solve their port flows against these waves)
    for (int i = 0; i < n; ++i) {
        double phiPrev = cyls_[i].prevPhi;
        double phi = wrapPos(thetaNew - cyls_[i].phase, cycle_);
        stepCylinder(i, dt, phiPrev, phi, rpm, spark, fuelCut);
        cyls_[i].prevPhi = phi;
    }
    if (geom_.rotary) apexLeakage(dt);

    // ---- crankcase ventilation and canister purge (S7): the blow-by just collected, the PCV / breather flows, the
    //      canister - their gas goes into the intake
    if (hasCrankcaseVent(p_) || hasEvap(p_)) {
        BreathIn bi;
        bi.dt = dt;
        bi.pPlenum = intake.map(); bi.tPlenum = intake.inlet(0).T;
        bi.pAir = kPatm; bi.tAmb = ambT_;
        bi.oilC = thermal.oilC;
        bi.blowM = bbM_; bi.blowMf = bbMf_; bi.blowMb = bbMb_; bi.linerFuel = linerKg_;
        bi.purgeDuty = ecu.cmd.purgeDuty;
        bi.throttle = intake.throttlePosition();
        bi.carb = p_.fuelSystem == FuelSystem::Carburetor;
        bi.engineOn = p_.ignition != 0;
        bi.tankL = tankL_; bi.tankCapL = kTankCapL; bi.rvp = fuelRvpPsi(tankProps_.alcoholPct);
        const BreathOut bo = breath.step(p_, bi);
        intake.addManifoldGas(bo.m, bo.mf, bo.mb);
        intake.addUpstreamGas(bo.upM, bo.upMf, bo.upMb);
        mafExtra_ += (bo.mafAirKgs - mafExtra_) * std::min(1.0, dt / 0.05);
    } else mafExtra_ = 0;
    bbM_ = bbMf_ = bbMb_ = linerKg_ = 0;

    // ---- knock sensing (S3): the block signal and the ECU's knock chip with its calibration (frequency, gains, window)
    {
        double phis[kMaxCyl * 3];
        const int nc = std::min((int)cyls_.size(), kMaxCyl * 3);
        for (int i = 0; i < nc; ++i) phis[i] = cyls_[i].prevPhi;
        knock.step(dt, rpm, nc, phis, portOf_, cycle_, ecu.cal(), clampv((int)p_.knockScopeCyl, 0, nPorts_ - 1));
    }

    // ---- afterfire (unburned fuel + oxygen igniting in a hot primary)
    for (int i = 0; i < n; ++i) {
        Cylinder& c = cyls_[i];
        c.afterfireFuel *= std::exp(-dt / 0.07);
        c.afterfireAir *= std::exp(-dt / 0.07);
        c.egt += (ambT_ + 150 - c.egt) * dt * 0.05; // slow cool down
        // only fuel that meets oxygen can burn: the exhaust of a complete rich burn holds unburned fuel (CO / HC)
        // but no air, so a rich engine does not pop - a misfired, cut or very lean charge brings both
        const double burnable = std::min(c.afterfireFuel, c.afterfireAir / fuel_.stoich);
        // a firing cylinder under load fills its port with hot, fast gas: mixture that slips through (scavenging
        // with a big overlap, late burning) burns there as a continuous flame. Pops need a pocket of mixture - an
        // unburned (misfired or cut) charge, or the cooler gas of the overrun.
        // (the hot blowdown gas lights it - the overlap flow itself is cool fresh mixture, so the average temperature
        //  of everything leaving the cylinder would wrongly keep a scavenging engine's slip from ever burning)
        if (!c.misfired && std::max(c.egt, c.tEvo) > 900 && burnable > 0) {
            const double b = burnable * std::min(1.0, dt / 0.004);
            c.afterfireFuel -= b; c.afterfireAir = std::max(0.0, c.afterfireAir - b * fuel_.stoich);
            afHeatJ_ += b * fuel_.lhv * 0.9;
        } else if (burnable > 1.5e-6 && c.egt > 650 && p_.ignition &&
                   // the pocket must be flammable: the trace of fuel the port walls give off during a fuel cut
                   // sits in far too much air to ignite (lean flammability limit ~ lambda 1.7)
                   c.afterfireAir < 1.7 * fuel_.stoich * c.afterfireFuel) {
            double rate = 25.0 * (burnable / 1e-5) * smoothstep(650, 950, c.egt);
            if (rng_.uniform() < rate * dt) {
                double burn = burnable * 0.7;
                c.afterfireFuel -= burn;
                c.afterfireAir = std::max(0.0, c.afterfireAir - burn * fuel_.stoich);
                afHeatJ_ += burn * fuel_.lhv * 0.9;
                GasNode& ep = exhaust.port(portOf_[i]);
                c.popPending += std::min(burn * fuel_.lhv * (kGamma - 1.0) / ep.V * 0.03, 0.7e5) * (0.6 + 0.4 * rng_.uniform());
                ++afterfires;
            }
        }
        if (c.popPending > 1.0) {
            // release the pop over ~0.6 ms: a sharp but band-limited bang
            GasNode& ep = exhaust.port(portOf_[i]);
            double dP = c.popPending * std::min(1.0, dt / 0.0006);
            c.popPending -= dP;
            double dmb = dP * ep.V / (kR * ep.T);
            if (exhaust.directPorts()) exhaust.addPortMass(portOf_[i], dmb);
            else { ep.m += dmb; ep.mb += dmb; }
            blockIn_ += dP * 2e-6;
        }
    }

    // two-stroke: the small volume behind each exhaust port holds the gas just out of the cylinder - at its exhaust
    // temperature, not the pipe's (its pressure, and so the blowdown pulse the tuned pipe works with, follow it)
    if (twoStroke_)
        for (int i = 0; i < n; ++i) {
            GasNode& g = exhaust.port(portOf_[i]);
            g.T += (clampv(cyls_[i].egt, 500.0, 1500.0) - g.T) * std::min(1.0, dt / 0.02);
        }
    if (pool_) {
        // multi-cylinder two-stroke: every tuned pipe and intake tract steps at once on the pool (same results as in
        // order - each duct only reads the boundary fluxes solved before)
        exhaust.stepPre(dt);
        intake.stepWavesPre(dt);
        ductTasks_.clear();
        for (int i = 0; i < exhaust.ductCount(); ++i) ductTasks_.push_back({&exhaust.duct(i), exhaust.ambientK()});
        if (intake.ductPorts()) for (int i = 0; i < nPorts_; ++i) ductTasks_.push_back({&intake.duct(i), intake.ambientK()});
        pool_->run(ductTasks_.data(), (int)ductTasks_.size(), dt);
        exhaust.stepPost(dt);
        intake.stepWavesPost();
    } else {
        exhaust.step(dt);
        intake.stepWaves(dt);
    }

    // ---- crank dynamics
    // volume swept per shaft revolution: four-stroke = half the displacement, rotary = Vd per rotor, two-stroke = all
    const double perRev = geom_.Vd * nPorts_ / revsPerFiring(p_);
    const double Sp = 2.0 * geom_.strokeEq * rpm / 60.0;
    // (two-stroke, rolling element bearings - motorcycles: fmep = 105 Lst N Pa, stroke in m, rpm - Blair, Design and
    //  Simulation of Two-Stroke Engines, SAE 1996, eq. 5.4.2, from measured engines; no constant term with rolling
    //  bearings. The crankcase pumping work is in the gas model itself.)
    const double fmep = geom_.rotary ? (70e3 + 5.0e3 * Sp + 0.15e3 * Sp * Sp)   // no valvetrain / rods
                      : twoStroke_  ? 105.0 * geom_.strokeEq * rpm
                                    : (88e3 + 6.0e3 * Sp + 0.12e3 * Sp * Sp);
    const double fmepAll = std::max(0.4 * fmep, fmep + comp_.extraFmep(p_, rpm, Sp, perRev)) * thermal.viscosityFriction() *
                           frictionScale(p_);
    // (+ a constant drag: a car engine's accessories, ~4 N m; a two-stroke bike engine has a flywheel magneto and no
    //  accessories - Blair's measured friction is the whole engine's)
    const double accessory = (twoStroke_ ? 0.0 : 4.0) + pumpKw_ * 1e3 / std::max(30.0, omega_);   // (+ the common rail pump)
    double tFric = (fmepAll * perRev / (2.0 * kPi) + accessory) * std::tanh(omega_ / 3.0);
    if (failure) tFric += 600.0 * std::tanh(omega_ / 3.0);     // broken parts: the engine locks up
    lastFricW_ = tFric * omega_;
    // (S4: alternator for the extra loads, A/C compressor - not engine heat; a two-stroke bike engine has a flywheel magneto
    //  and no belt, as with the accessory drag above)
    if (!twoStroke_) tFric += aux.torque() * std::tanh(omega_ / 3.0);
    double tStarter = 0;
    if (p_.starter) {
        double tmax = 60.0 + 200.0 * geom_.Vd * 1000.0 + 15.0 * nPorts_;
        // the starter is sized for the compression it has to push through (peak compression pressure ~ CR^1.3):
        // a diesel's is far stronger than a petrol engine's of the same size
        tmax *= std::max(1.0, std::pow(std::max(1.0, (double)p_.compression) / 10.0, 1.3));
        tStarter = tmax * clampv(1.0 - rpm / 380.0, 0.0, 1.0);
    }
    double tLoad = signedLoad ? loadTorque + scTorque * std::tanh(omega_ / 3.0)
                              : (loadTorque + scTorque) * std::tanh(omega_ / 3.0);
    // engine vibration through the mounts (every 4th step: it only has to follow up to a few hundred Hz)
    if (++vibTick_ >= 4) {
        vibTick_ = 0;
        double ph[kMaxCyl];
        const int nv = std::min((int)cyls_.size(), kMaxCyl);
        for (int i = 0; i < nv; ++i) ph[i] = cyls_[i].phase;
        vib.step(4.0 * dt, thetaNew, omega_, ph, nv, torqueInst_);
    }
    double J = totalInertia();
    double net = torqueInst_ - tFric;
    omega_ += (net - tLoad + tStarter) / J * dt;
    if (omega_ < 0) omega_ = 0;
    theta_ = wrapPos(thetaNew, cycle_);

    double tau = clampv(240.0 / std::max(rpm, 100.0), 0.04, 1.0);
    // cycle-average torque: integral of torque over exactly the last working cycle, kept in
    // one-degree bins (a boxcar over 720 / 1080 deg - only half a cycle of delay, no smearing)
    {
        const int nb = (int)cycle_;
        int bin = clampv((int)theta_, 0, nb - 1);
        if (bin != tqBin_) {
            // entering new bin(s): clear everything we skipped over
            int b = tqBin_;
            while (b != bin) { b = (b + 1) % nb; tqSum_ -= tqBins_[b]; tqBins_[b] = 0; }
            tqBin_ = bin;
        }
        double w = net * dTheta;
        tqBins_[bin] += w; tqSum_ += w;
        double cov = std::min((double)nb, cycleDegSeen_ += dTheta);
        double boxcar = cov > 1 ? tqSum_ / cov : net;
        // fall back to the old smoothing while stopped / cranking very slowly
        torqueAvg_ = rpm > 200 ? boxcar : torqueAvg_ + (net - torqueAvg_) * (dt / tau);
    }

    // ---- telemetry traces for cylinder 0
    {
        const Cylinder& c = cyls_[0];
        int idx = clampv((int)c.prevPhi, 0, (int)cycle_ - 1);
        traceP[idx] = (float)(c.p * 1e-5);
        traceV[idx] = (float)(c.V * 1e6);
        traceExh[idx] = (float)(exhaust.portPressure(0) * 1e-5);
        traceInt[idx] = (float)(intake.port(0).p() * 1e-5);
    }
    double lam = 0, ve = 0, kn = 0, egt = 0;
    for (const Cylinder& c : cyls_) { lam += std::min(c.lambda, 3.0); ve += c.ve; kn = std::max(kn, c.knock); egt += c.egt; }
    double a = dt / 0.4;
    lambdaAvg += (lam / n - lambdaAvg) * a;
    lamFast_ += (lam / n - lamFast_) * std::min(1.0, dt / 0.02);
    veAvg += (ve / n - veAvg) * a;
    // gas leaving the cylinders -> exhaust port and manifold: heat goes into the coolant-cooled port walls before
    // the gas reaches the pipes / the EGT sensor. Pipe-flow heat transfer (Dittus-Boelter, a laminar floor, x1.8
    // for the pulsating flow) over port + manifold run of ~4 port diameters: little loss at full flow, a lot at
    // idle, where the slow gas spends long in the port - that is why a real idle EGT is only some 300-550 C.
    {
        // the gas actually leaving the cylinders (the throttle flow stops at once on a lift-off, the exhaust flow
        // does not), averaged like the afterfire heat below so that the two always describe the same gas
        exhFlowAvg_ += (exhOutKg_ / std::max(1e-6, dt) - exhFlowAvg_) * std::min(1.0, dt / 0.15);
        exhFlowAvg_ = std::max(0.0, exhFlowAvg_);
        exhOutKg_ = 0;
        const double D = clampv((double)p_.primaryDia_mm, 20.0, 90.0) * 1e-3;
        const double mPort = std::max(1e-5, exhFlowAvg_ / std::max(1, nPorts_));
        const double Re = 4.0 * mPort / (kPi * D * 4.0e-5);
        const double Nu = 1.8 * std::max(14.0, 0.023 * std::pow(Re, 0.8) * 0.9);
        const double hA = Nu * 0.06 / D * kPi * D * (4.0 * D);
        const double ntu = hA / (mPort * 1150.0);
        const double Tw = thermal.coolantC + 273.15 + 120.0;
        const double Tcyl = egt / n;
        egtCyl = Tcyl;
        double Tport = Tcyl > Tw ? Tw + (Tcyl - Tw) * std::exp(-ntu) : Tcyl;
        // afterfire: fuel burning in the manifold (overrun pops, a spark-cut 2-step / limiter) heats the exhaust
        // gas downstream of the port - this is what spools a turbo on the 2-step
        afPower_ += (afHeatJ_ / std::max(1e-6, dt) - afPower_) * std::min(1.0, dt / 0.15);
        afHeatJ_ = 0;
        // (a burning pocket cannot heat the gas beyond a stoichiometric flame of it: a few hundred K at most)
        Tport += std::min(700.0, afPower_ / (std::max(1e-3, exhFlowAvg_) * 1150.0));
        egtAvg += (Tport - egtAvg) * a;

        // EGT sensor: a sheathed thermocouple in the header. Its tip takes heat from the gas by convection (strong in
        // the fast gas at full load, weak in the slow gas at idle / on a lift-off) and loses it by radiation to the
        // cooler pipe wall, which itself warms up slowly. So at idle it reads well below the gas, follows the gas
        // closely at full load, and a short hot burst at low flow barely moves it.
        const double area = kPi * 0.25 * D * D;
        const double G = mPort / area;                                // kg / m^2 s through a primary
        const double hOut = 20.0 + 1.2 * std::min(40.0, vehSpeed_);   // pipe outside: radiation + air
        const double Ta = ambT_;
        auto probe = [&](double Tgas, double Gp, double& Tp, double& Tw, double h) {
            const double hProbe = 800.0 * std::sqrt(std::max(0.02, Gp) / 32.0);
            const double hGasWall = 120.0 * std::pow(std::max(0.02, Gp) / 32.0, 0.8);
            Tw += h * (hGasWall * (Tgas - Tw) - hOut * (Tw - Ta)) / 4200.0;
            const double hRad = 4.0 * 0.8 * 5.67e-8 * std::pow(0.5 * (Tp + Tw), 3.0);
            Tp += h * (hProbe * (Tgas - Tp) - hRad * (Tp - Tw)) / 560.0;
        };
        probe(egtAvg, G, egtProbe_, egtWall_, dt);
        // the other thermocouples move slowly: updated every millisecond
        egtSub_ += dt;
        if (egtSub_ >= 1e-3) {
            const double h = egtSub_;
            egtSub_ = 0;
            // per-cylinder probes in the primaries: each sees its own cylinder's gas after the port
            if (p_.egtPerCyl) {
                double sum[kMaxCyl] = {}; int cnt[kMaxCyl] = {};
                for (int i = 0; i < (int)cyls_.size(); ++i) { const int pt = clampv(portOf_[i], 0, kMaxCyl - 1); sum[pt] += cyls_[i].egt; ++cnt[pt]; }
                const double afRise = std::min(700.0, afPower_ / (std::max(1e-3, exhFlowAvg_) * 1150.0));
                for (int pt = 0; pt < nPorts_ && pt < kMaxCyl; ++pt) {
                    const double Tc = cnt[pt] ? sum[pt] / cnt[pt] : Tcyl;
                    const double Tg = (Tc > Tw ? Tw + (Tc - Tw) * std::exp(-ntu) : Tc) + afRise;
                    probe(Tg, G, egtCylProbe_[pt], egtCylWall_[pt], h);
                }
            }
            // after the turbine: the gas has given up the turbine's work (the wastegate flow mixes back in)
            if (exhaust.hasTurbine()) {
                const double Dd = clampv((double)p_.pipeDia_mm, 30.0, 120.0) * 1e-3;
                const double Gd = exhFlowAvg_ / (kPi * 0.25 * Dd * Dd);
                // and loses heat to the turbine housing / downpipe on the way (a lot when it flows slowly)
                const double mt = std::max(1e-5, exhFlowAvg_);
                const double Ret = 4.0 * mt / (kPi * Dd * 4.0e-5);
                const double Nut = 1.8 * std::max(14.0, 0.023 * std::pow(Ret, 0.8) * 0.9);
                const double ntuT = Nut * 0.06 * kPi * (8.0 * Dd) / (mt * 1150.0);
                const double Tt = std::max(Ta, egtAvg - boost.turbineDropK);
                const double Tpost = egtPostWall_ + (Tt - egtPostWall_) * std::exp(-ntuT);
                probe(std::max(Ta, Tpost), Gd, egtPost_, egtPostWall_, h);
            } else { egtPost_ = egtProbe_; egtPostWall_ = egtWall_; }
        }
    }
    // ---- the gas at the wideband: what left the cylinders, mixed in the collector (or the turbine housing and
    //      downpipe after a turbo) - its residence time is the mixing volume over the volume flow
    {
        const bool post = p_.widebandPos && exhaust.hasTurbine();
        const double disp = geom_.Vd * nPorts_ * (2.0 / revsPerFiring(p_));
        const double V = post ? 1.0e-3 + 0.6 * disp : 0.3e-3 + 0.25 * disp;
        const double rho = kPatm / (kR * std::max(500.0, egtAvg));
        const double tau = clampv(V * rho / std::max(1e-4, exhFlowAvg_), 0.003, 0.3);
        const double k = std::min(1.0, dt / tau);
        wbA_ += (wbAirKg_ / std::max(1e-9, dt) - wbA_) * k;
        wbF_ += (wbFuelKg_ / std::max(1e-9, dt) - wbF_) * k;
        wbAirKg_ = wbFuelKg_ = 0;
        lamPipe_ = wbF_ > 1e-9 ? clampv(wbA_ / (wbF_ * fuel_.stoich), 0.3, 9.99) : (wbA_ > 1e-9 ? 9.99 : lamPipe_);
    }
    exhaust.setGasTemp(egtAvg);   // pipe sound speed follows the gas temperature
    if (exhaust.hasValve()) {
        // active exhaust flap: auto opens above the set speed or under load (pedal past 60 %) and shuts again below
        // 300 rpm under it with the pedal back under 45 % (hysteresis, chosen - so it does not flutter at the edge)
        double target = p_.exhaustValveMode == 1 ? 1.0 : p_.exhaustValveMode == 2 ? 0.0 : -1.0;
        if (target < 0) {
            const bool open = exhaust.valveOpen() > 0.5;
            const double r0 = p_.exhaustValveRpm - (open ? 300.0 : 0.0);
            target = rpm > r0 || pedal > (open ? 0.45 : 0.6) ? 1.0 : 0.0;
        }
        exhaust.stepValve(target, dt);
    }
    flowStep(dt);
    knockMax = std::max(kn, knockMax - dt * 0.5);

    // ---- sound
    exhaust.radiated(sExhL, sExhR);
    sIntake = intake.radiated();
    sBoost = isBoosted(p_) ? boost.sound() : 0.0;
    for (const Cylinder& c : cyls_) if (c.knockEvent && c.prevPhi < 40 && c.prevPhi > 5) pingIn_ += 0.05 * c.knock;
    for (Cylinder& c : cyls_) if (c.prevPhi > 40) c.knockEvent = false;
    double mech = head_.tick(tickIn_ * 0.0012);
    if (diesel_) {
        // combustion noise: all cylinder pressures (and their ringing) through the structure attenuation -> Pa
        double ps = 0;
        for (const Cylinder& c : cyls_) ps += c.p - kPatm + c.ringA * std::sin(c.ringPh);
        combNoise_ = cnStruct_.tick(ps);
        cnE2_ += combNoise_ * combNoise_; ++cnN_;
        mech += combNoise_;
    } else mech += block_.tick(blockIn_ * 0.08);
    mech += ping_.tick(pingIn_) * 2.0;
    tickIn_ = 0; pingIn_ = 0; blockIn_ = 0;
    if (p_.starter) {
        // ring gear mesh whine + motor brush noise
        starterPhase_ += 2.0 * kPi * (rpm / 60.0 * 120.0 + 180.0) * dt;
        if (starterPhase_ > 2 * kPi) starterPhase_ -= 2 * kPi;
        mech += 0.08 * std::sin(starterPhase_) + starterBp_.tick(rng_.bipolar() * 0.25);
    }
    sMech = mech;
}

// the end gas is gone (90 % burned, or the exhaust opened without a burn): this cycle's knock index
void Engine::closeKnockWindow(Cylinder& c) {
    if (!c.lwOpen) return;
    c.lwOpen = false;
    c.knock = knockIndexFromIntegral(c.lwI);
    c.knockEvent = c.knock > 1.0;
    c.knockT = c.knockCycle; c.knockP = c.knockPCycle;
    ++c.cycles;   // the ECU's knock window reads one value per cycle
}

// flow map (Package 3): what moves through each section of the gas path and the state of its volumes, averaged for
// display - forward and reverse flow kept apart so that a flow pulsing back and forth shows both directions
void Engine::flowStep(double dt) {
    const double kF = std::min(1.0, dt / 0.15), kP = std::min(1.0, dt / 0.1);
    FlowState& f = flow_;
    auto both = [&](int seg, double signedKgs) {
        f.fwd[seg] += (std::max(0.0, signedKgs) - f.fwd[seg]) * kF;
        f.back[seg] += (std::max(0.0, -signedKgs) - f.back[seg]) * kF;
    };
    auto split = [&](int seg, double fwdKgs, double backKgs) {
        f.fwd[seg] += (fwdKgs - f.fwd[seg]) * kF;
        f.back[seg] += (backKgs - f.back[seg]) * kF;
    };
    const double inv = 1.0 / std::max(1e-9, dt);
    double thrF, thrB;
    intake.throttleFlows(thrF, thrB);
    const bool boosted = isBoosted(p_), turbo = boosted && exhaust.hasTurbine();
    if (boosted) both(kFlowInlet, boost.compFlow); else split(kFlowInlet, thrF, thrB);
    split(kFlowBov, boosted ? boost.ventFlow : 0.0, 0.0);
    split(kFlowThrottle, thrF, thrB);
    split(kFlowIntakeValve, flInF_ * inv, flInB_ * inv);
    split(kFlowExhaustValve, flExF_ * inv, flExB_ * inv);
    both(kFlowTurbine, turbo ? boost.turbFlow : 0.0);
    both(kFlowWastegate, turbo ? boost.wgFlow : 0.0);
    // the tailpipe carries the net flow (the pulses are smoothed out by the pipes and silencers on the way)
    flTailNet_ += ((turbo ? boost.turbFlow + boost.wgFlow : (flExF_ - flExB_) * inv) - flTailNet_) * kF;
    f.fwd[kFlowTail] = std::max(0.0, flTailNet_); f.back[kFlowTail] = std::max(0.0, -flTailNet_);
    flInF_ = flInB_ = flExF_ = flExB_ = 0;

    auto ema = [kP](double& v, double x) { v += (x - v) * kP; };
    const double pa = kPatm * 1e-3;
    f.pAmb = pa; f.tAmb = ambT_;
    ema(f.pCharge, boosted ? intake.chargeNode().p() * 1e-3 : pa);
    ema(f.tCompOut, boosted ? boost.compOutT : ambT_);
    ema(f.tCharge, boosted ? boost.chargeT : ambT_);
    ema(f.pPlenum, intake.map() * 1e-3);
    ema(f.tPlenum, intake.plenumTemp());
    double pi = 0, ti = 0, pe = 0;
    for (int i = 0; i < nPorts_; ++i) { pi += intake.port(i).p(); ti += intake.port(i).T; pe += exhaust.port(i).p(); }
    const double np = std::max(1, nPorts_);
    ema(f.pPortIn, pi / np * 1e-3);
    ema(f.tPortIn, ti / np);
    ema(f.pPortEx, pe / np * 1e-3);
    ema(f.tCyl, egtCyl);
    ema(f.tCollector, egtAvg);
    ema(f.pTurbIn, turbo ? exhaust.turbineIn().p() * 1e-3 : pe / np * 1e-3);
    ema(f.pTurbOut, turbo ? exhaust.turbineOut().p() * 1e-3 : pa);
    ema(f.tPostTurb, std::max(ambT_, egtAvg - (turbo ? boost.turbineDropK : 0.0)));
}

// stress, plug temperature / fouling, oil pressure and (optionally) mechanical damage
void Engine::updateHealth(double dt, double rpm, double mapPa) {
    stress = comp_.stress(rpm);
    oilBar = ComponentModel::oilPressure(p_, rpm, thermal.oilC);
    // plug tip temperature: rises with load and speed, colder heat range runs cooler
    const double load = clampv(mapPa / kPatm, 0.0, 3.0);
    const double rpmF = clampv(rpm / 6000.0, 0.0, 1.6);
    const int heat = clampv((int)p_.comp.plugHeatRange, 4, 10);
    double target = 450.0 + 330.0 * std::sqrt(load) * std::pow(rpmF, 0.7) + 55.0 * (6 - heat);
    if (rpm < 100) target = ambT_ - 273.15 + 20.0;
    plugTempC += (target - plugTempC) * (1.0 - std::exp(-dt / 3.0));
    // too cold + rich: carbon fouling; hot enough: it burns off
    // (carbon builds up over minutes of rich running on a too-cold plug, not seconds)
    if (plugTempC < 450.0 && lambdaAvg < 0.95 && rpm > 300) fouling += dt * 0.0035 * (450.0 - plugTempC) / 50.0;
    else if (plugTempC > 500.0) fouling -= dt * 0.05;
    fouling = clampv(fouling, 0.0, 1.0);
    if (!p_.comp.allowFailure || failure) return;
    double d = 0;
    int cause = 0;
    if (stress > 1.0) { d += 2.0 * (stress - 1.0); cause = 1 + comp_.weakest; }
    double fl = std::max(floatIn, floatEx);
    if (fl > 0.5) { d += 0.5 * (fl - 0.5); if (!cause) cause = 4; }
    if (knockMax > 1.0) {
        static const double kKnockDmg[] = {0.05, 0.10, 0.015};   // cast, hypereutectic (brittle), forged
        d += (knockMax - 1.0) * kKnockDmg[clampv((int)p_.comp.pistonType, 0, 2)];
        if (!cause) cause = 5;
    }
    damage = std::min(1.0, damage + d * dt);
    if (damage >= 1.0) failure = cause ? cause : 1;
}

} // namespace es
