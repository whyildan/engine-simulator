#pragma once
// Auxiliary hardware an ECU drives (package S4): the alternator and the electrical loads, the radiator fan, the fuel
// pump's speed, the A/C compressor and its condenser, water / methanol injection and the intercooler water spray.
// Stepped at the ECU loop rate; the engine applies what it gives (crank torque, port charge and cooling, radiator
// air, intercooler evaporation).
//
// Sources and chosen numbers:
//  - Alternator: torque = electrical power / (efficiency x crank speed); efficiency 0.55 (chosen - Delco Remy, "High
//    Efficiency" white paper: 50-60 % typical); at idle it gives about half its rated current (same source).
//  - Fan: airflow follows the fan speed, the power its cube (fan laws); fans 120 W + 90 W per litre, 150..600 W
//    (chosen; 12" fans ~80-150 W, dual high-output kits ~50 A).
//  - Fuel pump (turbine pump, affinity laws): flow ~ speed, dead-head pressure ~ speed^2; speed ~ duty x battery volts.
//    Electrical power 0.6 W per l/h of rated flow at full speed (chosen: 255 l/h ~ 150 W), ~ speed^2.
//  - A/C: NREL (Rugh et al.) measured compressor power 3.89 kW at the start, 2.10 kW once the cabin had cooled down
//    (~10 min: tau 300 s chosen); the blower ~150 W. Torque at the crank capped at 14 N m (chosen) - at idle that is the
//    limit; engagement 1.3x for 0.3 s (chosen); demand x (ambient - 5) / 30 (chosen, 1 at 35 C). Condenser heat =
//    compressor power x (1 + COP 2) (chosen).
//  - Water / methanol: nozzle flow ~ sqrt(pump - boost pressure) (orifice); mix density by volume; water vapour is
//    inert (it dilutes like residual gas); methanol counts as 0.45 x its mass of petrol (19.9 MJ/kg and 6.45 AFR
//    against 43 / 14.7: 0.46 by energy, 0.44 by oxygen demand) and the rest of it as inert. Evaporation before the
//    valve closes: 50 % of the water, 60 % of the methanol (chosen - water evaporates slowly; the rest evaporates in
//    the cylinder late in compression); latent heat 2257 / 1100 kJ/kg. Nozzle by default 20 % of the rated fuel flow.
//  - Intercooler spray: the wetted core is pulled towards the wet-bulb temperature (Stull 2011 formula) instead of the
//    air temperature; 70 % of the water evaporates (chosen), the evaporative heat transfer at most 3x the dry air-side
//    conductance (chosen; reported gains vary widely: IOP Conf. Ser. 863 (2020) 012066, forum tests 18-20 F).
#include "sim/EngineParams.h"

namespace es {

constexpr double kAltEff = 0.55;           // alternator efficiency (chosen)
constexpr double kAcMaxTorque = 14.0;      // N m at the crank (chosen)
constexpr double kAcSteadyW = 2100.0;      // NREL steady compressor power
constexpr double kAcPullExtra = 0.85;      // NREL: 3.89 / 2.10 - 1
constexpr double kAcBlowerW = 150.0;
constexpr double kWmiPumpW = 60.0;         // chosen
constexpr double kHvapWater = 2257e3, kHvapMethanol = 1100e3;   // J/kg
constexpr double kMethFuelEquiv = 0.45;    // petrol-equivalent share of methanol's mass
constexpr double kPumpBleedLph = 6.0;      // electronic returnless: the bleed that keeps fuel moving (chosen)

// wet-bulb temperature (C) from the air temperature (C) and relative humidity (%), Stull, J. Appl. Meteor. Climatol.
// 50 (2011) 2267
double wetBulbC(double tC, double rhPct);
double fanRatedW(const EngineParams& p);
double wmiNozzleCcMin(const EngineParams& p);   // the nozzle in use (the default from the rated fuel flow)
double fuelPumpRatedW(const EngineParams& p);

struct AuxCommands {
    double fanDuty = -1;     // 0..1, -1: the radiator's own thermal switch
    double pumpDuty = 1;     // 0..1
    bool acClutch = false;
    bool acBlower = false;   // the A/C switched on (the cabin blower)
    double wmiDuty = 0;      // 0..1
    bool spray = false;
};

class Auxiliary {
public:
    void setup(const EngineParams& p);
    // one ECU tick: the loads and flows for these commands; fanDutyNow is the fan's actual duty (the thermal switch's
    // too); boostBar the charge pressure (gauge) the WMI nozzle sprays against; airKgs the engine's air flow
    void step(double dt, const AuxCommands& c, const EngineParams& p, double rpm, double volts, double fanDutyNow,
              double boostBar, double airKgs, bool ignition);
    void refill(const EngineParams& p) { wmiLevelL = p.wmiTankL; sprayLevelL = p.icSprayTankL; }

    // electrical
    double fanW = 0, pumpW = 0, extraW = 0;   // extraW: loads beyond the base the 4 N m accessory drag covers
    double pumpSpeed = 1;                     // fuel pump speed (1 = full speed at 13.5 V)
    // alternator: what it can give now (W), what it gives, the torque on the crank for the extra load
    double altMaxW = 0, altW = 0, altTorque = 0, demandW = 0;
    // A/C
    double acPowerW = 0, acTorque = 0, condenserW = 0, acPull = 1, acOnT = 0;
    // water / methanol
    double wmiLevelL = 0, wmiCcMin = 0, wmiExpectCcMin = 0, wmiWaterKgs = 0, wmiMethKgs = 0, wmiCoolK = 0;
    double wmiFlowPct = 100;                  // flow switch / sensor: measured share of the flow the duty asks for
    // intercooler spray
    double sprayLevelL = 0, sprayKgs = 0;
    double torque() const { return altTorque + acTorque; }   // crank torque taken by the auxiliaries (N m)
private:
    double baseW_ = 250, pumpFullW_ = 150;
};

} // namespace es
