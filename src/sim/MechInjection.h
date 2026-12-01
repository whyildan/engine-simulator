#pragma once
#include "sim/EngineParams.h"
#include <vector>

namespace es {

// Mechanical petrol injection (package E2): fuel metered by hardware, not by an ECU's pulse width.
//
// K-Jetronic (Bosch CIS; Bosch "Gasoline fuel-injection system K-Jetronic", technical instruction): an air-flow sensor
// plate floats in a funnel in the air ahead of the throttle ("suspended body" principle). The air lifts it until the
// pressure drop across the annular gap balances the control pressure pushing the fuel distributor's plunger down; the
// plunger opens metering slits whose differential-pressure valves hold 0.1 bar across each, so the fuel follows the
// open slit area - the plate's lift. With a conical funnel the gap area grows with the lift: lift ~ air / sqrt(rho_air
// x control pressure) - so less control pressure (cold: the warm-up regulator) and thinner air (altitude) both richen.
// The funnel's steps richen idle and full load and lean the part load. The fuel sprays continuously into each port
// (injectors open at ~3.5 bar; system pressure ~5 bar from the primary regulator); a cold start valve sprays into the
// plenum while cranking cold, timed by a thermo-time switch; an auxiliary air device (bimetal) gives fast idle air.
// Lambda version: a frequency (timing) valve bleeds the lower chambers of the differential valves - its duty, from
// the lambda ECU, moves the mixture (50 % = centre, ~15..90 %). KE-Jetronic: no control pressure; an electro-hydraulic
// pressure actuator (EHA) on the distributor sets the pressure drop across the slits from the ECU's current (~-60 ..
// +120 mA): warm-up, acceleration, full-load enrichment, lambda control, deceleration cut (negative current closes it).
//
// Hilborn constant flow (Hilborn catalogue; Kinsler "Orifice theory"): a gear pump at half crank speed pushes fuel
// through fixed orifices - the nozzles, a main bypass "pill" behind a check poppet back to the tank, a throttle-linked
// barrel valve that returns fuel at part throttle, a secondary bypass below ~25 deg of throttle, a high-speed lean-out
// poppet. Pump flow ~ rpm, so pressure ~ rpm^2 and nozzle flow ~ rpm: fuel per stroke is about constant while the air
// per stroke follows the engine's volumetric efficiency - the mixture drifts with it (the nature of the system).
//
// Kugelfischer PL 04 (Bosch / Kugelfischer; BMW 2002tii, E12 520i): an inline plunger pump, one element per cylinder,
// at camshaft speed; nozzles open at ~30-37 bar; the plunger stroke comes from a 3D cam turned by the throttle and slid
// by the flyweight governor (rpm) - a table rpm x throttle here (Calibration::mechCam, mm^3 per stroke), a warm-up wax
// element (-20..+80 C) and a barometric aneroid on top. Timed: one delivery per cycle at the injection angle.
enum class MechType : int32_t { KJetronic = 0, KLambda = 1, KEJetronic = 2, Hilborn = 3, Kugelfischer = 4, Count };
const char* mechTypeName(int t);
const char* mechTypeNames();   // '\0'-separated, for combo boxes
const char* mechTypeShort(int t);
inline bool mechIsCis(int t) { return t >= 0 && t <= (int)MechType::KEJetronic; }
inline bool isMechanical(const EngineParams& p) { return p.fuelSystem == FuelSystem::Mechanical; }
inline bool isMechType(const EngineParams& p, MechType t) { return isMechanical(p) && p.mechType == (int)t; }
// a type's typical settings (ITB for Hilborn, the mixture screw, the lean-out ...)
void applyMechType(EngineParams& p, int type);

// constants (sources in MechInjection.cpp)
constexpr double kCisDiffBar = 0.1;        // across each metering slit (Bosch)
constexpr double kCisInjOpenBar = 3.5;     // injector opening pressure (Bosch: "e.g. 3.5 bar"; Volvo: ~3.3)
constexpr double kCisPcWarm = 3.7;         // control pressure, warm (Bosch; VW workshop 3.4-3.8)
constexpr double kCisPcFullLoad = 0.7;     // the warm-up regulator's full-load diaphragm takes this off (Audi data)
constexpr double kKeDp0 = 0.2;             // KE: pressure drop across the slits at 0 mA (ATI: limp home, lean)
constexpr double kKeDpPerMa = 0.01;        // KE: bar per mA (k-jet.biz bench: lower chamber -10 mbar / mA)
constexpr double kKeBaseMa = 8.0;          // KE: warm, lambda 1 (ATI: 7-10 mA warm open loop)
constexpr double kHilbornCrackBar = 0.14;  // main bypass check poppet: Hilborn's standard 0.016 in spring, lighter than
                                           // Holley's 0.020 in (~3 psi) - ~2 psi chosen
constexpr double kKugelOpenBar = 33.0;     // nozzle opening pressure (BMW E12 520i spec 30-38 kg/cm2)
constexpr double kKugelPulseDeg = 60.0;    // crank degrees one plunger delivery lasts (chosen)

// inputs of one step (the ECU's rate)
struct MechIn {
    double rpm = 0, thr = 0;           // throttle 0..1 (after the cable)
    double ectC = 20, ambientC = 20, iatC = 20, fuelTempC = 20;
    double baroPa = 101325, mapPa = 101325;
    double airKgs = 0;                 // fresh air through the throttle(s) (the sensor plate sits ahead of it)
    bool ignition = false, starter = false;
    double supply = 1;                 // liquid at the tank pickup (0..1)
    double rhoF = 745;                 // fuel density (kg/m^3)
    double flowScale = 1;              // fuel temperature: an orifice's mass flow scale
    double freqDuty = 0.5;             // Lambda-K: frequency valve duty from the ECU
    double ehaMa = kKeBaseMa;          // KE: actuator current from the ECU
    double camMm3 = 0;                 // Kugelfischer: the cam's delivery at the governor's rpm x throttle
};

struct MechTelemetry {
    double systemBar = 0;      // K / KE system pressure (gauge); Hilborn: pump pressure; Kugelfischer: lift pump
    double controlBar = 0;     // K: control pressure (warm-up regulator)
    double plateLift = 0;      // K / KE: sensor plate lift (0..1 of its travel)
    double richness = 1;       // K: richening from the control pressure; KE: from the EHA; Lambda-K: frequency valve
    double ehaMa = 0, freqDuty = 0;
    double coldStart = 0;      // cold start valve open (0/1)
    double coldStartLeftS = 0; // thermo-time switch: seconds it still allows
    double auxAir = 0;         // auxiliary air device open 0..1
    double vapour = 0;         // vapour in the distributor / lines 0..1 (hot start)
    double pumpLh = 0, nozzleLh = 0, bypassLh = 0, leanOut = 0;   // Hilborn flows (l/h), lean-out poppet 0..1
    double deliveryMm3 = 0;    // Kugelfischer: per stroke
    double fuelGs = 0;         // total into the engine (g/s)
    // Hilborn sizes in use (auto or set)
    double pumpCc = 0, nozzleNo = 0, pillIn = 0, leanOutBar = 0;
};

class MechInjection {
public:
    // sizes from the engine (keeps the state: a parameter edit does not reset the pressures)
    void setup(const EngineParams& p, int ports, double vdCyl_m3);
    void reset(const EngineParams& p, double ectC);   // a new engine: pressures, warm-up state
    void step(double dt, const EngineParams& p, const MechIn& in);
    double portRate(int i) const { return i >= 0 && i < (int)rate_.size() ? rate_[i] : 0.0; }   // kg/s, continuous
    double coldStartKgs() const { return coldKgs_; }   // into the plenum
    double auxAir() const { return aux_; }              // extra idle air (0..1, as the carb's fast idle)
    double strokeKg(int i) const;                       // Kugelfischer: one delivery of port i
    double governorRpm() const { return gov_; }
    double ratedAirKgs() const { return airMax_; }
    MechTelemetry tel;

    // Hilborn sizing (also for the UI): the pump cc / pump rev, nozzle number and pill (in) jetted for the engine
    struct HilbornSize { double pumpCc, nozzleNo, pillIn; };
    static HilbornSize hilbornAutoSize(const EngineParams& p, double vdTotal_m3, int ports);

private:
    double hilbornSolve(double qPump, double thr, double backBar, double rho, double& noz, double& byp, double& lo) const;
    int type_ = 0, ports_ = 1;
    double vd_ = 5e-4;                 // all cylinders, m^3
    double airMax_ = 0.05;             // air at the plate's full lift (kg/s)
    double fuelRated_ = 0.004;         // fuel at rated power (kg/s, petrol-like 12.5:1)
    std::vector<double> rate_, spread_;
    double coldKgs_ = 0, aux_ = 0;
    // K / KE
    double runT_ = 100, sys_ = 0, keyOnT_ = 0, wur_ = 0, auxH_ = 0, lift_ = 0, liftV_ = 0, airF_ = 0, tts_ = 0, ttsIdle_ = 0, vap_ = 0;
    // Hilborn sizes (areas m^2, Cd included)
    double hPumpCc_ = 0, hAn_ = 0, hAp_ = 0, hLoBar_ = 0, hBvC_ = 0.05;
    // Kugelfischer
    double gov_ = 0, strokeMm3_ = 0;
    double rhoF_ = 745;
};

} // namespace es
