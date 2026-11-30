#pragma once
#include "sim/EngineParams.h"
#include <vector>

namespace es {

// Carburettor (package E1): the fuel a carburettor meters into the air passing through it, built from its circuits
// instead of a mixture target. Physics of the elementary carburettor (Heywood, Internal Combustion Engine
// Fundamentals, 2nd ed., sec. 7.2): the air through the venturi makes a depression dp = (m_a / (Cd A_v))^2 / (2 rho_a)
// (with the expansion of the gas in the throat, ISO 5167-4); the main jet passes m_f = Cd_j A_j sqrt(2 rho_f (dp_n -
// rho_f g h)) - dp_n the depression at the nozzle (a booster / auxiliary venturi multiplies the throat's), h the fuel
// level below the nozzle's spill point. So the jet starts only once the signal lifts the fuel, the mixture leans at
// low flow and richens as the throat gas expands at high flow; the main-well air bleed (emulsion tube / air corrector)
// takes that richening away ("compensation"). The other circuits:
//  - idle and progression (transfer) holes below / at the edge of the closed plate, fed by the manifold vacuum - they
//    carry the engine at idle and fade out as the plate opens and the vacuum falls
//  - power valve / power piston: opens below a manifold vacuum and adds fuel to the main circuit (full load)
//  - accelerator pump: a squirt when the throttle opens (Intake)
// and the types: all barrels together, staged (progressive 2-barrel, 4-barrel with vacuum or mechanical
// secondaries), side-draft (one choke per cylinder), constant-velocity (a piston keeps the depression over the jet
// about constant, a tapered needle in the jet meters the fuel) and the motorcycle slide carburettor (the slide is the
// throttle; pilot, cutaway, needle and main jet each rule a part of its travel).
enum class CarbType : int32_t {
    FixedVenturi = 0,   // all barrels open together (one- / two- / four-barrel downdraft)
    Progressive2 = 1,   // two-barrel, secondary opened by linkage late in the travel (Weber DGV, Solex)
    VacuumSec4 = 2,     // four-barrel, secondaries opened by a diaphragm from the primary venturi signal (Holley)
    MechSec4 = 3,       // four-barrel, secondaries on a progressive linkage, a second pump ("double pumper")
    SideDraft = 4,      // twin-choke side-draft, one choke per cylinder (Weber DCOE, Dellorto DHLA)
    CV = 5,             // constant velocity / constant depression (SU, Stromberg CD, Keihin CV)
    Slide = 6,          // motorcycle slide carburettor (Mikuni VM, Amal, Keihin PWK)
    Count
};
const char* carbTypeName(int t);
const char* carbTypeNames();   // '\0'-separated, for combo boxes
const char* carbTypeShort(int t);   // a short label (flow map)
// staged types have primaries and secondaries (half the barrels each)
inline bool carbStaged(int t) { return t == (int)CarbType::Progressive2 || t == (int)CarbType::VacuumSec4 || t == (int)CarbType::MechSec4; }
inline bool carbHasNeedle(int t) { return t == (int)CarbType::CV || t == (int)CarbType::Slide; }
// a type's typical settings (barrel count, power valve, pump, secondaries, piston, needle); side-draft sets ITB
void applyCarbType(EngineParams& p, int type);

// what the carburettor does, for the UI / log
struct CarbTelemetry {
    double signalKPa = 0;     // depression at the (primary) main nozzle / needle jet
    double secondary = 0;     // secondary throttles 0..1 (staged)
    double piston = 0;        // CV piston / slide lift 0..1
    double powerValve = 0;    // power valve / piston open 0..1
    double ice = 0;           // throttle area lost to ice 0..1
    double idleShare = 0, mainShare = 0, pumpShare = 0;   // of the fuel metered (last step)
    double venturiC = 25;     // air temperature in the venturi (evaporation + expansion), C
    double surfaceC = 25;     // venturi / plate metal, C
    double percolationGs = 0; // fuel boiling out of the nozzle after shutdown (hot soak), g/s
};

// inputs of one metering step (one inlet: the plenum, or one choke of a side-draft / ITB layout)
struct CarbIn {
    double ma = 0;          // air through this inlet's venturi (kg/s): the signal
    double fresh = 0;       // ... of it fresh air (not the standoff puff drawn back, which carries its fuel)
    double pm = 101325;     // pressure below the throttle (Pa)
    double pa = 101325;     // pressure in front of the carburettor (Pa)
    double Ta = 298;        // air temperature in front of it (K)
    double rhoF = 745;      // fuel density (kg/m^3)
    double flowScale = 1;   // fuel temperature: jet mass flow scale
    double hvap = 350e3;    // fuel latent heat (J/kg)
    double aIdle = 0;       // this inlet's idle speed screw opening (m^2)
    double aBore = 1e-3;    // this inlet's throttle bore area, all its barrels (m^2)
    double aVenturi = 1e-3; // this inlet's venturi area, all its barrels (m^2)
    double rpm = 0;
};

class Carburetor {
public:
    void reset(const EngineParams& p, int inlets);
    // throttle position (0..1, after the cable lag) -> open area of the barrels as a share of all bore area
    // (staging, slide shape). Updates the secondaries' state (vacuum: from the last step's primary signal).
    double openFraction(const EngineParams& p, double thr, double dt);
    // the primary plate's open share (idle / progression holes sit at its edge)
    double primaryPlate() const { return plateP_; }
    // secondary throttle position 0..1 (staged; a double pumper's second pump squirts as it opens)
    double secondaryPos() const { return secPos_; }
    // CV: the gap under the piston (m^2 effective, for an inlet with this venturi area) - in series with the throttle:
    // a piston held down by its damper restricts the air (0: no restriction - other types)
    double bridgeArea(int k, double aVenturi) const;
    // fuel (kg/s) the circuits meter for this inlet's fresh air (choke, cranking richness, pump and supply: Intake)
    double meter(const EngineParams& p, int k, const CarbIn& in, double dt);
    // per step, once: power valve, icing, the averaged telemetry. accelLong: vehicle acceleration (m/s^2, +forward:
    // the fuel in the bowl moves back - the jets sit ahead of the bowl's centre). wallK: manifold / head temperature
    void stepShared(const EngineParams& p, double dt, double humidityPct, double accelLong, double wallK);
    // ice on the plate / venturi: the share of the throttle area it blocks
    double iceBlock() const { return tel.ice; }
    // engine stopped and hot (hot soak): fuel boiling in the bowl / main well pushed out of the nozzle (kg/s)
    double percolation(const EngineParams& p, double bowlC, double alcoholPct, double rpm) ;
    CarbTelemetry tel;

private:
    int type_ = 0;
    double plateP_ = 0, plateS_ = 0, secVac_ = 0;   // primary / secondary plate open share, vacuum secondaries' state
    double secPos_ = 0, lift_ = 0;                   // secondary throttle position; throttle / slide position
    double sigS_ = 0;                                // secondary venturi depression (vacuum secondaries' second port)
    double pv_ = 0;                                  // power valve 0..1
    std::vector<double> piston_;                     // CV piston lift per inlet
    std::vector<double> pistonDp_;                   // CV: the depression over the piston, averaged (its inertia)
    double iceKg_ = 0, surfK_ = 298;
    double accel_ = 0;
    // last step's numbers from inlet 0 (shared state: vacuum secondaries, power valve, icing)
    double sigP_ = 0, vac_ = 0, far_ = 0, maTot_ = 0, dpV_ = 0, Ta_ = 298, pa_ = 101325, hvap_ = 350e3;
    double fIdle_ = 0, fMain_ = 0, fAll_ = 0;
};

// Buck's equations: saturation vapour pressure of water (Pa) over liquid / ice at T (C)
double satVapourPa(double tC, bool overIce);

} // namespace es
