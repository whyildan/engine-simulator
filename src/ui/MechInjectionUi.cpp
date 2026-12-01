// E2 UI: Engine Setup > Fuel system (mechanical injection hardware) and Engine Control > Mechanical injection (what
// the hardware and the ECU do: control pressure, plate, frequency valve, KE actuator current, Hilborn pressures, the
// Kugelfischer cam table).
#include "ui/App.h"
#include "ui/Widgets.h"
#include "sim/MechInjection.h"
#include "imgui.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace es {
using namespace ui;

// (the same small helpers as Panels.cpp's)
static bool SliderF(const char* label, float* v, float lo, float hi, const char* fmt, const char* help = nullptr) {
    bool ch = ImGui::SliderFloat(label, v, lo, hi, fmt);
    if (help) Help(help);
    return ch;
}
static bool Check(const char* label, int32_t* v) {
    bool b = *v != 0;
    bool ch = ImGui::Checkbox(label, &b);
    if (ch) *v = b ? 1 : 0;
    return ch;
}
static bool Combo(const char* label, int32_t* v, const char* items) {
    int t = (int)*v;
    bool ch = ImGui::Combo(label, &t, items);
    if (ch) *v = t;
    return ch;
}

static void rowLabelM(const char* k, const char* v) {
    ImGui::TextDisabled("%s", k);
    ImGui::SameLine(ImGui::GetFontSize() * 15.0f);
    ImGui::TextUnformatted(v);
}

// Engine Setup > Fuel system, fuelSystem Mechanical
void App::panelMechFuel() {
    int t = p_.mechType;
    Combo("Injection system", &t, mechTypeNames());
    if (t != p_.mechType) applyMechType(p_, t);
    Help("K-Jetronic (Bosch CIS, 1973-): a sensor plate in the air ahead of the throttle lifts the fuel distributor's\n"
         "plunger - the fuel follows the air it measures, sprayed continuously into the ports. A warm-up regulator lowers\n"
         "the control pressure when cold (richer), its diaphragm at full load. No ECU in the fuel.\n"
         "K-Jetronic Lambda: plus a frequency valve driven by a lambda module - closed loop around lambda 1.\n"
         "KE-Jetronic: the ECU sets the mixture with an electro-hydraulic actuator on the distributor (warm-up, acceleration,\n"
         "lambda control, deceleration cut, rev limit) and drives an idle air valve.\n"
         "Hilborn constant flow (racing): a pump at half crank speed pushes fuel through fixed nozzles and bypasses - the fuel\n"
         "per stroke is about constant, so the mixture follows the engine's VE curve. Tune it with the pill.\n"
         "Kugelfischer (BMW 2002tii, Lancia, Peugeot): an inline plunger pump, one element per cylinder, timed; a 3D cam\n"
         "(rpm x throttle) sets the delivery - edit it in Engine Control > Mechanical injection.");
    const int mt = p_.mechType;
    char b[256];
    if (mechIsCis(mt)) {
        SliderF("Mixture (CO) screw", &p_.mechMixture, 0.7f, 1.3f, "x%.2f", "The Allen screw on the plate lever: how far the plunger lifts for a plate lift.\n1.00 = the base setting (K: ~1.5 % CO; Lambda / KE: lambda 1 at the centre / base current).");
        if (mt != (int)MechType::KEJetronic) SliderF("Idle speed screw", &p_.idleScrew, 0, 12, "%.1f", "Air bypass around the throttle: sets the warm idle rpm. The auxiliary air device adds to it while cold.");
        else SliderF("Idle target", &p_.idleTargetRpm, 500, 1500, "%.0f rpm", "The KE ECU drives an idle air valve to it (Engine Control > Idle).");
        Check("Leaking accumulator / check valve (fault)", &p_.mechResidualLeak);
        Help("The accumulator holds the fuel pressure for minutes after shut-off (>= 2.6 bar after 10 min). Leaking, the pressure\n"
             "is gone in seconds and the fuel in the hot distributor and lines boils on a hot soak: a long, lean hot start.");
        if (mt != (int)MechType::KEJetronic)
            std::snprintf(b, sizeof(b), "system %.2f bar   control %.2f bar   plate %.0f %%   richness x%.2f", tel_.mechSystemBar, tel_.mechControlBar,
                          tel_.mechPlate * 100.0f, tel_.mechRichness);
        else
            std::snprintf(b, sizeof(b), "system %.2f bar   plate %.0f %%   actuator %.1f mA (x%.2f)", tel_.mechSystemBar, tel_.mechPlate * 100.0f, tel_.mechEhaMa, tel_.mechRichness);
        rowLabelM("Distributor", b);
        std::snprintf(b, sizeof(b), "cold start valve %s (%.1f s left)   aux air %.0f %%   vapour %.0f %%   fuel %.2f g/s", tel_.mechColdStart ? "SPRAYING" : "shut",
                      tel_.mechColdLeftS, tel_.mechAuxAir * 100.0f, tel_.mechVapour * 100.0f, tel_.mechFuelGs);
        rowLabelM("Starting", b);
        if (mt == (int)MechType::KLambda) {
            std::snprintf(b, sizeof(b), "frequency valve %.0f %%   %s", tel_.mechFreqDuty * 100.0f, tel_.closedLoop ? "closed loop" : "open loop (50 %)");
            rowLabelM("Lambda", b);
        }
    } else if (mt == (int)MechType::Hilborn) {
        SliderF("Pump size", &p_.mechPumpCc, 0, 30, p_.mechPumpCc > 0 ? "%.1f cc/rev" : "auto", "Displacement per pump revolution (the pump turns at half crank speed). 0 = sized ~35 %% over the\nengine's need at rated speed (Hilborn sizes them 25-50 %% over).");
        SliderF("Nozzle size", &p_.mechNozzle, 0, 40, p_.mechNozzle > 0 ? "#%.0f" : "auto", "Hilborn number (flow ~ number: #4 = 0.016 in, #12 = 0.028 in, #20 = 0.035 in). 0 = sized for ~50 psi at rated power.");
        SliderF("Main bypass pill", &p_.mechPill_in, 0, 0.25f, p_.mechPill_in > 0 ? "%.3f in" : "auto", "Returns fuel to the tank behind a check poppet: a BIGGER pill = LEANER at every rpm. 0 = jetted\nfor the full-load AFR at rated speed.");
        SliderF("High-speed lean-out", &p_.mechLeanOutRpm, 0, 12000, p_.mechLeanOutRpm > 0 ? "from %.0f rpm" : "none", "A spring poppet that opens above the pressure the system makes at this speed and bypasses more fuel\n(the engine wants less fuel per stroke where its VE falls off). Hilborn: usually around 6500 rpm.");
        SliderF("AFR full load (jetting target)", &p_.afrWot, 10, 15, "%.1f", "What the automatic pill / nozzle sizing aims at (gasoline AFR; alcohols scale by their stoichiometry).");
        SliderF("Idle speed screw", &p_.idleScrew, 0, 12, "%.1f");
        if (ImGui::SmallButton("Size it for the engine (auto)")) { p_.mechPumpCc = 0; p_.mechNozzle = 0; p_.mechPill_in = 0; }
        std::snprintf(b, sizeof(b), "pump %.1f cc/rev   nozzles #%.0f   pill %.3f in   lean-out at %.1f bar", tel_.mechPumpCc, tel_.mechNozzleNo, tel_.mechPillIn, tel_.mechLeanOutBar);
        rowLabelM("Sizes in use", b);
        std::snprintf(b, sizeof(b), "%.2f bar (%.0f psi)   pump %.1f l/h -> nozzles %.1f, bypass %.1f   lean-out %.0f %%", tel_.mechSystemBar, tel_.mechSystemBar * 14.504f,
                      tel_.mechPumpLh, tel_.mechNozzleLh, tel_.mechBypassLh, tel_.mechLeanOut * 100.0f);
        rowLabelM("Pump", b);
    } else {
        SliderF("Full-load stop", &p_.mechMixture, 0.7f, 1.3f, "x%.2f", "The pump's stroke adjustment: scales the whole cam's delivery.");
        SliderF("Injection angle", &p_.injectionAngle, 0, (float)cycleDeg(p_), "%.0f deg", "Where each element starts its delivery, from firing TDC (it lasts ~60 deg of crank).");
        SliderF("AFR cruise (cam target)", &p_.afrCruise, 11, 17, "%.1f");
        SliderF("AFR full load (cam target)", &p_.afrWot, 10, 15, "%.1f");
        SliderF("Idle speed screw", &p_.idleScrew, 0, 12, "%.1f");
        if (ImGui::SmallButton("Grind the cam for these targets")) { p_.cal.mechCam.locked = 0; mechCamFromVe(p_, p_.cal); }
        Help("Builds the cam table from the engine's measured air (the alpha-N VE map) for the cruise / full-load mixtures above -\n"
             "what the factory did on the dyno. Edit it cell by cell in Engine Control > Mechanical injection.");
        std::snprintf(b, sizeof(b), "%.1f mm3/stroke (cam %.1f at %.0f rpm)   warm-up element x%.2f   fuel %.2f g/s", tel_.mechDeliveryMm3, tel_.mechCamMm3,
                      tel_.mechGovRpm, tel_.mechRichness, tel_.mechFuelGs);
        rowLabelM("Pump", b);
        std::snprintf(b, sizeof(b), "cold start valve %s   aux air %.0f %%", tel_.mechColdStart ? "SPRAYING" : "shut", tel_.mechAuxAir * 100.0f);
        rowLabelM("Starting", b);
    }
}

// Engine Control > Mechanical injection
void App::tabMechInjection() {
    Calibration& c = p_.cal;
    const Calibration* ref = hasRef_ ? &refCal_ : nullptr;
    char b[256];
    if (p_.fuelSystem != FuelSystem::Mechanical) {
        ImGui::TextDisabled("No mechanical injection fitted (Engine Setup > Fuel system).");
        return;
    }
    const int mt = p_.mechType;
    ImGui::Text("%s", mechTypeName(mt));
    if (mt == (int)MechType::KJetronic || mt == (int)MechType::Hilborn) {
        ImGui::TextWrapped("The ECU has no part in the fuel here: it only fires the spark. Rev limit and protection cut the spark.");
    } else if (mt == (int)MechType::KLambda) {
        ImGui::TextWrapped("The lambda module drives the frequency valve: 50 %% open loop (cold, full load), the short-term trim moves it in\n"
                           "closed loop within 15..90 %% (Fuel Tuning > Closed loop sets the gain, limit and conditions).");
        std::snprintf(b, sizeof(b), "%.0f %%   STFT %+.1f %%   %s", tel_.mechFreqDuty * 100.0f, tel_.ecuStft, tel_.closedLoop ? "closed loop" : "open loop");
        rowLabelM("Frequency valve", b);
    } else if (mt == (int)MechType::KEJetronic) {
        ImGui::TextWrapped("The KE ECU wants a fuel factor over the plate's base mixture: the target lambda (map, cranking, after start, power\n"
                           "enrichment), warm-up and acceleration enrichment (Fuel Tuning curves), the closed-loop trim and an altitude\n"
                           "correction - and drives the actuator current for it: the slits' pressure drop 0.2 bar + 10 mbar per mA.\n"
                           "Fuel cuts (rev limit, protection, deceleration) drive it negative: the distributor closes.");
        std::snprintf(b, sizeof(b), "%.1f mA   target lambda %.3f   STFT %+.1f %%   %s", tel_.mechEhaMa, tel_.targetAfr / std::max(1.0f, tel_.fuelStoich),
                      tel_.ecuStft, tel_.closedLoop ? "closed loop" : "open loop");
        rowLabelM("Actuator", b);
        ImGui::PushItemWidth(-260);
        ImGui::SliderFloat("Decel cut resume above idle", &c.dfcoResumeAbove, 200, 3000, "%.0f rpm");
        ImGui::SliderFloat("Decel cut delay", &c.dfcoDelay, 0, 2, "%.2f s");
        ImGui::PopItemWidth();
    } else {
        ImGui::TextWrapped("The pump's 3D cam: plunger delivery per stroke over the governor's rpm x throttle. The warm-up element and the\n"
                           "aneroid scale it; the full-load stop (Engine Setup) scales all of it. The ECU only fires the spark.");
        if (ImGui::SmallButton("Grind from the VE map")) { c.mechCam.locked = 0; mechCamFromVe(p_, c); }
        ImGui::SameLine();
        ImGui::TextDisabled("(cam target AFRs: Engine Setup > Fuel system)");
        OpPoint op; op.x = tel_.mechGovRpm; op.y = tel_.snsValue[kSnsTPS]; op.valid = tel_.running;
        tabEd_[kCalMechCam].draw("mechcam", c.mechCam, calTableInfo(kCalMechCam), op, nullptr, ref ? &ref->mechCam : nullptr, refName_.c_str());
    }
}

} // namespace es
