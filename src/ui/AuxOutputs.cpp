// S4 UI: Engine Control > Aux outputs (radiator fan, fuel pump speed, A/C, water / methanol, intercooler spray, shift
// light) and Engine Control > Pit limiter.
#include "ui/App.h"
#include "ui/Widgets.h"
#include "sim/Auxiliary.h"
#include "imgui.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace es {
using namespace ui;

static void rowLabel(const char* k, const char* v) {
    ImGui::TextDisabled("%s", k);
    ImGui::SameLine(ImGui::GetFontSize() * 15.0f);
    ImGui::TextUnformatted(v);
}

static bool checkI(const char* label, int32_t* v) {
    bool b = *v != 0;
    if (!ImGui::Checkbox(label, &b)) return false;
    *v = b ? 1 : 0;
    return true;
}

void App::tabAux() {
    Calibration& c = p_.cal;
    const Calibration* ref = hasRef_ ? &refCal_ : nullptr;
    char b[256];
    ImGui::PushItemWidth(-260);

    // ---------------------------------------------------------------- electrical
    ImGui::SeparatorText("Electrical");
    std::snprintf(b, sizeof(b), "%.2f V   extra load %.0f W   alternator gives %.0f of %.0f W now   %.1f N m on the crank",
                  tel_.battery, tel_.elecExtraW, tel_.altW, tel_.altMaxW, tel_.altTorque);
    rowLabel("Battery / alternator", b);
    Help("Every electrical load is load on the engine: the alternator turns it into crank torque (power / (0.55 x crank\n"
         "speed)). At idle the alternator gives only about half its rating; beyond that the battery carries the rest and\n"
         "the voltage falls - injector dead times and coil dwell follow the voltage. Alternator size: Engine Setup > Parts.");

    // ---------------------------------------------------------------- radiator fan
    ImGui::SeparatorText("Radiator fan");
    std::snprintf(b, sizeof(b), "duty %.0f %%   %.0f W   coolant %.1f C   radiator %.1f kW", tel_.fanDuty * 100.0f, tel_.fanW, tel_.coolantC, tel_.radiatorKw);
    rowLabel("Fan", b);
    ImGui::Combo("Fan control", &c.fanMode, "Thermal switch on the radiator (not the ECU)\0ECU on / off\0ECU PWM over coolant\0");
    Help("Thermal switch: on at 98 C, off at 93 C, the ECU has no say. ECU on / off: a relay with the switch points below.\n"
         "PWM: the duty follows the curve - airflow grows with the duty, the electrical power with its cube (fan laws), so\n"
         "a fan at part speed holds the coolant steadier for a fraction of the power.");
    ImGui::BeginDisabled(c.fanMode == 0);
    if (c.fanMode == 1) {
        ImGui::SliderFloat("On above", &c.fanOnC, 70, 115, "%.0f C");
        ImGui::SliderFloat("Off below", &c.fanOffC, 65, 110, "%.0f C");
    }
    ImGui::SliderFloat("Minimum with the A/C running", &c.fanAcMin, 0, 100, "%.0f %%");
    ImGui::SliderFloat("Run-on after key off", &c.fanRunOn, 0, 300, "%.0f s");
    ImGui::SliderFloat("Idle valve added at full fan", &c.fanIdleUp, 0, 0.15f, "%.3f");
    Help("Idle-up for the fan's electrical load: the ECU opens the idle valve ahead of the dip instead of waiting for the\n"
         "idle controller to notice it.");
    ImGui::EndDisabled();
    ImGui::PopItemWidth();
    if (c.fanMode == 2) {
        ImGui::TextDisabled("Fan duty (%%) over coolant C");
        curveEd_[kCalFanDuty].drawCurve("fanduty", c.fanDuty, calCurveInfo(kCalFanDuty), tel_.coolantC, true, ref ? &ref->fanDuty : nullptr);
    }
    ImGui::PushItemWidth(-260);

    // ---------------------------------------------------------------- fuel pump
    if (p_.fuelSystem == FuelSystem::EFI) {
        ImGui::SeparatorText("Fuel pump speed");
        std::snprintf(b, sizeof(b), "duty %.0f %%   speed %.0f %%   %.0f W   %.2f bar across the injectors   fuel %.1f C", tel_.pumpDuty * 100.0f,
                      tel_.pumpSpeed * 100.0f, tel_.pumpW, tel_.fuelDeltaBar, tel_.fuelTempC);
        rowLabel("Pump", b);
        ImGui::Combo("Pump control", &c.pumpMode, "Relay (full speed)\0Duty over injector duty\0Closed loop on fuel pressure (electronic returnless)\0");
        Help("A turbine fuel pump slowed down gives less flow (~ speed) and much less pressure (~ speed squared): below about\n"
             "two thirds speed it cannot reach the regulator's pressure at all. Slower = less current and, with a return\n"
             "line, less fuel heated on its way round. Closed loop: no regulator - the ECU holds the pressure across the\n"
             "injectors with the pump speed (PI on the fuel pressure sensor), a small bleed keeps fuel moving.");
        ImGui::BeginDisabled(c.pumpMode == 0);
        ImGui::SliderFloat("Prime after key on", &c.pumpPrime, 0, 5, "%.1f s");
        ImGui::SliderFloat("Minimum duty", &c.pumpMinDuty, 0, 100, "%.0f %%");
        if (c.pumpMode == 2) {
            ImGui::SliderFloat("Target across the injectors", &c.pumpTargetBar, 1, 8, "%.2f bar");
            ImGui::SliderFloat("Kp", &c.pumpKp, 0, 50, "%.1f %%/bar");
            ImGui::SliderFloat("Ki", &c.pumpKi, 0, 200, "%.0f %%/bar s");
        }
        ImGui::EndDisabled();
        ImGui::PopItemWidth();
        if (c.pumpMode != 0) {
            ImGui::TextDisabled(c.pumpMode == 2 ? "Feed-forward duty (%%) over injector duty %%" : "Pump duty (%%) over injector duty %%");
            curveEd_[kCalPumpDuty].drawCurve("pumpduty", c.pumpDuty, calCurveInfo(kCalPumpDuty), tel_.injDuty * 100.0f, tel_.running, ref ? &ref->pumpDuty : nullptr);
        }
        ImGui::PushItemWidth(-260);
    }

    // ---------------------------------------------------------------- A/C
    ImGui::SeparatorText("A/C");
    if (!p_.acFitted) ImGui::TextDisabled("No A/C compressor fitted (Engine Setup > Parts).");
    else {
        checkI("A/C switch (A)", &p_.acSwitch);
        std::snprintf(b, sizeof(b), "%s   compressor %.2f kW, %.1f N m   condenser %.1f kW   idle-up %+.0f rpm",
                      tel_.acClutch ? "CLUTCH IN" : tel_.acRequest ? "requested (waiting / cut)" : "off", tel_.acKw, tel_.acTorque,
                      tel_.condenserKw, tel_.acIdleUp);
        rowLabel("A/C", b);
        Help("The compressor takes up to 14 N m at the crank - at idle that is a big share of what the engine makes. On the\n"
             "request the ECU raises the idle target and opens the idle valve a step first, then lets the clutch in after the\n"
             "delay. It cuts the compressor at full throttle (for a while after), at high revs, on a hot engine and when the\n"
             "revs sag towards a stall. Its condenser in front of the radiator heats the radiator's air.");
        ImGui::SliderFloat("Idle target added", &c.acIdleUp, 0, 400, "%.0f rpm");
        ImGui::SliderFloat("Idle valve step", &c.acIacStep, 0, 0.3f, "%.3f");
        ImGui::SliderFloat("Clutch delay", &c.acDelay, 0, 2, "%.2f s");
        ImGui::SliderFloat("Cut above throttle", &c.acCutTps, 30, 100, "%.0f %%");
        ImGui::SliderFloat("Stays cut for", &c.acCutTime, 0, 20, "%.1f s");
        ImGui::SliderFloat("Cut above", &c.acCutRpm, 2000, 12000, "%.0f rpm");
        ImGui::SliderFloat("Cut above coolant", &c.acCutEct, 90, 130, "%.0f C");
        ImGui::SliderFloat("Cut below (stall)", &c.acMinRpm, 300, 1000, "%.0f rpm");
    }

    // ---------------------------------------------------------------- water / methanol
    ImGui::SeparatorText("Water / methanol injection");
    if (!p_.wmiFitted) ImGui::TextDisabled("No water / methanol kit fitted (Engine Setup > Parts).");
    else {
        std::snprintf(b, sizeof(b), "duty %.0f %%   %.0f of %.0f cc/min (%.0f %%)   tank %.2f L   port charge -%.1f K", tel_.wmiDuty * 100.0f,
                      tel_.wmiCcMin, tel_.wmiExpectCcMin, tel_.wmiFlowPct, tel_.wmiLevelL, tel_.wmiCoolK);
        rowLabel("WMI", b);
        if (ImGui::SmallButton("Fill the tank")) p_.wmiRefill++;
        checkI("Water / methanol enabled", &c.wmiEnable);
        Help("A nozzle after the intercooler sprays water / methanol at the duty from the table. Half of the water and most\n"
             "of the methanol evaporate before the valve closes and cool the charge (denser, further from knock); the water\n"
             "vapour dilutes the charge like residual gas; the methanol is fuel (about 0.45 x its mass of petrol). The\n"
             "spark curve adds advance for the knock margin it buys, the fuel curve takes off the methanol's fuel. The flow\n"
             "sensor protection (Protection > Water / methanol flow low) acts when the tank runs dry or the nozzle clogs.");
        ImGui::SliderFloat("Min coolant temperature##wmi", &c.wmiMinEct, 0, 100, "%.0f C");
        ImGui::PopItemWidth();
        ImGui::TextDisabled("Duty (%%) over rpm x MAP");
        OpPoint op; op.x = tel_.rpm; op.y = tel_.ecuMap; op.valid = tel_.running;
        tabEd_[kCalWmi].draw("wmi", c.wmiMap, calTableInfo(kCalWmi), op, nullptr, ref ? &ref->wmiMap : nullptr, refName_.c_str());
        ImGui::TextDisabled("Spark added (deg) over duty %%");
        curveEd_[kCalWmiSpark].drawCurve("wmispark", c.wmiSpark, calCurveInfo(kCalWmiSpark), tel_.wmiDuty * 100.0f, tel_.running, ref ? &ref->wmiSpark : nullptr);
        ImGui::TextDisabled("Fuel trim (%%) over duty %%");
        curveEd_[kCalWmiFuel].drawCurve("wmifuel", c.wmiFuel, calCurveInfo(kCalWmiFuel), tel_.wmiDuty * 100.0f, tel_.running, ref ? &ref->wmiFuel : nullptr);
        ImGui::PushItemWidth(-260);
    }

    // ---------------------------------------------------------------- intercooler spray
    ImGui::SeparatorText("Intercooler spray");
    if (!p_.icSprayFitted) ImGui::TextDisabled("No intercooler spray fitted (Engine Setup > Parts).");
    else {
        std::snprintf(b, sizeof(b), "%s   tank %.2f L   core %.1f C   evaporation %.1f kW (wet bulb %.1f C)", tel_.spray ? "SPRAYING" : "off",
                      tel_.sprayLevelL, tel_.icCoreC, tel_.sprayKw, wetBulbC(p_.ambientTemp_C, p_.humidity_pct));
        rowLabel("Spray", b);
        if (ImGui::SmallButton("Fill the spray tank")) p_.icSprayRefill++;
        checkI("Spray button (K, hold)", &p_.icSprayButton);
        ImGui::Combo("Spray control", &c.icSprayMode, "Button only\0Automatic (hot charge under load)\0");
        Help("Water on the core evaporates and pulls it towards the wet-bulb temperature (dry, hot air: far below the air\n"
             "temperature) - mostly useful on a heat-soaked core. Automatic: above the IAT and throttle thresholds, a burst\n"
             "of at most the max time, then again only after the throttle has come back.");
        ImGui::BeginDisabled(c.icSprayMode == 0);
        ImGui::SliderFloat("Above IAT", &c.icSprayIat, 20, 90, "%.0f C");
        ImGui::SliderFloat("Above throttle##spray", &c.icSprayMinTps, 0, 100, "%.0f %%");
        ImGui::SliderFloat("Max burst", &c.icSprayMaxTime, 1, 60, "%.0f s");
        ImGui::EndDisabled();
    }

    // ---------------------------------------------------------------- shift light
    ImGui::SeparatorText("Shift light");
    checkI("Shift light enabled", &c.shiftLight);
    ImGui::SliderFloat("Stages over the last", &c.shiftRange, 200, 4000, "%.0f rpm");
    Help("Five lights come on one by one over this range below the shift point and all flash at it (Live Dashboard).\n"
         "Gear 0 is used without a gear sensor (dyno).");
    ImGui::PopItemWidth();
    ImGui::TextDisabled("Shift point (rpm) by gear");
    curveEd_[kCalShiftRpm].drawCurve("shiftrpm", c.shiftRpm, calCurveInfo(kCalShiftRpm), (float)tel_.gear, p_.vehicle != 0, ref ? &ref->shiftRpm : nullptr);
}

void App::tabPitLimiter() {
    Calibration& c = p_.cal;
    ImGui::PushItemWidth(-260);
    checkI("Pit lane limiter enabled", &c.pitLimiter);
    checkI("Pit limiter switch (P)", &p_.pitButton);
    char b[160];
    std::snprintf(b, sizeof(b), "%s   %.1f km/h", tel_.pitActive ? "HOLDING" : "off", tel_.speedKmh);
    rowLabel("Pit limiter", b);
    Help("With its switch on (armed only below the arming speed - it cannot slam on at race speed) the ECU cuts sparks (or\n"
         "fuel) as the car reaches the speed limit: from none at limit - band to all at limit + band, with retard while it\n"
         "holds and a throttle cap on drive-by-wire (less to cut: less heat and popping). Choose the gear so the limit is\n"
         "not near the rev limiter.");
    ImGui::SliderFloat("Speed limit", &c.pitSpeed, 20, 120, "%.0f km/h");
    ImGui::SliderFloat("Cut band (+-)", &c.pitBand, 0.5f, 10, "%.1f km/h");
    ImGui::SliderFloat("Arms only below", &c.pitArmMax, 20, 300, "%.0f km/h");
    ImGui::SliderFloat("Retard while holding", &c.pitRetard, 0, 30, "%.0f deg");
    ImGui::SliderFloat("DBW throttle cap", &c.pitThrottle, 10, 100, "%.0f %%");
    ImGui::Combo("Cut", &c.pitCutMode, "Spark cut\0Fuel cut\0");
    ImGui::PopItemWidth();
}

} // namespace es
