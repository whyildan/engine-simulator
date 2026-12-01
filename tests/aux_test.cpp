// Auxiliary outputs an ECU drives (package S4):
//  - radiator fan from the ECU: on / off and PWM; PWM holds the coolant steadier with less electrical power;
//  - the alternator: more load than it can give at idle -> the battery voltage sags;
//  - A/C at idle: the compressor pulls the revs down without idle-up, the idle-up holds them;
//  - fuel pump speed: duty table and closed loop on the pressure sensor (electronic returnless) - less pump power at idle;
//  - water / methanol: cools the port charge and takes knock away; a dry tank trips the flow protection;
//  - intercooler spray: a heat-soaked core cools towards the wet-bulb temperature;
//  - shift light stages, pit lane limiter holding the speed.
#include "sim/Engine.h"
#include "sim/Simulator.h"
#include "sim/Auxiliary.h"
#include "sim/Thermal.h"
#include "ecu/BaseMap.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <vector>
using namespace es;

static int failures = 0;
#define CHECK(c, ...) do { if (c) { std::printf("  ok:   "); std::printf(__VA_ARGS__); std::printf("\n"); } \
                           else { ++failures; std::printf("  FAIL: "); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

constexpr double kFs = 48000.0, kDt = 1.0 / kFs;

// engine held at rpm (motoring dyno); fn is called every ECU-ish millisecond
template <class F>
static void hold(Engine& e, double rpm, double pedal, double secs, F fn) {
    const double w = rpm * 2.0 * kPi / 60.0;
    e.setCrank(w, e.theta());
    int k = 0;
    for (double t = 0; t < secs; t += kDt) {
        e.setCrank(w, e.theta());
        e.step(kDt, pedal, 0.0);
        if (++k % 48 == 0) fn(t);
    }
}

static std::vector<float> buf(480 * 2);
static void run(Simulator& s, double sec) { for (double t = 0; t < sec; t += 0.01) s.render(buf.data(), 480); }

int main() {
    const EngineParams base = makeCalibratedPreset(0);   // I4 2.0

    std::printf("[radiator fan from the ECU] (coolant set to 97 C, 2500 rpm part throttle)\n");
    {
        double duty[3] = {}, w[3] = {}, alt[3] = {};
        for (int m = 0; m < 3; ++m) {
            EngineParams p = base; p.ignition = 1; p.cal.fanMode = m;
            auto e = std::make_unique<Engine>(p, kFs);
            e->thermal.coolantC = 97;
            hold(*e, 2500, 0.3, 1.5, [&](double) { e->thermal.coolantC = 97; });
            duty[m] = e->thermal.fanDuty; w[m] = e->aux.fanW; alt[m] = e->aux.altTorque;
            std::printf("    mode %d: duty %.2f, fan %.0f W, alternator torque for the extra load %.2f N m\n", m, duty[m], w[m], alt[m]);
        }
        CHECK(duty[0] < 0.01 && duty[1] > 0.99, "thermal switch off below 98 C; ECU on / off on above 96 C");
        CHECK(duty[2] > 0.5 && duty[2] < 0.95 && w[2] < 0.6 * w[1], "PWM runs it part speed with %.0f %% of the power", 100.0 * w[2] / std::max(1.0, w[1]));
        CHECK(alt[1] > alt[0] + 1.0, "the fan's load reaches the crank through the alternator");
    }

    std::printf("[fan: on / off against PWM] (thermal model alone, 35 C, standing, 1 h)\n");
    {
        EngineParams p = base; p.ambientTemp_C = 35;
        const double rated = ThermalModel::ratedFuelPowerW(p);
        double meanW[2] = {}, lo[2] = {1e9, 1e9}, hi[2] = {-1e9, -1e9};
        for (int m = 0; m < 2; ++m) {
            ThermalModel tm; tm.init(p);
            ThermalInputs ti;
            ti.fuelPowerW = ti.releasedPowerW = 0.15 * rated; ti.frictionPowerW = 3000; ti.rpm = 2500; ti.ambientC = 35;
            bool latch = false; int n = 0;
            for (double t = 0; t < 3600; t += 0.05) {
                if (m == 0) { if (tm.coolantC > p.cal.fanOnC) latch = true; else if (tm.coolantC < p.cal.fanOffC) latch = false; ti.fanCmd = latch ? 1.0 : 0.0; }
                else ti.fanCmd = curveLookup(p.cal.fanDuty, tm.coolantC) * 0.01;
                tm.step(0.05, ti, p);
                if (t > 1800) {
                    meanW[m] += fanRatedW(p) * std::pow(tm.fanDuty, 3); ++n;
                    lo[m] = std::min(lo[m], tm.coolantC); hi[m] = std::max(hi[m], tm.coolantC);
                }
            }
            meanW[m] /= std::max(1, n);
        }
        std::printf("    on / off: coolant %.1f..%.1f C, fan %.0f W mean; PWM: %.1f..%.1f C, %.0f W\n", lo[0], hi[0], meanW[0], lo[1], hi[1], meanW[1]);
        CHECK(hi[1] - lo[1] < hi[0] - lo[0] && meanW[1] < meanW[0], "PWM holds the coolant steadier with less power");
    }

    std::printf("[alternator at idle]\n");
    {
        double v[2] = {}, demand[2] = {}, supply[2] = {};
        for (int k = 0; k < 2; ++k) {
            EngineParams p = base; p.ignition = 1; p.starter = 1;
            p.altAmps = k == 0 ? 120 : 40; p.cal.fanMode = 1; p.cal.fanOnC = 0; p.cal.fanOffC = -10;   // fan always on
            p.fanW = 300; p.acFitted = 1; p.acSwitch = 1;
            Simulator sim(p); Telemetry t;
            run(sim, 1.5); p.starter = 0; sim.setParams(p); run(sim, 6.0);
            sim.getTelemetry(t);
            v[k] = t.battery; demand[k] = t.elecExtraW; supply[k] = t.altMaxW;
            std::printf("    %3.0f A alternator: idle %.0f rpm, extra load %.0f W, alternator can give %.0f W, battery %.2f V\n",
                        p.altAmps, t.rpm, t.elecExtraW, t.altMaxW, t.battery);
        }
        CHECK(v[0] > 13.8 && v[1] < 13.0, "a small alternator cannot carry fan + A/C at idle: the voltage sags");
    }

    std::printf("[A/C at idle]\n");
    {
        double minR[2] = {}, meanR[2] = {}, kw = 0, target = 0;
        for (int k = 0; k < 2; ++k) {
            EngineParams p = base; p.ignition = 1; p.starter = 1; p.acFitted = 1;
            if (k == 0) { p.cal.acIdleUp = 0; p.cal.acIacStep = 0; }
            Simulator sim(p); Telemetry t;
            run(sim, 1.5); p.starter = 0; sim.setParams(p); run(sim, 5.0);
            sim.getTelemetry(t); target = t.idleTarget;
            p.acSwitch = 1; sim.setParams(p);
            double mn = 1e9, sum = 0; int n = 0;
            for (double tt = 0; tt < 6.0; tt += 0.05) {
                run(sim, 0.05); sim.getTelemetry(t);
                mn = std::min(mn, (double)t.rpm);
                if (tt > 3.0) { sum += t.rpm; ++n; kw = t.acKw; }
            }
            minR[k] = mn; meanR[k] = sum / n;
            std::printf("    %s: dip to %.0f rpm, settles at %.0f rpm (target %.0f), compressor %.2f kW\n",
                        k == 0 ? "no idle-up" : "idle-up   ", mn, meanR[k], target, kw);
        }
        CHECK(kw > 1.0 && kw < 2.5, "the compressor takes %.1f kW at idle (torque-limited)", kw);
        CHECK(minR[1] > minR[0] + 30 && meanR[1] > meanR[0] + 50, "idle-up keeps the revs up under the compressor's load");
    }

    std::printf("[fuel pump speed] (pressure across the injectors, pump power)\n");
    {
        double w[3][2] = {}, d[3][2] = {}, duty[3][2] = {};
        for (int m = 0; m < 3; ++m)
            for (int k = 0; k < 2; ++k) {
                EngineParams p = base; p.ignition = 1; p.cal.pumpMode = m;
                auto e = std::make_unique<Engine>(p, kFs);
                hold(*e, k == 0 ? 900 : 6000, k == 0 ? 0.0 : 1.0, 3.0, [](double) {});
                w[m][k] = e->aux.pumpW; d[m][k] = e->rail.deltaBar((e->intake.map() - 101325.0) / 1e5); duty[m][k] = e->ecu.cmd.pumpDuty;
            }
        for (int m = 0; m < 3; ++m)
            std::printf("    mode %d: idle %.2f bar, duty %.2f, %.0f W | 6000 rpm WOT %.2f bar, duty %.2f, %.0f W\n", m, d[m][0], duty[m][0], w[m][0], d[m][1], duty[m][1], w[m][1]);
        const double tgt = base.cal.pumpTargetBar;
        CHECK(w[1][0] < 0.6 * w[0][0], "the duty table slows the pump at idle (%.0f vs %.0f W)", w[1][0], w[0][0]);
        CHECK(std::fabs(d[2][0] - tgt) < 0.15 && std::fabs(d[2][1] - tgt) < 0.15, "closed loop holds %.1f bar across the injectors at idle and at full load", tgt);
        CHECK(w[2][0] < 0.6 * w[0][0], "closed loop at idle: %.0f %% of the relay's pump power", 100.0 * w[2][0] / w[0][0]);
    }

    std::printf("[water / methanol] (turbo I4, 3500 rpm full throttle, 6 deg too much advance, no knock control)\n");
    {
        EngineParams tb = makeCalibratedPreset(16);
        tb.ignition = 1; tb.cal.knockControl = 0; tb.wmiFitted = 1;
        for (auto& row : tb.cal.ignition.v) for (float& v : row) v += 6;
        for (int i = 0; i < tb.cal.wmiSpark.n; ++i) tb.cal.wmiSpark.v[i] = 0;   // (the physics alone)
        double ki[2] = {}, cool[2] = {}, cc = 0, tq[2] = {};
        for (int k = 0; k < 2; ++k) {
            EngineParams p = tb; p.cal.wmiEnable = k;
            auto e = std::make_unique<Engine>(p, kFs);
            double kmax = 0, tsum = 0; int n = 0;
            hold(*e, 3500, 1.0, 6.0, [&](double t) {
                if (t > 4.0) { kmax = std::max(kmax, e->knockMax); tsum += e->netTorque(); ++n; }
            });
            ki[k] = kmax; cool[k] = e->aux.wmiCoolK; tq[k] = tsum / std::max(1, n);
            if (k) cc = e->aux.wmiCcMin;
            std::printf("    WMI %s: knock index %.2f, port charge cooled %.1f K, torque %.0f N m%s\n", k ? "on " : "off", kmax, cool[k], tq[k],
                        k ? "" : "");
        }
        std::printf("    nozzle %.0f cc/min, flowing %.0f cc/min against the boost\n", wmiNozzleCcMin(tb), cc);
        CHECK(cool[1] > 5.0 && ki[1] < 0.9 * ki[0], "water / methanol cools the charge and takes knock away");
        // dry tank -> flow protection
        EngineParams p = tb; p.cal.wmiEnable = 1; p.wmiTankL = 0.008f;
        auto e = std::make_unique<Engine>(p, kFs);
        hold(*e, 3500, 1.0, 5.0, [](double) {});
        std::printf("    tank 0.008 L: level %.3f L, flow %.0f %% of expected, protection state %d\n", e->aux.wmiLevelL, e->aux.wmiFlowPct, e->ecu.protState[kProtWmi]);
        CHECK(e->ecu.protState[kProtWmi] == 2, "a dry tank trips the flow protection (%s)", protActionName(p.cal.prot[kProtWmi].action));
    }

    std::printf("[intercooler spray] (turbo I4, 3000 rpm full throttle, no cooling air - heat soak; 30 C, 40 %% RH)\n");
    {
        double core[2] = {}, iat[2] = {};
        for (int k = 0; k < 2; ++k) {
            EngineParams p = makeCalibratedPreset(16);
            p.ignition = 1; p.coolingFan_kmh = 0; p.ambientTemp_C = 30; p.humidity_pct = 40; p.icSprayFitted = k;
            auto e = std::make_unique<Engine>(p, kFs);
            hold(*e, 3000, 1.0, 10.0, [](double) {});
            if (k) { p.icSprayButton = 1; e->apply(p); }
            hold(*e, 3000, 1.0, 20.0, [](double) {});
            core[k] = e->boost.icCoreT - 273.15; iat[k] = e->intake.inlet(0).T - 273.15;
            std::printf("    spray %s: core %.1f C, charge %.1f C (wet bulb %.1f C), spray tank %.2f L\n", k ? "on " : "off", core[k], iat[k],
                        wetBulbC(30, 40), e->aux.sprayLevelL);
        }
        CHECK(core[1] < core[0] - 5.0 && iat[1] < iat[0] - 3.0, "the spray cools the heat-soaked core and the charge");
    }

    std::printf("[shift light] (shift point %.0f rpm, range %.0f)\n", base.revLimit - 300.0, base.cal.shiftRange);
    {
        const double sp = base.revLimit - 300.0;
        const double rp[4] = {sp - 1700, sp - 700, sp - 100, sp + 50};
        int st[4] = {}; bool fl[4] = {};
        for (int k = 0; k < 4; ++k) {
            EngineParams p = base; p.ignition = 1;
            auto e = std::make_unique<Engine>(p, kFs);
            hold(*e, rp[k], 0.5, 0.3, [](double) {});
            st[k] = e->ecu.shiftStage; fl[k] = e->ecu.shiftFlash;
            std::printf("    %.0f rpm: stage %d%s\n", rp[k], st[k], fl[k] ? " FLASH" : "");
        }
        CHECK(st[0] == 0 && st[1] == 3 && st[2] == 5 && !fl[2] && fl[3], "the lights come on in stages and flash at the shift point");
    }

    std::printf("[pit lane limiter] (car, 2nd gear, full throttle, limit 60 km/h)\n");
    {
        EngineParams p = base;
        p.vehicle = 1; p.transMode = TransMode::ManualAutoClutch; p.ignition = 1; p.starter = 1;
        p.cal.pitLimiter = 1; p.pitButton = 1;
        Simulator sim(p); Telemetry t;
        run(sim, 1.5); p.starter = 0; sim.setParams(p); run(sim, 2.0);
        p.gear = 2; sim.setParams(p); run(sim, 0.3);
        p.throttle = 1.0f; sim.setParams(p);
        double lo = 1e9, hi = 0;
        for (double tt = 0; tt < 20; tt += 0.05) {
            run(sim, 0.05); sim.getTelemetry(t);
            if (tt > 12) { lo = std::min(lo, (double)t.speedKmh); hi = std::max(hi, (double)t.speedKmh); }
        }
        std::printf("    held %.1f..%.1f km/h at %.0f rpm (active %d)\n", lo, hi, t.rpm, (int)t.pitActive);
        CHECK(t.pitActive && lo > 57.0 && hi < 63.0, "the pit limiter holds the speed at the limit");
        p.pitButton = 0; sim.setParams(p); run(sim, 3.0); sim.getTelemetry(t);
        std::printf("    switch off: %.1f km/h after 3 s\n", t.speedKmh);
        CHECK(!t.pitActive && t.speedKmh > 70.0, "released, the car pulls away");
    }

    std::printf(failures ? "\n%d check(s) FAILED\n" : "\nall checks passed\n", failures);
    return failures ? 1 : 0;
}
