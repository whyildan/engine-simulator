// Fuel model and injector data (S1 / S2), as standalone ECUs have them:
//  - the intake charge picks up heat from the runner / port walls - a lot at idle, little at full load - and the ECU's
//    charge temperature estimate (IAT / ECT blend by air flow) follows the actual air at the ports;
//  - with the estimate the mixture holds when the ambient air is hotter than on the day the map was made;
//  - a big injector at idle works in its non-linear short-pulse range: without the short pulse adder it runs lean, with
//    the base map's adder (the injector's flow-bench data) on target;
//  - the injection timing table may mark the end of the pulse: the engine still gets one pulse per cycle;
//  - warm fuel is less dense: the fuel temperature correction adds what the injectors lose.
#include "sim/Engine.h"
#include "ecu/BaseMap.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
using namespace es;

static int failures = 0;
#define CHECK(c, ...) do { if (c) { std::printf("  ok:   "); std::printf(__VA_ARGS__); std::printf("\n"); } \
                           else { ++failures; std::printf("  FAIL: "); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

struct Pt { double lam, portC, plenumC, ecuC, effMs, adderMs; };

// held at this speed and throttle for 4 s, open loop; the mean of the last 1.5 s
static Pt hold(EngineParams p, double rpm, double throttle, const char* what) {
    p.cal.closedLoop = 0; p.cal.autoTune = 0; p.cal.ltftLearn = 0;
    p.ignition = 1;
    const double fs = 48000.0, dt = 1.0 / fs, w = rpm * 2.0 * kPi / 60.0;
    auto e = std::make_unique<Engine>(p, fs);
    e->setCrank(w, 0.0);
    Pt r{0, 0, 0, 0, 0, 0};
    int n = 0;
    for (double t = 0; t < 4.0; t += dt) {
        e->setCrank(w, e->theta());
        e->step(dt, throttle, 0.0);
        if (t > 2.5 && e->ecu.targetLambda > 0) {
            double l = 0;
            for (int c = 0; c < e->cylinders(); ++c) l += std::min(3.0, e->cyl(c).lambda);
            r.lam += l / e->cylinders() / e->ecu.targetLambda;
            r.portC += e->intake.portTemp() - 273.15; r.plenumC += e->intake.plenumTemp() - 273.15;
            r.ecuC += e->ecu.chargeTempK - 273.15; r.effMs += e->ecu.effMs; r.adderMs += e->ecu.shortPulseMs;
            ++n;
        }
    }
    if (n) { r.lam /= n; r.portC /= n; r.plenumC /= n; r.ecuC /= n; r.effMs /= n; r.adderMs /= n; }
    std::printf("    %-34s %5.0f rpm thr %.2f: lambda/target %.3f  plenum %.1f C  ports %.1f C  ECU charge %.1f C  pulse %.3f ms (adder %+.3f)\n",
                what, rpm, throttle, r.lam, r.plenumC, r.portC, r.ecuC, r.effMs, r.adderMs);
    return r;
}

int main() {
    const int I4 = 0;
    const EngineParams base = makeCalibratedPreset(I4);
    std::printf("[%s]\n", presetName(I4));

    // ---- charge heating and the ECU's estimate of it
    const Pt idle = hold(base, 850, 0.0, "idle");
    const Pt wot = hold(base, 6000, 1.0, "full load");
    const double riseIdle = idle.portC - idle.plenumC, riseWot = wot.portC - wot.plenumC;
    CHECK(riseIdle > 8.0 && riseWot < 0.5 * riseIdle, "the charge picks up wall heat at idle (%.1f K), far less at full load (%.1f K)", riseIdle, riseWot);
    CHECK(std::fabs(idle.ecuC - idle.portC) < 4.0 && std::fabs(wot.ecuC - wot.portC) < 4.0,
          "the ECU's charge temperature follows the air at the ports (idle %.1f vs %.1f C, full load %.1f vs %.1f C)",
          idle.ecuC, idle.portC, wot.ecuC, wot.portC);
    // (the base map is measured at a few rpm columns and interpolated between them: full load at 6000 sits between two)
    CHECK(std::fabs(idle.lam - 1.0) < 0.03, "on the base map the idle mixture is on target (%.3f)", idle.lam);

    // ---- a hotter day than the map was made on: the estimate keeps the mixture; IAT + a fixed offset drifts more
    {
        EngineParams hot = base; hot.ambientTemp_C = base.ambientTemp_C + 20.0f;
        EngineParams hotFixed = hot; hotFixed.cal.chargeTempMode = kChargeFixed;
        EngineParams fixed = base; fixed.cal.chargeTempMode = kChargeFixed;
        const Pt a = hold(hot, 850, 0.0, "idle, +20 C ambient (estimate)");
        const Pt b = hold(fixed, 850, 0.0, "idle (IAT + 15 K)");
        const Pt c = hold(hotFixed, 850, 0.0, "idle, +20 C ambient (IAT + 15 K)");
        const double shiftEst = std::fabs(a.lam / idle.lam - 1.0), shiftFixed = std::fabs(c.lam / b.lam - 1.0);
        CHECK(shiftEst < 0.012 && shiftEst < shiftFixed, "+20 C ambient moves the idle mixture %.1f %% with the estimate, %.1f %% with IAT + 15 K",
              100 * shiftEst, 100 * shiftFixed);
    }

    // ---- big injectors at idle: the short pulse range
    {
        EngineParams big = base;
        big.injector_ccmin = 2600; big.cal.injFlow = 2600;
        const Pt with = hold(big, 850, 0.0, "2600 cc/min injectors, adder");
        EngineParams none = big;
        for (int i = 0; i < none.cal.shortPulse.n; ++i) none.cal.shortPulse.v[i] = 0;
        const Pt without = hold(none, 850, 0.0, "2600 cc/min injectors, no adder");
        CHECK(with.effMs < 0.4, "the idle pulse is in the non-linear range (%.3f ms of spraying)", with.effMs);
        CHECK(without.lam > 1.06 && std::fabs(with.lam - 1.0) < 0.04,
              "without the short pulse adder the idle runs lean (lambda x %.3f), with it on target (x %.3f)", without.lam, with.lam);
    }

    // ---- injection timing marked at the end of the pulse: one pulse per cycle all the same
    {
        EngineParams endRef = base;
        endRef.cal.injTimingRef = kInjRefEnd;
        for (int r = 0; r < kTabMax; ++r) for (int k = 0; k < kTabMax; ++k) endRef.cal.injTiming.v[r][k] = 300;
        const Pt s = hold(base, 3500, 0.3, "part load, start of pulse");
        const Pt e = hold(endRef, 3500, 0.3, "part load, end of pulse at 300 deg");
        CHECK(std::fabs(e.lam / s.lam - 1.0) < 0.05, "timing by the end of the pulse fuels each cycle once (%.3f vs %.3f)", e.lam, s.lam);
    }

    // ---- fuel temperature: the base map's correction is what the density takes away
    {
        const Curve1D& f = base.cal.fuelTempFuel;
        const double at60 = curveLookup(f, 60.0), at20 = curveLookup(f, 20.0);
        CHECK(std::fabs(at20) < 0.05 && at60 > 1.5 && at60 < 2.5, "fuel temperature correction: %+.2f %% at 20 C, %+.2f %% at 60 C", at20, at60);
    }

    std::printf(failures ? "\n%d FAILED\n" : "\nALL PASSED\n", failures);
    return failures ? 1 : 0;
}
