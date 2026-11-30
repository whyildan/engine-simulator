// Carburettor types and circuits (package E1):
//  - the elementary carburettor's physics: no main flow below the float head, richer at high flow without a main-well
//    air bleed, flat with it; richer in thin air (altitude: fuel / air ~ 1 / sqrt(air density));
//  - the power valve enriches once the manifold vacuum falls below its rating;
//  - staging: a progressive 2-barrel's secondary opens late in the pedal travel; vacuum secondaries stay shut at low
//    speed and open with the air flow; mechanical secondaries open with the pedal and weaken the primary signal;
//  - CV: the depression over the jet stays about constant over speed and load; its damper holds the piston on a snap;
//  - slide: pilot, needle and main jet each rule their part of the travel, a bigger cutaway leans 1/8-1/4;
//  - icing in cold humid air at part throttle closes the throttle (carb heat prevents it), none in warm dry air;
//  - hot soak percolation; fuel slosh under acceleration leans the main circuit.
#include "sim/Engine.h"
#include "sim/Carburetor.h"
#include "ecu/BaseMap.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
using namespace es;

static int failures = 0;
#define CHECK(c, ...) do { if (c) { std::printf("  ok:   "); std::printf(__VA_ARGS__); std::printf("\n"); } \
                           else { ++failures; std::printf("  FAIL: "); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

struct Res { double lam, torque, sig, sec, idle, ice, piston, air; };

// held at this speed on the motoring dyno: throttle steps, then the mean over the last `avg` seconds
static Res hold(const EngineParams& p0, double rpm, double throttle, double secs = 4.0, double avg = 1.5) {
    EngineParams p = p0;
    p.ignition = 1;
    const double fs = 48000.0, dt = 1.0 / fs, w = rpm * 2.0 * kPi / 60.0;
    auto e = std::make_unique<Engine>(p, fs);
    e->setCrank(w, 0.0);
    Res r{0, 0, 0, 0, 0, 0, 0, 0};
    int n = 0;
    for (double t = 0; t < secs; t += dt) {
        e->setCrank(w, e->theta());
        e->step(dt, throttle, 0.0);
        if (t > secs - avg) {
            double l = 0;
            for (int c = 0; c < e->cylinders(); ++c) l += std::min(3.0, e->cyl(c).lambda);
            const CarbTelemetry& ct = e->intake.carbTel();
            r.lam += l / e->cylinders(); r.torque += e->netTorque(); r.sig += ct.signalKPa; r.sec += ct.secondary;
            r.idle += ct.idleShare; r.ice += ct.ice; r.piston += ct.piston; r.air += e->intake.airFlow();
            ++n;
        }
    }
    r.lam /= n; r.torque /= n; r.sig /= n; r.sec /= n; r.idle /= n; r.ice /= n; r.piston /= n; r.air /= n;
    return r;
}

// one carburettor metering a steady flow (unit level): fuel / air of the main circuit
static double carbFar(const EngineParams& p, double ma, double accel = 0.0) {
    Carburetor c;
    c.reset(p, 1);
    CarbIn in;
    in.ma = in.fresh = ma; in.pm = 95000; in.pa = 101325; in.Ta = 298.15;
    in.aBore = std::max(1, (int)p.carbBarrels) * kPi * 0.25 * 0.043 * 0.043;
    in.aVenturi = std::max(1, (int)p.carbBarrels) * kPi * 0.25 * 0.032 * 0.032;
    double f = 0;
    for (int i = 0; i < 400; ++i) {
        c.openFraction(p, 1.0, 1e-3);
        f = c.meter(p, 0, in, 1e-3);
        c.stepShared(p, 1e-3, 50, accel, 360);
    }
    return f / ma;
}

int main() {
    std::printf("[elementary carburettor] (unit: one barrel, 32 mm venturi)\n");
    {
        EngineParams p = makePreset(4);
        applyCarbType(p, (int)CarbType::FixedVenturi);
        p.carbBarrels = 1; p.powerValve_kPa = 0; p.powerEnrich = 0;
        const double f0 = carbFar(p, 0.003), f1 = carbFar(p, 0.015), f2 = carbFar(p, 0.05), f3 = carbFar(p, 0.11);
        std::printf("    compensated: F/A at 3 / 15 / 50 / 110 g/s = %.4f %.4f %.4f %.4f\n", f0, f1, f2, f3);
        CHECK(f0 < 0.85 * f1, "low flow leans: the signal barely lifts the fuel over the float head (%.4f vs %.4f)", f0, f1);
        CHECK(std::fabs(f3 / f2 - 1.0) < 0.02, "with the main-well air bleed the mixture holds at high flow (%.3f)", f3 / f2);
        p.airBleed = 0;
        const double e2 = carbFar(p, 0.05), e3 = carbFar(p, 0.11);
        CHECK(e3 / e2 - f3 / f2 > 0.015, "without the bleed the expanding throat gas richens it at high flow (%.3f vs %.3f)", e3 / e2, f3 / f2);
        p.airBleed = 1;
        const double s0 = carbFar(p, 0.01, 0.0), s1 = carbFar(p, 0.01, 9.81);
        CHECK(s1 < 0.97 * s0, "1 g of acceleration moves the fuel off the jets: leaner at low flow (%.3f)", s1 / s0);
        Carburetor c; c.reset(p, 1);
        const double hot = c.percolation(p, 75.0, 0.0, 0.0), run = c.percolation(p, 75.0, 0.0, 2000.0), cool = c.percolation(p, 45.0, 0.0, 0.0);
        CHECK(hot > 0 && run == 0 && cool == 0, "hot soak percolation: %.2f mL/min at 75 C stopped, none running or at 45 C", hot / 0.745 * 6e4);
    }

    std::printf("[altitude] V8 four-barrel, 3400 rpm full throttle\n");
    {
        EngineParams p = makePreset(4);
        const Res sea = hold(p, 3400, 1.0);
        p.baro_kPa = 79.5f;   // ~2000 m
        const Res high = hold(p, 3400, 1.0);
        const double want = std::sqrt(79.5 / 101.325);   // lambda ~ sqrt(density ratio)
        std::printf("    lambda sea level %.3f, 2000 m %.3f (ratio %.3f, sqrt of the density ratio %.3f)\n", sea.lam, high.lam, high.lam / sea.lam, want);
        CHECK(std::fabs(high.lam / sea.lam - want) < 0.04, "thin air: the fixed jets run richer as 1 / sqrt(density)");
    }

    std::printf("[power valve] V8, 3400 rpm\n");
    {
        EngineParams p = makePreset(4);
        const Res part = hold(p, 3400, 0.2), wot = hold(p, 3400, 1.0);
        EngineParams q = p; q.powerValve_kPa = 0;
        const Res wotNo = hold(q, 3400, 1.0);
        std::printf("    lambda part throttle %.3f, full %.3f, full without the power valve %.3f\n", part.lam, wot.lam, wotNo.lam);
        CHECK(wotNo.lam / wot.lam > 1.10 && wotNo.lam / wot.lam < 1.20, "the 6.5 inHg valve adds ~15 %% at full load (%.3f)", wotNo.lam / wot.lam);
        CHECK(part.lam > 0.93 && part.lam < 1.07, "cruise on the lean main jet with the valve shut (lambda %.3f)", part.lam);
    }

    std::printf("[staging]\n");
    {
        EngineParams p = makePreset(4);   // vacuum secondaries
        const Res low = hold(p, 1500, 1.0), high = hold(p, 5200, 1.0);
        std::printf("    vacuum secondaries at full throttle: 1500 rpm %.2f, 5200 rpm %.2f open\n", low.sec, high.sec);
        CHECK(low.sec < 0.05 && high.sec > 0.3, "vacuum secondaries stay shut at low speed and open with the air flow");
        EngineParams m = p; applyCarbType(m, (int)CarbType::MechSec4);
        const Res ml = hold(m, 1500, 1.0);
        std::printf("    mechanical secondaries at 1500 rpm: %.2f open, primary venturi signal %.2f kPa (vacuum: %.2f)\n", ml.sec, ml.sig, low.sig);
        CHECK(ml.sec > 0.95 && ml.sig < 0.6 * low.sig, "mechanical secondaries open with the pedal and weaken the primary signal (bog)");
        EngineParams g = p; applyCarbType(g, (int)CarbType::Progressive2);
        const Res half = hold(g, 3000, 0.5), full = hold(g, 3000, 1.0);
        std::printf("    progressive 2-barrel: secondary %.2f at half pedal, %.2f at full; lambda %.3f / %.3f\n", half.sec, full.sec, half.lam, full.lam);
        CHECK(half.sec < 0.01 && full.sec > 0.99, "progressive linkage: the secondary only in the last third");
    }

    std::printf("[constant velocity] V-twin, 40 mm CV\n");
    {
        EngineParams p = makePreset(9);
        double lo = 1e9, hi = 0;
        for (double rpm : {2000.0, 3500.0}) for (double th : {0.1, 0.25}) {
            const Res r = hold(p, rpm, th);
            lo = std::min(lo, r.sig); hi = std::max(hi, r.sig);
        }
        std::printf("    depression over the jet at part load: %.2f-%.2f kPa (piston %.1f kPa)\n", lo, hi, p.cvDepression_kPa);
        CHECK(lo > 0.75 * p.cvDepression_kPa && hi < 1.5 * p.cvDepression_kPa, "the piston holds the depression about constant");
        // snap opening from part throttle: the damper holds the piston down - the gap under it restricts the air and
        // the depression over the jet climbs far above the piston's; the mixture is no leaner for it
        struct Snap { double minLam, maxLam, peakSig, pistonAt50ms; };
        auto snap = [&](float damper) {
            EngineParams q = p; q.cvDamper_s = damper; q.accelPump = 0;
            q.ignition = 1;
            const double fs = 48000.0, dt = 1.0 / fs, w = 3000.0 * 2.0 * kPi / 60.0;
            auto e = std::make_unique<Engine>(q, fs);
            e->setCrank(w, 0.0);
            Snap r{9, 0, 0, 0};
            for (double t = 0; t < 3.0; t += dt) {
                e->setCrank(w, e->theta());
                e->step(dt, t < 2.5 ? 0.12 : 1.0, 0.0);
                if (t > 2.5) {
                    double l = 0;
                    for (int c = 0; c < e->cylinders(); ++c) l += std::min(3.0, e->cyl(c).lambda);
                    r.minLam = std::min(r.minLam, l / e->cylinders()); r.maxLam = std::max(r.maxLam, l / e->cylinders());
                    r.peakSig = std::max(r.peakSig, e->intake.carbTel().signalKPa);
                    if (r.pistonAt50ms == 0 && t > 2.55) r.pistonAt50ms = e->intake.carbTel().piston;
                }
            }
            std::printf("    snap open, damper %.2f s: piston %.2f after 50 ms, peak jet depression %.1f kPa, lambda %.3f-%.3f\n",
                        damper, r.pistonAt50ms, r.peakSig, r.minLam, r.maxLam);
            return r;
        };
        const Snap damped = snap(0.15f), free = snap(0.0f);
        CHECK(damped.pistonAt50ms < 0.6 * free.pistonAt50ms && damped.peakSig > 1.3 * free.peakSig,
              "the oil damper holds the piston down and the depression over the jet climbs");
        CHECK(damped.maxLam <= free.maxLam + 0.005, "... the snap runs no leaner for it (%.3f vs %.3f)", damped.maxLam, free.maxLam);
    }

    std::printf("[slide] 500 cc single, flat slide\n");
    {
        EngineParams p = makePreset(10);
        const Res s1 = hold(p, 4000, 0.08), s2 = hold(p, 4000, 0.5), s3 = hold(p, 4000, 1.0);
        std::printf("    idle-circuit share: slide 0.08 %.2f, 0.5 %.2f, 1.0 %.2f; lambda %.3f %.3f %.3f\n", s1.idle, s2.idle, s3.idle, s1.lam, s2.lam, s3.lam);
        CHECK(s1.idle > 0.5 && s2.idle < 0.05 && s3.idle < 0.02, "pilot circuit at small openings, needle / main jet above");
        EngineParams lean = p, rich = p; lean.slideCutaway = 3.5f; rich.slideCutaway = 1.5f;
        const Res l = hold(lean, 4000, 0.17), r = hold(rich, 4000, 0.17);
        std::printf("    1/6 slide: cutaway 1.5 lambda %.3f, 3.5 lambda %.3f\n", r.lam, l.lam);
        CHECK(l.lam > r.lam * 1.05, "a bigger cutaway leans the 1/8-1/4 range");
        EngineParams m = p; m.mainJet = 1.1f;
        const Res mHalf = hold(m, 4000, 0.5), mFull = hold(m, 4000, 1.0);
        CHECK(std::fabs(mHalf.lam / s2.lam - 1.0) < 0.03 && mFull.lam / s3.lam < 0.95,
              "a bigger main jet changes full throttle (%.3f), not half (%.3f)", mFull.lam / s3.lam, mHalf.lam / s2.lam);
    }

    std::printf("[icing] 500 cc single, 3000 rpm, 12 %% slide, 60 s\n");
    {
        EngineParams p = makePreset(10);
        p.ambientTemp_C = 5; p.humidity_pct = 90;
        const Res cold = hold(p, 3000, 0.12, 60.0, 5.0);
        const Res start = hold(p, 3000, 0.12, 6.0, 2.0);
        EngineParams h = p; h.carbHeat = 1;
        const Res heated = hold(h, 3000, 0.12, 60.0, 5.0);
        EngineParams w = p; w.ambientTemp_C = 30; w.humidity_pct = 30;
        const Res warm = hold(w, 3000, 0.12, 60.0, 5.0);
        std::printf("    5 C / 90 %%: ice %.0f %% after 60 s, air %.1f -> %.1f g/s; carb heat: ice %.0f %%; 30 C / 30 %%: ice %.0f %%\n",
                    cold.ice * 100, start.air * 1e3, cold.air * 1e3, heated.ice * 100, warm.ice * 100);
        CHECK(cold.ice > 0.05 && cold.air < 0.97 * start.air, "cold humid air: ice grows and closes the throttle");
        CHECK(heated.ice < 0.01, "carb heat keeps it clear");
        CHECK(warm.ice < 0.01, "warm dry air: no ice");
    }

    std::printf("\n%s\n", failures ? "SOME CHECKS FAILED" : "all checks passed");
    return failures ? 1 : 0;
}
