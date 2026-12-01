// Mechanical petrol injection (package E2):
//  - K-Jetronic: the sensor plate meters the air - the mixture holds over the part load, richer at full load (the
//    warm-up regulator's diaphragm); a cold control pressure richens it and the heater takes that away in ~2 min;
//    thinner air richens it; the plate swings past its new lift on a snap opening; the cold start valve's time limit
//    from the thermo-time switch; the residual pressure holds for minutes after shut-off (a leaking accumulator loses
//    it and hot fuel boils in the distributor);
//  - K-Jetronic Lambda: the frequency valve pulls a mis-set mixture screw back to lambda 1;
//  - KE-Jetronic: the actuator current sits in its warm band in closed loop; a closed throttle at speed cuts the fuel
//    with a negative current;
//  - Hilborn: nozzle flow ~ rpm; a bigger pill leans it; the high-speed lean-out takes fuel away above its rpm;
//  - Kugelfischer: delivery from the cam ground on the measured air - the mixture where the engine wants it; the wax
//    element richens it cold;
//  - the four mechanical injection presets start (warm, and cold at 5 C), idle, rev and come back to idle.
#include "sim/Engine.h"
#include "sim/MechInjection.h"
#include "sim/Simulator.h"
#include "ecu/BaseMap.h"
#include <vector>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <functional>
#include <memory>
using namespace es;

static int failures = 0;
#define CHECK(c, ...) do { if (c) { std::printf("  ok:   "); std::printf(__VA_ARGS__); std::printf("\n"); } \
                           else { ++failures; std::printf("  FAIL: "); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

constexpr double kFs = 48000.0, kDt = 1.0 / kFs;

static double meanLambda(const Engine& e) {
    double l = 0;
    for (int c = 0; c < e.cylinders(); ++c) l += std::min(3.0, e.cyl(c).lambda);
    return l / e.cylinders();
}

struct Res { double lam = 0, fuelGs = 0, air = 0, torque = 0; };

// held at rpm on the motoring dyno at a throttle; the means over the last `avg` seconds; fn(e, t) each millisecond
static Res hold(Engine& e, double rpm, double thr, double secs, double avg, const std::function<void(Engine&, double)>& fn = nullptr) {
    const double w = rpm * 2.0 * kPi / 60.0;
    Res r; int n = 0, k = 0;
    for (double t = 0; t < secs; t += kDt) {
        e.setCrank(w, e.theta());
        e.step(kDt, thr, 0.0);
        if (++k % 48 == 0 && fn) fn(e, t);
        if (t > secs - avg) { r.lam += meanLambda(e); r.fuelGs += e.mech.tel.fuelGs; r.air += e.intake.airFlow(); r.torque += e.netTorque(); ++n; }
    }
    r.lam /= std::max(1, n); r.fuelGs /= std::max(1, n); r.air /= std::max(1, n); r.torque /= std::max(1, n);
    return r;
}

static EngineParams mechEngine(int preset, MechType t) {
    EngineParams p = makeCalibratedPreset(preset);
    applyMechType(p, (int)t);
    if (t == MechType::Kugelfischer) mechCamFromVe(p, p.cal);
    p.ignition = 1;
    return p;
}

int main(int argc, char** argv) {
    // a section filter for quick runs: mech_injection_test [k|unit|lambda|ke|hilborn|kugel]
    auto want = [&](const char* k) { return argc < 2 || std::strcmp(argv[1], k) == 0; };
    const EngineParams pk = mechEngine(0, MechType::KJetronic);
    if (want("k")) {
    std::printf("[K-Jetronic: mixture over the load] (I4 2.0, warm)\n");

        double lam[4] = {};
        const double thr[4] = {0.08, 0.14, 0.22, 1.0};
        for (int i = 0; i < 4; ++i) {
            auto e = std::make_unique<Engine>(pk, kFs);
            const Res r = hold(*e, 3000, thr[i], 3.0, 1.0);
            lam[i] = r.lam;
            std::printf("    3000 rpm throttle %.2f: lambda %.3f, plate %.2f, control %.2f bar, system %.2f bar\n", thr[i], r.lam,
                        e->mech.tel.plateLift, e->mech.tel.controlBar, e->mech.tel.systemBar);
        }
        const double lo = std::min({lam[0], lam[1], lam[2]}), hi = std::max({lam[0], lam[1], lam[2]});
        CHECK(hi / lo < 1.08, "part load holds within 8 %% (%.3f .. %.3f)", lo, hi);
        CHECK(lam[3] < 0.95 * lam[2], "full load richer: the diaphragm drops the control pressure (%.3f vs %.3f)", lam[3], lam[2]);
        CHECK(lam[1] > 0.88 && lam[1] < 1.05, "part load near the K-Jetronic's CO setting (lambda %.3f)", lam[1]);
    }

    if (want("k")) {
    std::printf("[K-Jetronic: warm-up regulator] (cold start at 20 C)\n");

        EngineParams p = pk; p.coldStart = 1; p.ambientTemp_C = 20;
        auto e = std::make_unique<Engine>(p, kFs);
        const Res r0 = hold(*e, 2000, 0.2, 2.0, 0.5);
        const double pc0 = e->mech.tel.controlBar;
        double pcT = 0;
        const Res r1 = hold(*e, 2000, 0.2, 150.0, 1.0, [&](Engine& en, double) { pcT = en.mech.tel.controlBar; });
        auto w = std::make_unique<Engine>(pk, kFs);
        const Res rw = hold(*w, 2000, 0.2, 3.0, 1.0);
        std::printf("    cold: control %.2f bar, lambda %.3f; after 2.5 min: %.2f bar, lambda %.3f; warm engine lambda %.3f\n", pc0, r0.lam, pcT, r1.lam, rw.lam);
        CHECK(pc0 < 1.8 && r0.lam < 0.8 * rw.lam, "cold control pressure %.2f bar richens it (lambda %.3f vs %.3f)", pc0, r0.lam, rw.lam);
        CHECK(pcT > 3.3 && std::fabs(r1.lam / rw.lam - 1.0) < 0.08, "the heater brings it to warm within 2.5 min (%.2f bar)", pcT);
    }

    if (want("k")) {
    std::printf("[K-Jetronic: altitude] (2000 m)\n");

        EngineParams p = pk; p.baro_kPa = (float)baroAtAltitude(2000);
        auto a = std::make_unique<Engine>(p, kFs), b = std::make_unique<Engine>(pk, kFs);
        const Res ra = hold(*a, 3000, 0.3, 3.0, 1.0), rb = hold(*b, 3000, 0.3, 3.0, 1.0);
        std::printf("    lambda %.3f at 2000 m, %.3f at sea level\n", ra.lam, rb.lam);
        CHECK(ra.lam < 0.97 * rb.lam, "thinner air lifts the plate further for the same mass: richer");
    }

    if (want("k")) {
    std::printf("[K-Jetronic: snap opening] (2500 rpm, 0.08 -> 0.6)\n");

        auto e = std::make_unique<Engine>(pk, kFs);
        hold(*e, 2500, 0.08, 2.0, 0.5);
        double maxLift = 0, minLam = 9;
        const Res r = hold(*e, 2500, 0.6, 1.5, 0.5, [&](Engine& en, double t) {
            if (t < 0.3) maxLift = std::max(maxLift, en.mech.tel.plateLift);
            if (t < 0.6) minLam = std::min(minLam, meanLambda(en)); });
        const double steady = e->mech.tel.plateLift;
        std::printf("    plate peak %.3f, steady %.3f; lambda min %.3f, steady %.3f\n", maxLift, steady, minLam, r.lam);
        CHECK(maxLift > 1.05 * steady, "the plate swings past its new lift (acceleration enrichment)");
    }

    if (want("unit")) {
    std::printf("[cold start valve + thermo-time switch] (unit, cranking)\n");

        for (double ect : {-20.0, 10.0, 40.0}) {
            MechInjection m;
            EngineParams p = pk;
            m.setup(p, 4, 0.5e-3);
            m.reset(p, ect);
            MechIn in; in.rpm = 200; in.ectC = ect; in.ignition = true; in.starter = true; in.airKgs = 0.003;
            double open = 0;
            for (double t = 0; t < 12.0; t += 0.01) { m.step(0.01, p, in); if (m.coldStartKgs() > 0) open += 0.01; }
            std::printf("    %+.0f C: open %.1f s\n", ect, open);
            if (ect < -10) CHECK(open > 6.5 && open < 8.0, "-20 C: about 7.5 s (Bosch)");
            if (ect > 35) CHECK(open == 0.0, "above 35 C it stays shut");
        }
    }

    if (want("unit")) {
    std::printf("[residual pressure / hot start vapour] (unit)\n");

        double bar[2] = {}, vap[2] = {};
        for (int leak = 0; leak < 2; ++leak) {
            MechInjection m;
            EngineParams p = pk; p.mechResidualLeak = leak;
            m.setup(p, 4, 0.5e-3);
            m.reset(p, 90);
            MechIn in; in.rpm = 900; in.ectC = 90; in.ignition = true; in.airKgs = 0.006; in.fuelTempC = 40;
            for (double t = 0; t < 5; t += 0.01) m.step(0.01, p, in);
            in.rpm = 0; in.ignition = false; in.airKgs = 0; in.fuelTempC = 78;   // hot soak
            for (double t = 0; t < 600; t += 0.05) m.step(0.05, p, in);
            bar[leak] = m.tel.systemBar; vap[leak] = m.tel.vapour;
        }
        std::printf("    after 10 min: %.2f bar (vapour %.2f); leaking: %.2f bar (vapour %.2f)\n", bar[0], vap[0], bar[1], vap[1]);
        CHECK(bar[0] >= 2.6, "the accumulator holds >= 2.6 bar after 10 min (spec)");
        CHECK(bar[1] < 0.5 && vap[1] > 0.5 && vap[0] < 0.05, "a leaking one loses it and the hot fuel boils");
    }

    if (want("lambda")) {
    std::printf("[K-Jetronic Lambda: frequency valve] (mixture screw off by 10 %%)\n");

        const EngineParams pl = mechEngine(0, MechType::KLambda);
        for (float screw : {0.9f, 1.1f}) {
            EngineParams p = pl; p.mechMixture = screw;
            auto e = std::make_unique<Engine>(p, kFs);
            const Res r = hold(*e, 2500, 0.2, 12.0, 2.0);
            std::printf("    screw %.2f: lambda %.3f, duty %.2f, closed loop %d\n", screw, r.lam, e->ecu.cmd.freqDuty, (int)e->ecu.closedLoop);
            CHECK(std::fabs(r.lam - 1.0) < 0.04 && e->ecu.closedLoop, "lambda pulled back to %.3f", r.lam);
            CHECK(screw < 1.0 ? e->ecu.cmd.freqDuty > 0.55 : e->ecu.cmd.freqDuty < 0.45, "duty %.2f moves the right way", e->ecu.cmd.freqDuty);
        }
    }

    if (want("ke")) {
    std::printf("[KE-Jetronic: actuator current]\n");

        const EngineParams pe = mechEngine(0, MechType::KEJetronic);
        auto e = std::make_unique<Engine>(pe, kFs);
        double ma = 0; int n = 0;
        const Res r = hold(*e, 2500, 0.2, 12.0, 2.0, [&](Engine& en, double t) { if (t > 10.0) { ma += en.ecu.cmd.ehaMa; ++n; } });
        ma /= std::max(1, n);
        std::printf("    2500 rpm part load: lambda %.3f, %.1f mA, closed loop %d\n", r.lam, ma, (int)e->ecu.closedLoop);
        CHECK(ma > 2.0 && ma < 18.0 && std::fabs(r.lam - 1.0) < 0.04, "closed loop holds lambda 1 in the warm band (%.1f mA)", ma);
        double cutMa = 9, fuel = 9;
        hold(*e, 3500, 0.0, 1.5, 0.5, [&](Engine& en, double t) { if (t > 1.0) { cutMa = std::min(cutMa, en.ecu.cmd.ehaMa); fuel = std::min(fuel, en.mech.tel.fuelGs); } });
        std::printf("    closed throttle at 3500 rpm: %.0f mA, fuel %.3f g/s\n", cutMa, fuel);
        CHECK(cutMa < -30 && fuel < 0.01, "deceleration cut: negative current closes the distributor");
    }

    if (want("hilborn")) {
    std::printf("[Hilborn constant flow] (I4 ITB race, wide open)\n");

        EngineParams ph = mechEngine(11, MechType::Hilborn);
        ph.mechLeanOutRpm = 6500;   // (Hilborn: "usually around 6500 rpm")
        auto at = [&](const EngineParams& p, double rpm) {
            auto e = std::make_unique<Engine>(p, kFs);
            const Res r = hold(*e, rpm, 1.0, 2.0, 0.8);
            std::printf("    %5.0f rpm: lambda %.3f, nozzles %.1f l/h, bypass %.1f l/h, %.2f bar, lean-out %.2f\n", rpm, r.lam, e->mech.tel.nozzleLh,
                        e->mech.tel.bypassLh, e->mech.tel.systemBar, e->mech.tel.leanOut);
            return std::make_pair(r, e->mech.tel);
        };
        const auto a = at(ph, 3000), b = at(ph, 6000);
        std::printf("    sized: pump %.1f cc/rev, nozzle #%.0f, pill %.3f in\n", a.second.pumpCc, a.second.nozzleNo, a.second.pillIn);
        const double ratio = b.second.nozzleLh / std::max(1e-6, a.second.nozzleLh);
        CHECK(ratio > 1.8 && ratio < 2.2, "nozzle flow ~ rpm (x%.2f for twice the speed)", ratio);
        CHECK(b.first.lam > 0.75 && b.first.lam < 1.0, "jetted rich for full power at 6000 (lambda %.3f)", b.first.lam);
        EngineParams big = ph; big.mechPill_in = (float)(a.second.pillIn + 0.01);
        const auto c = at(big, 6000);
        CHECK(c.first.lam > b.first.lam * 1.03, "a bigger pill leans it (%.3f vs %.3f)", c.first.lam, b.first.lam);
        if (ph.mechLeanOutRpm > 0) {
            const double hi = std::min(9000.0, ph.mechLeanOutRpm + 1200.0);
            EngineParams none = ph; none.mechLeanOutRpm = 0;
            const auto d = at(ph, hi), n0 = at(none, hi);
            CHECK(d.second.leanOut > 0.2 && d.first.lam > 1.03 * n0.first.lam, "the lean-out poppet leans it above %.0f rpm (%.3f vs %.3f without)",
                  (double)ph.mechLeanOutRpm, d.first.lam, n0.first.lam);
        }
    }

    if (want("kugel")) {
    std::printf("[Kugelfischer plunger pump] (I4 2.0, cam ground on the measured air)\n");

        const EngineParams pg = mechEngine(0, MechType::Kugelfischer);
        auto e = std::make_unique<Engine>(pg, kFs);
        const Res wot = hold(*e, 4000, 1.0, 3.0, 1.0);
        const double mm3 = e->mech.tel.deliveryMm3;
        auto f = std::make_unique<Engine>(pg, kFs);
        const Res part = hold(*f, 3000, 0.25, 3.0, 1.0);
        // the same engine on its EFI calibration in alpha-N (the map the cam was ground from), auto-tune and closed loop off:
        // the cam should fuel it as that map does (where the measured base map itself is off, both are)
        auto efiRef = [&](double rpm, double thr) {
            EngineParams q = makeCalibratedPreset(0); q.ignition = 1;
            q.cal.loadMode = LoadMode::AlphaN; q.cal.autoTune = 0; q.cal.closedLoop = 0; q.cal.ltftLearn = 0;
            auto x = std::make_unique<Engine>(q, kFs);
            return hold(*x, rpm, thr, 3.0, 1.0).lam;
        };
        const double refW = efiRef(4000, 1.0), refP = efiRef(3000, 0.25);
        std::printf("    WOT 4000: lambda %.3f (%.1f mm3/stroke; EFI on the same map %.3f); 3000 part: lambda %.3f (EFI %.3f)\n", wot.lam, mm3, refW, part.lam, refP);
        CHECK(std::fabs(wot.lam / refW - 1.0) < 0.07, "full load: the cam fuels as the map it was ground from (%.3f vs %.3f)", wot.lam, refW);
        // (part load: the EFI map targets a power enrichment from ~80 % load on - the cam its cruise mixture there)
        CHECK(std::fabs(part.lam - pg.afrCruise / 14.7) < 0.08, "part load at the cam's cruise mixture (%.3f vs %.3f)", part.lam, pg.afrCruise / 14.7);
        CHECK(wot.lam < 0.93 * part.lam, "rich at full throttle, the cruise mixture at part throttle");
        EngineParams pc = pg; pc.coldStart = 1; pc.ambientTemp_C = 0;
        auto g = std::make_unique<Engine>(pc, kFs);
        const Res cold = hold(*g, 3000, 0.25, 2.0, 0.5);
        std::printf("    cold (0 C): lambda %.3f, wax element x%.2f\n", cold.lam, g->mech.tel.richness);
        // (the colder, denser air takes part of it back: the pump has no air temperature correction)
        CHECK(cold.lam < 0.95 * part.lam, "the wax element richens it cold (%.3f vs %.3f warm)", cold.lam, part.lam);
    }

    if (want("start")) {
    std::printf("[the mechanical injection presets start, idle and come back from a blip]\n");
        // warm (88 C), and cold at 5 C except the methanol Hilborn (no cold enrichment or fast idle: warmed up first)
        struct Case { int preset; float coldC; };
        const Case cases[] = {{37, -1}, {38, -1}, {39, -1}, {40, -1}, {37, 5}, {38, 5}, {39, 5}};
        std::vector<float> buf(480 * 2);
        auto run = [&](Simulator& s, double sec) { for (double t = 0; t < sec; t += 0.01) s.render(buf.data(), 480); };
        for (const Case& c : cases) {
            EngineParams p = makeCalibratedPreset(c.preset);
            if (c.coldC > -1) { p.coldStart = 1; p.ambientTemp_C = c.coldC; }
            p.ignition = 1; p.starter = 1;
            Simulator sim(p);
            Telemetry t;
            double crank = 0, caught = 0;
            for (; crank < 6.0; crank += 0.01) {
                run(sim, 0.01); sim.getTelemetry(t);
                caught = t.running && t.rpm > starterReleaseRpm(p, t.snsValue[kSnsECT]) ? caught + 0.01 : 0.0;
                if (caught > 0.15) break;
            }
            p.starter = 0; sim.setParams(p);
            run(sim, 5.0); sim.getTelemetry(t);
            const double idle = t.rpm, idleAfr = t.afr;
            p.throttle = 1; sim.setParams(p); run(sim, 0.6); sim.getTelemetry(t);
            const double blip = t.rpm;
            p.throttle = 0; sim.setParams(p); run(sim, 4.0); sim.getTelemetry(t);
            std::printf("    %-46.46s %s: crank %.2f s, idle %4.0f rpm (AFR %.1f), blip %4.0f, back %4.0f rpm\n", p.name,
                        c.coldC > -1 ? " 5 C" : "warm", crank, idle, idleAfr, blip, t.rpm);
            CHECK(crank < 4.0 && idle > 550 && blip > 2500 && t.rpm > 550, "%s %s: starts, idles, revs and returns", p.name, c.coldC > -1 ? "cold" : "warm");
        }
    }

    if (argc > 2 && std::strcmp(argv[1], "probe") == 0) {   // diagnostics: mech_injection_test probe <preset> [rpm thr]
        EngineParams p = makeCalibratedPreset(std::atoi(argv[2])); p.ignition = 1;
        const double rpm = argc > 3 ? std::atof(argv[3]) : 900, thr = argc > 4 ? std::atof(argv[4]) : 0.0;
        auto e = std::make_unique<Engine>(p, kFs);
        hold(*e, rpm, thr, 3.0, 1.0, [&](Engine& en, double t) {
            if (std::fmod(t, 0.25) < 0.001) {
                const MechTelemetry& m = en.mech.tel;
                std::printf("  t %.2f lam %.3f air %.2f g/s fuel %.3f g/s plate %.3f sys %.2f pc %.2f rich %.2f mm3 %.1f psi %.1f map %.1f\n", t, meanLambda(en),
                            en.intake.airFlow() * 1e3, m.fuelGs, m.plateLift, m.systemBar, m.controlBar, m.richness, m.deliveryMm3, m.systemBar * 14.5, en.intake.map() * 1e-3);
            }
        });
    }
    std::printf(failures ? "\n%d FAILED\n" : "\nall passed\n", failures);
    return failures ? 1 : 0;
}
