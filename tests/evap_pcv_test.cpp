// Crankcase ventilation and EVAP purge (package S7):
//  - blow-by: a new engine's at rated power against DieselNet's yardstick (rated kW / 180 dm3/s), worn rings about
//    double it, well under 1 % of the intake flow;
//  - PCV: draws a share of the idle air out of the crankcase (slight crankcase vacuum); shut under boost - the
//    blow-by goes out the breather; a blocked breather pressurises the crankcase at full load;
//  - a cracked PCV hose is unmetered air: a MAF engine's short-term trim goes positive (a speed-density ECU sees it
//    in the MAP);
//  - purge only in closed loop; a loaded canister drives the trim negative; learning the vapour concentration
//    takes it back towards 0;
//  - refuelling loads the canister (AP-42 displacement loss); a cold engine puts fuel into its oil, fuel in hot oil
//    comes back through the PCV and the closed loop takes fuel out.
#include "sim/Engine.h"
#include "sim/Breathing.h"
#include "ecu/BaseMap.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
using namespace es;

static int failures = 0;
#define CHECK(c, ...) do { if (c) { std::printf("  ok:   "); std::printf(__VA_ARGS__); std::printf("\n"); } \
                           else { ++failures; std::printf("  FAIL: "); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

constexpr double kFs = 48000.0, kDt = 1.0 / kFs;

struct Avg { double tq = 0, bb = 0, bbGs = 0, pcv = 0, br = 0, cc = 0, air = 0, stft = 0, conc = 0, duty = 0, hc = 0, oilPct = 0, ev = 0; int n = 0;
    void add(Engine& e) {
        tq += e.netTorque(); bb += e.breath.blowbyLpm(); bbGs += e.breath.blowbyGs(); pcv += e.breath.pcvGs(); br += e.breath.breatherGs();
        cc += e.breath.crankcaseKPaG(); air += e.intake.airFlow() * 1e3; stft += e.ecu.stft; conc += e.ecu.purgeConc;
        duty += e.breath.purgeDutyNow(); hc += e.breath.purgeHcGs(); oilPct += e.breath.oilFuelPct(); ev += e.breath.oilFuelGs(); ++n;
    }
    void done() { const double k = 1.0 / std::max(1, n); tq *= k; bb *= k; bbGs *= k; pcv *= k; br *= k; cc *= k; air *= k; stft *= k; conc *= k; duty *= k; hc *= k; oilPct *= k; ev *= k; }
};

// held at a speed on the motoring dyno (rpm > 0), or left to idle on its own (rpm = 0); averaged over the last `avg` s
// (`later`: parameters applied after 3 s - a MAF engine started straight at idle with a full plenum reads no air flow
//  at first and stalls; it starts on speed density and changes over)
static Avg run(const EngineParams& p0, double rpm, double throttle, double secs, double avg, std::unique_ptr<Engine>* keep = nullptr,
               const EngineParams* later = nullptr) {
    EngineParams p = p0;
    p.ignition = 1;
    auto e = std::make_unique<Engine>(p, kFs);
    const double w0 = (rpm > 0 ? rpm : std::max(700.0f, p.idleTargetRpm)) * 2.0 * kPi / 60.0;
    e->setCrank(w0, 0.0);
    Avg a;
    bool switched = false;
    for (double t = 0; t < secs; t += kDt) {
        if (later && !switched && t >= 3.0) { EngineParams q = *later; q.ignition = 1; e->apply(q); switched = true; }
        if (rpm > 0) e->setCrank(w0, e->theta());
        e->step(kDt, throttle, 0.0);
        if (t > secs - avg) a.add(*e);
    }
    a.done();
    if (keep) *keep = std::move(e);
    return a;
}

int main() {
    // ---------------------------------------------------------------- blow-by
    std::printf("[blow-by] (I4 2.0 K20A-style, full throttle at 85 %% of the rev limit)\n");
    {
        EngineParams p = makePreset(0);
        const double rpm = 0.85 * p.revLimit;
        const Avg a = run(p, rpm, 1.0, 2.5, 1.0);
        const double kw = a.tq * rpm * 2.0 * kPi / 60.0 * 1e-3;
        const double yard = kw / 180.0 * 60.0;   // L/min
        std::printf("    %.0f kW: blow-by %.1f L/min (%.2f g/s), DieselNet new-engine maximum %.1f L/min, intake %.0f g/s\n", kw, a.bb, a.bbGs, yard, a.air);
        CHECK(a.bb > 0.5 * yard && a.bb < 1.5 * yard, "new engine near DieselNet's yardstick (%.2f of it)", a.bb / yard);
        CHECK(a.bbGs < 0.01 * a.air && a.bbGs > 0.002 * a.air, "well under 1 %% of the intake flow (%.2f %%)", 100.0 * a.bbGs / a.air);
        p.ringWear = 1.0f;
        const Avg w = run(p, rpm, 1.0, 2.5, 1.0);
        CHECK(w.bb > 1.7 * a.bb && w.bb < 2.4 * a.bb, "worn rings about double it (%.2fx)", w.bb / a.bb);
        CHECK(w.tq < a.tq, "and cost torque (%.1f vs %.1f Nm)", w.tq, a.tq);
    }

    // ---------------------------------------------------------------- PCV / breather
    std::printf("[PCV]\n");
    {
        EngineParams p = makePreset(0);
        const Avg idle = run(p, p.idleTargetRpm, 0.0, 2.5, 1.0);
        std::printf("    idle: PCV %.2f g/s of %.2f g/s through the throttle, crankcase %+.2f kPa, blow-by %.1f L/min\n", idle.pcv, idle.air, idle.cc, idle.bb);
        CHECK(idle.pcv > 0.05 * idle.air && idle.pcv < 0.2 * idle.air, "the PCV valve passes a share of the idle air (%.0f %%)", 100.0 * idle.pcv / idle.air);
        CHECK(idle.cc < -0.05 && idle.cc > -2.0, "slight crankcase vacuum at idle (%+.2f kPa)", idle.cc);
        const double rpm = 0.85 * p.revLimit;
        const Avg wot = run(p, rpm, 1.0, 2.5, 1.0);
        p.pcvFault = kPcvBreatherBlocked;
        const Avg blk = run(p, rpm, 1.0, 2.5, 1.0);
        std::printf("    full load: crankcase %+.2f kPa, blocked breather %+.2f kPa\n", wot.cc, blk.cc);
        CHECK(blk.cc > wot.cc + 1.0, "a blocked breather pressurises the crankcase at full load (%+.2f vs %+.2f kPa)", blk.cc, wot.cc);
    }
    {
        EngineParams p = makePreset(16);   // I4 2.0 turbo
        const Avg b = run(p, 0.85 * p.revLimit, 1.0, 3.0, 1.0);
        std::printf("    turbo, boost: PCV %.3f g/s, breather %+.2f g/s, crankcase %+.2f kPa\n", b.pcv, b.br, b.cc);
        CHECK(b.pcv < 0.02 && b.br > 0.1, "under boost the check valve shuts - the blow-by leaves through the breather (%.2f g/s)", b.br);
        CHECK(b.cc > 0.0, "the crankcase is above the air pressure (%+.2f kPa)", b.cc);
    }

    // ---------------------------------------------------------------- cracked PCV hose: unmetered air
    std::printf("[cracked PCV hose] (calibrated I4 2.0, closed loop at idle)\n");
    {
        EngineParams p = makeCalibratedPreset(0);
        p.cal.closedLoop = 1; p.cal.autoTune = 0; p.cal.ltftLearn = 0; p.cal.clDelay = 1.0f;
        p.canister_L = 0;   // (no purge in this one)
        p.fanW = 1;         // (S4: the radiator fan cycling on its switch loads the idle through the alternator - out of this one)
        EngineParams maf = p; maf.cal.loadMode = LoadMode::Maf;
        const Avg ok = run(p, 0, 0.0, 25.0, 12.0, nullptr, &maf);   // (a long average: the idle STFT swings)
        maf.pcvFault = kPcvHoseLeak;
        EngineParams sdLeak = p; sdLeak.pcvFault = kPcvHoseLeak;
        const Avg lk = run(sdLeak, 0, 0.0, 25.0, 12.0, nullptr, &maf);
        std::printf("    MAF: STFT %+.1f %% -> %+.1f %% with the hose cracked\n", ok.stft, lk.stft);
        CHECK(lk.stft - ok.stft > 3.0, "a MAF engine's short-term trim goes positive (%+.1f %%)", lk.stft - ok.stft);
        const Avg sd0 = run(p, 0, 0.0, 12.0, 3.0);
        p.pcvFault = kPcvHoseLeak;
        const Avg sd1 = run(p, 0, 0.0, 12.0, 3.0);
        std::printf("    speed density: STFT %+.1f %% -> %+.1f %%\n", sd0.stft, sd1.stft);
        CHECK(std::fabs(sd1.stft - sd0.stft) < 0.5 * (lk.stft - ok.stft), "speed density sees the leak in the MAP (%+.1f %%)", sd1.stft - sd0.stft);
    }

    // ---------------------------------------------------------------- canister purge
    std::printf("[purge] (calibrated I4 2.0, 2500 rpm part load, canister full)\n");
    {
        EngineParams p = makeCalibratedPreset(0);
        p.cal.closedLoop = 1; p.cal.autoTune = 0; p.cal.ltftLearn = 1; p.cal.clDelay = 1.0f;
        p.cal.purgeDelay = 1.0f; p.cal.purgeRamp = 20.0f;
        p.canister_L = 1.5f; p.canisterLoad_pct = 100;
        const double thr = 0.12;
        EngineParams off = p; off.cal.closedLoop = 0;
        const Avg ol = run(off, 2500, thr, 6.0, 3.0);
        CHECK(ol.duty < 0.01, "open loop: the purge valve stays shut (duty %.0f %%)", ol.duty * 100);
        EngineParams noL = p; noL.cal.purgeLearn = 0;
        const Avg nl = run(noL, 2500, thr, 14.0, 4.0);
        const Avg ln = run(p, 2500, thr, 14.0, 4.0);
        EngineParams none = p; none.canister_L = 0;
        const Avg base = run(none, 2500, thr, 14.0, 4.0);
        std::printf("    no canister STFT %+.1f %%; purging: vapour %.3f g/s, duty %.0f %%, STFT %+.1f %% (no learning) / %+.1f %% (learning, %.2f g/g)\n",
                    base.stft, nl.hc, nl.duty * 100, nl.stft, ln.stft, ln.conc);
        CHECK(nl.hc > 0.01 && nl.stft < base.stft - 4.0, "the vapour drives the short-term trim negative (%+.1f %%)", nl.stft - base.stft);
        CHECK(ln.conc > 0.05 && std::fabs(ln.stft - base.stft) < 0.6 * std::fabs(nl.stft - base.stft),
              "learning the concentration takes the trim back towards 0 (%+.1f %% vs %+.1f %%)", ln.stft - base.stft, nl.stft - base.stft);
        std::unique_ptr<Engine> e;
        EngineParams half = p; half.canisterLoad_pct = 60;
        run(half, 2500, thr, 14.0, 1.0, &e);
        CHECK(e->breath.canisterPct() < 59.0, "the canister empties as it purges (%.1f %%)", e->breath.canisterPct());
    }

    // ---------------------------------------------------------------- refuelling
    std::printf("[refuelling]\n");
    {
        EngineParams p = makePreset(0);
        p.canister_L = 1.5f; p.canisterLoad_pct = 0;
        Engine e(p, kFs);
        p.refuelType = p.fuelType; p.refuelLitres = 20; p.refuelRequest += 1;   // (30 L in a 50 L tank: 20 L fit)
        const double before = e.breath.canisterG();
        e.apply(p);
        const double g = e.breath.canisterG() - before;
        std::printf("    20 L at 25 C: %.1f g of vapour into the canister (%.2f g/L)\n", g, g / 20.0);
        CHECK(g > 17.0 && g < 40.0, "AP-42 displacement loss ~1-1.5 g per litre (%.2f g/L)", g / 20.0);
    }

    // ---------------------------------------------------------------- fuel in the oil
    std::printf("[oil dilution]\n");
    {
        EngineParams p = makeCalibratedPreset(0);
        p.canister_L = 0;
        EngineParams cold = p; cold.coldStart = 1; cold.ambientTemp_C = 5;
        const Avg c = run(cold, 0, 0.0, 40.0, 0.5);
        const Avg w = run(p, 0, 0.0, 40.0, 0.5);
        std::printf("    40 s idle: fuel in oil %.4f %% from cold, %.4f %% warm\n", c.oilPct, w.oilPct);
        CHECK(c.oilPct > 0.003 && c.oilPct > 2.0 * w.oilPct, "a cold engine puts fuel into its oil (%.4f %% vs %.4f %%)", c.oilPct, w.oilPct);
        p.cal.closedLoop = 1; p.cal.autoTune = 0; p.cal.ltftLearn = 0; p.cal.clDelay = 1.0f;
        const Avg clean = run(p, 0, 0.0, 12.0, 3.0);
        EngineParams dil = p; dil.oilFuel_pct = 3.0f;
        const Avg d = run(dil, 0, 0.0, 12.0, 3.0);
        std::printf("    3 %% fuel in warm oil: %.3f g/s evaporating, idle STFT %+.1f %% (clean oil %+.1f %%)\n", d.ev, d.stft, clean.stft);
        CHECK(d.ev > 0.005 && d.stft < clean.stft - 2.0, "hot oil gives its fuel back through the PCV - the closed loop takes fuel out (%+.1f %%)", d.stft - clean.stft);
    }

    std::printf(failures ? "\n%d check(s) FAILED\n" : "\nall checks passed\n", failures);
    return failures ? 1 : 0;
}
