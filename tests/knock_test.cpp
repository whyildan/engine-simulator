// Knock sensing as a standalone ECU does it (package S3):
//  - the knock oscillation rings at the bore's first circumferential mode (900 / (pi r));
//  - the engine's background noise grows with speed; knock stands well above it at mid speed;
//  - a band-pass at the wrong frequency loses the knock in the noise;
//  - a cylinder far from the sensor is heard weaker, its gain makes up for it;
//  - only the knocking cylinder is retarded; the learned-background threshold works without a table;
//  - a silent (disconnected) sensor is taken as failed: safety retard; knock learning keeps a retard per cell.
#include "sim/Engine.h"
#include "sim/KnockSensor.h"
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

struct Run {
    double level[kMaxCyl] = {}, retard[kMaxCyl] = {}, thr[kMaxCyl] = {}, bg[kMaxCyl] = {}, ki = 0, learned = 0;
    bool fault = false;
    std::vector<float> audio;   // the knock oscillation (Pa), the last second
};

// held at rpm on the motoring dyno at full throttle; levels averaged over the last 2 s
static Run hold(const EngineParams& p0, double rpm, double secs = 4.0, bool keepAudio = false) {
    EngineParams p = p0;
    p.ignition = 1;
    const double w = rpm * 2.0 * kPi / 60.0;
    auto e = std::make_unique<Engine>(p, kFs);
    e->setCrank(w, 0.0);
    Run r;
    int seen[kMaxCyl] = {}, n[kMaxCyl] = {};
    for (double t = 0; t < secs; t += kDt) {
        e->setCrank(w, e->theta());
        e->step(kDt, 1.0, 0.0);
        if (t > secs - 2.0) {
            for (int c = 0; c < e->ports(); ++c)
                if (e->knock.seq(c) != seen[c]) { seen[c] = e->knock.seq(c); r.level[c] += e->knock.level(c); ++n[c]; }
            r.ki = std::max(r.ki, e->knockMax);
            if (keepAudio && t > secs - 1.0) r.audio.push_back((float)e->knock.audio());
        } else for (int c = 0; c < e->ports(); ++c) seen[c] = e->knock.seq(c);
    }
    for (int c = 0; c < e->ports(); ++c) { r.level[c] /= std::max(1, n[c]); r.retard[c] = e->ecu.cmd.cylRetard[c]; r.thr[c] = e->ecu.knockThrNow[c]; r.bg[c] = e->ecu.knockNoise[c]; }
    r.fault = e->ecu.knockSensorFault;
    r.learned = e->ecu.knockLearnNow;
    return r;
}
static double mean(const Run& r, int n) { double s = 0; for (int c = 0; c < n; ++c) s += r.level[c]; return s / n; }

// Goertzel power at f
static double tone(const std::vector<float>& x, double f) {
    const double k = 2.0 * std::cos(2.0 * kPi * f / kFs);
    double s1 = 0, s2 = 0;
    for (float v : x) { const double s = v + k * s1 - s2; s2 = s1; s1 = s; }
    return s1 * s1 + s2 * s2 - k * s1 * s2;
}

int main() {
    EngineParams base = makeCalibratedPreset(0);   // I4 2.0, 86 mm bore
    base.cal.knockControl = 0;
    const int n = base.cylinders;
    EngineParams hot = base;                        // 12 deg too much advance: it knocks
    for (auto& row : hot.cal.ignition.v) for (float& v : row) v += 12;
    EngineParams cool = base;                       // 6 deg retarded: it does not
    for (auto& row : cool.cal.ignition.v) for (float& v : row) v -= 6;

    std::printf("[frequency] (bore %.0f mm: 900 / (pi r) = %.0f Hz, calibration %.0f Hz)\n", base.bore_mm, knockFreqFromBore(base.bore_mm), base.cal.knockFreqHz);
    {
        const Run r = hold(hot, 3000, 3.0, true);
        double best = 0, fBest = 0;
        for (double f = 3000; f <= 12000; f += 100) { const double pw = tone(r.audio, f); if (pw > best) { best = pw; fBest = f; } }
        std::printf("    the knock oscillation's strongest tone: %.0f Hz\n", fBest);
        CHECK(std::fabs(fBest / knockFreqFromBore(base.bore_mm) - 1.0) < 0.15, "rings at the bore's first circumferential mode (%.0f Hz)", fBest);
    }

    std::printf("[background and knock]\n");
    double snrRight = 0;
    {
        const Run c15 = hold(cool, 1500), c30 = hold(cool, 3000), c60 = hold(cool, 6000);
        const Run k30 = hold(hot, 3000);
        std::printf("    clean (6 deg retarded) levels: 1500 %.2f, 3000 %.2f, 6000 rpm %.2f (knock index %.2f / %.2f / %.2f)\n",
                    mean(c15, n), mean(c30, n), mean(c60, n), c15.ki, c30.ki, c60.ki);
        std::printf("    12 deg too much advance at 3000 rpm: level %.2f (knock index %.2f)\n", mean(k30, n), k30.ki);
        CHECK(c15.ki < 1.0 && c30.ki < 1.0 && c60.ki < 1.0, "the retarded engine does not knock");
        CHECK(mean(c60, n) > 3.0 * mean(c15, n), "the background grows with speed (%.1fx from 1500 to 6000 rpm)", mean(c60, n) / mean(c15, n));
        snrRight = mean(k30, n) / mean(c30, n);
        CHECK(k30.ki > 1.0 && snrRight > 3.0, "knock stands well above the background at 3000 rpm (%.1fx)", snrRight);
        EngineParams wrongH = hot, wrongC = cool;
        wrongH.cal.knockFreqHz = wrongC.cal.knockFreqHz = 15000;
        const double snrWrong = mean(hold(wrongH, 3000), n) / mean(hold(wrongC, 3000), n);
        CHECK(snrWrong < 0.5 * snrRight, "a band-pass at 15 kHz loses it in the noise (%.1fx vs %.1fx)", snrWrong, snrRight);
    }

    std::printf("[cylinder path and gain] (unit: one sensor in the middle of the I4)\n");
    {
        Calibration cal = base.cal;
        auto levelOf = [&](int cyl, double gain) {
            KnockSystem k;
            k.setup(base, n, base.bore_mm, kFs);
            cal.knockGain[cyl] = (float)gain;
            int ports[kMaxCyl]; double phi[kMaxCyl];
            for (int c = 0; c < n; ++c) { ports[c] = c; phi[c] = 300.0; }
            for (int s = 0; s < 400; ++s) {   // the window opens, the knock kicks, the window closes
                phi[cyl] = 5.0 + s * 0.15;
                if (s == 40) k.kick(cyl, cyl, 3e5, 2300.0);
                k.step(kDt, 0.0, n, phi, ports, 720.0, cal, 0);
            }
            cal.knockGain[cyl] = 1.0f;
            return k.level(cyl);
        };
        KnockSystem k; k.setup(base, n, base.bore_mm, kFs);
        const double l1 = levelOf(0, 1.0), l2 = levelOf(1, 1.0);
        std::printf("    same 3 bar knock: cylinder 1 (end, path %.2f) level %.2f, cylinder 2 (path %.2f) %.2f\n", k.pathGain(0), l1, k.pathGain(1), l2);
        CHECK(l1 < 0.85 * l2, "the end cylinder is heard weaker (%.2f)", l1 / l2);
        const double l1g = levelOf(0, k.pathGain(1) / k.pathGain(0));
        CHECK(std::fabs(l1g / l2 - 1.0) < 0.12, "its gain makes up for it (%.2f)", l1g / l2);
    }

    std::printf("[control]\n");
    {
        // only cylinder 3 over-advanced
        EngineParams one = base;
        one.cal.knockControl = 1;
        one.cal.cylSpark[2] = 12;
        const Run r = hold(one, 3000, 5.0);
        std::printf("    cylinder 3 +12 deg: retard %.1f %.1f %.1f %.1f deg\n", r.retard[0], r.retard[1], r.retard[2], r.retard[3]);
        CHECK(r.retard[2] > 2.0 && r.retard[0] < 1.0 && r.retard[1] < 1.0 && r.retard[3] < 1.0, "only the knocking cylinder is retarded");
        // thresholds far too high: the table misses it, the learned background catches it
        EngineParams blind = one;
        for (auto& row : blind.cal.knockThr.v) for (float& v : row) v *= 10;
        const Run tb = hold(blind, 3000, 5.0);
        blind.cal.knockThrMode = 1;
        const Run lb = hold(blind, 3000, 5.0);
        std::printf("    thresholds x10: table %.1f deg, learned background x %.1f: %.1f deg (cyl 3 level %.2f, threshold %.2f, background %.2f / cyl 1 %.2f)\n",
                    tb.retard[2], blind.cal.knockNoiseFactor, lb.retard[2], lb.level[2], lb.thr[2], lb.bg[2], lb.bg[0]);
        CHECK(tb.retard[2] < 1.0 && lb.retard[2] > 2.0, "the learned-background threshold needs no table");
        // no sensor: silent above 2000 rpm -> failed -> safety retard
        EngineParams deaf = base;
        deaf.cal.knockControl = 1; deaf.knockSensors = 0;
        const Run d = hold(deaf, 3000, 4.0);
        std::printf("    no knock sensor: fault %d, retard %.1f deg (half the max: %.1f)\n", (int)d.fault, d.retard[0], 0.5 * deaf.cal.knockMaxRetard);
        CHECK(d.fault && d.retard[0] >= 0.5 * deaf.cal.knockMaxRetard - 1e-6, "a silent sensor is taken as failed - safety retard");
        // knock learning
        EngineParams lrn = hot;
        lrn.cal.knockControl = 1; lrn.cal.knockLearn = 1;
        const Run l = hold(lrn, 3000, 6.0);
        std::printf("    knock learning (+12 deg everywhere): learned %.1f deg in this cell\n", l.learned);
        CHECK(l.learned > 1.0, "knock learning keeps a retard for the cell (%.1f deg)", l.learned);
    }

    std::printf(failures ? "\n%d check(s) FAILED\n" : "\nall checks passed\n", failures);
    return failures ? 1 : 0;
}
