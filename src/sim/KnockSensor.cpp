#include "sim/KnockSensor.h"
#include "ecu/Calibration.h"
#include <algorithm>
#include <cmath>

namespace es {

int knockSensorCount(const EngineParams& p) {
    if (p.knockSensors >= 0) return clampv((int)p.knockSensors, 0, 2);
    if (isRotary(p)) return 1;
    if (p.layout != Layout::Inline && p.cylinders >= 2) return 2;
    return p.cylinders >= 5 ? 2 : 1;
}

void KnockSystem::setup(const EngineParams& p, int ports, double boreMm, double fs) {
    ports_ = clampv(ports, 1, kMaxCyl);
    nSens_ = knockSensorCount(p);
    fs_ = fs;
    boreM_ = std::max(0.02, boreMm * 1e-3);
    // the block mode the valve impacts ring (chosen: 1.4x the knock frequency - near enough to leak into the band)
    fRes_ = 1.4 * knockFreqFromBore(boreMm);
    // where each cylinder sits along the block and which sensor hears it
    const bool banks = !isRotary(p) && p.layout != Layout::Inline && ports_ >= 2;
    int nb[2] = {0, 0}, rank[kMaxCyl] = {}, bankOf[kMaxCyl] = {};
    for (int i = 0; i < ports_; ++i) { bankOf[i] = banks ? (p.bank[i] ? 1 : 0) : 0; rank[i] = nb[bankOf[i]]++; }
    for (int i = 0; i < ports_; ++i) {
        double x = rank[i], s;
        int sens = 0;
        if (nSens_ == 2 && banks) { sens = bankOf[i]; s = 0.5 * (nb[sens] - 1); }
        else if (nSens_ == 2) {   // a long inline: front and rear halves
            const int half = (ports_ + 1) / 2;
            sens = i < half ? 0 : 1;
            s = sens == 0 ? 0.5 * (half - 1) : half + 0.5 * (ports_ - half - 1);
        } else s = 0.5 * (std::max(nb[0], nb[1]) - 1);
        sensOf_[i] = sens;
        path_[i] = nSens_ > 0 ? std::pow(10.0, -kKnockDbPerPitch * std::fabs(x - s) / 20.0) : 0.0;
    }
    osc_.assign(ports_ * 3, Osc());
    for (int k = 0; k < 2; ++k) { bp_[k].reset(); ring_[k] = 0; ringPh_[k] = 0; }
    fSet_ = -1;
    for (int i = 0; i < kMaxCyl * 3; ++i) { acc_[i] = 0; accN_[i] = 0; open_[i] = false; }
    for (int i = 0; i < kMaxCyl; ++i) { level_[i] = 0; seq_[i] = 0; }
    levelMax_ = 0;
}

void KnockSystem::kick(int chamber, int port, double mapoPa, double gasT) {
    if (chamber < 0 || chamber >= (int)osc_.size() || mapoPa <= 0) return;
    Osc& o = osc_[chamber];
    o.a = std::max(o.a, mapoPa);
    o.port = clampv(port, 0, kMaxCyl - 1);
    // first circumferential mode at the gas's speed of sound (gamma 1.3)
    const double c = std::sqrt(1.3 * 287.0 * std::max(600.0, gasT));
    o.f = 1.841 * c / (kPi * boreM_);
}

void KnockSystem::valveImpact(int port, double rpm) {
    if (nSens_ <= 0 || port < 0 || port >= ports_) return;
    // a seating valve rings a block mode: ~1 g at 3000 rpm at the nearest sensor, with the closing speed (chosen)
    ring_[sensOf_[port]] += 1.0 * std::max(0.0, rpm) / 3000.0 * path_[port];
}

void KnockSystem::step(double dt, double rpm, int chambers, const double* phi, const int* portOf, double cycle,
                       const Calibration& cal, int scopePort) {
    if (dt <= 0) return;
    const double f = clampv((double)cal.knockFreqHz, 1000.0, 20000.0);
    if (f != fSet_) {
        for (int k = 0; k < 2; ++k) { bp_[k].bandpass(std::min(f, 0.45 / dt), kKnockChipQ, 1.0 / dt); }
        fSet_ = f;
    }
    static const double kRatio[3] = {1.0, 3.054 / 1.841, 3.832 / 1.841};   // Draper's modes over the first
    static const double kWeight[3] = {1.0, 0.45, 0.3};                       // (chosen: the first dominates)
    double g[2] = {0, 0};
    audio_ = 0;
    const double decay = std::exp(-dt / kKnockRingTau);
    for (Osc& o : osc_) {
        if (o.a < 1.0) { o.a = 0; continue; }
        double s = 0;
        for (int m = 0; m < 3; ++m) {
            o.ph[m] += 2.0 * kPi * o.f * kRatio[m] * dt;
            if (o.ph[m] > 2.0 * kPi) o.ph[m] -= 2.0 * kPi;
            if (o.f * kRatio[m] < 0.45 / dt) s += kWeight[m] * std::sin(o.ph[m]);
        }
        const double pa = o.a * s;
        audio_ += pa;
        if (nSens_ > 0) g[sensOf_[o.port]] += pa * 1e-5 * kKnockGPerBar * path_[o.port];
        o.a *= decay;
    }
    // block noise and the valve impacts' ringing, then the sensor and the chip's band-pass
    double y[2] = {0, 0};
    const double sig = knockNoiseG(rpm) / std::sqrt(24000.0) * std::sqrt(0.5 / dt);
    const double ringDecay = std::exp(-dt * kPi * fRes_ / 12.0);   // Q 12 (chosen)
    double raw0 = 0;
    for (int k = 0; k < nSens_; ++k) {
        ringPh_[k] += 2.0 * kPi * fRes_ * dt;
        if (ringPh_[k] > 2.0 * kPi) ringPh_[k] -= 2.0 * kPi;
        const double ring = fRes_ < 0.45 / dt ? ring_[k] * std::sin(ringPh_[k]) : 0.0;
        ring_[k] *= ringDecay;
        const double v = (g[k] + ring + sig * rng_.gauss()) * kKnockSensorVPerG;
        y[k] = bp_[k].tick(v);
        if (k == sensOf_[clampv(scopePort, 0, kMaxCyl - 1)]) raw0 = v;
    }
    // the chip: each chamber's window, rectified and averaged; the level when it closes
    const double w0 = curveLookup(cal.knockWinStart, rpm), w1 = w0 + std::max(1.0, curveLookup(cal.knockWinWidth, rpm));
    bool scoped = false;
    for (int c = 0; c < chambers && c < kMaxCyl * 3; ++c) {
        const int port = clampv(portOf[c], 0, kMaxCyl - 1);
        const bool open = phi[c] >= w0 && phi[c] < w1;
        if (open) { acc_[c] += std::fabs(y[sensOf_[port]]); ++accN_[c]; }
        else if (open_[c]) {
            const double lv = accN_[c] > 0 ? kKnockLevelGain * std::max(0.0f, cal.knockGain[port]) * acc_[c] / accN_[c] : 0.0;
            level_[port] = lv;
            ++seq_[port];
            levelMax_ = std::max(levelMax_, lv);
            histLevel[histW] = (float)lv; histRpm[histW] = (float)rpm; histCyl[histW] = (unsigned char)port;
            histW = (histW + 1) % kHist;
            acc_[c] = 0; accN_[c] = 0;
        }
        open_[c] = open;
        // the scope follows the selected cylinder's first chamber over its cycle
        if (port == scopePort && !scoped) {
            scoped = true;
            const int bin = clampv((int)(phi[c] / std::max(1.0, cycle) * kScope), 0, kScope - 1);
            if (bin != scopeBin_) { scopeRaw[bin] = 0; scopeFilt[bin] = 0; scopeBin_ = bin; }
            scopeRaw[bin] = std::max(scopeRaw[bin], (float)std::fabs(raw0));
            scopeFilt[bin] = std::max(scopeFilt[bin], (float)std::fabs(y[sensOf_[port]]));
            scopeWin[bin] = open ? 1 : 0;
        }
    }
    levelMax_ = std::max(0.0, levelMax_ - dt * 0.5);
}

} // namespace es
