#pragma once
// Knock sensing as a standalone ECU sees it (package S3): the signal on the block, and the knock interface chip.
//
// Signal: when the end gas autoignites the chamber rings at its acoustic modes (Draper 1938: f = alpha c / (pi B) -
// first circumferential mode alpha 1.841, second 3.054, first radial 3.832; c the gas's speed of sound). The usual ECU
// rule f = 900 / (pi r) (r bore radius in m, Hz - ECUMaster, Silicon Chip 1995) is the first mode with c ~ 980 m/s.
// The oscillation's amplitude (MAPO) grows with the end gas left when it ignites: chosen MAPO = 0.17 x unburned share x
// cylinder pressure (a borderline knock - 10-15 % left at ~55 bar - ~1-1.4 bar; light knock is quoted below ~1 bar,
// heavy above 10 bar); it rings down in ~1 ms (chosen). The block carries it to the sensor - 5 g per bar (chosen),
// 3 dB less per cylinder pitch of distance (chosen: why an ECU has a gain per cylinder) - on top of the engine's
// mechanical noise: valve seating impacts ringing a block mode, and broadband noise that grows with speed (patents
// US 4899711 / US 6591660: the background grows ~10x from idle to top speed - at high rpm it can bury light knock).
// Piezo sensor: Bosch KS4, 26 mV/g, 3-25 kHz.
//
// Interface chip (after TI TPIC8101): per sensor channel a band-pass at the ECU's knock frequency (Q 3 - chosen), the
// gain of the cylinder whose window is open, full-wave rectification and an integrator over the knock window (crank
// degrees after that cylinder's firing TDC). Its result per combustion - the knock level - goes to the ECU, which
// compares it with its threshold. (Normalised: the mean rectified signal x 50, so the level does not depend on the
// window's length - chosen scale, background ~0.2-1, knock ~1-5.)
#include "sim/EngineParams.h"
#include "audio/Filters.h"
#include "core/MathUtil.h"
#include <vector>

namespace es {

struct Calibration;

constexpr double kKnockMapoPerP = 0.17;      // MAPO / (unburned share x cylinder pressure)
constexpr double kKnockRingTau = 1.0e-3;     // s
constexpr double kKnockGPerBar = 5.0;        // block acceleration at the sensor per bar of oscillation (nearest cylinder)
constexpr double kKnockDbPerPitch = 3.0;     // attenuation per cylinder pitch along the block
constexpr double kKnockSensorVPerG = 0.026;  // Bosch KS4
constexpr double kKnockChipQ = 3.0;
constexpr double kKnockLevelGain = 50.0;     // level = 50 x mean |filtered volts| x cylinder gain
// broadband block noise, full band (0-24 kHz) rms in g: 2 g x (0.15 + (rpm / 6000)^2) - chosen
inline double knockNoiseG(double rpm) { return 2.0 * (0.15 + (rpm / 6000.0) * (rpm / 6000.0)); }
// the knock frequency an ECU calibration starts from: f = 900 / (pi r), r in m
inline double knockFreqFromBore(double boreMm) { return 900.0 / (kPi * std::max(0.01, boreMm * 0.5e-3)); }
// the background level the chip reports for the broadband noise alone (gain 1, filter at freqHz): the base
// calibration's threshold starts from a multiple of it (a Gaussian's mean |x| = sqrt(2/pi) sigma; a 2-pole band-pass's
// noise bandwidth pi f / (2 Q))
inline double knockBackgroundLevel(double rpm, double freqHz) {
    const double sigBand = knockNoiseG(rpm) * std::sqrt(kPi * freqHz / (2.0 * kKnockChipQ) / 24000.0);
    return kKnockLevelGain * kKnockSensorVPerG * std::sqrt(2.0 / kPi) * sigBand;
}
// sensors fitted: the parameter, or auto - one per bank on a V / boxer, two on an inline of five or more, else one
int knockSensorCount(const EngineParams& p);

class KnockSystem {
public:
    void setup(const EngineParams& p, int ports, double boreMm, double fs);
    // a chamber's end gas autoignited: the oscillation's amplitude (Pa) and the gas temperature (K)
    void kick(int chamber, int port, double mapoPa, double gasT);
    void valveImpact(int port, double rpm);
    // one simulation step: the signal at each sensor, then the chip with the ECU's settings. phi: each chamber's
    // angle from its firing TDC; portOf: its port (cylinder / rotor)
    void step(double dt, double rpm, int chambers, const double* phi, const int* portOf, double cycle, const Calibration& cal,
              int scopePort);

    double level(int port) const { return port >= 0 && port < kMaxCyl ? level_[port] : 0.0; }
    int seq(int port) const { return port >= 0 && port < kMaxCyl ? seq_[port] : 0; }
    double levelMax() const { return levelMax_; }        // recent highest level (sensor monitoring value)
    int sensors() const { return nSens_; }
    int sensorOf(int port) const { return port >= 0 && port < kMaxCyl ? sensOf_[port] : 0; }
    double pathGain(int port) const { return port >= 0 && port < kMaxCyl ? path_[port] : 0.0; }
    double audio() const { return audio_; }               // the oscillations (Pa, summed) - for the sound
    // knock scope: the last cycle of the selected cylinder, per crank degree from its firing TDC - the raw sensor
    // voltage's peak and the filtered one's, and whether its window was open
    static constexpr int kScope = 720;
    float scopeRaw[kScope] = {}, scopeFilt[kScope] = {};
    unsigned char scopeWin[kScope] = {};
    // the last levels with the rpm they came at (level-vs-rpm plot)
    static constexpr int kHist = 512;
    float histLevel[kHist] = {}, histRpm[kHist] = {};
    unsigned char histCyl[kHist] = {};
    int histW = 0;

private:
    struct Osc { double a = 0, ph[3] = {}, f = 0; int port = 0; };
    std::vector<Osc> osc_;          // per chamber
    int ports_ = 1, nSens_ = 1;
    int sensOf_[kMaxCyl] = {};
    double path_[kMaxCyl] = {};
    double fs_ = 48000, fRes_ = 9000;
    Biquad bp_[2];                  // the chip's band-pass, per sensor
    double ring_[2] = {}, ringPh_[2] = {};   // the block mode the valve impacts ring, per sensor
    double boreM_ = 0.086;
    int scopeBin_ = -1;
    double fSet_ = -1;
    double acc_[kMaxCyl * 3] = {};  // per chamber: rectified sum over its open window
    int accN_[kMaxCyl * 3] = {};
    bool open_[kMaxCyl * 3] = {};
    double level_[kMaxCyl] = {}, levelMax_ = 0, audio_ = 0;
    int seq_[kMaxCyl] = {};
    double prevPhiScope_ = 0;
    Rng rng_{777};
};

} // namespace es
