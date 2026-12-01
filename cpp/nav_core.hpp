// nav_core.hpp — SwarmOS navigation core in C++ (brief point L: "C++ navigator wiring")
// 4-state Kalman [x z bx bz] + GNSS trust guard + FULL/DEGRADED/DENIED mode supervisor.
// Same model/constants as navigation.py + nav_modes.py (velocity-domain INS/VIO drift model).
// Header-only, no heap, no exceptions => suitable for a companion computer / flight-controller module.
//
// BUILD FLAGS (real compile-time profile separation, brief point D):
//   -DSWARMOS_MODE_CIVILIAN  : altitude ceiling 120 m, defence-only code NOT compiled
//   -DSWARMOS_MODE_DEFENCE   : tactical ceiling 350 m, defence-only code compiled
//   (neither)                : FULL / dev build
#pragma once
#include <cmath>
#include <cstdint>

namespace swarmos {

#if defined(SWARMOS_MODE_CIVILIAN)
constexpr const char* kProfile = "CIVILIAN";
constexpr double kMaxAltM = 120.0;
constexpr bool kDefenceFeatures = false;
#elif defined(SWARMOS_MODE_DEFENCE)
constexpr const char* kProfile = "DEFENCE";
constexpr double kMaxAltM = 350.0;
constexpr bool kDefenceFeatures = true;
#else
constexpr const char* kProfile = "FULL";
constexpr double kMaxAltM = 350.0;
constexpr bool kDefenceFeatures = true;
#endif

constexpr double kGnssSigma = 0.10, kRtkSigma = 0.03, kInsVelNoise = 0.02, kBiasInit = 0.03, kBiasRW = 0.004;
constexpr double kGate = 13.8, kDispGate = 18.4, kHold = 15.0;
constexpr int kRetrustN = 20;

enum class Mode : uint8_t { FULL = 0, DEGRADED = 1, DENIED = 2 };
inline const char* mode_name(Mode m) { return m == Mode::FULL ? "FULL" : m == Mode::DEGRADED ? "DEGRADED" : "DENIED"; }

struct Navigator {
  double s[4] = {0, 0, 0, 0};
  double P[4][4] = {};
  double ins_dx = 0, ins_dz = 0, t_total = 0, ins_scale = 1.0;

  explicit Navigator(double x = 0, double z = 0) {
    s[0] = x; s[1] = z;
    P[0][0] = P[1][1] = kGnssSigma * kGnssSigma;
    P[2][2] = P[3][3] = kBiasInit * kBiasInit;
  }
  void set_grade(double g) {
    double r = g / ins_scale; ins_scale = g;
    P[2][2] *= r * r; P[3][3] *= r * r;
  }
  // measured velocity (VIO / optical-flow / EKF) -> predict
  void predict(double vx, double vz, double dt) {
    if (dt <= 0) return;
    double dx = (vx - s[2]) * dt, dz = (vz - s[3]) * dt;
    s[0] += dx; s[1] += dz; ins_dx += dx; ins_dz += dz; t_total += dt;
    // P = F P F^T + Q ; F = [[1,0,-dt,0],[0,1,0,-dt],[0,0,1,0],[0,0,0,1]]
    double F[4][4] = {{1, 0, -dt, 0}, {0, 1, 0, -dt}, {0, 0, 1, 0}, {0, 0, 0, 1}};
    double T[4][4], N[4][4];
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) { T[i][j] = 0; for (int k = 0; k < 4; k++) T[i][j] += F[i][k] * P[k][j]; }
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) { N[i][j] = 0; for (int k = 0; k < 4; k++) N[i][j] += T[i][k] * F[j][k]; }
    double qp = (kInsVelNoise * ins_scale) * (kInsVelNoise * ins_scale) * dt;
    double qb = (kBiasRW * ins_scale) * (kBiasRW * ins_scale) * dt;
    N[0][0] += qp; N[1][1] += qp; N[2][2] += qb; N[3][3] += qb;
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) P[i][j] = N[i][j];
  }
  // 2-D position measurement (GNSS / landmark / map match): H = [I2 0]
  void position_fix(double zx, double zz, double sigma) {
    double r = sigma * sigma;
    double S00 = P[0][0] + r, S01 = P[0][1], S10 = P[1][0], S11 = P[1][1] + r;
    double det = S00 * S11 - S01 * S10; if (det < 1e-12) return;
    double i00 = S11 / det, i01 = -S01 / det, i10 = -S10 / det, i11 = S00 / det;
    double K[4][2];
    for (int i = 0; i < 4; i++) { K[i][0] = P[i][0] * i00 + P[i][1] * i10; K[i][1] = P[i][0] * i01 + P[i][1] * i11; }
    double y0 = zx - s[0], y1 = zz - s[1];
    for (int i = 0; i < 4; i++) s[i] += K[i][0] * y0 + K[i][1] * y1;
    double Pn[4][4];
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) Pn[i][j] = P[i][j] - (K[i][0] * P[0][j] + K[i][1] * P[1][j]);
    for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) P[i][j] = 0.5 * (Pn[i][j] + Pn[j][i]);   // keep symmetric
  }
  double innovation_m2(double zx, double zz, double sigma) const {
    double r = sigma * sigma, y0 = zx - s[0], y1 = zz - s[1];
    double S00 = P[0][0] + r, S01 = P[0][1], S11 = P[1][1] + r;
    double det = S00 * S11 - S01 * S01; if (det <= 1e-12) return 1e30;
    return (S11 * y0 * y0 - 2 * S01 * y0 * y1 + S00 * y1 * y1) / det;
  }
};

// GNSS trust guard: innovation gate + GNSS-vs-INS displacement (2 s / 10 s) + hold + re-trust. (Rollback lives in the Python reference.)
struct GnssGuard {
  static constexpr int kHist = 128;
  struct Rec { double t, zx, zz, ix, iz, sig; };
  Rec h[kHist]; int n = 0, head = 0;
  bool suspect = false; double until = 0; int ok_streak = 0, consec_rej = 0;
  uint32_t accepted = 0, rejected = 0, flags = 0;

  void push(const Rec& r) { h[head] = r; head = (head + 1) % kHist; if (n < kHist) n++; }
  const Rec* ago(double t, double age) const {          // newest record at least `age` old
    for (int k = 0; k < n; k++) { int i = (head - 1 - k + 2 * kHist) % kHist; if (t - h[i].t >= age - 1e-9) return &h[i]; }
    return nullptr;
  }
  bool disp_violation(const Navigator& nv, double zx, double zz, double sig) const {
    static const double W[2] = {2.0, 10.0};
    for (double H : W) {
      const Rec* o = ago(nv.t_total, H); if (!o) continue;
      double span = nv.t_total - o->t;
      double rx = (zx - o->zx) - (nv.ins_dx - o->ix), rz = (zz - o->zz) - (nv.ins_dz - o->iz);
      double bsd = std::sqrt(std::fmax(nv.P[2][2], nv.P[3][3]));
      double var = sig * sig + o->sig * o->sig + (kInsVelNoise * nv.ins_scale) * (kInsVelNoise * nv.ins_scale) * span + bsd * bsd * span * span;
      if ((rx * rx + rz * rz) / std::fmax(var, 1e-6) > kDispGate) return true;
    }
    return false;
  }
  // returns true if the fix may be fused
  bool check(const Navigator& nv, double zx, double zz, double sig, double fix_dt) {
    double t = nv.t_total;
    if (n > 0 && t - h[(head - 1 + kHist) % kHist].t > 1.0) { n = 0; head = 0; }          // outage gap
    Rec rec{t, zx, zz, nv.ins_dx, nv.ins_dz, sig};
    if (suspect) {
      bool consistent = nv.innovation_m2(zx, zz, sig) <= kGate && !disp_violation(nv, zx, zz, sig);
      push(rec); rejected++;
      if (t < until) return false;
      ok_streak = consistent ? ok_streak + 1 : 0;
      if (ok_streak < kRetrustN) { if (!consistent) until = t + 1.0; return false; }
      suspect = false; n = 0; head = 0; return true;
    }
    if (nv.innovation_m2(zx, zz, sig) > kGate) {
      push(rec); rejected++;
      if (++consec_rej >= 3) { consec_rej = 0; suspect = true; until = t + kHold; ok_streak = 0; flags++; }
      return false;
    }
    consec_rej = 0;
    bool viol = disp_violation(nv, zx, zz, sig);
    push(rec);
    if (viol) { rejected++; suspect = true; until = t + kHold; ok_streak = 0; flags++; return false; }
    accepted++; (void)fix_dt; return true;
  }
};

// Complete navigator node: feed measured inputs only (like PX4 gives you), read belief + mode.
struct NavNode {
  Navigator nav; GnssGuard guard;
  bool gnss_present = false, internet = false, rtk = false;
  explicit NavNode(double x = 0, double z = 0) : nav(x, z) {}
  void on_velocity(double vx, double vz, double dt) { nav.predict(vx, vz, dt); }
  void on_gps(double x, double z, int fix_type) {
    gnss_present = fix_type >= 3;
    if (!gnss_present) return;
    double sig = (rtk && internet) ? kRtkSigma : kGnssSigma;
    if (guard.check(nav, x, z, sig, 0.1)) nav.position_fix(x, z, sig);
  }
  void on_gps_lost() { gnss_present = false; }
  void on_landmark(double x, double z, double sigma) { nav.position_fix(x, z, sigma); }
  Mode mode() const {
    if (gnss_present && !guard.suspect) return (rtk && internet) ? Mode::FULL : Mode::DEGRADED;
    return Mode::DENIED;
  }
  double x() const { return nav.s[0]; }
  double z() const { return nav.s[1]; }
  bool altitude_ok(double alt_m) const { return alt_m <= kMaxAltM; }
};

}  // namespace swarmos
