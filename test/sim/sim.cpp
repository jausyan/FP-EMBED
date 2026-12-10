// Native simulation of the self-balancing robot: nonlinear two-wheel inverted pendulum + geared DC motors
// (back-EMF, gearbox friction, driver drop, battery), noisy IMU, quantised encoders, 200 Hz loop, 1 tick delay.
// It runs the SAME controller code as the ESP32 (src/control/*.h).
//
//   g++ -O2 -std=c++17 -I../../src/control sim.cpp -o sim
//   ./sim                         run with the defaults of tuned.h, print metrics
//   ./sim --csv run.csv           also write a CSV (plot with plot_sim.py)
//   ./sim kp=2.5 kd=0.1 ...       override controller parameters; plant.mb=0.5 ... overrides the plant
//   ./sim seed=3 plant.vibr=2     seed and noise level
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <random>
#include <string>
#include <vector>
#include "tuned.h"
#include "motor_map.h"

using namespace sbr;

struct PlantParams {
  double mb = 0.427, l = 0.0405, Ib = 7e-4, mw = 0.06, Iw = 3.2e-5, r = 0.0325;
  double Jr = 6e-7;                      // both rotors, kg m^2 (reflected N^2 times to the wheel)
  double N = 34, Kt = 0.0127, Ke = 0.0127, R = 6.0;
  double fric = 0.05;                    // gearbox friction per motor, wheel side (Nm)  -> the PWM deadzone
  double Vbat = 11.1, Vdrop = 1.8;       // Vdrop: L298 bipolar bridge loses about 1.8 V (L9110S: 0.3 V)
  double Iz = 0.002, cyaw = 0.01, scrub = 0.01, track = 0.167;
  double hImu = 0.06;                    // IMU height above the axle
  double gyroNoise = 0.004, gyroBias = 0.02, accNoise = 0.015, vibr = 1.0;
  double dead = 0.22;                    // deadzone used by the controller's motor map (what motor_test would measure)
  double pwmBits = 10;
  int delay = 1;                         // control ticks of actuator delay
  double theta0 = 2.0;                   // deg, lean when released
  double push = 0.4;                     // rad/s kick on the pitch rate at t = 3 s
};

struct Plant {
  PlantParams q;
  double x = 0, th = 0, xd = 0, thd = 0, yaw = 0, yawd = 0, xdd = 0, thdd = 0;
  void step(double uL, double uR, double h) {
    const auto& P = q;
    double xv[2] = {xd - 0.5 * P.track * yawd, xd + 0.5 * P.track * yawd};
    double u[2] = {uL, uR}, T[2];
    for (int k = 0; k < 2; k++) {
      double V = u[k] * P.Vbat;
      V = (V < 0 ? -1 : 1) * std::max(0.0, std::fabs(V) - P.Vdrop);
      double wrel = xv[k] / P.r - thd;
      double i = (V - P.Ke * P.N * wrel) / P.R;
      T[k] = P.N * P.Kt * i - P.fric * std::tanh(wrel / 0.05);
    }
    double tau = T[0] + T[1];
    double J = P.Jr * P.N * P.N;
    double M11 = P.mw + P.mb + (P.Iw + J) / (P.r * P.r);
    double M12 = P.mb * P.l * std::cos(th) - J / P.r;
    double M22 = P.Ib + P.mb * P.l * P.l + J;
    double b1 = tau / P.r + P.mb * P.l * thd * thd * std::sin(th);
    double b2 = P.mb * G * P.l * std::sin(th) - tau;
    double det = M11 * M22 - M12 * M12;
    xdd = (b1 * M22 - M12 * b2) / det;
    thdd = (M11 * b2 - M12 * b1) / det;
    double yawdd = ((T[1] - T[0]) / P.r * 0.5 * P.track - P.cyaw * yawd - P.scrub * std::tanh(yawd / 0.1)) / P.Iz;
    xd += xdd * h; thd += thdd * h; yawd += yawdd * h;
    x += xd * h; th += thd * h; yaw += yawd * h;
  }
};

int main(int argc, char** argv) {
  Params p = tunedParams();
  PlantParams pp;
  std::map<std::string, float*> pm = {
      {"kp", &p.kp}, {"ki", &p.ki}, {"kd", &p.kd}, {"kvp", &p.kvp}, {"kvi", &p.kvi},
      {"kyp", &p.kyp}, {"kyi", &p.kyi}, {"kHead", &p.kHead}, {"kBemf", &p.kBemf},
      {"gyroLpHz", &p.gyroLpHz}, {"speedLpHz", &p.speedLpHz}, {"accelLpHz", &p.accelLpHz},
      {"accCompGain", &p.accCompGain}, {"qAngle", &p.qAngle}, {"qBias", &p.qBias}, {"rAcc", &p.rAcc},
      {"uLpHz", &p.uLpHz}, {"vRefSlew", &p.vRefSlew}, {"thetaRefMax", &p.thetaRefMax}, {"thetaRefSlew", &p.thetaRefSlew}};
  std::map<std::string, double*> qm = {
      {"mb", &pp.mb}, {"l", &pp.l}, {"Ib", &pp.Ib}, {"mw", &pp.mw}, {"Jr", &pp.Jr}, {"N", &pp.N},
      {"Vdrop", &pp.Vdrop}, {"Kt", &pp.Kt}, {"Ke", &pp.Ke}, {"R", &pp.R}, {"fric", &pp.fric}, {"Vbat", &pp.Vbat},
      {"gyroNoise", &pp.gyroNoise}, {"gyroBias", &pp.gyroBias}, {"accNoise", &pp.accNoise},
      {"vibr", &pp.vibr}, {"dead", &pp.dead}, {"hImu", &pp.hImu}, {"theta0", &pp.theta0}, {"push", &pp.push}};
  const char* csvPath = nullptr;
  unsigned seed = 1;
  float tEnd = 22.f;
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    if (a == "--csv" && i + 1 < argc) { csvPath = argv[++i]; continue; }
    auto eq = a.find('=');
    if (eq == std::string::npos) { fprintf(stderr, "bad arg %s\n", a.c_str()); return 2; }
    std::string k = a.substr(0, eq);
    double v = atof(a.c_str() + eq + 1);
    if (k == "seed") seed = (unsigned)v;
    else if (k == "tEnd") tEnd = (float)v;
    else if (k == "plant.delay") pp.delay = (int)v;
    else if (k.rfind("plant.", 0) == 0 && qm.count(k.substr(6))) *qm[k.substr(6)] = v;
    else if (pm.count(k)) *pm[k] = (float)v;
    else { fprintf(stderr, "unknown %s\n", k.c_str()); return 2; }
  }

  const double dtc = 0.005;
  const int sub = 10;
  const double h = dtc / sub;
  std::mt19937 rng(seed);
  std::normal_distribution<double> nd(0.0, 1.0);
  auto randn = [&]() { return nd(rng); };

  Plant pl;
  pl.q = pp;
  pl.th = pp.theta0 * DEG;
  double gyroBias = pp.gyroBias * (0.5 + 0.5 * randn());

  BalanceController bc;
  bc.p = p;
  bc.p.countsPerRev = 11.f * 4.f * (float)pp.N;
  bc.p.wheelRadius = (float)pp.r;
  bc.p.track = (float)pp.track;
  bc.configure((float)dtc);
  bc.requestArm(true);

  std::vector<Output> pipe(pp.delay + 1);
  Output uApplied;
  FILE* csv = csvPath ? fopen(csvPath, "w") : nullptr;
  if (csv) fprintf(csv, "t,theta_deg,theta_true_deg,v,v_true,vref,u,x,heading,yaw_true,thetaref_deg,yawref,state\n");

  double sumTh2 = 0, sumDu2 = 0, sumU2 = 0, sumVe2 = 0, sumYe2 = 0, maxTh = 0, maxThPush = 0, tFall = -1;
  int nTh = 0, nDu = 0, nV = 0, nY = 0;
  double uPrev = 0;
  double estErr2 = 0; int nEst = 0;
  const double tRelease = 0.7;
  int steps = (int)(tEnd / dtc);
  for (int n = 0; n < steps; n++) {
    double t = n * dtc;
    // ---- scenario ----
    float vref = 0.f, yref = 0.f;
    if (t >= 6 && t < 10) vref = 0.3f;
    if (t >= 14 && t < 17) vref = -0.2f;
    if (t >= 18 && t < 20) yref = 1.0f;
    bc.setCommand(vref, yref);

    // ---- physics for one control tick ----
    bool held = t < tRelease;
    for (int s = 0; s < sub; s++) {
      if (held) { pl.x = 0; pl.xd = 0; pl.th = pp.theta0 * DEG; pl.thd = 0; pl.yaw = 0; pl.yawd = 0; pl.xdd = pl.thdd = 0; }
      else pl.step(uApplied.uL, uApplied.uR, h);
      if (!held && std::fabs(t - 3.0) < dtc / 2 && s == 0) pl.thd += pp.push;
    }
    // ---- sensors ----
    double th = pl.th, thd = pl.thd;
    double ax_in = pl.xdd + pp.hImu * (pl.thdd * std::cos(th) - thd * thd * std::sin(th));
    double az_in = pp.hImu * (-pl.thdd * std::sin(th) - thd * thd * std::cos(th)) + G;
    double fx = ax_in * std::cos(th) - az_in * std::sin(th);
    double fz = ax_in * std::sin(th) + az_in * std::cos(th);
    double effort = 0.5 * (std::fabs(uApplied.uL) + std::fabs(uApplied.uR));
    double accN = pp.accNoise + 0.03 * pp.vibr * effort;
    double gyN = pp.gyroNoise + 0.01 * pp.vibr * effort;
    Input in;
    in.ax = (float)(fx / G + accN * randn());
    in.az = (float)(fz / G + accN * randn());
    in.aNorm = std::sqrt(in.ax * in.ax + in.az * in.az);
    in.gyroPitch = (float)(thd + gyroBias + gyN * randn());
    in.gyroYaw = (float)(pl.yawd + 0.002 * randn());
    double cpr = bc.p.countsPerRev;
    double psiL = (pl.x - 0.5 * pp.track * pl.yaw) / pp.r - pl.th;
    double psiR = (pl.x + 0.5 * pp.track * pl.yaw) / pp.r - pl.th;
    in.encL = (int32_t)std::floor(psiL * cpr / (2 * PI_F));
    in.encR = (int32_t)std::floor(psiR * cpr / (2 * PI_F));

    // ---- controller ----
    Output cmd = bc.step(in);
    pipe.push_back(cmd);
    Output d = pipe[pipe.size() - 1 - pp.delay];
    pipe.erase(pipe.begin());
    double scale = std::pow(2.0, pp.pwmBits) - 1;
    uApplied.uL = std::round(dutyFromCommand(d.uL, (float)pp.dead) * scale) / scale;
    uApplied.uR = std::round(dutyFromCommand(d.uR, (float)pp.dead) * scale) / scale;

    // ---- metrics ----
    bool running = bc.state() == State::RUNNING;
    if (tFall < 0 && std::fabs(pl.th) > 35 * DEG) tFall = t;
    if (running && t > 1.5) {
      double thd_ = bc.debug().theta / DEG;
      sumTh2 += (pl.th / DEG) * (pl.th / DEG); nTh++;
      maxTh = std::max(maxTh, std::fabs(pl.th / DEG));
      if (t > 3.0 && t < 4.5) maxThPush = std::max(maxThPush, std::fabs(pl.th / DEG));
      double du = (cmd.uL + cmd.uR) * 0.5 - uPrev;
      sumDu2 += du * du; nDu++;
      sumU2 += 0.25 * (cmd.uL + cmd.uR) * (cmd.uL + cmd.uR);
      estErr2 += (thd_ - pl.th / DEG) * (thd_ - pl.th / DEG); nEst++;
      if (t > 6 && t < 17) { double e = vref - pl.xd; sumVe2 += e * e; nV++; }
      if (t > 18 && t < 21) { double e = yref - pl.yawd; sumYe2 += e * e; nY++; }
    }
    uPrev = (cmd.uL + cmd.uR) * 0.5;
    if (csv && n % 2 == 0)
      fprintf(csv, "%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%d\n", t, bc.debug().theta / DEG,
              pl.th / DEG, bc.debug().v, pl.xd, vref, uPrev, pl.x, bc.debug().heading, pl.yaw,
              bc.debug().thetaRef / DEG, yref, (int)bc.state());
  }
  if (csv) fclose(csv);
  bool fell = tFall >= 0;
  printf("fell=%d tfall=%.2f rmsTheta=%.4f maxTheta=%.3f maxThetaPush=%.3f jitter=%.5f uRms=%.4f rmsVerr=%.4f "
         "rmsYawErr=%.4f estErr=%.4f x=%.3f xErr=%.3f\n",
         fell ? 1 : 0, tFall, nTh ? std::sqrt(sumTh2 / nTh) : 99.0, maxTh, maxThPush, nDu ? std::sqrt(sumDu2 / nDu) : 9.0,
         nTh ? std::sqrt(sumU2 / nTh) : 9.0, nV ? std::sqrt(sumVe2 / nV) : 9.0, nY ? std::sqrt(sumYe2 / nY) : 9.0,
         nEst ? std::sqrt(estErr2 / nEst) : 9.0, pl.x, std::fabs(pl.x - 0.6));
  return 0;
}
