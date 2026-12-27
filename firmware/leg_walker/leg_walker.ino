/*
  Biped lower body walker - ESP8266 NodeMCU + PCA9685 + 14x MG90S (7 per leg)   v2 (tuned)

  GAIT
    Human-like sagittal gait: heel strike -> flat foot -> heel rise while the foot is unloaded -> swing -> reach.
    Swing foot leaves and lands moving backward at ground speed (zero scuffing), all curves are C1-smooth.
    This leg has no hip-roll joint, so the body is tilted onto the stance foot with the ANKLE ROLL servos.
    The ankle-roll servo is the weak link: it needs about (robot weight x 38 mm) of torque when the body tilts.
    An MG90S (2 kg*cm) therefore limits the WHOLE ROBOT to about 450 g.  Heavier -> the roll servo stalls/overheats.

  PRESETS (tuned with a speed/torque model of the MG90S, 450 g robot)
    NATURAL  1.20 s cycle, 36 mm step, ~50 mm/s   (default - smoother, straighter knees)
    QUICK    1.15 s cycle, 36 mm step, ~54 mm/s   (bent knees, lower foot lift)
    SHORT    0.66 s cycle, 27 mm step, ~72 mm/s   (steps before the body can fall sideways)

  WIRING
    NodeMCU D2 (GPIO4) -> PCA9685 SDA      NodeMCU D1 (GPIO5) -> PCA9685 SCL
    NodeMCU 3V3 -> PCA9685 VCC             NodeMCU GND -> PCA9685 GND  (common ground with the servo supply)
    Servo power: 5-6 V, 5 A+ BEC/supply -> PCA9685 V+ terminal (never from the NodeMCU), 1000 uF across V+.
    Power the NodeMCU on its own 5 V -> VIN so servo current spikes cannot reset it.
    PCA9685 channels: left leg 0..6, right leg 8..14 (hip, yaw, kneeA, kneeB, ankle pitch, ankle roll, toe)

  ARDUINO IDE: board "NodeMCU 1.0 (ESP-12E Module)", library "Adafruit PWM Servo Driver Library".
  USE: join WiFi "BipedBot" (password walker1234), open http://192.168.4.1
       or Serial Monitor 115200:  c centre | k check signs | s stand | w walk | f fast walk | h short quick steps | p stop walking | x relax

  FIRST RUN (robot held in the air!): c -> fit horns -> k (watch each joint, flip signs in CFG if told to) -> s -> fix offsets
  until legs are straight and feet flat -> only then w.
*/
#ifndef HOST_TEST
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#endif
#include <math.h>
#include <stdio.h>
#include <stdint.h>

const float ROBOT_MASS_G = 450.0f;           // set your real robot weight

// ---------------------------------------------------------------- geometry (mm) - matches the printed legs
const float L_THIGH = 70.0f, L_SHIN = 70.0f;
const float SPACING = 76.0f;                 // leg centre to leg centre
const float ROLL_DROP = 162.0f;              // hip axis to ankle-roll axis
const float HCOM = 90.0f;                    // centre of mass above the hip axis (adjust to your torso)

// ---------------------------------------------------------------- joints and servo map
enum { HIP, YAW, KNEE_A, KNEE_B, ANK_P, ANK_R, TOE, NJ };
enum Mode { RELAX, CENTER, STAND, WALK, STOPPING };  // up here: the Arduino IDE needs it before the first function
struct Pose  { float j[2][NJ]; };                    // [0] = left leg, [1] = right leg, degrees
struct Servo { uint8_t ch; int8_t sign; float off; };

// servo angle = 90 + sign * joint_deg + off.
// The right leg is a mirror image: pitch joints (hip, knee, ankle pitch, toe) point their shafts the opposite way,
// yaw and ankle roll shafts point the same way.  Use 'k' (check signs) to confirm, flip a sign here if a joint moves backwards.
Servo CFG[2][NJ] = {
  { {0,+1,0},{1,+1,0},{2,+1,0},{3,-1,0},{4,+1,0},{5,-1,0},{6,+1,0} },      // left
  { {8,-1,0},{9,+1,0},{10,-1,0},{11,+1,0},{12,-1,0},{13,-1,0},{14,-1,0} }   // right
};
const float LIM[NJ][2] = { {-50,50},{-20,20},{0,100},{0,100},{-45,45},{-20,20},{-5,40} };
const float SLEW_DPS = 300.0f;               // never command a servo faster than this (deg/s)
const unsigned DT_MS = 20;                   // 50 Hz

// ---------------------------------------------------------------- gait presets
struct Gait {
  float T, S, H, lift, st;                   // cycle s, step mm, hip height mm, foot lift mm, stance fraction
  float bob, lean;                           // pelvis bob mm, forward torso lean deg
  float roll, rollPhase;                     // sideways tilt: 1 = body right over the foot; phase in cycles, + = earlier
};
const Gait GAIT_NATURAL = {1.20f, 36.0f, 133.0f, 12.0f, 0.60f, 2.0f,  3.0f, 1.00f,  0.00f};
const Gait GAIT_QUICK   = {1.15f, 36.0f, 130.0f, 10.0f, 0.58f, 2.0f,  3.0f, 1.00f,  0.00f};
const Gait GAIT_SHORT   = {0.66f, 27.0f, 130.0f, 10.7f, 0.57f, 3.6f, -1.8f, 1.09f, -0.08f};   // searched in a physics simulation
Gait GT = GAIT_NATURAL;

// ---------------------------------------------------------------- maths
static float smoothf(float x) { if (x < 0) x = 0; if (x > 1) x = 1; return x * x * (3 - 2 * x); }

static float keyed(float ph, const float *K, const float *V, int n) {       // smooth-step through key points (C1)
  for (int i = 0; i < n - 1; i++)
    if (ph <= K[i + 1]) return V[i] + (V[i + 1] - V[i]) * smoothf((ph - K[i]) / (K[i + 1] - K[i]));
  return V[n - 1];
}

// ankle target (ax forward, az negative down) in hip frame -> thigh angle, knee flexion, ankle angle (deg)
static void legIK(float ax, float az, float footPitch, float &th, float &knee, float &ank) {
  float d = sqrtf(ax * ax + az * az), dmax = L_THIGH + L_SHIN - 0.5f;
  if (d > dmax) d = dmax;
  float c = (L_THIGH * L_THIGH + L_SHIN * L_SHIN - d * d) / (2 * L_THIGH * L_SHIN);
  if (c > 1) c = 1;
  if (c < -1) c = -1;
  float phi   = (float)M_PI - acosf(c);
  float alpha = atan2f(ax, -az);
  float beta  = atan2f(L_SHIN * sinf(phi), L_THIGH + L_SHIN * cosf(phi));
  float r2d = 180.0f / (float)M_PI;
  th = (alpha + beta) * r2d; knee = phi * r2d;
  ank = footPitch - th + knee;                                         // foot keeps the requested world pitch
}

// one leg at its own phase; amp (0..1) scales everything so amp=0 is the standing pose
static void legTargets(float ph, float amp, float *out) {
  const float st = GT.st;
  float S = GT.S * amp, ax, az;
  if (ph < st) {                                                         // stance: ankle slides back under the hip
    float s = ph / st;
    ax = S / 2 - S * s;
    float sn = sinf((float)M_PI * s);
    az = -GT.H + GT.bob * amp * sn * sn;
  } else {                                                               // swing: Hermite path, speed matches ground speed at both ends
    float s = (ph - st) / (1 - st);
    float v = -S / (st * GT.T);                                          // mm/s of the ankle relative to the hip during stance
    float m = v * (1 - st) * GT.T;                                       // same velocity as Hermite slope
    float s2 = s * s, s3 = s2 * s;
    ax = (2*s3 - 3*s2 + 1) * (-S / 2) + (s3 - 2*s2 + s) * m + (-2*s3 + 3*s2) * (S / 2) + (s3 - s2) * m;
    float sn = sinf((float)M_PI * s);
    az = -GT.H + GT.lift * amp * sn * sn;
  }
  const float KP[7] = {0.0f, 0.10f, st - 0.16f, st, st + 0.12f, 0.90f, 1.0f};
  const float VP[7] = {8.0f, 0.0f, 0.0f, -12.0f, -4.0f, 6.0f, 8.0f};     // heel strike -> flat -> heel rise (unloaded) -> reach
  const float KT[6] = {0.0f, st - 0.16f, st, st + 0.12f, st + 0.26f, 1.0f};
  const float VT[6] = {0.0f, 0.0f, 10.0f, 3.0f, 0.0f, 0.0f};              // toe bends up for push-off
  float pitch = amp * keyed(ph, KP, VP, 7), th, knee, ank;
  legIK(ax, az, pitch, th, knee, ank);
  out[HIP] = th - GT.lean; out[KNEE_A] = out[KNEE_B] = knee; out[ANK_P] = ank;
  out[TOE] = amp * keyed(ph, KT, VT, 6);
  out[YAW] = 0; out[ANK_R] = 0;
}

static Pose poseAt(float t, float amp) {
  float ph = fmodf(t / GT.T, 1.0f);
  float A = atanf((SPACING / 2) / (ROLL_DROP + HCOM)) * 180.0f / (float)M_PI;      // tilt that puts the body over one foot
  float roll = GT.roll * A * amp * sinf(2 * (float)M_PI * (ph + GT.rollPhase));                                // + = onto the LEFT foot; feet land when upright
  Pose p;
  for (int l = 0; l < 2; l++) {
    legTargets(fmodf(ph + (l ? 0.5f : 0.0f), 1.0f), amp, p.j[l]);
    p.j[l][ANK_R] = roll;
  }
  return p;
}
static Pose standPose() { return poseAt(0, 0); }

static Pose lerpPose(const Pose &a, const Pose &b, float k) {
  Pose o;
  for (int l = 0; l < 2; l++) for (int j = 0; j < NJ; j++) o.j[l][j] = a.j[l][j] + (b.j[l][j] - a.j[l][j]) * k;
  return o;
}

#ifndef HOST_TEST
// ---------------------------------------------------------------- hardware
Adafruit_PWMServoDriver pwm(0x40);
ESP8266WebServer server(80);
float servoAng[2][NJ];                       // last commanded servo angle, -1 = unknown

static void servoWrite(uint8_t ch, float deg) {
  if (deg < 0) deg = 0;
  if (deg > 180) deg = 180;
  float us = 500.0f + deg * (1900.0f / 180.0f);                          // MG90S 500..2400 us
  pwm.setPWM(ch, 0, (uint16_t)(us * 4096.0f / 20000.0f));
}
static void applyPose(const Pose &p) {
  const float maxStep = SLEW_DPS * DT_MS / 1000.0f;
  for (int l = 0; l < 2; l++)
    for (int j = 0; j < NJ; j++) {
      float a = p.j[l][j];
      if (a < LIM[j][0]) a = LIM[j][0];
      if (a > LIM[j][1]) a = LIM[j][1];
      float target = 90.0f + CFG[l][j].sign * a + CFG[l][j].off, &last = servoAng[l][j];
      if (last >= 0) {
        if (target > last + maxStep) target = last + maxStep;
        if (target < last - maxStep) target = last - maxStep;
      }
      last = target;
      servoWrite(CFG[l][j].ch, target);
    }
}
static void releaseAll() { for (int c = 0; c < 16; c++) pwm.setPWM(c, 0, 4096); for (int l = 0; l < 2; l++) for (int j = 0; j < NJ; j++) servoAng[l][j] = -1; }
static void centerAll()  { for (int l = 0; l < 2; l++) for (int j = 0; j < NJ; j++) { servoWrite(CFG[l][j].ch, 90); servoAng[l][j] = 90; } }

// ---------------------------------------------------------------- state machine
Mode mode = RELAX;
Pose cur, blendFrom;
unsigned long modeT0 = 0, blendT0 = 0, stopT0 = 0, lastTick = 0;
const float BLEND_S = 2.0f;

static void setMode(Mode m) {
  blendFrom = cur; blendT0 = modeT0 = millis(); mode = m;
  if (m == RELAX)  releaseAll();
  if (m == CENTER) centerAll();
  Serial.printf("mode %d\n", (int)m);
}
static void startWalk(const Gait &g) { if (mode == STAND || mode == RELAX || mode == CENTER) { GT = g; cur = standPose(); setMode(WALK); } }
static void stopWalk() { if (mode == WALK) { stopT0 = millis(); mode = STOPPING; Serial.println("stopping (one cycle)"); } }

static void tick() {
  if (mode == RELAX || mode == CENTER) return;
  float now = millis(), t = (now - modeT0) / 1000.0f;
  if (mode == WALK)          cur = poseAt(t, smoothf(t / GT.T));                         // eases in over the first cycle
  else if (mode == STOPPING) {
    float k = (now - stopT0) / 1000.0f / GT.T;
    cur = poseAt(t, 1.0f - smoothf(k));                                                  // eases out over one cycle
    if (k >= 1.0f) { mode = STAND; blendFrom = cur; blendT0 = millis(); Serial.println("stand"); }
  } else cur = lerpPose(blendFrom, standPose(), smoothf((now - blendT0) / 1000.0f / BLEND_S));
  applyPose(cur);
}

// guided sign check: wiggle each joint +12 deg, say what you should see. Robot held in the air!
static void checkSigns() {
  const char *name[2] = {"LEFT", "RIGHT"};
  struct T { int j, j2; const char *label, *expect; } tests[] = {
    {HIP,   -1,    "hip",        "thigh swings FORWARD"},
    {KNEE_A, KNEE_B, "knee",     "shin folds BACKWARD (heel toward the bottom); if the knee buzzes, one knee sign is wrong"},
    {ANK_P, -1,    "ankle pitch", "toes tilt UP"},
    {ANK_R, -1,    "ankle roll", "leg above the foot leans toward the robot's LEFT (sole turns toward the right)"},
    {TOE,   -1,    "toe",        "toe plate bends UP"}};
  for (int l = 0; l < 2; l++)
    for (auto &t : tests) {
      Pose p = standPose(); p.j[l][t.j] += 12; if (t.j2 >= 0) p.j[l][t.j2] += 12;
      Serial.printf("%s %s +12 deg: expect %s. Wrong? flip the sign in CFG.\n", name[l], t.label, t.expect);
      for (int i = 0; i < 75; i++) { cur = lerpPose(standPose(), p, smoothf(i / 50.0f)); applyPose(cur); delay(DT_MS); }
      Pose s = standPose();
      for (int i = 0; i < 50; i++) { cur = lerpPose(p, s, smoothf(i / 50.0f)); applyPose(cur); delay(DT_MS); }
    }
  Serial.println("check done");
}

static void page() {
  server.send(200, "text/html",
    "<meta name=viewport content='width=device-width'><style>a{display:block;margin:10px;padding:18px;"
    "background:#2b6cb0;color:#fff;font:22px sans-serif;text-align:center;text-decoration:none;border-radius:10px}</style>"
    "<a href=/center>1 CENTRE (90&deg;)</a><a href=/check>2 CHECK SIGNS</a><a href=/stand>3 STAND</a>"
    "<a href=/walk>WALK</a><a href=/fast style='background:#2f855a'>WALK FAST</a><a href=/short style='background:#2f855a'>WALK SHORT</a><a href=/stop style='background:#b7791f'>STOP (graceful)</a>"
    "<a href=/relax style='background:#c53030'>RELAX (limp)</a>");
}
static void route(const char *path, void (*fn)()) { server.on(path, [fn]() { fn(); server.sendHeader("Location", "/"); server.send(303); }); }

void setup() {
  Serial.begin(115200);
  Wire.begin(4, 5);                                    // SDA = D2 (GPIO4), SCL = D1 (GPIO5)
  Wire.setClock(400000);
  pwm.begin(); pwm.setPWMFreq(50);
  cur = blendFrom = standPose();
  releaseAll();
  WiFi.mode(WIFI_AP); WiFi.softAP("BipedBot", "walker1234");
  server.on("/", page);
  route("/center", []() { setMode(CENTER); }); route("/stand", []() { setMode(STAND); });
  route("/walk", []() { startWalk(GAIT_NATURAL); }); route("/fast", []() { startWalk(GAIT_QUICK); });
  route("/short", []() { startWalk(GAIT_SHORT); });
  route("/stop", []() { stopWalk(); }); route("/relax", []() { setMode(RELAX); });
  route("/check", []() { checkSigns(); });
  server.begin();
  if (ROBOT_MASS_G > 460) Serial.println("WARNING: robot heavier than ~450 g - the ankle-roll servos will stall during the weight shift.");
  Serial.println("Ready: http://192.168.4.1   serial: c k s w f h p x");
}

void loop() {
  server.handleClient();
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'c') setMode(CENTER); else if (c == 's') setMode(STAND);
    else if (c == 'w') startWalk(GAIT_NATURAL); else if (c == 'f') startWalk(GAIT_QUICK);
    else if (c == 'h') startWalk(GAIT_SHORT);
    else if (c == 'p') stopWalk(); else if (c == 'x') setMode(RELAX); else if (c == 'k') checkSigns();
  }
  if (millis() - lastTick >= DT_MS) { lastTick = millis(); tick(); }
}

#else
// ---------------------------------------------------------------- host self-test (g++ -DHOST_TEST)
static void report(const char *label, const Gait &g) {
  GT = g;
  float lo[NJ], hi[NJ], vmax[NJ] = {0}; Pose prev = poseAt(0, 1);
  for (int k = 0; k < NJ; k++) { lo[k] = 1e9f; hi[k] = -1e9f; }
  float tiltErr = 0;
  for (float t = 0; t < GT.T; t += 0.005f) {
    Pose p = poseAt(t, 1.0f);
    for (int l = 0; l < 2; l++) for (int k = 0; k < NJ; k++) {
      if (p.j[l][k] < lo[k]) lo[k] = p.j[l][k];
      if (p.j[l][k] > hi[k]) hi[k] = p.j[l][k];
      float v = fabsf(p.j[l][k] - prev.j[l][k]) / 0.005f; if (v > vmax[k]) vmax[k] = v;
    }
    prev = p;
    float ph = fmodf(t / GT.T, 1.0f);
    if (ph > 0.10f && ph < GT.st - 0.16f) { float e = fabsf((p.j[0][HIP] + GT.lean) - p.j[0][KNEE_A] + p.j[0][ANK_P]); if (e > tiltErr) tiltErr = e; }
  }
  printf("%s: T=%.2f S=%.0f H=%.0f lift=%.0f st=%.2f  speed %.0f mm/s\n", label, GT.T, GT.S, GT.H, GT.lift, GT.st, GT.S / (GT.st * GT.T));
  const char *n[NJ] = {"hip","yaw","knee","knee_b","ank_pitch","ank_roll","toe"};
  for (int k = 0; k < NJ; k++) if (k != KNEE_B) printf("   %-10s %7.1f .. %6.1f  peak %4.0f deg/s %s\n", n[k], lo[k], hi[k], vmax[k],
        (lo[k] < LIM[k][0] || hi[k] > LIM[k][1]) ? " <-- OUTSIDE LIMITS" : "");
  printf("   flat-foot tilt error in mid-stance %.4f deg\n", tiltErr);
}
int main() {
  report("NATURAL", GAIT_NATURAL);
  report("QUICK  ", GAIT_QUICK);
  report("SHORT  ", GAIT_SHORT);
  GT = GAIT_NATURAL; Pose s = standPose();
  printf("stand pose: hip %.1f knee %.1f ankle %.1f roll %.1f toe %.1f\n", s.j[0][HIP], s.j[0][KNEE_A], s.j[0][ANK_P], s.j[0][ANK_R], s.j[0][TOE]);
}
#endif
