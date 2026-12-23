#include "racer_buggy.hpp"

#include <math.h>

namespace Racer {
namespace Buggy {

namespace {

// Geometry matching RacerGame (src/racer_game.cpp)
constexpr float kUnitsPerMetre = 1.22F;
constexpr float kGravity = 9.81F * kUnitsPerMetre;  // 11.9682 u/s^2
constexpr float kHalfTrack = 0.915F;
constexpr float kAxleFrontZ = 1.47F;
constexpr float kAxleRearZ = -1.824F;
constexpr float kWheelX[4] = {-kHalfTrack, kHalfTrack, -kHalfTrack, kHalfTrack};
constexpr float kWheelZ[4] = {kAxleRearZ, kAxleRearZ, kAxleFrontZ, kAxleFrontZ};

// Fixed physics substep: 240 Hz (4 substeps per 60 Hz frame)
constexpr float kSubDt = 1.0F / 240.0F;
constexpr int kMaxSubSteps = 8;

// Suspension datum: at design ride height (carPos.y = ground + radius),
// physics compression is kStaticSag, which maps to kDesignSag visually.
constexpr float kRestDroop = 0.095F;  // full droop below carPos (u)
constexpr float kDesignSag = 0.06F;

// CoG offset in car-local coordinates (relative to carPos):
// Slightly above hub height (+0.26 u) for authentic weight transfer & body roll,
// and slightly behind carPos (-0.12 u) for ~52/48 front/rear weight balance.
constexpr float kCogY = 0.26F;
constexpr float kCogZ = -0.12F;

// Normalized rigid-body inertia (mass = 1.0; forces are accelerations in u/s^2).
// Real RX-8 / desert ute radii of gyration scaled by kUnitsPerMetre:
//   Ix (pitch): ~1.35 m -> 1.65 u -> I_pitch = 2.72
//   Iz (roll):  ~0.68 m -> 0.83 u -> I_roll  = 0.72
//   Iy (yaw):   ~1.42 m -> 1.73 u -> I_yaw   = 2.85
constexpr float kInvIPitch = 1.0F / 2.72F;
constexpr float kInvIRoll = 1.0F / 0.78F;
constexpr float kInvIYaw = 1.0F / 2.65F;

// Reference stock corner spring (~55) scaled to give natural ride frequency ~1.9 Hz
// (4 corners * kSpring = ~135 s^-2 -> static sag = g / 135 ≈ 0.089 u).
constexpr float kSpringScale = 0.62F;
constexpr float kBumpScale = 0.085F;
constexpr float kReboundScale = 0.072F;
constexpr float kArbStiffness = 26.0F;  // anti-roll bar force per unit delta compression

// Drivetrain: 5-speed automatic + Reverse
constexpr float kIdleRpm = 1000.0F;
constexpr float kRedlineRpm = 7200.0F;
constexpr float kUpshiftRpm = 6350.0F;
constexpr float kDownshiftRpm = 2500.0F;
// Gear ratios (final drive baked in) tuned for ~26 u/s (~21.3 m/s, ~77 km/h) on snow
constexpr float kGearRatios[6] = {
    -15.0F,  // index 0 -> Reverse (gear == -1)
    16.5F,   // 1st
    11.6F,   // 2nd
    8.4F,    // 3rd
    6.4F,    // 4th
    4.9F     // 5th
};
constexpr float kPeakEngineTorque = 1.38F;  // normalized wheel-accel units at ratio=1

// Surface properties: {gripMult, rollingDrag}
struct SurfProps {
  float grip;
  float rollDrag;
};

constexpr SurfProps kSurfProps[5] = {
    {0.72F, 0.050F},  // SurfaceSnow (loose snow)
    {0.88F, 0.032F},  // SurfacePackedSnow
    {0.98F, 0.030F},  // SurfaceSoil
    {0.84F, 0.044F},  // SurfaceRubble
    {1.15F, 0.020F},  // SurfaceRock
};

inline float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

inline float wrapPi(float a) {
  constexpr float kPi = 3.14159265F;
  constexpr float kTwoPi = 6.2831853F;
  while (a > kPi) a -= kTwoPi;
  while (a < -kPi) a += kTwoPi;
  return a;
}

inline float dot3(const float a[3], const float b[3]) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

inline void cross3(const float a[3], const float b[3], float out[3]) {
  out[0] = a[1] * b[2] - a[2] * b[1];
  out[1] = a[2] * b[0] - a[0] * b[2];
  out[2] = a[0] * b[1] - a[1] * b[0];
}

inline void norm3(float v[3]) {
  float l2 = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
  if (l2 > 1.0e-10F) {
    float inv = 1.0F / sqrtf(l2);
    v[0] *= inv;
    v[1] *= inv;
    v[2] *= inv;
  }
}

// Smooth Pacejka-like grip curve:
//   rises smoothly to peak 1.0 at u = 1.0, then decays gently toward 0.78
//   for progressive, controllable slides/drifts.
inline float tireCurve(float u) {
  if (u <= 0.0F) return 0.0F;
  if (u <= 1.0F) {
    // Smooth rise: 2u / (1 + u^2), peak 1.0 at u = 1
    return (2.0F * u) / (1.0F + u * u);
  }
  // Progressive slide decay past peak, asymptoting to 0.78
  float ex = u - 1.0F;
  return 0.78F + 0.22F / (1.0F + 0.85F * ex * ex);
}

// Smooth engine torque curve vs RPM (0.55..1.00, peaking at 4500 RPM)
inline float engineTorqueCurve(float rpm) {
  float x = (rpm - 4500.0F) / 3400.0F;
  float t = 1.0F - 0.42F * x * x;
  if (rpm > 6800.0F) {
    float cut = 1.0F - (rpm - 6800.0F) / 600.0F;
    if (cut < 0.0F) cut = 0.0F;
    t *= cut;
  }
  return clampf(t, 0.0F, 1.0F);
}

// Sample terrain height and approximate surface normal at (x, z)
inline float sampleTerrain(float x, float z, TerrainFn terrain, void* ctx,
                           float normalOut[3], SurfaceKind* surfOut) {
  float h = terrain(x, z, surfOut, ctx);
  constexpr float kEps = 0.35F;
  float hx = terrain(x + kEps, z, nullptr, ctx);
  float hz = terrain(x, z + kEps, nullptr, ctx);
  // Tangent X = (kEps, hx - h, 0), Tangent Z = (0, hz - h, kEps)
  // Upward normal = (-(hx-h), kEps, -(hz-h))
  normalOut[0] = -(hx - h);
  normalOut[1] = kEps;
  normalOut[2] = -(hz - h);
  norm3(normalOut);
  return h;
}

void subStep(State* s, float dt, const Input& in, const CornerConfig corners[4],
             const WorldParams& world, TerrainFn terrain, void* terrainCtx) {
  float fwd[3], right[3], up[3];
  basis(s->yaw, s->pitch, s->roll, fwd, right, up);

  // Speed-sensitive steering: full lock at low speed, calmer at high speed
  float vFwd = s->vx * fwd[0] + s->vy * fwd[1] + s->vz * fwd[2];
  float absSpeed = fabsf(vFwd);
  float maxSteer = 0.56F / (1.0F + 0.032F * absSpeed);
  float wantSteer = -clampf(in.steer, -1.0F, 1.0F) * maxSteer;
  float steerRate = 1.0F - expf(-11.0F * dt);
  s->steerAngle += (wantSteer - s->steerAngle) * steerRate;

  // Automatic transmission + reverse logic (compatible with CONTROLS.txt:
  // L2 brakes, and once nearly stopped L2 reverses)
  if (s->shiftCooldown > 0.0F) {
    s->shiftCooldown -= dt;
    if (s->shiftCooldown < 0.0F) s->shiftCooldown = 0.0F;
  }

  bool wantReverse = false;
  float driveThrottle = clampf(in.throttle, 0.0F, 1.0F);
  float serviceBrake = clampf(in.brake, 0.0F, 1.0F);
  if (serviceBrake > 0.05F && driveThrottle < 0.05F && vFwd < 0.65F) {
    wantReverse = true;
    driveThrottle = serviceBrake * 0.72F;
    serviceBrake = 0.0F;
  } else if (driveThrottle > 0.05F && vFwd < -0.65F) {
    // Pressing gas while rolling backward brakes first
    serviceBrake = driveThrottle;
    driveThrottle = 0.0F;
  }

  if (wantReverse) {
    s->gear = -1;
  } else {
    if (s->gear < 1) s->gear = 1;
    if (s->shiftCooldown <= 0.0F) {
      if (s->engineRpm > kUpshiftRpm && s->gear < 5 && driveThrottle > 0.1F) {
        s->gear++;
        s->shiftCooldown = 0.28F;
      } else if (s->engineRpm < kDownshiftRpm && s->gear > 1) {
        s->gear--;
        s->shiftCooldown = 0.22F;
      }
    }
  }

  // Compute wheel-to-engine RPM from driven wheels (AWD average)
  float avgWheelOmega = 0.25F * (s->wheels[0].omega + s->wheels[1].omega +
                                 s->wheels[2].omega + s->wheels[3].omega);
  int gIdx = (s->gear == -1) ? 0 : clampf(static_cast<float>(s->gear), 1.0F, 5.0F);
  float ratio = kGearRatios[gIdx];
  float wheelRpm = fabsf(avgWheelOmega * ratio) * (60.0F / 6.2831853F);
  float targetRpm = kIdleRpm + wheelRpm + driveThrottle * 650.0F;
  targetRpm = clampf(targetRpm, kIdleRpm, kRedlineRpm);
  s->engineRpm += (targetRpm - s->engineRpm) * (1.0F - expf(-14.0F * dt));

  // Total drive torque (normalized)
  float engTorque = kPeakEngineTorque * engineTorqueCurve(s->engineRpm) *
                    driveThrottle * ratio;
  // Engine braking when off throttle
  float engBrake = (driveThrottle < 0.05F) ? 0.35F : 0.0F;

  // Accumulate world force (acceleration, since mass = 1) and car-frame torques
  float force[3] = {0.0F, -kGravity, 0.0F};
  float tauYaw = 0.0F;
  float tauPitch = 0.0F;
  float tauRoll = 0.0F;

  const float cy0 = cosf(s->yaw);
  const float sy0 = sinf(s->yaw);
  const float rHoriz[3] = {cy0, 0.0F, -sy0};

  // Helper: apply world force F at car-local offset (lx, ly, lz) from CoG
  // Exact left-handed Euler-axis torques matching carBasis(yaw, pitch, roll):
  //   yaw   about (0, 1, 0):  +dot(rW x F, worldUp)
  //   pitch about rHoriz:     -dot(rW x F, rHoriz)
  //   roll  about body fwd:   -dot(rW x F, fwd)
  auto applyForceAtLocal = [&](const float F[3], float lx, float ly, float lz) {
    force[0] += F[0];
    force[1] += F[1];
    force[2] += F[2];
    float rW[3] = {
        right[0] * lx + up[0] * ly + fwd[0] * lz,
        right[1] * lx + up[1] * ly + fwd[1] * lz,
        right[2] * lx + up[2] * ly + fwd[2] * lz,
    };
    float rxF[3];
    cross3(rW, F, rxF);
    tauYaw += rxF[1];
    tauPitch -= dot3(rxF, rHoriz);
    tauRoll -= dot3(rxF, fwd);
  };

  // --- Pass 1: 4 wheel raycasts & suspension compression ---
  float suspForce[4] = {0.0F, 0.0F, 0.0F, 0.0F};
  float wNormal[4][3];
  float wLocalX[4], wLocalY[4], wLocalZ[4];
  int grounded = 0;

  // Only cast wheels when buggy is not completely upside down
  bool wheelsCanTouch = (up[1] > 0.15F);

  for (int i = 0; i < 4; i++) {
    WheelState& w = s->wheels[i];
    const CornerConfig& cfg = corners[i];
    float wx = kWheelX[i];
    float wz = kWheelZ[i];

    // Wheel mount point in world space (at carPos datum, hub height)
    float mx = s->x + right[0] * wx + fwd[0] * wz;
    float my = s->y + right[1] * wx + fwd[1] * wz;
    float mz = s->z + right[2] * wx + fwd[2] * wz;

    // Raycast downward along -up to full droop + tire radius
    float maxRay = kRestDroop + cfg.tireRadius;
    float tipX = mx - up[0] * maxRay;
    float tipZ = mz - up[2] * maxRay;

    SurfaceKind surf = SurfaceSnow;
    float gY = sampleTerrain(tipX, tipZ, terrain, terrainCtx, wNormal[i], &surf);
    w.surface = surf;

    // Distance along world Y from mount to ground, projected onto up.y
    float uy = up[1] > 0.35F ? up[1] : 0.35F;
    float distAlongUp = (my - gY) / uy;
    float comp = maxRay - distAlongUp;

    w.prevComp = w.compression;

    if (wheelsCanTouch && comp > 0.0F) {
      w.grounded = true;
      grounded++;

      float bumpStop = 0.0F;
      float clampedComp = comp;
      if (comp > cfg.travel) {
        // Progressive bumpstop prevents chassis bottoming explosion
        float over = comp - cfg.travel;
        bumpStop = over * 260.0F;
        clampedComp = cfg.travel;
      }
      w.compression = clampedComp;

      // Suspension velocity along chassis up
      float compVel = (w.compression - w.prevComp) / dt;
      // Add direct rigid-body mount vertical velocity for crisp damping
      float rx = wx;
      float rz = wz - kCogZ;
      // Mount velocity along up: dot(v, up) + pitchVel*rz - rollVel*rx
      float mountVUp = dot3(&s->vx, up) + s->pitchVel * rz - s->rollVel * rx;
      // compVel > 0 means compressing (mount moving down -> mountVUp < 0)
      float dampVel = -mountVUp;
      // Blend finite-diff and analytic velocity for smooth terrain traversal
      float vComp = 0.5F * (compVel + dampVel);

      float kEff = cfg.effectiveK * kSpringScale;
      float cDamp = (vComp >= 0.0F) ? (cfg.bump * kBumpScale)
                                    : (cfg.rebound * kReboundScale);
      float fSusp = kEff * clampedComp + cDamp * vComp + bumpStop;
      if (fSusp < 0.0F) fSusp = 0.0F;
      suspForce[i] = fSusp;

      // Contact patch world position & local offset from CoG
      float hubOff = -(kRestDroop - clampedComp);
      w.contactX = mx + up[0] * (hubOff - cfg.tireRadius);
      w.contactY = gY;
      w.contactZ = mz + up[2] * (hubOff - cfg.tireRadius);
      wLocalX[i] = wx;
      wLocalY[i] = hubOff - cfg.tireRadius - kCogY;
      wLocalZ[i] = wz - kCogZ;
    } else {
      w.grounded = false;
      // Smoothly droop toward 0 when airborne
      float droopRate = 1.0F - expf(-16.0F * dt);
      w.compression += (0.0F - w.compression) * droopRate;
      if (w.compression < 1.0e-4F) w.compression = 0.0F;
      w.normalLoad = 0.0F;
      w.slipRatio = 0.0F;
      w.slipAngle = 0.0F;
      w.contactX = tipX;
      w.contactY = my - up[1] * maxRay;
      w.contactZ = tipZ;
      wLocalX[i] = wx;
      wLocalY[i] = -kRestDroop - cfg.tireRadius - kCogY;
      wLocalZ[i] = wz - kCogZ;
    }
  }

  // --- Anti-roll bars (swayConnected[0] = front 2/3, swayConnected[1] = rear 0/1) ---
  if (in.swayRear && (s->wheels[0].grounded || s->wheels[1].grounded)) {
    float diff = s->wheels[0].compression - s->wheels[1].compression;
    float fArb = diff * kArbStiffness;
    if (s->wheels[0].grounded) suspForce[0] += fArb;
    if (s->wheels[1].grounded) suspForce[1] -= fArb;
  }
  if (in.swayFront && (s->wheels[2].grounded || s->wheels[3].grounded)) {
    float diff = s->wheels[2].compression - s->wheels[3].compression;
    float fArb = diff * kArbStiffness;
    if (s->wheels[2].grounded) suspForce[2] += fArb;
    if (s->wheels[3].grounded) suspForce[3] -= fArb;
  }
  for (int i = 0; i < 4; i++) {
    if (suspForce[i] < 0.0F) suspForce[i] = 0.0F;
    s->wheels[i].normalLoad = suspForce[i];
  }

  // --- Pass 2: Apply suspension & tire forces ---
  // AWD torque split: 35% front (17.5% each), 65% rear (32.5% each)
  constexpr float kDriveSplit[4] = {0.325F, 0.325F, 0.175F, 0.175F};
  // Brake bias: 62% front, 38% rear
  constexpr float kBrakeSplit[4] = {0.19F, 0.19F, 0.31F, 0.31F};
  constexpr float kMaxBrakeForce = 28.0F;

  for (int i = 0; i < 4; i++) {
    WheelState& w = s->wheels[i];
    const CornerConfig& cfg = corners[i];
    float R = cfg.tireRadius > 0.05F ? cfg.tireRadius : 0.40F;

    if (!w.grounded) {
      // Free-spinning airborne wheel responds to throttle/brakes
      float freeTorque = engTorque * kDriveSplit[i] * 2.4F;
      w.omega += (freeTorque - w.omega * (0.4F + engBrake)) * dt;
      if (serviceBrake > 0.05F || (in.handbrake && i < 2)) {
        w.omega *= expf(-16.0F * dt);
      }
      w.omega = clampf(w.omega, -40.0F, 95.0F);
      w.spin += w.omega * dt;
      continue;
    }

    float Fz = suspForce[i];
    if (Fz <= 1.0e-4F) continue;

    // 1) Normal suspension force along terrain normal (blended with chassis up
    //    for steep terrain stability)
    float fN[3] = {
        wNormal[i][0] * Fz,
        wNormal[i][1] * Fz,
        wNormal[i][2] * Fz,
    };
    applyForceAtLocal(fN, wLocalX[i], wLocalY[i], wLocalZ[i]);

    // 2) Wheel heading in ground tangent plane
    float steer = 0.0F;
    if (i >= 2) {
      // Slight Ackermann steering geometry
      float sideSign = (i == 3) ? 1.0F : -1.0F;
      steer = s->steerAngle * (1.0F + 0.08F * sideSign * s->steerAngle);
    }
    float cs = cosf(steer);
    float ss = sinf(steer);
    // Wheel forward in world space before ground projection
    float wf[3] = {
        fwd[0] * cs + right[0] * ss,
        fwd[1] * cs + right[1] * ss,
        fwd[2] * cs + right[2] * ss,
    };
    // Project onto ground tangent plane perpendicular to wNormal[i]
    float dN = dot3(wf, wNormal[i]);
    wf[0] -= wNormal[i][0] * dN;
    wf[1] -= wNormal[i][1] * dN;
    wf[2] -= wNormal[i][2] * dN;
    norm3(wf);
    // Wheel right in ground tangent plane: up x fwd = right (left-handed!)
    float wr[3];
    cross3(wNormal[i], wf, wr);
    norm3(wr);

    // 3) Contact patch velocity: v_cg + v_rot(local)
    float lx = wLocalX[i], ly = wLocalY[i], lz = wLocalZ[i];
    float vLocR = s->yawRate * lz + s->rollVel * ly;
    float vLocU = s->pitchVel * lz - s->rollVel * lx;
    float vLocF = -s->yawRate * lx - s->pitchVel * ly;
    float vc[3] = {
        s->vx + right[0] * vLocR + up[0] * vLocU + fwd[0] * vLocF,
        s->vy + right[1] * vLocR + up[1] * vLocU + fwd[1] * vLocF,
        s->vz + right[2] * vLocR + up[2] * vLocU + fwd[2] * vLocF,
    };

    float vLong = dot3(vc, wf);
    float vLat = dot3(vc, wr);

    // 4) Tire grip & surface multiplier with subtle load sensitivity
    const SurfProps& sp = kSurfProps[static_cast<int>(w.surface)];
    float fzNom = kGravity * 0.25F;
    float fzEff = Fz / (1.0F + 0.08F * (Fz / fzNom));
    float mu = cfg.tireGrip * sp.grip;
    float maxGrip = mu * fzEff;

    // 5) Longitudinal drive / brake / handbrake target force & wheel spin
    bool rearLock = in.handbrake && (i < 2);
    float fDrive = engTorque * kDriveSplit[i];
    if (rearLock) fDrive = 0.0F;

    float fBrake = 0.0F;
    if (rearLock) {
      fBrake = 16.0F;
    } else if (serviceBrake > 0.01F) {
      fBrake = serviceBrake * kMaxBrakeForce * kBrakeSplit[i];
    }

    // Rolling resistance + tire pressure drag + engine braking
    float fRoll = (sp.rollDrag + cfg.pressureDrag * 0.06F) * Fz +
                  engBrake * 0.35F;

    // Update wheel angular velocity from drive & braking, coupled to ground
    float groundOmega = vLong / R;
    if (rearLock) {
      w.omega *= expf(-35.0F * dt);
    } else {
      // Wheel spin response: drive torque spins wheel, tire traction pulls it toward groundOmega
      float slipErr = w.omega - groundOmega;
      float wheelAccel = (fDrive * 1.45F - slipErr * 14.0F) / R;
      if (fBrake > 0.0F) {
        float bDecel = (fBrake * 2.2F) / R;
        if (w.omega > bDecel * dt) wheelAccel -= bDecel;
        else if (w.omega < -bDecel * dt) wheelAccel += bDecel;
        else w.omega = 0.0F;
      }
      w.omega += wheelAccel * dt;
      w.omega = clampf(w.omega, -40.0F, 95.0F);
    }
    w.spin += w.omega * dt;

    // Longitudinal slip ratio & lateral slip angle
    float denomLong = fabsf(vLong) > 1.4F ? fabsf(vLong) : 1.4F;
    float kappa = (w.omega * R - vLong) / denomLong;
    kappa = clampf(kappa, -2.5F, 2.5F);

    float denomLat = fabsf(vLong) > 1.2F ? fabsf(vLong) : 1.2F;
    float alpha = atan2f(-vLat, denomLat);

    w.slipRatio = kappa;
    w.slipAngle = alpha;

    // Combined friction circle (Pacejka-like peak around kappaPeak=0.18, alphaPeak=0.20 rad)
    constexpr float kKappaPeak = 0.20F;
    constexpr float kAlphaPeak = 0.22F;
    float nx = kappa / kKappaPeak;
    float ny = alpha / kAlphaPeak;

    // Also blend in direct low-speed drive/brake force so creep & hill-hold are crisp
    float comb = sqrtf(nx * nx + ny * ny);
    float fLong = 0.0F;
    float fLat = 0.0F;

    if (comb > 1.0e-4F) {
      float mag = maxGrip * tireCurve(comb);
      fLong = mag * (nx / comb);
      fLat = mag * (ny / comb);
    }

    // Add direct drive torque assistance up to grip limit so low-speed launch is snappy
    if (!rearLock && fabsf(fDrive) > 0.01F) {
      float wantLong = fDrive;
      fLong = 0.45F * fLong + 0.55F * clampf(wantLong, -maxGrip, maxGrip);
    }

    // Service brake / handbrake / rolling resistance opposing vLong cleanly without jitter
    float totalResist = fBrake + fRoll;
    if (fabsf(vLong) > 0.06F) {
      float sgn = (vLong > 0.0F) ? -1.0F : 1.0F;
      fLong += sgn * totalResist;
    } else if (fabsf(fDrive) < totalResist) {
      // Static hold at near-zero speed
      fLong -= vLong * 18.0F;
    }

    // Handbrake reduces rear lateral grip so the tail steps out cleanly on snow
    if (rearLock) {
      fLat *= 0.42F;
    }

    // Clamp combined planar tire force to the friction circle
    float fPlanar = sqrtf(fLong * fLong + fLat * fLat);
    if (fPlanar > maxGrip && fPlanar > 1.0e-5F) {
      float sc = maxGrip / fPlanar;
      fLong *= sc;
      fLat *= sc;
    }

    // Apply tire force at contact patch (offset slightly toward wheel hub to
    // keep roll moment realistic and avoid jacking instability on steep ruts)
    float fTire[3] = {
        wf[0] * fLong + wr[0] * fLat,
        wf[1] * fLong + wr[1] * fLat,
        wf[2] * fLong + wr[2] * fLat,
    };
    float effY = 0.65F * wLocalY[i];
    applyForceAtLocal(fTire, wLocalX[i], effY, wLocalZ[i]);
  }

  // --- Aerodynamic drag & gentle angular damping ---
  float spd2 = s->vx * s->vx + s->vy * s->vy + s->vz * s->vz;
  if (spd2 > 1.0e-4F) {
    float spd = sqrtf(spd2);
    float drag = 0.0042F * spd + 0.015F;
    force[0] -= s->vx * drag;
    force[1] -= s->vy * (drag * 0.5F);
    force[2] -= s->vz * drag;
  }

  // Subtle air/chassis angular damping (stronger when grounded, light in air)
  float angDamp = (grounded > 0) ? 1.8F : 0.45F;
  tauPitch -= s->pitchVel * angDamp;
  tauRoll -= s->rollVel * angDamp;
  tauYaw -= s->yawRate * (grounded > 0 ? 1.2F : 0.30F);

  // --- Chassis belly / roof / bumper ground collision ---
  // 6 hull sample points in car-local space: 4 roof corners + front/rear belly
  static constexpr float kHullPts[6][3] = {
      {-0.75F, 1.20F, 0.70F},   // roof front-left
      { 0.75F, 1.20F, 0.70F},   // roof front-right
      {-0.75F, 1.20F, -0.85F},  // roof rear-left
      { 0.75F, 1.20F, -0.85F},  // roof rear-right
      { 0.00F, -0.02F, 1.90F},  // front skid / bumper
      { 0.00F, -0.02F, -2.10F}, // rear skid / tailgate
  };
  for (int k = 0; k < 6; k++) {
    float hx = kHullPts[k][0], hy = kHullPts[k][1], hz = kHullPts[k][2];
    float px = s->x + right[0] * hx + up[0] * hy + fwd[0] * hz;
    float py = s->y + right[1] * hx + up[1] * hy + fwd[1] * hz;
    float pz = s->z + right[2] * hx + up[2] * hy + fwd[2] * hz;
    float gY = terrain(px, pz, nullptr, terrainCtx);
    float pen = gY - py;
    if (pen > 0.0F) {
      // Point velocity
      float lx = hx, ly = hy - kCogY, lz = hz - kCogZ;
      float vLocR = s->yawRate * lz + s->rollVel * ly;
      float vLocU = s->pitchVel * lz - s->rollVel * lx;
      float vLocF = -s->yawRate * lx - s->pitchVel * ly;
      float pvx = s->vx + right[0] * vLocR + up[0] * vLocU + fwd[0] * vLocF;
      float pvy = s->vy + right[1] * vLocR + up[1] * vLocU + fwd[1] * vLocF;
      float pvz = s->vz + right[2] * vLocR + up[2] * vLocU + fwd[2] * vLocF;

      float fUp = pen * 220.0F - pvy * 18.0F;
      if (fUp < 0.0F) fUp = 0.0F;
      // Scrape friction on snow
      float fHull[3] = {-pvx * 4.5F, fUp, -pvz * 4.5F};
      applyForceAtLocal(fHull, lx, ly, lz);
    }
  }

  // --- Semi-implicit Euler integration ---
  s->vx += force[0] * dt;
  s->vy += force[1] * dt;
  s->vz += force[2] * dt;

  // Safety velocity clamp against extreme terrain discontinuities
  constexpr float kMaxSpeed = 42.0F;
  float vMag2 = s->vx * s->vx + s->vy * s->vy + s->vz * s->vz;
  if (vMag2 > kMaxSpeed * kMaxSpeed) {
    float sc = kMaxSpeed / sqrtf(vMag2);
    s->vx *= sc;
    s->vy *= sc;
    s->vz *= sc;
  }

  s->yawRate += tauYaw * kInvIYaw * dt;
  s->pitchVel += tauPitch * kInvIPitch * dt;
  s->rollVel += tauRoll * kInvIRoll * dt;

  s->yawRate = clampf(s->yawRate, -6.0F, 6.0F);
  s->pitchVel = clampf(s->pitchVel, -5.5F, 5.5F);
  s->rollVel = clampf(s->rollVel, -7.0F, 7.0F);

  s->x += s->vx * dt;
  s->y += s->vy * dt;
  s->z += s->vz * dt;

  s->yaw = wrapPi(s->yaw + s->yawRate * dt);
  s->pitch = clampf(s->pitch + s->pitchVel * dt, -1.32F, 1.32F);
  s->roll = wrapPi(s->roll + s->rollVel * dt);

  // World bounds clamp
  if (world.worldLimit > 0.0F) {
    float lim = world.worldLimit;
    if (s->x < -lim) { s->x = -lim; if (s->vx < 0.0F) s->vx *= -0.35F; }
    if (s->x >  lim) { s->x =  lim; if (s->vx > 0.0F) s->vx *= -0.35F; }
    if (s->z < -lim) { s->z = -lim; if (s->vz < 0.0F) s->vz *= -0.35F; }
    if (s->z >  lim) { s->z =  lim; if (s->vz > 0.0F) s->vz *= -0.35F; }
  }

  // World obstacle collisions (parked heavy machines, wax bench)
  constexpr float kCarRadius = 1.95F;
  if (world.obstacles && world.obstacleCount > 0) {
    for (int i = 0; i < world.obstacleCount; i++) {
      const Obstacle& ob = world.obstacles[i];
      float dx = s->x - ob.x;
      float dz = s->z - ob.z;
      float minDist = kCarRadius + ob.radius;
      float d2 = dx * dx + dz * dz;
      if (d2 < minDist * minDist && d2 > 1.0e-6F) {
        float d = sqrtf(d2);
        float nx = dx / d;
        float nz = dz / d;
        float overlap = minDist - d;
        s->x += nx * overlap;
        s->z += nz * overlap;
        float vn = s->vx * nx + s->vz * nz;
        if (vn < 0.0F) {
          // Restitution 0.25 (solid metallic thud, no crazy pinball bounce)
          float imp = -1.25F * vn;
          s->vx += nx * imp;
          s->vz += nz * imp;
          // Tangential scrape friction
          float tx = -nz, tz = nx;
          float vt = s->vx * tx + s->vz * tz;
          s->vx -= tx * vt * 0.18F;
          s->vz -= tz * vt * 0.18F;
          // Glancing yaw kick
          float crossY = fwd[0] * nz - fwd[2] * nx;
          s->yawRate += crossY * (-vn) * 0.15F;
        }
      }
    }
  }

  // Hard terrain floor guard for chassis center (prevents ever falling through)
  float midG = terrain(s->x, s->z, nullptr, terrainCtx);
  float minCenterY = midG + 0.22F;
  if (s->y < minCenterY) {
    s->y = minCenterY;
    if (s->vy < 0.0F) s->vy = 0.0F;
  }

  // Update airtime & rollover recovery timers
  s->groundedCount = grounded;
  if (grounded == 0) {
    s->airTime += dt;
  } else {
    s->airTime = 0.0F;
  }

  // Recompute basis after step for telemetry and rollover check
  basis(s->yaw, s->pitch, s->roll, fwd, right, up);
  float horizSpeed = sqrtf(s->vx * s->vx + s->vz * s->vz);
  bool inverted = (up[1] < 0.30F);
  if (inverted && horizSpeed < 3.5F) {
    s->invertedTime += dt;
  } else if (!inverted) {
    s->invertedTime = 0.0F;
  }

  if ((inverted && s->invertedTime >= 2.5F) ||
      (in.rightNow && (inverted || fabsf(s->roll) > 0.95F))) {
    // Pop upright cleanly above local terrain
    float g = terrain(s->x, s->z, nullptr, terrainCtx);
    s->y = g + corners[0].tireRadius + 0.35F;
    s->pitch = 0.0F;
    s->roll = 0.0F;
    s->pitchVel = 0.0F;
    s->rollVel = 0.0F;
    s->yawRate = 0.0F;
    s->vx *= 0.2F;
    s->vz *= 0.2F;
    s->vy = 1.8F;
    s->invertedTime = 0.0F;
    s->justRighted = true;
  }

  s->forwardSpeed = s->vx * fwd[0] + s->vy * fwd[1] + s->vz * fwd[2];
  s->lateralSpeed = s->vx * right[0] + s->vy * right[1] + s->vz * right[2];
  s->wheelSpin = 0.25F * (s->wheels[0].spin + s->wheels[1].spin +
                          s->wheels[2].spin + s->wheels[3].spin);
}

}  // namespace

void reset(State* s, float x, float y, float z, float yaw) {
  if (!s) return;
  s->x = x;
  s->y = y;
  s->z = z;
  s->vx = 0.0F;
  s->vy = 0.0F;
  s->vz = 0.0F;
  s->yaw = yaw;
  s->pitch = 0.0F;
  s->roll = 0.0F;
  s->yawRate = 0.0F;
  s->pitchVel = 0.0F;
  s->rollVel = 0.0F;
  s->steerAngle = 0.0F;
  s->engineRpm = kIdleRpm;
  s->gear = 1;
  s->shiftCooldown = 0.0F;
  s->forwardSpeed = 0.0F;
  s->lateralSpeed = 0.0F;
  s->wheelSpin = 0.0F;
  s->groundedCount = 4;
  s->airTime = 0.0F;
  s->invertedTime = 0.0F;
  s->justRighted = false;
  s->subAcc = 0.0F;
  for (int i = 0; i < 4; i++) {
    WheelState& w = s->wheels[i];
    w.compression = kDesignSag;
    w.prevComp = kDesignSag;
    w.normalLoad = kGravity * 0.25F;
    w.omega = 0.0F;
    w.spin = 0.0F;
    w.slipRatio = 0.0F;
    w.slipAngle = 0.0F;
    w.contactX = x;
    w.contactY = y - 0.40F;
    w.contactZ = z;
    w.surface = SurfaceSnow;
    w.grounded = true;
  }
}

void basis(float yaw, float pitch, float roll,
           float fwd[3], float right[3], float up[3]) {
  float cy = cosf(yaw);
  float sy = sinf(yaw);
  float cp = cosf(pitch);
  float sp = sinf(pitch);
  float cr = cosf(roll);
  float sr = sinf(roll);

  float f[3] = {sy, 0.0F, cy};
  float r[3] = {cy, 0.0F, -sy};
  float u[3] = {0.0F, 1.0F, 0.0F};

  float f2[3] = {f[0] * cp + u[0] * sp, f[1] * cp + u[1] * sp, f[2] * cp + u[2] * sp};
  float u2[3] = {u[0] * cp - f[0] * sp, u[1] * cp - f[1] * sp, u[2] * cp - f[2] * sp};
  float r2[3] = {r[0] * cr - u2[0] * sr, r[1] * cr - u2[1] * sr, r[2] * cr - u2[2] * sr};

  // Left-handed: forward x right = up (exact match to RacerGame::carBasis)
  float u3[3];
  cross3(f2, r2, u3);
  norm3(u3);
  norm3(f2);
  cross3(u3, f2, r2);
  norm3(r2);

  for (int k = 0; k < 3; k++) {
    fwd[k] = f2[k];
    right[k] = r2[k];
    up[k] = u3[k];
  }
}

void step(State* s, float dt, const Input& in, const CornerConfig corners[4],
          const WorldParams& world, TerrainFn terrain, void* terrainCtx) {
  if (!s || !terrain || dt <= 0.0F) return;
  if (dt > 0.08F) dt = 0.08F;

  s->justRighted = false;
  s->subAcc += dt;

  int n = 0;
  while (s->subAcc >= kSubDt && n < kMaxSubSteps) {
    subStep(s, kSubDt, in, corners, world, terrain, terrainCtx);
    s->subAcc -= kSubDt;
    n++;
  }
  if (n == kMaxSubSteps && s->subAcc > kSubDt) {
    s->subAcc = 0.0F;
  }
}

void stepParked(State* s, float dt, const CornerConfig corners[4],
                const WorldParams& world, TerrainFn terrain, void* terrainCtx) {
  Input park{};
  park.steer = 0.0F;
  park.throttle = 0.0F;
  park.brake = 0.85F;
  park.handbrake = true;
  park.rightNow = false;
  park.swayFront = true;
  park.swayRear = true;
  step(s, dt, park, corners, world, terrain, terrainCtx);
}

}  // namespace Buggy
}  // namespace Racer
