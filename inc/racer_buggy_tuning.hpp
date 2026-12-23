#pragma once
// All buggy handling, chassis, and surface numbers live here so a feel
// pass can retune the car without hunting through the solver.
// Units are world units (1.22 per metre) unless a comment says otherwise.

namespace Racer {
namespace Buggy {
namespace Tune {

// --- World scale and integration ---
constexpr float kUnitsPerMetre = 1.22F;
constexpr float kGravity = 9.81F * kUnitsPerMetre;  // 11.9682 u/s^2
constexpr float kSubDt = 1.0F / 240.0F;             // fixed physics substep
constexpr int kMaxSubSteps = 8;                     // 20 FPS hitch still caps here
constexpr float kMaxFrameDt = 0.10F;                // clamp a 0.1 s spike / stall
constexpr float kMaxSpeed = 42.0F;                  // safety clamp, u/s

// --- Chassis geometry (matches RacerGame) ---
constexpr float kHalfTrack = 0.915F;
constexpr float kAxleFrontZ = 1.47F;
constexpr float kAxleRearZ = -1.824F;
constexpr float kWheelbase = kAxleFrontZ - kAxleRearZ;
constexpr float kCarRadius = 1.95F;  // obstacle capsule radius

// Suspension datum: design ride height is carPos.y = ground + radius.
constexpr float kRestDroop = 0.095F;  // full droop below carPos
constexpr float kDesignSag = 0.06F;   // visual / reset sag

// CoG relative to carPos: a little above the hubs, a little rearward.
constexpr float kCogY = 0.26F;
constexpr float kCogZ = -0.12F;

// Inverse inertia, mass = 1. Pitch / roll / yaw.
constexpr float kInvIPitch = 1.0F / 2.72F;
constexpr float kInvIRoll = 1.0F / 0.78F;
constexpr float kInvIYaw = 1.0F / 2.65F;

// --- Suspension ---
constexpr float kSpringScale = 0.62F;
constexpr float kBumpScale = 0.085F;
constexpr float kReboundScale = 0.072F;
constexpr float kArbStiffness = 26.0F;     // anti-roll bar, force per delta compression
constexpr float kBumpStopRate = 260.0F;    // extra force past full travel
constexpr float kDroopRate = 16.0F;        // airborne wheel extension, 1/s
constexpr float kLoadSens = 0.08F;         // tire load sensitivity

// --- Drivetrain ---
constexpr float kIdleRpm = 1000.0F;
constexpr float kRedlineRpm = 7200.0F;
constexpr float kUpshiftRpm = 6350.0F;
constexpr float kDownshiftRpm = 2500.0F;
constexpr float kShiftUpHold = 0.28F;
constexpr float kShiftDownHold = 0.22F;
constexpr float kPeakEngineTorque = 1.38F;
constexpr float kEngineBrake = 0.35F;
constexpr float kReverseScale = 0.72F;
constexpr float kReverseEngageSpeed = 0.65F;
// Gear ratios with final drive baked in. Index 0 is reverse.
constexpr float kGearRatios[6] = {-15.0F, 16.5F, 11.6F, 8.4F, 6.4F, 4.9F};
constexpr float kDriveSplit[4] = {0.325F, 0.325F, 0.175F, 0.175F};  // RL RR FL FR
constexpr float kBrakeSplit[4] = {0.19F, 0.19F, 0.31F, 0.31F};
constexpr float kMaxBrakeForce = 28.0F;
constexpr float kHandbrakeForce = 16.0F;
constexpr float kHandbrakeLatKeep = 0.42F;  // rear lateral grip left while locked

// --- Steering (PS2 pad) ---
// Left stick still steers; these only shape the same axis.
constexpr float kSteerDeadzone = 0.10F;     // small extra deadzone after the pad read
constexpr float kSteerCurveLin = 0.55F;     // response: out = x * (lin + cub * x^2)
constexpr float kSteerCurveCub = 0.45F;
constexpr float kSteerLockLow = 0.58F;      // radians of road-wheel lock near standstill
constexpr float kSteerSpeedFalloff = 0.038F;  // lock shrinks as 1 / (1 + falloff * |v|)
constexpr float kSteerLockMin = 0.16F;      // never less than this at speed
constexpr float kSteerRate = 10.0F;         // 1/s, smooth chase of the wanted angle
constexpr float kAckermann = 0.08F;

// --- Assists ---
// Mild opposite lock when the chassis yaw runs ahead of the steer angle.
constexpr float kCounterSteerGain = 0.22F;
constexpr float kCounterSteerMinSpeed = 5.0F;
constexpr float kCounterSteerMax = 0.18F;  // radians of added road-wheel angle
// Anti-rollover: restoring roll torque while tires are loaded on flat-ish ground.
// Airborne and bad landings can still flip.
constexpr float kAntiRollTorque = 9.5F;
constexpr float kAntiRollDamp = 3.4F;
constexpr float kAntiRollMinUp = 0.55F;    // fade out once the chassis is already over
constexpr int kAntiRollMinWheels = 2;
// Gentle air control from the left stick. X rolls, Y pitches. Wheels still steer.
constexpr float kAirPitchTorque = 3.2F;
constexpr float kAirRollTorque = 3.6F;
constexpr float kAirControlMinTime = 0.08F;  // ignore the first hop frames

// --- Get unstuck ---
constexpr float kRightHoldSec = 2.0F;      // auto-right after this long flipped
constexpr float kRightMaxSpeed = 3.5F;     // only auto-right when nearly stopped
constexpr float kRightPopVy = 1.8F;

// --- Surfaces: grip multiplier and rolling-drag coefficient ---
// Ice is the frozen lake. Rock is steep faces and dug bedrock.
constexpr float kGripSnow = 0.72F;
constexpr float kDragSnow = 0.050F;
constexpr float kGripPacked = 0.90F;
constexpr float kDragPacked = 0.030F;
constexpr float kGripSoil = 0.98F;
constexpr float kDragSoil = 0.030F;
constexpr float kGripRubble = 0.84F;
constexpr float kDragRubble = 0.044F;
constexpr float kGripRock = 1.14F;
constexpr float kDragRock = 0.022F;
constexpr float kGripIce = 0.34F;
constexpr float kDragIce = 0.012F;

// Frozen lake: a flat basin already in the heightfield, south-east of spawn.
constexpr float kLakeX = 96.0F;
constexpr float kLakeZ = -168.0F;
constexpr float kLakeRadius = 26.0F;
// Untouched faces steeper than this count as rock, matching the ground tint.
constexpr float kRockSlope = 0.75F;

// --- Tire model ---
constexpr float kKappaPeak = 0.20F;
constexpr float kAlphaPeak = 0.22F;
constexpr float kSlideFloor = 0.78F;
constexpr float kDriveBlend = 0.55F;  // direct drive vs slip-curve force

// --- Aero and chassis ---
constexpr float kDragLin = 0.0042F;
constexpr float kDragConst = 0.015F;
constexpr float kAngDampGround = 1.8F;
constexpr float kAngDampAir = 0.45F;
constexpr float kYawDampGround = 1.2F;
constexpr float kYawDampAir = 0.30F;

}  // namespace Tune
}  // namespace Buggy
}  // namespace Racer
