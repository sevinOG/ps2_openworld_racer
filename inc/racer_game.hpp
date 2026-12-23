#pragma once

#include <tyra>

#include "racer_ground.hpp"
#include "racer_dozer.hpp"
#include "racer_skid.hpp"
#include "racer_challenge.hpp"
#include "racer_grader.hpp"
#include "racer_crane.hpp"
#include "racer_excavator.hpp"
#include "racer_loader.hpp"
#include "racer_buggy_camera.hpp"
#include "racer_buggy_collision.hpp"
#include "racer_buggy.hpp"
#include "racer_hud.hpp"

// Scripted loader test builds share the loader test harness.
#if defined(RACER_TEST_SCOOP) || defined(RACER_TEST_DUMP) || defined(RACER_TEST_LOADER) || \
    defined(RACER_TEST_EXCAV) || defined(RACER_TEST_DOZER) || defined(RACER_TEST_DAMAGE) || \
    defined(RACER_TEST_DEPOT) || defined(RACER_TEST_ADT) || defined(RACER_TEST_STREAM) || \
    defined(RACER_TEST_SKID) || defined(RACER_TEST_GRADER) || defined(RACER_TEST_CRANE)
#define RACER_LOADER_TEST 1
#endif

namespace Racer {

struct Cube {
  Tyra::Vec4 pos;  // bottom-center (matches drawBoxYaw)
  Tyra::Vec4 vel;
  float size;  // half-extent
};

// Swappable buggy parts. Stock values live in equipStockParts(); a later
// shop can replace any corner's shock or tire without touching the solver.
enum TireCompound { TireSoft = 0, TireMedium = 1, TireHard = 2 };

struct ShockSpec {
  float spring;   // force per unit of compression
  float bump;     // damping while the shock is compressing
  float rebound;  // damping while the shock is extending
  float travel;   // max compression
};

struct TireSpec {
  float radius;
  float pressure;       // psi
  float ratedPressure;  // psi where this compound grips the most
  float grip;           // friction coefficient of the compound
  float sidewall;       // tire spring rate at rated pressure
  TireCompound compound;
};

struct CornerPart {
  ShockSpec shock;
  TireSpec tire;
};

// Drawn on the wax bench, then copied into inventory. Shocks are not
// drawable; those get found later and installed as real components.
enum PartKind { PartNone = 0, PartLowerArm = 1, PartUpperArm = 2 };

struct CraftPart {
  PartKind kind;
  float tweak;  // arm spread, modified on the bench
};

// Solved pose of one corner's upright (hub/knuckle) and everything bolted to
// it, in world space. Rebuilt every frame by poseCorners().
struct HubPose {
  Tyra::Vec4 wheel;        // wheel center = spindle tip
  Tyra::Vec4 axle;         // wheel axle direction (points toward car +right)
  Tyra::Vec4 spindleRoot;  // where the spindle leaves the upright
  Tyra::Vec4 lowerJoint;   // lower ball joint (lower arm outer end)
  Tyra::Vec4 upperJoint;   // upper ball joint (upper arm outer end)
  Tyra::Vec4 hubFwd;       // upright's forward, turned with the steering
  Tyra::Vec4 shockEye;     // shock lower eye, on the lower arm's bracket
  Tyra::Vec4 shockMount;   // bracket base: midpoint of the lower arm axis
  Tyra::Vec4 armNormal;    // lower arm's "up" in its own plane (bracket dir)
  Tyra::Vec4 shockTop;     // shock upper mount on the chassis
  Tyra::Vec4 lowerPivot;   // chassis inner pivot (center of the arm's axis)
  Tyra::Vec4 upperPivot;
  float compression;       // 0..shock.travel
};

struct MountedPart {
  CraftPart part;
  int socket;  // 0-3 lower corners, 4-7 upper corners
  bool welded;
};

class RacerGame;
namespace Audio {
void update(const RacerGame& g, float dt);
}  // namespace Audio

class RacerGame : public Tyra::Game {
 public:
  explicit RacerGame(Tyra::Engine* engine);
  ~RacerGame() {}

  void init() override;
  void loop() override;

 private:
  friend void Audio::update(const RacerGame& g, float dt);  // burn/A1 audio reads state
  static const int kCubeCount = 7;
  static const int kInvCap = 8;
  static const int kSocketCount = 8;

  Tyra::Engine* engine;
  Tyra::StaticPipeline stapip;

  bool inCar;
  bool atBench = false;
  float playerYaw;
  float carYaw;
  float carPitch = 0.0F;
  float carRoll = 0.0F;
  float carVelY = 0.0F;
  float pitchVel = 0.0F;
  float rollVel = 0.0F;
  float wheelSpin = 0.0F;
  float steerAngle = 0.0F;
  float carSpeed;
  float carSlideFwd = 0.0F;  // fall-line slide along the heading, world units/s
  float carSlideLat = 0.0F;  // side-slope slide, world units/s to the right
  float camYaw;
  float camPitch;
  float playerVelY = 0.0F;
  float yawRate = 0.0F;
  bool lookHeld = false;
  bool lookWasHeld = false;
  bool lookReturning = false;
  // First-person view (Select toggles). On foot fpYaw/fpPitch are the
  // absolute view angles; in the car they are the look offset from the nose.
  bool firstPerson = false;
  float fpYaw = 0.0F;
  float fpPitch = 0.0F;
  Tyra::Vec4 playerPos;
  Tyra::Vec4 carPos;
  Tyra::Vec4 camPos;
  Tyra::Vec4 camLook;
  // 0 rear-left, 1 rear-right, 2 front-left, 3 front-right (+z is forward)
  CornerPart corners[4];
  Cube cubes[kCubeCount];

  float wax = 28.0F;
  int recipe = 0;
  int glitchPhase = 0;
  float glitchClock = 0.0F;
  unsigned int lastFrameCycles = 0;
  bool frameCyclesValid = false;
  float simAcc = 0.0F;  // F1: sim time owed, seconds
  void serviceTerrain();
  bool simWasBehind = false;  // F1: last frame owed more than its fields
  float deny = 0.0F;
  float helpHold = 0.0F;
  bool helpVisible = true;
  bool mapVisible = true;
  bool fullMapOpen = false;
  int fullMapPick = 0;
  char helpMsg[96] = {};
  // M14 controls bubble (seated): shown for a while on getting in, START
  // pins it open or hides it. ctlSeat is the seat it was last shown for.
  float ctlHold = 0.0F;
  bool ctlPinned = false;
  int ctlSeat = 0;
  int seatId() const;
#ifdef RACER_TEST_SELFCLIP
  void testSelfclip(float dt);
  void scLeaveSeat();
  void scReport(const char* tag);
  float scClock = 0.0F;
  int scStep = -1, scMachine = -1;
  bool scOn = false, scDone = false;
  ExcavatorInput scEx{};
  SkidInput scSk{};
  LoaderInput scLd{};
  CraneInput scCr{};
  DozerInput scDz{};
#endif
#ifdef RACER_TEST_VIEWS
  void testViews(float dt);
  void viewsLeaveSeat();
  void viewsSpikeScan(const char* tag);
  float viewsClock = 0.0F;
  int viewsSeat = -1;
  int viewsRing = -1;
  int viewsPass = -1;
  bool viewsCam = false;
  bool viewsDozerOn = false;
  bool viewsDone = false;
  float viewsDigX = 0.0F, viewsDigZ = 0.0F;
  Tyra::Vec4 viewsCamPos, viewsCamLook;
  DozerInput viewsDozerIn{};
#endif
  void keepCamOverGround();
  bool machineInView(const Tyra::Vec4& c, float r, float* dist) const;
  float cursorX = 0.0F;
  float cursorZ = 0.0F;
  float benchYaw = 0.0F;
  float benchPitch = 1.05F;
  float draftTweak = 1.0F;
  unsigned int traceBits = 0;
  bool traceLatched = false;
  bool tableHas = false;
  CraftPart tablePart{};
  CraftPart inv[kInvCap]{};
  int invCount = 0;
  MountedPart mounts[kSocketCount]{};
  int mountCount = 0;
  Tyra::Vec4 benchPos;
  HubPose hubs[4];
  float testClock = 0.0F;
  bool hideBody = false;  // test camera only: show the chassis without panels
  // Anti-roll bar disconnects (front, rear; Systems::kSwayBars). Circle in
  // the car toggles both. Drawing only for now; handling ignores them.
  bool swayConnected[2] = {true, true};
  float swayTwist[2] = {0.0F, 0.0F};  // right minus left arm angle (rad)

  float analog(unsigned char raw) const;
  float fpAxis(unsigned char raw) const;
  float turnShape(float a) const;
  void toggleView();
  void updateFirstPersonLook(float dt);
  void equipStockParts();
  float tireGrip(const TireSpec& tire) const;
  float cornerSpring(const CornerPart& corner) const;
  void clampToWorld(Tyra::Vec4* p) const;
  void updateLook(float dt);
  void updateOnFoot(float dt);
  void updateInCar(float dt);
  void syncBuggySolids();
  void resolveBuggySolids(float dt);
  void tryEnterExit();
  void enterBench();
  void updateCamera(float dt);
  BuggyCam::State carCam{};
  Buggy::State buggy{};
  void buildBuggyCorners(Buggy::CornerConfig out[4]) const;
  void syncCarFromBuggy();
  void quietBuggyTravel();
  void initCubes();
  void updateCubes(float dt);
  void pushCubesFromCircle(float cx, float cz, float radius, float vx,
                           float vz, float strength);
  void updateCraft(float dt);
  bool nearBench() const;
  Tyra::Vec4 carDoorPoint() const;
  bool nearCarDoor() const;
  bool nearCarCraft() const;
  bool socketTaken(int socket) const;
  void drawWorld();
  void drawPlayer();
  void drawCar();
  void drawUteBody(const Tyra::Vec4& origin, const Tyra::Vec4& right,
                   const Tyra::Vec4& up, const Tyra::Vec4& fwd);
  void drawCubes();
  void drawBench();
  void drawHelp(float dt);
  void drawBubbles(float dt);
  void drawMinimap();
  void drawFullMap();
  void drawRaceHud();
#ifdef RACER_TEST_AUTODRIVE
  void autoDrive(float dt, float* lx, bool* gas, bool* brake);
  void autoDriveLog(float frameDt);
  float adClock = 0.0F;
  float adLogT = 0.0F;
  float adMinDt = 1.0F;
  float adMaxDt = 0.0F;
  float adSumDt = 0.0F;
  int adFrames = 0;
  float adAllMin = 1.0F;
  float adAllMax = 0.0F;
  float adAllSum = 0.0F;
  int adAllFrames = 0;
  bool adWasRacing = false;
  bool adDone = false;
  float adStuck = 0.0F;
  float adRecoverT = 0.0F;
  float adRecoverDir = 1.0F;
#endif
#ifdef RACER_TEST_STILLS
  bool stillHideHud = false;
  unsigned stillDone = 0;
  void noteStills();
#endif
  void addRaceBlips(Hud::Blip* blips, int* n, int cap);
  void fastTravel(int dest);
  void mapActor(float* x, float* z, float* heading) const;
  void say(const char* text);
  void armGuide(Tyra::Vec4* a, Tyra::Vec4* b, Tyra::Vec4* tip) const;
  void drawWaxPips(const Tyra::Vec4& head, const Tyra::Vec4& right,
                   const Tyra::Vec4& up);
  void drawArmShape(const Tyra::Vec4& origin, const Tyra::Vec4& right,
                    const Tyra::Vec4& up, const Tyra::Vec4& fwd, float x0,
                    float x1, float y0, float y1, float spread,
                    const Tyra::Color& color, bool glow);
  void drawMountedArms(const Tyra::Vec4& fwd);
  float cornerCompression(int i, const Tyra::Vec4& origin,
                          const Tyra::Vec4& right, const Tyra::Vec4& up,
                          const Tyra::Vec4& fwd) const;
  void poseCorners(const Tyra::Vec4& origin, const Tyra::Vec4& right,
                   const Tyra::Vec4& up, const Tyra::Vec4& fwd);
  void drawCornerWheelOnly(int i, const Tyra::Vec4& right);
  static constexpr float kCarDetailDist = 11.0F;  // units: past this a parked ute drops drivetrain and arms
  static constexpr float kCarMidDist = 22.0F;     // units: past this only body and wheels
  void drawCorner(int i, const Tyra::Vec4& origin, const Tyra::Vec4& right,
                  const Tyra::Vec4& up, const Tyra::Vec4& fwd);
  void drawShock(const Tyra::Vec4& top, const Tyra::Vec4& eye,
                 const Tyra::Vec4& side);
  void drawDrivetrain(const Tyra::Vec4& origin, const Tyra::Vec4& right,
                      const Tyra::Vec4& up, const Tyra::Vec4& fwd);
#if defined(RACER_TEST_CAR) || defined(RACER_TEST_FPCAR)
  void testCarSetup();
#endif
#ifdef RACER_TEST_CAR
  void testCarCamera(float dt);
#endif
#ifdef RACER_TEST_FPCAR
  void testFpCarView(float dt);
#endif
#ifdef RACER_TEST_FP
  // Scripted pad for the first-person test build, already past analog().
  struct TestPad {
    float lx, ly, rx, ry;
    bool select, triangle, gas;
  } tin{};
  int testPhase = -1;
  void testFpScript(float dt);
#endif
#ifdef RACER_TEST_TRACE
  int testState = 0;
  int testWaypoint = 0;
  int testDone = 0;
  float testWax = 0.0F;
  float testStateClock = 0.0F;
  void testTraceInput(float dt, float* lx, float* ly, float* rx, float* ry,
                      bool* square);
#endif
  // Wheel loader (plan M1): parked near spawn, R3 on foot summons it,
  // Triangle at its cab door gets in and out.
  WheelLoader loader;
  DumpTruck adt;
  bool loaderCavWarned = false;
  // M10 parts depot: a drive-in bay beside the bench; with a machine in it
  // the bench is its service table (unlimited catalog, nothing spent).
  Tyra::Vec4 bayPos;
  static constexpr float kBayHalfX = 2.4F, kBayHalfZ = 3.6F;
  bool serviceMode = false;
  int serviceSel = 0;
  float servicePourMl = 0.0F;
  bool serviceFullSaid = false;
  struct SvcInput {
    bool up, down, act, hold;
  } svcIn{};
  bool loaderInBay() const;
  void drawDepot();
  void updateService(float dt, bool up, bool down, bool act, bool hold);
  int serviceRows(char rows[6][28]) const;
  // Static .bss (see racer_game.cpp), not a value member: the mesh buffers
  // are ~2.4MB and used to sit in main's stack frame. Placement-new runs
  // in init(), not as a global constructor.
  GroundRenderer& ground;
  bool inLoader = false;
  Tyra::Vec4 loaderDoorPoint() const;
  bool nearLoader() const;
  void summonLoader();
  void enterLoader();
  void exitLoader();
  void updateInLoader(float dt);
  void updateLoaderCamera(float dt);
  void keepLoaderOutOfNearClip();
  void drawLoader();
  void drawTerrainEdits();
  // Excavator (plan M7): parked near spawn, Triangle at its cab door.
  Excavator excav;
  bool inExcav = false;
  Tyra::Vec4 excavDoorPoint() const;
  bool nearExcav() const;
  void enterExcav();
  void exitExcav();
  void updateInExcav(float dt);
  void updateExcavCamera(float dt);
  void keepExcavOutOfNearClip();
  void drawExcavator();
  void drawExcavatorSolid();  // M16
  // M17: rounded solid models for the other machines and the robot player.
  void drawDozerSolid();
  void drawSkidSolid();
  void drawLoaderSolid();
  void drawGraderSolid(bool far);
  void drawCraneSolid(bool far);
  void drawAdtSolid();
  void drawUteBodySolid(const Tyra::Vec4& origin, const Tyra::Vec4& right, const Tyra::Vec4& up,
                        const Tyra::Vec4& fwd);
  bool solidWheels = false;
  Tyra::Vec4 wheelHubRef;
  void drawRobot(const Tyra::Vec4& feet, const Tyra::Vec4& fwd, const Tyra::Vec4& right, const Tyra::Vec4& up);
  void doorHint(const Tyra::Vec4& d);
  float robotWalkPhase = 0.0F, robotSpeed = 0.0F;
  Tyra::Vec4 robotPrevPos;
  // Crawler dozer (plan M8): parked near spawn, Triangle at its cab.
  Dozer dozer;
  bool inDozer = false;
  bool inAdt = false;
  Tyra::Vec4 dozerDoorPoint() const;
  bool nearDozer() const;
  void enterDozer();
  void enterAdt();
  void exitAdt();
  void updateInAdt(float dt);
  void updateAdtCamera(float dt);
  void drawAdt();
  bool nearAdt() const;
  Tyra::Vec4 adtDoorPoint() const;
  void exitDozer();
  void updateInDozer(float dt);
  void updateDozerCamera(float dt);
  void keepDozerOutOfNearClip();
  void drawDozer();
  // Skid steer / compact track loader (plan M13a): parked beside the dozer.
  SkidSteer skid;
  bool inSkid = false;
  Tyra::Vec4 skidDoorPoint() const;
  bool nearSkid() const;
  void enterSkid();
  void exitSkid();
  void updateInSkid(float dt);
  void updateSkidCamera(float dt);
  void keepSkidOutOfNearClip();
  void drawSkid();
  // Sandbox challenges (plan M13d): L3 in the skid steer or grader cycles
  // off -> STOCKPILE -> CLEAR LANE -> off, laid out ahead of the machine.
  Challenge challenge;
  float challengeSay = 0.0F;
  void challengeStart(Challenge::Kind k, float x, float z, float yaw);
  void challengeKey(float x, float z, float yaw);
  void challengeUpdate(float dt);
  void drawChallenge();
#ifdef RACER_TEST_SKID
  void testSkidInput(float dt, SkidInput* in);
#endif
#ifdef RACER_TEST_DIGDEPTH
  // burn/digdepth A/B script: each bucket machine lowers into snow standing
  // still, then digs on past full (src/racer_game_digdepth.cpp).
  void digTestSetup();
  void digTestLoaderInput(float dt, LoaderInput* in);
  void digTestSkidInput(float dt, SkidInput* in);
  void digTestExcavInput(float dt, ExcavatorInput* in);
  void digTestNext();
  int digStage = 0;
  float digT = 0.0F, digRep = 0.0F, digMaxSunk = 0.0F;
#endif
#ifdef RACER_TEST_SKID
  void testSkidReport(const char* tag);
#endif
  // Motor grader (plan M13b): parked behind the skid steer.
  Grader grader;
  bool inGrader = false;
  Tyra::Vec4 graderDoorPoint() const;
  bool nearGrader() const;
  void enterGrader();
  void exitGrader();
  void updateInGrader(float dt);
  void updateGraderCamera(float dt);
  void keepGraderOutOfNearClip();
  void drawGrader();
  void drawGraderFar();
#ifdef RACER_TEST_GRADER
  void testGraderInput(float dt, GraderInput* in);
  void testGraderReport(const char* tag);
#endif
  // Crane service truck (plan M13c): parked beside the grader.
  CraneTruck crane;
  bool inCrane = false;
  bool craneHookClick = false;
  float craneTestLoadKg = 0.0F;  // extra mass the load-limiter test hangs on the hook
  Tyra::Vec4 craneDoorPoint() const;
  bool nearCrane() const;
  void enterCrane();
  void exitCrane();
  void updateInCrane(float dt);
  void updateCraneCamera(float dt);
  void keepCraneOutOfNearClip();
  void drawCrane();
  void drawCraneFar();
#ifdef RACER_TEST_CRANE
  void testCraneInput(float dt, CraneInput* in);
  void testCraneReport(const char* tag);
#endif
#ifdef RACER_TEST_DOZER
  static constexpr int kDzSamples = 241;  // pass centre line, every 0.1 m over 24 m
  int dzStep = -1;
  float dzStepClock = 0.0F;
  int dzPass = 0;
  float dzAxisX = 0.0F, dzAxisZ = 1.0F, dzStartX = 0.0F, dzStartZ = 0.0F;
  int dzBox[4] = {0, 0, 0, 0};
  long long dzBooks0[4] = {0, 0, 0, 0};
  float dzTop0[kDzSamples] = {}, dzSolid0[kDzSamples] = {};
  float dzCutFrom = 0.0F, dzCutT = 0.0F, dzTargetM = 0.0F, dzLayerM = 0.0F;
  float dzStallT = 0.0F, dzPeakP = 0.0F, dzSampleT = 0.0F;
  int dzStalls = 0, dzSamplesN = 0, dzMode = 0, dzRipPasses = 0;
  bool dzCarry = false, dzRockHit = false;
  double dzSx = 0, dzSy = 0, dzSxx = 0, dzSyy = 0, dzSxy = 0;  // load vs push pressure
  double dzLx = 0, dzLy = 0, dzLxx = 0, dzLyy = 0, dzLxy = 0;  // load vs lift pressure
  int dzLn = 0;
  double dzKx = 0, dzKy = 0, dzKxx = 0, dzKyy = 0, dzKxy = 0;  // load vs lift pressure (all)
  int dzKn = 0;
  int dzLayer = 0, dzSlot = 0, dzNext = 0;
  bool dzLayerDone = false, dzRipped = false, dzOverDone = false;
  float dzRockT = 0.0F, dzLine = 0.0F, dzOverT = 0.0F, dzOverV = 0.0F, dzRidge0[3] = {};
  long long dzRock0 = 0;
  float dzTargetY(float t) const;
  float dzRidgeH(float t);
  Tyra::Vec4 dzPoint(float t, float lat) const;
  float dzAlong() const;
  float dzLateral() const;
  int dzSample(float t) const;
  void dzPhase(int p, const char* name);
  void dzBooks(long long* out);
  void testDozerSetup();
  void testDozerReport(const char* tag, bool books);
  void dzProfile(const char* tag);
  void testDozerInput(float dt, DozerInput* in);
  float dzSteer(float latT, float yawT);
#endif
#ifdef RACER_TEST_EXCAV
  static constexpr int kExSamples = 101;  // trench centre line, every 0.1 m
  int exStep = -1;
  float exStepClock = 0.0F;
  int exStation = 0, exSegN = 0, exSeg = 0, exSegPasses = 0;
  float exSegs[4][2] = {};
  bool exSegAdj[4] = {}, exSegEndB[4] = {};
  bool exAfterBridge = false, exSegAdjCur = false, exSegEndCur = false;
  int exTunnelB = -1, exTunnelK = 0, exKind = 0, exTunnelRep = 0;
  float exTunnelReach = 0.0F, exTunStartT = 0.0F, exTunEndT = 0.0F;
  float exSegT0 = 0.0F, exSegT1 = 0.0F, exStartT = 0.0F, exA3 = 0.0F, exSwingT = 0.0F;
  float exDragTNow = 0.0F, exDragT = 0.0F, exStallT = 0.0F, exRaise = 0.0F, exBiteM = 0.0F, exPeakDig = 0.0F;
  int exStalls = 0, exPassN = 1;
  int exLoad0G = 0, exLoad0SoilG = 0, exPassLoadG = 0, exPassSoilG = 0;
  float exLoad0M3 = 0.0F, exPassM3 = 0.0F;
  float exFillSum[3] = {0.0F, 0.0F, 0.0F};
  int exFillN[3] = {0, 0, 0};
  bool exBridgeDone[2] = {false, false};
  float exAxisX = 0.0F, exAxisZ = 1.0F, exFarX = 0.0F, exFarZ = 0.0F;
  int exBox[4] = {0, 0, 0, 0};
  long long exSoil0 = 0;
  float exTop0[kExSamples] = {}, exSolid0[kExSamples] = {};
  Tyra::Vec4 exTrenchPoint(float t) const;
  float exPlaneY(float wy) const;
  int exSample(float t) const;
  bool exInBridge(float t, float margin) const;
  float exOperate(float r, float y, float a3, float swingT, ExcavatorInput* in);
  float exJoints(float t1, float t2, float t3, float swingT, ExcavatorInput* in, float r, float y);
  void exPhase(int p, const char* name);
  long long exSoilBoxG();
  void exSpikeReport();
  int exSegLastKind = -1;
  float exSegLastFill = 1.0F;
  int exSegLowDirt = 0;
  bool exSegDirtStarted = false;
  int exSnowSide = 0;
  float exSnowOff = 0.0F;
  long long exTunnelSoilG[2] = {0, 0};
  void testExcavReport(const char* tag, bool books);
  void testExcavSetup();
  void exSegmentLeft(float t0, float t1, float* snowM, float* dirtM);
  void exPassReport();
  int exRoofCells(int b, int* tunnelCells);
  void exBridgeReport(int b, const char* when);
  void testExcavInput(float dt, ExcavatorInput* in);
  void exPlanStation();
  bool exNextPass();
  void testExcavScript(float dt, ExcavatorInput* in);
#endif
#ifdef RACER_LOADER_TEST
  int testPhase = -1;
  float scoopClock = 0.0F;
  float testPhaseClock = 0.0F;
  float testLastPrint = 0.0F;
  bool testReported = false;
  bool testCamInit = false;
  float testFrameMsSum = 0.0F;
  float testFrameMsMax = 0.0F;
  float testCpuMsSum = 0.0F;
  float testCpuMsMax = 0.0F;
  int testFrames = 0;
  unsigned int testPrevFrameCycles = 0;
  bool testSkipNext = false;
  bool testSkipPending = false;
  int testSkippedFrames = 0;
  unsigned int testPrevCpuCycles = 0;
  // Per-section EE cycles of this frame, and of the worst-CPU frame of the
  // report window (upd, loader, service, misc, ground, world, edits, draw, flush).
  static constexpr int kCostN = 12;  // + cubes, car, loader
  unsigned int testCostCur[kCostN] = {};
  unsigned int testCostPrev[kCostN] = {};
  unsigned int testCostWorst[kCostN] = {};
  unsigned int testCostStamp = 0;
  int testRemeshSum = 0;  // full patch builds in the report window
  int testQuadsMax = 0;   // most quads re-meshed in one frame
  unsigned int testCurPhase[5] = {}, testPrevPhase[5] = {}, testWorstPhase[5] = {};
  int testPrevQuads = 0, testCurQuads = 0, testWorstQuads = 0;
  void testCost(int i);
  void testLoaderInput(float dt, LoaderInput* in);
  void testScoopScript(LoaderInput* in);
  void testDumpScript(LoaderInput* in);
  void testPhaseTo(int p, const char* name);
  void testPileReport(const char* tag, float tx, float tz);
  float testPeakBefore = 0.0F;
  bool testCamOverride = false;
  int testSideDropped = 0;
  int testCaveStep = 0;
  long long testCaveSnow0 = 0;
  int testCaveBox[4] = {};
  int testCaveFell = 0;
  long long testCaveRelaxG = 0;
  float testCaveRelaxT = 0.0F;
  float testCaveHold = 0.0F;
  float testCaveFallT = 0.0F;
  static constexpr int kBridgePitch = 12;
  int testBridgeX0 = 0, testBridgeZ0 = 0, testBridgeStep = 0;
  long long testBridgeMass0 = 0;
  float testBridgeFallT = 0.0F;
  float testBridgeRelaxT = 0.0F;
  long long testBridgeRelaxG = 0;
  int testBridgeBox[4] = {0, 0, 0, 0};
  bool testBridgeBoxValid = false;
  bool testBridgeOdd = false;
  bool testPackedDone = false;
  float testHydMsMax = 0.0F;
  float testLoaderMs[4] = {0.0F, 0.0F, 0.0F, 0.0F};
  float testHydT0 = 0.0F, testHydLast = 0.0F, testHydClock = 0.0F, testHydPeakP = 0.0F;
  float testHydRaise[2] = {0.0F, 0.0F};
  int testHydStep = 0, testHydStill = 0;
  float testHydPrevLift = 0.0F, testHydLift0 = 0.0F;
  void testBuildBank();
  void testBuildBridges();
  long long testBridgeBoxMass();
  long long testSoilBoxMass(int cx, int cz);
  // M12 RACER_TEST_STREAM.
#ifdef RACER_TEST_STREAM
  void testStreamScript(LoaderInput* in);
#endif
  // M11 RACER_TEST_ADT.
  void testAdtScript(LoaderInput* lin, AdtInput* ain, float dt);
  void testAdtReport(const char* tag);
  long long testAdtSoilBox();
  int adtPass = 0;           // 0..2 within a job
  int adtJob = 0;            // 0 snow, 1 dirt
  float adtLast = 0.0F, adtPileX = 0.0F, adtPileZ = 0.0F;
  float adtTx = 0.0F, adtTz = 0.0F, adtTipX = 0.0F, adtTipZ = 0.0F;
  float adtFillM3[2] = {0.0F, 0.0F};
  long long adtSnow0 = 0, adtSoil0 = 0;
  bool adtBookOk = true, adtFillOk = true, adtEmptyOk = true, adtPileOk = true;
  // M10 RACER_TEST_DEPOT.
  void testDepotScript(LoaderInput* in);
  float testWax0 = 0.0F, dpPeakP = 0.0F, dpLiftHold0 = 0.0F, dpLast = 0.0F, dpDrift = 0.0F;
  float dpLeakMax = 0.0F;
  int dpRefillMl = 0, dpTankBefore = 0;
  bool dpBookOk = true, dpCavSeen = false, dpInBay = false, dpBroken = false, dpRemovedOpen = false;
  bool dpFixedOk = false, dpTopReached = false, dpActed = false;
  // M9 RACER_TEST_DAMAGE.
  void testDamageScript(LoaderInput* in);
  void testDamageLine(const char* tag);
  float dmLift0 = 0.0F, dmDriftT0 = 0.0F, dmLiftHit = 0.0F, dmDrift10 = 0.0F;
  float dmPeakP = 0.0F, dmPeakCapP = 0.0F, dmLowPAfterBurst = 1e12F, dmBurstT = -1.0F, dmCavT = -1.0F;
  float dmHitNs = 0.0F, dmLast = 0.0F, dmLeakMax = 0.0F;
  int dmHitStage = 0, dmTank0 = 0, dmStainAtCav = 0;
  long long dmLeakedAtBurst = 0;
  bool dmBookOk = true;
  // M6 RACER_TEST_LOADER.
  void testLoaderScript(LoaderInput* in);
  void testBuildPile();
  void testStillSample(bool start);
  void testStillReport(const char* tag);
  int testStillN = 0;
  float testStillMin[3] = {0.0F, 0.0F, 0.0F}, testStillMax[3] = {0.0F, 0.0F, 0.0F};
  float testStillRate = 0.0F;
  float testPileX = 0.0F, testPileZ = 0.0F, testLdTx = 0.0F, testLdTz = 0.0F;
  static constexpr int kRutMax = 64;
  float testRutX[kRutMax] = {}, testRutZ[kRutMax] = {};
  int testRutN = 0;
  float testSink0 = 0.0F;
  unsigned int testLoaderPrev[5] = {0, 0, 0, 0, 0};
  float testStillTilt0 = 0.0F, testStillAxle0 = 0.0F, testStillAxleD = 0.0F;
  int testStillRelaxFrames = 0;
  int testStillPackMilli = 0;
  int testStillFlips = 0;
  int testStillSign[2] = {0, 0};
  float testStillSpeed = 0.0F, testStillLift0 = 0.0F, testStillLiftD = 0.0F;
  int testSoilX = 0, testSoilZ = 0;
  long long testSoil0 = 0;
  bool testLinesNoDepth = false;
  Tyra::Vec4 testCamPos, testCamLook;
  int testSiteX = 0, testSiteZ = 0;
  float testFloorY = 0.0F;
  void testBuildUndercut();
  void testBuildUndercutCam();
  void testScoopReport(const char* tag);
  void testHashReport(const char* tag);
  void testScoopNoteFrame(unsigned int frameCycles, unsigned int cpuCycles);
#endif
  void ink(const Tyra::Vec4& a, const Tyra::Vec4& b, const Tyra::Color& c);
  void carBasis(Tyra::Vec4* fwd, Tyra::Vec4* right, Tyra::Vec4* up) const;
  void drawWheel(const Tyra::Vec4& center, const Tyra::Vec4& axle, float spin,
                 float radius, const Tyra::Color& rubber, const Tyra::Color& hub,
                 float omega = 0.0F);
  void drawPenguin(const Tyra::Vec4& feet, const Tyra::Vec4& fwd,
                   const Tyra::Vec4& right, const Tyra::Vec4& up);
  void drawBoxYaw(const Tyra::Vec4& center, float yaw, float hx, float hy,
                  float hz, const Tyra::Color& color);
  void line(const Tyra::Vec4& a, const Tyra::Vec4& b, const Tyra::Color& c);
  Tyra::Vec4 rotateYaw(const Tyra::Vec4& local, float yaw,
                       const Tyra::Vec4& origin) const;
};

}  // namespace Racer
