// SteamVR driver for the Open XR Camera Controller.
//
// Adds two virtual hand controllers (left/right) to SteamVR. The driver is
// kept deliberately thin: all tracking and mapping logic lives in the Rust
// app, which sends hand positions over UDP (see `Packet`). A crash here takes
// SteamVR down, so keep it simple: no threads, no allocations per frame.
//
// Placement: the app sends each hand relative to the head, in meters, in a
// body frame (x = person's right, y = up, z = forward). The driver puts the
// head at the headset's raw pose (the same raw tracking space our poses are
// in) and turns the body frame to the "facing" direction: the headset's yaw
// saved when the app asks to calibrate ("Calibrate"), or the headset's
// current yaw until then. Without a headset the head is fixed at 1.6 m.
//
// Fingers: the app sends a curl (0 straight .. 1 fist) per finger; Valve's
// hand simulation sample (third_party/openvr_samples) turns that into the
// 31-bone SteamVR hand skeleton (/input/skeleton/left|right), which SteamVR
// and games that support skeletal input draw as a hand.
//
// Hand rotation: the app sends the palm's rotation (a frame built from the
// wrist and the index, middle and little knuckles, see `PalmFrame`). The
// driver builds the same frame from the skeleton in controller space once,
// and turns and places the controller so the skeleton's palm matches the
// real one, with the skeleton's wrist on the real wrist. Until a rotation
// arrives, the controller keeps a fixed grip tilt with its origin at the
// wrist.

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#ifdef _MSC_VER
#pragma comment(lib, "ws2_32.lib")
#endif
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <chrono>
#include <cmath>
#include <cstring>
#include <string>

#include "hand_simulation.h"
#include "openvr_driver.h"

using namespace vr;

namespace {

// The UDP socket, the same on Linux and Windows (Winsock).
#ifdef _WIN32
using Socket = SOCKET;
const Socket kNoSocket = INVALID_SOCKET;
void CloseSocket(Socket s) { closesocket(s); }
std::string SocketError() { return "error " + std::to_string(WSAGetLastError()); }
bool SetNonBlocking(Socket s) {
    u_long on = 1;
    return ioctlsocket(s, FIONBIO, &on) == 0;
}
#else
using Socket = int;
const Socket kNoSocket = -1;
void CloseSocket(Socket s) { close(s); }
std::string SocketError() { return std::strerror(errno); }
bool SetNonBlocking(Socket s) { return fcntl(s, F_SETFL, fcntl(s, F_GETFL) | O_NONBLOCK) == 0; }
#endif

// Must match src/vr.rs.
constexpr uint16_t kPort = 41700;
constexpr char kMagic[4] = {'O', 'X', 'R', 'C'};
constexpr uint8_t kVersion = 6;
// WireHand::buttons bits (src/vr.rs BUTTON_*).
constexpr uint8_t kButtonA = 1, kButtonB = 2, kButtonSystem = 4, kButtonStick = 8;
// The trigger "clicks" from this value on (real Index: a click at the end of
// the pull); touch counts from a small value on.
constexpr float kTriggerClick = 0.9f;
constexpr float kTouch = 0.05f;
// Grip force (squeeze) starts when the grip is this closed; some games grab
// with the force instead of the value.
constexpr float kGripForceFrom = 0.7f;
constexpr uint8_t kFlagCalibrateFacing = 1;
// A hand counts as lost when no packet came for this long.
constexpr double kStaleSeconds = 0.5;
// Velocity extrapolation is only trusted this far past the last packet.
constexpr double kMaxExtrapolation = 0.1;
// SteamVR is told a pose is at most this old (camera image to now), so it
// predicts at most this far forward with the velocity.
constexpr double kMaxPrediction = 0.25;
// Head position when there is no headset (raw space), meters.
constexpr double kNoHmdHeadHeight = 1.6;

#pragma pack(push, 1)
struct WireHand {
    uint8_t valid;           // position valid
    uint8_t fingers_valid;   // curls valid (the hand model found the hand)
    uint8_t rotation_valid;  // rotation valid
    uint8_t buttons;         // kButton* bits
    float pos[3];   // meters, body frame, relative to the head
    float vel[3];   // meters/second, body frame
    float curl[5];  // thumb, index, middle, ring, little: 0 straight .. 1 fist
    float rot[4];   // palm rotation (w, x, y, z), body frame with OpenVR axes
    float trigger;  // 0..1
    float grip;     // 0..1
    float stick[2]; // -1..1, + = right / forward
    float angular[3]; // palm angular velocity, rad/s, body frame with OpenVR axes
};
struct Packet {
    char magic[4];
    uint8_t version;
    uint8_t flags;
    uint16_t reserved;
    uint32_t seq;
    float latency;      // seconds from the camera image to sending, incl. the
                        // assumed camera delay ("Prediction" in the app)
    WireHand hands[2];  // left, right
};
#pragma pack(pop)
static_assert(sizeof(Packet) == 16 + 2 * 92, "wire format");

using Clock = std::chrono::steady_clock;

void Log(const std::string &message) {
    if (IVRDriverLog *log = VRDriverLog()) {
        log->Log(("[oxr_camera] " + message + "\n").c_str());
    }
}

HmdQuaternion_t Identity() { return {1.0, 0.0, 0.0, 0.0}; }

// Rotation about the vertical axis.
HmdQuaternion_t YawQuaternion(double yaw) {
    return {std::cos(yaw / 2), 0.0, std::sin(yaw / 2), 0.0};
}

// Rotation about the sideways (x) axis.
HmdQuaternion_t PitchQuaternion(double pitch) {
    return {std::cos(pitch / 2), std::sin(pitch / 2), 0.0, 0.0};
}

// a then b in a's frame: a * b.
HmdQuaternion_t Multiply(const HmdQuaternion_t &a, const HmdQuaternion_t &b) {
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
}

HmdQuaternion_t Conjugate(const HmdQuaternion_t &q) { return {q.w, -q.x, -q.y, -q.z}; }

// `v` rotated by `q`.
void Rotate(const HmdQuaternion_t &q, const double v[3], double out[3]) {
    const HmdQuaternion_t p = Multiply(Multiply(q, {0.0, v[0], v[1], v[2]}), Conjugate(q));
    out[0] = p.x;
    out[1] = p.y;
    out[2] = p.z;
}

void Sub(const double a[3], const double b[3], double out[3]) {
    for (int i = 0; i < 3; ++i) out[i] = a[i] - b[i];
}

void Cross(const double a[3], const double b[3], double out[3]) {
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

bool Normalize(double v[3]) {
    const double len = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (len < 1e-9) return false;
    for (int i = 0; i < 3; ++i) v[i] /= len;
    return true;
}

// The rotation whose matrix has the orthonormal columns x, y, z.
HmdQuaternion_t FromColumns(const double x[3], const double y[3], const double z[3]) {
    const double m[3][3] = {{x[0], y[0], z[0]}, {x[1], y[1], z[1]}, {x[2], y[2], z[2]}};
    const double trace = m[0][0] + m[1][1] + m[2][2];
    HmdQuaternion_t q;
    if (trace > 0) {
        const double s = std::sqrt(trace + 1.0) * 2;
        q = {s / 4, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s};
    } else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) {
        const double s = std::sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2;
        q = {(m[2][1] - m[1][2]) / s, s / 4, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s};
    } else if (m[1][1] > m[2][2]) {
        const double s = std::sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2;
        q = {(m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, s / 4, (m[1][2] + m[2][1]) / s};
    } else {
        const double s = std::sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2;
        q = {(m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, s / 4};
    }
    const double len = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return {q.w / len, q.x / len, q.y / len, q.z / len};
}

// The palm frame, built exactly like `quat::palm_frame` in the app: y from
// the wrist to the middle knuckle, z = (index − little knuckle) × y,
// x = y × z. False for a degenerate hand.
bool PalmFrame(const double wrist[3], const double index[3], const double middle[3],
               const double little[3], HmdQuaternion_t *out) {
    double x[3], y[3], z[3], across[3];
    Sub(middle, wrist, y);
    Sub(index, little, across);
    if (!Normalize(y)) return false;
    Cross(across, y, z);
    if (!Normalize(z)) return false;
    Cross(y, z, x);
    *out = FromColumns(x, y, z);
    return true;
}

// The Index controller model's grip runs from its origin (top of the ring)
// toward +z, i.e. straight back with no rotation. Tilting it by this pitch
// about x points the grip down and a little back, like holding it with the
// forearm forward. Fixed until the hand's orientation is tracked (step 5d).
constexpr double kGripPitch = 65.0 * 3.14159265358979 / 180.0;

// Body frame (x right, y up, z forward) to raw space, turned by `yaw`.
// OpenVR: x right, y up, -z forward.
void BodyToWorld(const float in[3], double yaw, double out[3]) {
    const double x = in[0], y = in[1], z = -in[2];
    out[0] = x * std::cos(yaw) + z * std::sin(yaw);
    out[1] = y;
    out[2] = -x * std::sin(yaw) + z * std::cos(yaw);
}

// Where the head is and which way the body faces, in raw space.
struct Head {
    double pos[3] = {0.0, kNoHmdHeadHeight, 0.0};
    double yaw = 0.0;
};

class Controller : public ITrackedDeviceServerDriver {
public:
    explicit Controller(ETrackedControllerRole role) : role_(role) {}

    const char *Serial() const { return IsLeft() ? "oxr_camera_left" : "oxr_camera_right"; }

    EVRInitError Activate(uint32_t object_id) override {
        object_id_ = object_id;
        PropertyContainerHandle_t props =
            VRProperties()->TrackedDeviceToPropertyContainer(object_id_);
        VRProperties()->SetStringProperty(props, Prop_ManufacturerName_String,
                                          "Open XR Camera Controller");
        VRProperties()->SetStringProperty(props, Prop_ModelNumber_String, "OXR Camera Hand");
        VRProperties()->SetStringProperty(props, Prop_SerialNumber_String, Serial());
        VRProperties()->SetInt32Property(props, Prop_ControllerRoleHint_Int32, role_);
        // Present as Valve Index controllers ("knuckles", Valve's input
        // profile): apps only bind input (and the hand skeleton) for
        // controller types they know, and Index support is widespread. Real
        // Index controllers shouldn't be on at the same time.
        VRProperties()->SetStringProperty(props, Prop_ControllerType_String, "knuckles");
        VRProperties()->SetStringProperty(props, Prop_InputProfilePath_String,
                                          "{indexcontroller}/input/index_controller_profile.json");
        // Borrow the Index controller model from SteamVR so it is easy to spot.
        VRProperties()->SetStringProperty(
            props, Prop_RenderModelName_String,
            IsLeft() ? "{indexcontroller}valve_controller_knu_1_0_left"
                     : "{indexcontroller}valve_controller_knu_1_0_right");
        // Hand skeleton, positioned relative to the controller model like a
        // hand holding an Index controller. Partial: fingers are estimated.
        const EVRInputError err = VRDriverInput()->CreateSkeletonComponent(
            props, IsLeft() ? "/input/skeleton/left" : "/input/skeleton/right",
            IsLeft() ? "/skeleton/hand/left" : "/skeleton/hand/right", "/pose/raw",
            VRSkeletalTracking_Partial, nullptr, 0, &skeleton_);
        if (err != VRInputError_None) {
            Log("could not create the hand skeleton: error " + std::to_string(err));
            skeleton_ = k_ulInvalidInputComponentHandle;
        }
        // Finger curls as the Index's per-finger values (thumb has none).
        const char *const finger_paths[4] = {"/input/finger/index", "/input/finger/middle",
                                             "/input/finger/ring", "/input/finger/pinky"};
        for (int i = 0; i < 4; ++i) {
            VRDriverInput()->CreateScalarComponent(props, finger_paths[i], &fingers_[i],
                                                   VRScalarType_Absolute,
                                                   VRScalarUnits_NormalizedOneSided);
        }
        CreateInputs(props);
        UpdateSkeleton();  // SteamVR wants skeleton data right away
        MeasureSkeletonPalm();
        Log(std::string("activated ") + Serial());
        return VRInitError_None;
    }

    void Deactivate() override { object_id_ = k_unTrackedDeviceIndexInvalid; }
    void EnterStandby() override {}
    void *GetComponent(const char *) override { return nullptr; }
    void DebugRequest(const char *, char *response, uint32_t size) override {
        if (size > 0) response[0] = '\0';
    }
    DriverPose_t GetPose() override { return pose_; }

    // A new hand state from the app.
    void Receive(const WireHand &hand, float latency, Clock::time_point when) {
        hand_ = hand;
        latency_ = std::isfinite(latency) && latency > 0.f ? latency : 0.0;
        received_ = when;
        has_data_ = true;
        // Without fingers (hand not found) keep the last curls and rotation.
        if (hand.fingers_valid) std::memcpy(curls_, hand.curl, sizeof curls_);
        if (hand.rotation_valid) {
            palm_ = {hand.rot[0], hand.rot[1], hand.rot[2], hand.rot[3]};
            has_palm_ = true;
        }
    }

    void RunFrame(const Head &head, Clock::time_point now) {
        if (object_id_ == k_unTrackedDeviceIndexInvalid) return;
        DriverPose_t pose = {};
        pose.qWorldFromDriverRotation = Identity();
        pose.qDriverFromHeadRotation = Identity();
        // With a palm rotation: controller = real palm × (skeleton palm in
        // controller space)⁻¹, and the skeleton's wrist sits on the hand
        // position. Without: a fixed grip tilt, origin at the hand position.
        const bool aligned = has_palm_ && has_skeleton_palm_;
        pose.qRotation =
            aligned ? Multiply(Multiply(YawQuaternion(head.yaw), palm_), Conjugate(skeleton_palm_))
                    : Multiply(YawQuaternion(head.yaw), PitchQuaternion(kGripPitch));
        double wrist_offset[3] = {0.0, 0.0, 0.0};
        if (aligned) Rotate(pose.qRotation, skeleton_wrist_, wrist_offset);
        pose.deviceIsConnected = true;

        const double age = std::chrono::duration<double>(now - received_).count();
        if (!has_data_ || !hand_.valid || age > kStaleSeconds) {
            // Keep the last position, but tell SteamVR it isn't tracked.
            for (int i = 0; i < 3; ++i) pose.vecPosition[i] = pose_.vecPosition[i];
            pose.result = TrackingResult_Running_OutOfRange;
            pose.poseIsValid = false;
        } else {
            double offset[3], velocity[3];
            BodyToWorld(hand_.pos, head.yaw, offset);
            BodyToWorld(hand_.vel, head.yaw, velocity);
            for (int i = 0; i < 3; ++i) {
                pose.vecPosition[i] = head.pos[i] + offset[i] - wrist_offset[i];
                pose.vecVelocity[i] = age <= kMaxExtrapolation ? velocity[i] : 0.0;
            }
            // The palm's turn rate, in world space like the velocity: the
            // controller is yaw × palm × constant, so it turns like the
            // palm, rotated by the yaw. SteamVR predicts the rotation with it.
            if (aligned && hand_.rotation_valid && age <= kMaxExtrapolation) {
                const double angular[3] = {hand_.angular[0], hand_.angular[1], hand_.angular[2]};
                Rotate(YawQuaternion(head.yaw), angular, pose.vecAngularVelocity);
            }
            // The position shows the hand as it was when the camera took the
            // image: `latency` before sending plus `age` since. SteamVR
            // predicts forward from there with the velocity.
            pose.poseTimeOffset = -std::fmin(latency_ + age, kMaxPrediction);
            pose.result = TrackingResult_Running_OK;
            pose.poseIsValid = true;
        }
        pose_ = pose;
        VRServerDriverHost()->TrackedDevicePoseUpdated(object_id_, pose, sizeof(DriverPose_t));
        UpdateSkeleton();
        // Inputs go neutral when the app stops sending.
        UpdateInputs(has_data_ && age <= kStaleSeconds ? hand_ : WireHand{});
    }

private:
    bool IsLeft() const { return role_ == TrackedControllerRole_LeftHand; }

    // The Index controller inputs (paths from Valve's
    // index_controller_profile.json) that the app can drive.
    enum Bool { kA, kATouch, kB, kBTouch, kSystem, kTriggerClick, kTriggerTouch, kGripTouch,
                kStickClick, kStickTouch, kBoolCount };
    enum Scalar { kTrigger, kGrip, kGripForce, kStickX, kStickY, kScalarCount };

    void CreateInputs(PropertyContainerHandle_t props) {
        const char *const bools[kBoolCount] = {
            "/input/a/click",       "/input/a/touch",        "/input/b/click",
            "/input/b/touch",       "/input/system/click",   "/input/trigger/click",
            "/input/trigger/touch", "/input/grip/touch",     "/input/thumbstick/click",
            "/input/thumbstick/touch"};
        for (int i = 0; i < kBoolCount; ++i) {
            if (VRDriverInput()->CreateBooleanComponent(props, bools[i], &bools_[i]) !=
                VRInputError_None) {
                bools_[i] = k_ulInvalidInputComponentHandle;
            }
        }
        struct ScalarSpec { const char *path; EVRScalarUnits units; };
        const ScalarSpec scalars[kScalarCount] = {
            {"/input/trigger/value", VRScalarUnits_NormalizedOneSided},
            {"/input/grip/value", VRScalarUnits_NormalizedOneSided},
            {"/input/grip/force", VRScalarUnits_NormalizedOneSided},
            {"/input/thumbstick/x", VRScalarUnits_NormalizedTwoSided},
            {"/input/thumbstick/y", VRScalarUnits_NormalizedTwoSided}};
        for (int i = 0; i < kScalarCount; ++i) {
            if (VRDriverInput()->CreateScalarComponent(props, scalars[i].path, &scalars_[i],
                                                       VRScalarType_Absolute,
                                                       scalars[i].units) != VRInputError_None) {
                scalars_[i] = k_ulInvalidInputComponentHandle;
            }
        }
    }

    void UpdateInputs(const WireHand &h) {
        const auto clamp = [](float v, float lo, float hi) { return std::fmin(std::fmax(v, lo), hi); };
        const float trigger = clamp(h.trigger, 0.f, 1.f), grip = clamp(h.grip, 0.f, 1.f);
        const float sx = clamp(h.stick[0], -1.f, 1.f), sy = clamp(h.stick[1], -1.f, 1.f);
        const bool bools[kBoolCount] = {
            (h.buttons & kButtonA) != 0, (h.buttons & kButtonA) != 0,
            (h.buttons & kButtonB) != 0, (h.buttons & kButtonB) != 0,
            (h.buttons & kButtonSystem) != 0, trigger >= kTriggerClick,
            trigger >= kTouch, grip >= kTouch,
            (h.buttons & kButtonStick) != 0,
            (h.buttons & kButtonStick) != 0 || std::fabs(sx) + std::fabs(sy) >= kTouch};
        const float force = clamp((grip - kGripForceFrom) / (1.f - kGripForceFrom), 0.f, 1.f);
        const float scalars[kScalarCount] = {trigger, grip, force, sx, sy};
        for (int i = 0; i < kBoolCount; ++i) {
            if (bools_[i] != k_ulInvalidInputComponentHandle) {
                VRDriverInput()->UpdateBooleanComponent(bools_[i], bools[i], 0.0);
            }
        }
        for (int i = 0; i < kScalarCount; ++i) {
            if (scalars_[i] != k_ulInvalidInputComponentHandle) {
                VRDriverInput()->UpdateScalarComponent(scalars_[i], scalars[i], 0.0);
            }
        }
    }

    // The skeleton's open-hand palm frame and wrist position in controller
    // space (bone transforms are relative to their parent bone).
    void MeasureSkeletonPalm() {
        VRBoneTransform_t bones[eBone_Count];
        hand_sim_.ComputeSkeletonTransforms(role_, {0.f, 0.f, 0.f, 0.f, 0.f},
                                            {0.f, 0.f, 0.f, 0.f, 0.f}, bones);
        double pos[eBone_Count][3] = {};
        HmdQuaternion_t rot[eBone_Count];
        rot[eBone_Root] = Identity();
        for (int b = eBone_Wrist; b <= eBone_PinkyFinger4; ++b) {
            const bool finger_base = b == eBone_Thumb0 || b == eBone_IndexFinger0 ||
                                     b == eBone_MiddleFinger0 || b == eBone_RingFinger0 ||
                                     b == eBone_PinkyFinger0;
            const int parent = b == eBone_Wrist ? eBone_Root : finger_base ? eBone_Wrist : b - 1;
            const HmdQuaternionf_t &o = bones[b].orientation;
            const double local[3] = {bones[b].position.v[0], bones[b].position.v[1],
                                     bones[b].position.v[2]};
            double moved[3];
            Rotate(rot[parent], local, moved);
            for (int i = 0; i < 3; ++i) pos[b][i] = pos[parent][i] + moved[i];
            rot[b] = Multiply(rot[parent], {o.w, o.x, o.y, o.z});
        }
        // Knuckles = where the proximal bones start (MediaPipe's MCPs).
        has_skeleton_palm_ = PalmFrame(pos[eBone_Wrist], pos[eBone_IndexFinger1],
                                       pos[eBone_MiddleFinger1], pos[eBone_PinkyFinger1],
                                       &skeleton_palm_);
        for (int i = 0; i < 3; ++i) skeleton_wrist_[i] = pos[eBone_Wrist][i];
        if (!has_skeleton_palm_) Log("could not measure the skeleton's palm");
    }

    void UpdateSkeleton() {
        if (skeleton_ == k_ulInvalidInputComponentHandle) return;
        const MyFingerCurls curls = {curls_[0], curls_[1], curls_[2], curls_[3], curls_[4]};
        const MyFingerSplays splays = {0.f, 0.f, 0.f, 0.f, 0.f};
        hand_sim_.ComputeSkeletonTransforms(role_, curls, splays, bones_);
        // The same pose with and without a controller in the hand: ours is
        // an empty hand either way.
        for (EVRSkeletalMotionRange range :
             {VRSkeletalMotionRange_WithController, VRSkeletalMotionRange_WithoutController}) {
            VRDriverInput()->UpdateSkeletonComponent(skeleton_, range, bones_, eBone_Count);
        }
        for (int i = 0; i < 4; ++i) {
            if (fingers_[i] != k_ulInvalidInputComponentHandle) {
                VRDriverInput()->UpdateScalarComponent(fingers_[i], curls_[i + 1], 0.0);
            }
        }
    }

    ETrackedControllerRole role_;
    uint32_t object_id_ = k_unTrackedDeviceIndexInvalid;
    WireHand hand_ = {};
    double latency_ = 0.0;
    bool has_data_ = false;
    Clock::time_point received_;
    DriverPose_t pose_ = {};
    VRInputComponentHandle_t skeleton_ = k_ulInvalidInputComponentHandle;
    VRInputComponentHandle_t fingers_[4] = {
        k_ulInvalidInputComponentHandle, k_ulInvalidInputComponentHandle,
        k_ulInvalidInputComponentHandle, k_ulInvalidInputComponentHandle};
    float curls_[5] = {};
    VRInputComponentHandle_t bools_[kBoolCount] = {};
    VRInputComponentHandle_t scalars_[kScalarCount] = {};
    HmdQuaternion_t palm_ = {1.0, 0.0, 0.0, 0.0};  // real palm, body frame
    bool has_palm_ = false;
    HmdQuaternion_t skeleton_palm_ = {1.0, 0.0, 0.0, 0.0};  // controller space
    double skeleton_wrist_[3] = {0.0, 0.0, 0.0};             // controller space
    bool has_skeleton_palm_ = false;
    MyHandSimulation hand_sim_;
    VRBoneTransform_t bones_[eBone_Count] = {};
};

class Provider : public IServerTrackedDeviceProvider {
public:
    EVRInitError Init(IVRDriverContext *context) override {
        VR_INIT_SERVER_DRIVER_CONTEXT(context);
        Log("driver loaded (wire v6: hands, controller inputs and rotation prediction over UDP)");
        OpenSocket();
        for (Controller *c : {&left_, &right_}) {
            if (!VRServerDriverHost()->TrackedDeviceAdded(c->Serial(),
                                                          TrackedDeviceClass_Controller, c)) {
                Log(std::string("could not add ") + c->Serial());
            }
        }
        return VRInitError_None;
    }

    void Cleanup() override {
        if (socket_ != kNoSocket) CloseSocket(socket_);
        socket_ = kNoSocket;
#ifdef _WIN32
        if (winsock_) WSACleanup();
        winsock_ = false;
#endif
        VR_CLEANUP_SERVER_DRIVER_CONTEXT();
    }

    const char *const *GetInterfaceVersions() override { return k_InterfaceVersions; }

    void RunFrame() override {
        const Clock::time_point now = Clock::now();
        ReadPackets(now);
        const Head head = CurrentHead();
        left_.RunFrame(head, now);
        right_.RunFrame(head, now);
    }

    bool ShouldBlockStandbyMode() override { return false; }
    void EnterStandby() override {}
    void LeaveStandby() override {}

private:
    void OpenSocket() {
#ifdef _WIN32
        WSADATA wsa;
        if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
            Log("could not start Winsock");
            return;
        }
        winsock_ = true;
#endif
        socket_ = socket(AF_INET, SOCK_DGRAM, 0);
        sockaddr_in addr = {};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(kPort);
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (socket_ == kNoSocket || !SetNonBlocking(socket_) ||
            bind(socket_, reinterpret_cast<sockaddr *>(&addr), sizeof addr) != 0) {
            Log("could not listen on 127.0.0.1:" + std::to_string(kPort) + ": " + SocketError());
            if (socket_ != kNoSocket) CloseSocket(socket_);
            socket_ = kNoSocket;
            return;
        }
        Log("listening on 127.0.0.1:" + std::to_string(kPort));
    }

    // Takes every waiting packet; the newest wins.
    void ReadPackets(Clock::time_point now) {
        if (socket_ == kNoSocket) return;
        Packet packet;
        for (;;) {
            const long n = recv(socket_, reinterpret_cast<char *>(&packet), sizeof packet, 0);
            if (n < 0) break;  // would block: nothing more waiting
            if (n != static_cast<long>(sizeof packet) ||
                std::memcmp(packet.magic, kMagic, 4) != 0 || packet.version != kVersion) {
                if (!warned_bad_packet_) {
                    Log("ignoring a packet with the wrong size, magic or version");
                    warned_bad_packet_ = true;
                }
                continue;
            }
            if (!receiving_) {
                Log("receiving hand positions from the app");
                receiving_ = true;
            }
            left_.Receive(packet.hands[0], packet.latency, now);
            right_.Receive(packet.hands[1], packet.latency, now);
            if (packet.flags & kFlagCalibrateFacing) calibrate_requested_ = true;
        }
    }

    // The headset's raw pose, or the fixed head without one.
    Head CurrentHead() {
        Head head;
        TrackedDevicePose_t poses[k_unTrackedDeviceIndex_Hmd + 1] = {};
        VRServerDriverHost()->GetRawTrackedDevicePoses(0.0f, poses, k_unTrackedDeviceIndex_Hmd + 1);
        const TrackedDevicePose_t &hmd = poses[k_unTrackedDeviceIndex_Hmd];
        if (hmd.bPoseIsValid) {
            const HmdMatrix34_t &m = hmd.mDeviceToAbsoluteTracking;
            for (int i = 0; i < 3; ++i) head.pos[i] = m.m[i][3];
            // The headset looks along its -z axis; yaw of that, about +y.
            const double fx = -m.m[0][2], fz = -m.m[2][2];
            const double hmd_yaw = std::atan2(-fx, -fz);
            if (calibrate_requested_) {
                facing_yaw_ = hmd_yaw;
                has_facing_ = true;
                calibrate_requested_ = false;
                Log("facing direction saved");
            }
            head.yaw = has_facing_ ? facing_yaw_ : hmd_yaw;
        } else {
            head.yaw = has_facing_ ? facing_yaw_ : 0.0;
        }
        return head;
    }

    Controller left_{TrackedControllerRole_LeftHand};
    Controller right_{TrackedControllerRole_RightHand};
    Socket socket_ = kNoSocket;
#ifdef _WIN32
    bool winsock_ = false;
#endif
    bool receiving_ = false;
    bool warned_bad_packet_ = false;
    bool calibrate_requested_ = false;
    bool has_facing_ = false;
    double facing_yaw_ = 0.0;
};

Provider g_provider;

}  // namespace

// SteamVR looks up this symbol when it loads the driver.
#ifdef _WIN32
#define OXR_EXPORT __declspec(dllexport)
#else
#define OXR_EXPORT __attribute__((visibility("default")))
#endif
extern "C" OXR_EXPORT void *HmdDriverFactory(
    const char *interface_name, int *return_code) {
    if (std::strcmp(interface_name, IServerTrackedDeviceProvider_Version) == 0) {
        return &g_provider;
    }
    if (return_code) *return_code = VRInitError_Init_InterfaceNotFound;
    return nullptr;
}
