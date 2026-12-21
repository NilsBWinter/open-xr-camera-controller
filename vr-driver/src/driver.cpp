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

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <string>

#include "hand_simulation.h"
#include "openvr_driver.h"

using namespace vr;

namespace {

// Must match src/vr.rs.
constexpr uint16_t kPort = 41700;
constexpr char kMagic[4] = {'O', 'X', 'R', 'C'};
constexpr uint8_t kVersion = 2;
constexpr uint8_t kFlagCalibrateFacing = 1;
// A hand counts as lost when no packet came for this long.
constexpr double kStaleSeconds = 0.5;
// Velocity extrapolation is only trusted this far past the last packet.
constexpr double kMaxExtrapolation = 0.1;
// Head position when there is no headset (raw space), meters.
constexpr double kNoHmdHeadHeight = 1.6;

#pragma pack(push, 1)
struct WireHand {
    uint8_t valid;          // position valid
    uint8_t fingers_valid;  // curls valid (the hand model found the hand)
    uint8_t pad[2];
    float pos[3];    // meters, body frame, relative to the head
    float vel[3];    // meters/second, body frame
    float curl[5];   // thumb, index, middle, ring, little: 0 straight .. 1 fist
};
struct Packet {
    char magic[4];
    uint8_t version;
    uint8_t flags;
    uint16_t reserved;
    uint32_t seq;
    WireHand hands[2];  // left, right
};
#pragma pack(pop)
static_assert(sizeof(Packet) == 12 + 2 * 48, "wire format");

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
        UpdateSkeleton();  // SteamVR wants skeleton data right away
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
    void Receive(const WireHand &hand, Clock::time_point when) {
        hand_ = hand;
        received_ = when;
        has_data_ = true;
        // Without fingers (hand not found) keep the last curls.
        if (hand.fingers_valid) std::memcpy(curls_, hand.curl, sizeof curls_);
    }

    void RunFrame(const Head &head, Clock::time_point now) {
        if (object_id_ == k_unTrackedDeviceIndexInvalid) return;
        DriverPose_t pose = {};
        pose.qWorldFromDriverRotation = Identity();
        pose.qDriverFromHeadRotation = Identity();
        pose.qRotation = Multiply(YawQuaternion(head.yaw), PitchQuaternion(kGripPitch));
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
                pose.vecPosition[i] = head.pos[i] + offset[i];
                pose.vecVelocity[i] = age <= kMaxExtrapolation ? velocity[i] : 0.0;
            }
            // The position is from `age` seconds ago; SteamVR predicts forward
            // from there with the velocity.
            pose.poseTimeOffset = -std::fmin(age, kMaxExtrapolation);
            pose.result = TrackingResult_Running_OK;
            pose.poseIsValid = true;
        }
        pose_ = pose;
        VRServerDriverHost()->TrackedDevicePoseUpdated(object_id_, pose, sizeof(DriverPose_t));
        UpdateSkeleton();
    }

private:
    bool IsLeft() const { return role_ == TrackedControllerRole_LeftHand; }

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
    bool has_data_ = false;
    Clock::time_point received_;
    DriverPose_t pose_ = {};
    VRInputComponentHandle_t skeleton_ = k_ulInvalidInputComponentHandle;
    VRInputComponentHandle_t fingers_[4] = {
        k_ulInvalidInputComponentHandle, k_ulInvalidInputComponentHandle,
        k_ulInvalidInputComponentHandle, k_ulInvalidInputComponentHandle};
    float curls_[5] = {};
    MyHandSimulation hand_sim_;
    VRBoneTransform_t bones_[eBone_Count] = {};
};

class Provider : public IServerTrackedDeviceProvider {
public:
    EVRInitError Init(IVRDriverContext *context) override {
        VR_INIT_SERVER_DRIVER_CONTEXT(context);
        Log("driver loaded (step 5d: hand positions and finger curls over UDP)");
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
        if (socket_ >= 0) close(socket_);
        socket_ = -1;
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
        socket_ = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
        sockaddr_in addr = {};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(kPort);
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (socket_ < 0 || bind(socket_, reinterpret_cast<sockaddr *>(&addr), sizeof addr) != 0) {
            Log("could not listen on 127.0.0.1:" + std::to_string(kPort) + ": " +
                std::strerror(errno));
            if (socket_ >= 0) close(socket_);
            socket_ = -1;
            return;
        }
        Log("listening on 127.0.0.1:" + std::to_string(kPort));
    }

    // Takes every waiting packet; the newest wins.
    void ReadPackets(Clock::time_point now) {
        if (socket_ < 0) return;
        Packet packet;
        for (;;) {
            const ssize_t n = recv(socket_, &packet, sizeof packet, 0);
            if (n < 0) break;  // EAGAIN: nothing more waiting
            if (n != static_cast<ssize_t>(sizeof packet) ||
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
            left_.Receive(packet.hands[0], now);
            right_.Receive(packet.hands[1], now);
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
    int socket_ = -1;
    bool receiving_ = false;
    bool warned_bad_packet_ = false;
    bool calibrate_requested_ = false;
    bool has_facing_ = false;
    double facing_yaw_ = 0.0;
};

Provider g_provider;

}  // namespace

// SteamVR looks up this symbol when it loads the driver.
extern "C" __attribute__((visibility("default"))) void *HmdDriverFactory(
    const char *interface_name, int *return_code) {
    if (std::strcmp(interface_name, IServerTrackedDeviceProvider_Version) == 0) {
        return &g_provider;
    }
    if (return_code) *return_code = VRInitError_Init_InterfaceNotFound;
    return nullptr;
}
