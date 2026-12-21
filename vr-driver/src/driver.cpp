// SteamVR driver for the Open XR Camera Controller.
//
// Adds two virtual hand controllers (left/right) to SteamVR. The driver is
// kept deliberately thin: all tracking and mapping logic lives in the Rust
// app, which will feed poses and inputs to this driver over a local socket
// (roadmap 5b/5c). A crash here takes SteamVR down, so keep it simple.
//
// Step 5a: the controllers show up at a fixed spot in front of the play
// space origin, to prove that building, registering and loading work.

#include <cstring>
#include <string>

#include "openvr_driver.h"

using namespace vr;

namespace {

void Log(const std::string &message) {
    if (IVRDriverLog *log = VRDriverLog()) {
        log->Log(("[oxr_camera] " + message + "\n").c_str());
    }
}

HmdQuaternion_t Identity() { return {1.0, 0.0, 0.0, 0.0}; }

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
        VRProperties()->SetStringProperty(props, Prop_ControllerType_String,
                                          "oxr_camera_controller");
        VRProperties()->SetStringProperty(props, Prop_InputProfilePath_String,
                                          "{oxr_camera}/input/oxr_camera_controller_profile.json");
        // Borrow the Index controller model from SteamVR so it is easy to spot.
        VRProperties()->SetStringProperty(
            props, Prop_RenderModelName_String,
            IsLeft() ? "{indexcontroller}valve_controller_knu_1_0_left"
                     : "{indexcontroller}valve_controller_knu_1_0_right");
        Log(std::string("activated ") + Serial());
        return VRInitError_None;
    }

    void Deactivate() override { object_id_ = k_unTrackedDeviceIndexInvalid; }
    void EnterStandby() override {}
    void *GetComponent(const char *) override { return nullptr; }
    void DebugRequest(const char *, char *response, uint32_t size) override {
        if (size > 0) response[0] = '\0';
    }

    DriverPose_t GetPose() override {
        DriverPose_t pose = {};
        pose.qWorldFromDriverRotation = Identity();
        pose.qDriverFromHeadRotation = Identity();
        pose.qRotation = Identity();
        // Meters: x right, y up, -z forward. Chest height, half a meter ahead.
        pose.vecPosition[0] = IsLeft() ? -0.25 : 0.25;
        pose.vecPosition[1] = 1.1;
        pose.vecPosition[2] = -0.5;
        pose.result = TrackingResult_Running_OK;
        pose.poseIsValid = true;
        pose.deviceIsConnected = true;
        return pose;
    }

    void RunFrame() {
        if (object_id_ == k_unTrackedDeviceIndexInvalid) return;
        DriverPose_t pose = GetPose();
        VRServerDriverHost()->TrackedDevicePoseUpdated(object_id_, pose, sizeof(DriverPose_t));
    }

private:
    bool IsLeft() const { return role_ == TrackedControllerRole_LeftHand; }

    ETrackedControllerRole role_;
    uint32_t object_id_ = k_unTrackedDeviceIndexInvalid;
};

class Provider : public IServerTrackedDeviceProvider {
public:
    EVRInitError Init(IVRDriverContext *context) override {
        VR_INIT_SERVER_DRIVER_CONTEXT(context);
        Log("driver loaded (step 5a: fixed poses)");
        for (Controller *c : {&left_, &right_}) {
            if (!VRServerDriverHost()->TrackedDeviceAdded(c->Serial(),
                                                          TrackedDeviceClass_Controller, c)) {
                Log(std::string("could not add ") + c->Serial());
            }
        }
        return VRInitError_None;
    }

    void Cleanup() override { VR_CLEANUP_SERVER_DRIVER_CONTEXT(); }
    const char *const *GetInterfaceVersions() override { return k_InterfaceVersions; }

    void RunFrame() override {
        left_.RunFrame();
        right_.RunFrame();
    }

    bool ShouldBlockStandbyMode() override { return false; }
    void EnterStandby() override {}
    void LeaveStandby() override {}

private:
    Controller left_{TrackedControllerRole_LeftHand};
    Controller right_{TrackedControllerRole_RightHand};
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
