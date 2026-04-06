// Avatar Hand — Quest hand tracking to ESP32 UDP streaming
//
// Reads right-hand finger joint positions via OpenXR hand tracking,
// computes finger curl values, and streams them as 9-byte UDP packets
// to the ESP32 servo controller. Renders a teal hand mesh overlay and
// a floating debug panel with live finger values.

#include <openxr/openxr.h>
#include <cmath>
#include <cstring>
#include <vector>

#include <android/log.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include "XrApp.h"
#include "Misc/Log.h"
#include "Input/HandRenderer.h"
#include "Input/TinyUI.h"

// ---- Configuration ----
static constexpr const char* ESP32_IP = "192.168.4.1";
static constexpr int ESP32_PORT = 8266;
static constexpr float SEND_INTERVAL_SEC = 1.0f / 60.0f;
static constexpr float CURL_SCALE = 1.4f; // Scale up so ~70% human curl = 100% robot

// ---- OpenXR hand joint indices (XR_EXT_hand_tracking) ----
// Thumb:  2=metacarpal 3=proximal 4=distal 5=tip
// Index:  6=metacarpal 7=proximal 8=intermediate 9=distal 10=tip
// Middle: 11=metacarpal 12=proximal 13=intermediate 14=distal 15=tip
// Ring:   16=metacarpal 17=proximal 18=intermediate 19=distal 20=tip
// Pinky:  21=metacarpal 22=proximal 23=intermediate 24=distal 25=tip

// ---- Helpers ----

struct Vec3 {
    float x, y, z;
};

static Vec3 toVec3(const XrVector3f& v) {
    return {v.x, v.y, v.z};
}

static Vec3 sub(Vec3 a, Vec3 b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

static float dot(Vec3 a, Vec3 b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static float length(Vec3 v) {
    return sqrtf(dot(v, v));
}

static Vec3 normalize(Vec3 v) {
    float len = length(v);
    if (len < 1e-6f) return {0, 0, 0};
    return {v.x / len, v.y / len, v.z / len};
}

// Angle between two direction vectors in radians
static float angleBetween(Vec3 a, Vec3 b) {
    a = normalize(a);
    b = normalize(b);
    float d = dot(a, b);
    d = fmaxf(-1.0f, fminf(1.0f, d));
    return acosf(d);
}

// Compute curl for a 4-bone finger (index/middle/ring/pinky)
// Joints: metacarpal, proximal, intermediate, distal, tip
// We measure angle at 3 joints: MCP (meta→prox vs prox→inter),
// PIP (prox→inter vs inter→dist), DIP (inter→dist vs dist→tip)
static float fingerCurl4(const XrHandJointLocationEXT* joints, int metacarpal) {
    Vec3 pos[5];
    for (int i = 0; i < 5; i++) {
        pos[i] = toVec3(joints[metacarpal + i].pose.position);
    }

    Vec3 bone0 = sub(pos[1], pos[0]); // metacarpal → proximal
    Vec3 bone1 = sub(pos[2], pos[1]); // proximal → intermediate
    Vec3 bone2 = sub(pos[3], pos[2]); // intermediate → distal
    Vec3 bone3 = sub(pos[4], pos[3]); // distal → tip

    float mcp = angleBetween(bone0, bone1);
    float pip = angleBetween(bone1, bone2);
    float dip = angleBetween(bone2, bone3);

    float avg = (mcp + pip + dip) / 3.0f;
    static constexpr float kHalfPi = (float)M_PI / 2.0f;
    return fminf(avg / kHalfPi, 1.0f);
}

// Compute curl for thumb (3-bone: metacarpal, proximal, distal, tip)
// Joints: 2=metacarpal, 3=proximal, 4=distal, 5=tip
static float thumbCurl(const XrHandJointLocationEXT* joints) {
    Vec3 meta = toVec3(joints[2].pose.position);
    Vec3 prox = toVec3(joints[3].pose.position);
    Vec3 dist = toVec3(joints[4].pose.position);
    Vec3 tip = toVec3(joints[5].pose.position);

    Vec3 bone0 = sub(prox, meta);
    Vec3 bone1 = sub(dist, prox);
    Vec3 bone2 = sub(tip, dist);

    float j0 = angleBetween(bone0, bone1);
    float j1 = angleBetween(bone1, bone2);

    float avg = (j0 + j1) / 2.0f;
    static constexpr float kHalfPi = (float)M_PI / 2.0f;
    return fminf(avg / kHalfPi, 1.0f);
}

// Rotate a vector by a quaternion: q * v * q^-1
static Vec3 quatRotate(const XrQuaternionf& q, Vec3 v) {
    // t = 2 * cross(q.xyz, v)
    float tx = 2.0f * (q.y * v.z - q.z * v.y);
    float ty = 2.0f * (q.z * v.x - q.x * v.z);
    float tz = 2.0f * (q.x * v.y - q.y * v.x);
    // result = v + q.w * t + cross(q.xyz, t)
    return {
        v.x + q.w * tx + (q.y * tz - q.z * ty),
        v.y + q.w * ty + (q.z * tx - q.x * tz),
        v.z + q.w * tz + (q.x * ty - q.y * tx),
    };
}

// Extract wrist pronation/supination from palm normal direction.
// Palm normal = wrist local Y-axis rotated into world space.
// Right hand: palm facing left (toward body centerline) = neutral.
// Maps: palm-down (pronated) = 0, palm-left (neutral) = 0.5, palm-up (supinated) = 1.
static float wristRoll(const XrHandJointLocationEXT* joints) {
    const XrQuaternionf& q = joints[XR_HAND_JOINT_WRIST_EXT].pose.orientation;
    Vec3 palmNormal = quatRotate(q, {0.0f, 1.0f, 0.0f});
    // Project palm normal onto XY plane to measure pronation angle.
    // atan2(-x, y) gives: palm-up (0,1,0)=0, palm-left (-1,0,0)=π/2, palm-down (0,-1,0)=π
    float angle = atan2f(-palmNormal.x, palmNormal.y);
    // Map: 0 (palm up) → 1.0, π/2 (palm left/neutral) → 0.5, π (palm down) → 0.0
    static constexpr float kPi = (float)M_PI;
    float normalized = 1.0f - angle / kPi;
    return fmaxf(0.0f, fminf(1.0f, normalized));
}

static uint8_t toU8(float v) {
    return (uint8_t)(fmaxf(0.0f, fminf(1.0f, v)) * 255.0f);
}

// ---- App ----

class AvatarHandApp : public OVRFW::XrApp {
   public:
    AvatarHandApp() : OVRFW::XrApp() {
        BackgroundColor = OVR::Vector4f(0.0f, 0.0f, 0.0f, 0.0f);
    }

    std::vector<const char*> GetExtensions() override {
        std::vector<const char*> extensions = XrApp::GetExtensions();
        extensions.push_back(XR_EXT_HAND_TRACKING_EXTENSION_NAME);
        extensions.push_back(XR_FB_HAND_TRACKING_MESH_EXTENSION_NAME);
        extensions.push_back(XR_FB_HAND_TRACKING_AIM_EXTENSION_NAME);
        extensions.push_back(XR_FB_PASSTHROUGH_EXTENSION_NAME);
        return extensions;
    }

    bool AppInit(const xrJava* context) override {
        ALOG("AvatarHand: AppInit starting");

        // Hand tracking function pointers
        xrGetInstanceProcAddr(
            GetInstance(), "xrCreateHandTrackerEXT",
            (PFN_xrVoidFunction*)&xrCreateHandTrackerEXT_);
        xrGetInstanceProcAddr(
            GetInstance(), "xrDestroyHandTrackerEXT",
            (PFN_xrVoidFunction*)&xrDestroyHandTrackerEXT_);
        xrGetInstanceProcAddr(
            GetInstance(), "xrLocateHandJointsEXT",
            (PFN_xrVoidFunction*)&xrLocateHandJointsEXT_);
        xrGetInstanceProcAddr(
            GetInstance(), "xrGetHandMeshFB",
            (PFN_xrVoidFunction*)&xrGetHandMeshFB_);

        // Passthrough function pointers
        xrGetInstanceProcAddr(
            GetInstance(), "xrCreatePassthroughFB",
            (PFN_xrVoidFunction*)&xrCreatePassthroughFB_);
        xrGetInstanceProcAddr(
            GetInstance(), "xrDestroyPassthroughFB",
            (PFN_xrVoidFunction*)&xrDestroyPassthroughFB_);
        xrGetInstanceProcAddr(
            GetInstance(), "xrPassthroughStartFB",
            (PFN_xrVoidFunction*)&xrPassthroughStartFB_);
        xrGetInstanceProcAddr(
            GetInstance(), "xrCreatePassthroughLayerFB",
            (PFN_xrVoidFunction*)&xrCreatePassthroughLayerFB_);
        xrGetInstanceProcAddr(
            GetInstance(), "xrDestroyPassthroughLayerFB",
            (PFN_xrVoidFunction*)&xrDestroyPassthroughLayerFB_);
        xrGetInstanceProcAddr(
            GetInstance(), "xrPassthroughLayerResumeFB",
            (PFN_xrVoidFunction*)&xrPassthroughLayerResumeFB_);

        ALOG("AvatarHand: Extension fn ptrs: handCreate=%p handLocate=%p mesh=%p passCreate=%p",
             (void*)xrCreateHandTrackerEXT_, (void*)xrLocateHandJointsEXT_,
             (void*)xrGetHandMeshFB_, (void*)xrCreatePassthroughFB_);

        if (!xrCreateHandTrackerEXT_ || !xrLocateHandJointsEXT_) {
            ALOGE("AvatarHand: Hand tracking extension not available");
            return false;
        }

        if (!xrCreatePassthroughFB_) {
            ALOGE("AvatarHand: Passthrough extension not available");
            return false;
        }

        // Verify hand tracking support
        XrSystemHandTrackingPropertiesEXT handTrackingProps{
            XR_TYPE_SYSTEM_HAND_TRACKING_PROPERTIES_EXT};
        XrSystemProperties systemProps{XR_TYPE_SYSTEM_PROPERTIES};
        systemProps.next = &handTrackingProps;
        XrResult r = xrGetSystemProperties(GetInstance(), GetSystemId(), &systemProps);
        ALOG("AvatarHand: xrGetSystemProperties result=%d supportsHand=%d",
             (int)r, (int)handTrackingProps.supportsHandTracking);

        if (!handTrackingProps.supportsHandTracking) {
            ALOGE("AvatarHand: System does not support hand tracking");
            return false;
        }

        if (!ui_.Init(context, GetFileSys())) {
            ALOGE("AvatarHand: TinyUI init failed");
            return false;
        }

        ALOG("AvatarHand: AppInit complete - hand tracking supported");
        return true;
    }

    bool SessionInit() override {
        ALOG("AvatarHand: SessionInit starting");
        CurrentSpace = LocalSpace;

        // Create right hand tracker
        XrHandTrackerCreateInfoEXT createInfo{XR_TYPE_HAND_TRACKER_CREATE_INFO_EXT};
        createInfo.hand = XR_HAND_RIGHT_EXT;
        createInfo.handJointSet = XR_HAND_JOINT_SET_DEFAULT_EXT;

        XrResult result = xrCreateHandTrackerEXT_(GetSession(), &createInfo, &handTracker_);
        ALOG("AvatarHand: xrCreateHandTrackerEXT result=%d tracker=%p",
             (int)result, (void*)handTracker_);
        if (XR_FAILED(result)) {
            ALOGE("AvatarHand: Failed to create hand tracker: %d", (int)result);
            return false;
        }

        // Create left hand tracker (for UI pinch interaction only)
        {
            XrHandTrackerCreateInfoEXT leftInfo{XR_TYPE_HAND_TRACKER_CREATE_INFO_EXT};
            leftInfo.hand = XR_HAND_LEFT_EXT;
            leftInfo.handJointSet = XR_HAND_JOINT_SET_DEFAULT_EXT;
            result = xrCreateHandTrackerEXT_(GetSession(), &leftInfo, &leftHandTracker_);
            ALOG("AvatarHand: left hand tracker result=%d", (int)result);
        }

        // Create passthrough
        XrPassthroughCreateInfoFB ptCreateInfo{XR_TYPE_PASSTHROUGH_CREATE_INFO_FB};
        ptCreateInfo.flags = 0;
        result = xrCreatePassthroughFB_(GetSession(), &ptCreateInfo, &passthrough_);
        ALOG("AvatarHand: xrCreatePassthroughFB result=%d", (int)result);
        if (XR_FAILED(result)) {
            ALOGE("AvatarHand: Failed to create passthrough: %d", (int)result);
            return false;
        }
        xrPassthroughStartFB_(passthrough_);

        // Create passthrough layer
        XrPassthroughLayerCreateInfoFB layerCreateInfo{XR_TYPE_PASSTHROUGH_LAYER_CREATE_INFO_FB};
        layerCreateInfo.passthrough = passthrough_;
        layerCreateInfo.purpose = XR_PASSTHROUGH_LAYER_PURPOSE_RECONSTRUCTION_FB;
        layerCreateInfo.flags = XR_PASSTHROUGH_IS_RUNNING_AT_CREATION_BIT_FB;
        result = xrCreatePassthroughLayerFB_(GetSession(), &layerCreateInfo, &passthroughLayer_);
        ALOG("AvatarHand: xrCreatePassthroughLayerFB result=%d", (int)result);
        if (XR_FAILED(result)) {
            ALOGE("AvatarHand: Failed to create passthrough layer: %d", (int)result);
            return false;
        }
        xrPassthroughLayerResumeFB_(passthroughLayer_);

        // Fetch hand mesh for rendering (two-pass: get sizes, allocate, get data)
        if (xrGetHandMeshFB_) {
            mesh_ = {XR_TYPE_HAND_TRACKING_MESH_FB};
            mesh_.next = nullptr;
            mesh_.jointCapacityInput = 0;
            mesh_.vertexCapacityInput = 0;
            mesh_.indexCapacityInput = 0;
            // Pass 1: query sizes
            result = xrGetHandMeshFB_(handTracker_, &mesh_);
            if (XR_SUCCEEDED(result)) {
                mesh_.jointCapacityInput = mesh_.jointCountOutput;
                mesh_.vertexCapacityInput = mesh_.vertexCountOutput;
                mesh_.indexCapacityInput = mesh_.indexCountOutput;
                // Allocate storage
                meshVertexPositions_.resize(mesh_.vertexCountOutput);
                meshVertexNormals_.resize(mesh_.vertexCountOutput);
                meshVertexUVs_.resize(mesh_.vertexCountOutput);
                meshVertexBlendIndices_.resize(mesh_.vertexCountOutput);
                meshVertexBlendWeights_.resize(mesh_.vertexCountOutput);
                meshIndices_.resize(mesh_.indexCountOutput);
                // Link pointers
                mesh_.jointBindPoses = meshBindPoses_;
                mesh_.jointParents = meshParentJoints_;
                mesh_.jointRadii = meshRadii_;
                mesh_.vertexPositions = meshVertexPositions_.data();
                mesh_.vertexNormals = meshVertexNormals_.data();
                mesh_.vertexUVs = meshVertexUVs_.data();
                mesh_.vertexBlendIndices = meshVertexBlendIndices_.data();
                mesh_.vertexBlendWeights = meshVertexBlendWeights_.data();
                mesh_.indices = meshIndices_.data();
                // Pass 2: fetch data
                result = xrGetHandMeshFB_(handTracker_, &mesh_);
                if (XR_SUCCEEDED(result)) {
                    handRenderer_.Init(&mesh_, false); // false = right hand
                    handRenderer_.GlowColor = {0.0f, 0.8f, 0.7f}; // teal
                    handRenderer_.Confidence = 1.0f;
                    ALOG("AvatarHand: Hand mesh loaded (%d verts, %d indices)",
                         mesh_.vertexCountOutput, mesh_.indexCountOutput);
                } else {
                    ALOGE("AvatarHand: xrGetHandMeshFB pass 2 failed: %d", (int)result);
                }
            } else {
                ALOGE("AvatarHand: xrGetHandMeshFB pass 1 failed: %d", (int)result);
            }
        }

        // Create debug panel — floating 1.5m ahead, slightly below eye level.
        // Each element at a different Z to avoid z-fighting between panels.
        serverLabel_ = ui_.AddLabel(
            "Server: CONNECTED", {0.0f, 1.25f, -1.495f}, {400.0f, 50.0f});
        serverLabel_->SetSurfaceColor(0, {0.0f, 0.2f, 0.6f, 1.0f});

        valuesLabel_ = ui_.AddLabel(
            "Hand  Robot\n...", {0.0f, 0.90f, -1.500f}, {400.0f, 280.0f});

        controlLabel_ = ui_.AddLabel(
            "Control: ACTIVE", {0.0f, 0.55f, -1.495f}, {400.0f, 50.0f});
        controlLabel_->SetSurfaceColor(0, {0.0f, 0.4f, 0.0f, 1.0f});

        hintLabel_ = ui_.AddLabel(
            "Left hand: menu button to toggle",
            {0.0f, 0.42f, -1.495f}, {400.0f, 40.0f});

        controlToggle_ = ui_.AddToggleButton(
            "ACTIVE", "INACTIVE", &controlActive_,
            {0.0f, 0.30f, -1.490f}, {300.0f, 60.0f});

        // Open UDP socket
        sock_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (sock_ < 0) {
            ALOGE("AvatarHand: Failed to create UDP socket: %s", strerror(errno));
            return false;
        }

        memset(&destAddr_, 0, sizeof(destAddr_));
        destAddr_.sin_family = AF_INET;
        destAddr_.sin_port = htons(ESP32_PORT);
        inet_pton(AF_INET, ESP32_IP, &destAddr_.sin_addr);

        ALOG("AvatarHand: SessionInit complete, streaming to %s:%d (sock=%d)",
             ESP32_IP, ESP32_PORT, sock_);
        return true;
    }

    void Update(const OVRFW::ovrApplFrameIn& in) override {
        // Menu button toggles control active/inactive
        if (in.Clicked(OVRFW::ovrApplFrameIn::kButtonMenu)) {
            controlActive_ = !controlActive_;
        }

        // Update UI
        ui_.Update(in);

        if (handTracker_ == XR_NULL_HANDLE) {
            return;
        }

        XrSpace currentSpace = GetCurrentSpace();
        XrTime displayTime = ToXrTime(in.PredictedDisplayTime);

        // Left hand: locate for UI pinch interaction only
        if (leftHandTracker_ != XR_NULL_HANDLE) {
            XrHandTrackingAimStateFB leftAim{XR_TYPE_HAND_TRACKING_AIM_STATE_FB};
            leftAim.next = nullptr;
            XrHandJointLocationEXT leftJoints[XR_HAND_JOINT_COUNT_EXT];
            XrHandJointLocationsEXT leftLoc{XR_TYPE_HAND_JOINT_LOCATIONS_EXT};
            leftLoc.next = &leftAim;
            leftLoc.jointCount = XR_HAND_JOINT_COUNT_EXT;
            leftLoc.jointLocations = leftJoints;
            XrHandJointsLocateInfoEXT leftInfo{XR_TYPE_HAND_JOINTS_LOCATE_INFO_EXT};
            leftInfo.baseSpace = currentSpace;
            leftInfo.time = displayTime;
            XrResult lr = xrLocateHandJointsEXT_(leftHandTracker_, &leftInfo, &leftLoc);
            if (XR_SUCCEEDED(lr) && leftLoc.isActive) {
                bool pinch = (leftAim.status & XR_HAND_TRACKING_AIM_INDEX_PINCHING_BIT_FB) != 0;
                OVR::Posef pose;
                pose.Translation = {leftAim.aimPose.position.x,
                                    leftAim.aimPose.position.y,
                                    leftAim.aimPose.position.z};
                pose.Rotation = {leftAim.aimPose.orientation.x,
                                 leftAim.aimPose.orientation.y,
                                 leftAim.aimPose.orientation.z,
                                 leftAim.aimPose.orientation.w};
                ui_.AddHitTestRay(pose, pinch && !lastPinchL_, 1);
                lastPinchL_ = pinch;
            }
        }

        // Right hand: locate with aim state for tracking + UI
        XrHandTrackingAimStateFB aimState{XR_TYPE_HAND_TRACKING_AIM_STATE_FB};
        aimState.next = nullptr;

        XrHandJointLocationEXT jointLocations[XR_HAND_JOINT_COUNT_EXT];
        XrHandJointLocationsEXT locations{XR_TYPE_HAND_JOINT_LOCATIONS_EXT};
        locations.next = &aimState;
        locations.jointCount = XR_HAND_JOINT_COUNT_EXT;
        locations.jointLocations = jointLocations;

        XrHandJointsLocateInfoEXT locateInfo{XR_TYPE_HAND_JOINTS_LOCATE_INFO_EXT};
        locateInfo.baseSpace = currentSpace;
        locateInfo.time = displayTime;

        XrResult result = xrLocateHandJointsEXT_(handTracker_, &locateInfo, &locations);

        // Feed right hand aim pose into TinyUI
        if (XR_SUCCEEDED(result) && locations.isActive) {
            bool pinching = (aimState.status & XR_HAND_TRACKING_AIM_INDEX_PINCHING_BIT_FB) != 0;
            OVR::Posef aimPose;
            aimPose.Translation = {aimState.aimPose.position.x,
                                   aimState.aimPose.position.y,
                                   aimState.aimPose.position.z};
            aimPose.Rotation = {aimState.aimPose.orientation.x,
                                aimState.aimPose.orientation.y,
                                aimState.aimPose.orientation.z,
                                aimState.aimPose.orientation.w};
            ui_.AddHitTestRay(aimPose, pinching && !lastPinchR_, 0);
            lastPinchR_ = pinching;

            // Update hand mesh renderer
            handRenderer_.Update(jointLocations);
        }

        // Log diagnostics periodically (every ~2 seconds)
        diagAccum_ += in.DeltaSeconds;
        if (diagAccum_ >= 2.0f) {
            diagAccum_ = 0.0f;
            ALOG("AvatarHand: locate result=%d active=%d packets_sent=%u",
                 (int)result, (int)locations.isActive, packetsSent_);
        }

        if (XR_FAILED(result) || !locations.isActive) {
            return;
        }

        // Compute finger curls
        float thumb = thumbCurl(jointLocations);
        float index = fingerCurl4(jointLocations, 6);
        float middle = fingerCurl4(jointLocations, 11);
        float ring = fingerCurl4(jointLocations, 16);
        float pinky = fingerCurl4(jointLocations, 21);
        float wrist = wristRoll(jointLocations);

        // Scale up curls so robot closes fully before human fist is fully closed
        float thumbScaled = fminf(thumb * CURL_SCALE, 1.0f);
        float indexScaled = fminf(index * CURL_SCALE, 1.0f);
        float middleScaled = fminf(middle * CURL_SCALE, 1.0f);
        float ringScaled = fminf(ring * CURL_SCALE, 1.0f);
        float pinkyScaled = fminf(pinky * CURL_SCALE, 1.0f);

        // Update debug panel
        hzAccum_ += in.DeltaSeconds;
        if (hzAccum_ >= 1.0f) {
            lastHz_ = packetsSent_ - lastPacketCount_;
            lastPacketCount_ = packetsSent_;
            hzAccum_ = 0.0f;
        }

        if (serverLabel_) {
            if (sock_ >= 0) {
                serverLabel_->SetText("Server: CONNECTED");
                serverLabel_->SetSurfaceColor(0, {0.0f, 0.2f, 0.6f, 1.0f});
            } else {
                serverLabel_->SetText("Server: DISCONNECTED");
                serverLabel_->SetSurfaceColor(0, {0.5f, 0.0f, 0.0f, 1.0f});
            }
        }
        if (controlLabel_) {
            if (controlActive_) {
                controlLabel_->SetText("Control: ACTIVE");
                controlLabel_->SetSurfaceColor(0, {0.0f, 0.4f, 0.0f, 1.0f});
            } else {
                controlLabel_->SetText("Control: INACTIVE");
                controlLabel_->SetSurfaceColor(0, {0.5f, 0.0f, 0.0f, 1.0f});
            }
        }

        if (valuesLabel_) {
            char buf[256];
            snprintf(buf, sizeof(buf),
                "Packets: %u  %u Hz\n\n"
                "Hand  Robot\n"
                "T: %3d -> %3d\n"
                "I: %3d -> %3d\n"
                "M: %3d -> %3d\n"
                "R: %3d -> %3d\n"
                "P: %3d -> %3d\n"
                "W: %3d   %3d",
                packetsSent_, lastHz_,
                toU8(thumb), toU8(thumbScaled),
                toU8(index), toU8(indexScaled),
                toU8(middle), toU8(middleScaled),
                toU8(ring), toU8(ringScaled),
                toU8(pinky), toU8(pinkyScaled),
                toU8(wrist), toU8(wrist));
            valuesLabel_->SetText(buf);
        }

        // Rate limit UDP sends
        sendAccum_ += in.DeltaSeconds;
        if (sendAccum_ < SEND_INTERVAL_SEC) {
            return;
        }
        sendAccum_ = 0.0f;

        // Only send when control is active
        if (!controlActive_) {
            return;
        }

        // Build and send UDP packet (using scaled values)
        uint8_t packet[9];
        packet[0] = 0xAA;
        packet[1] = seq_++;
        packet[2] = toU8(thumbScaled);
        packet[3] = toU8(indexScaled);
        packet[4] = toU8(middleScaled);
        packet[5] = toU8(ringScaled);
        packet[6] = toU8(pinkyScaled);
        packet[7] = toU8(wrist);

        uint8_t checksum = 0;
        for (int i = 0; i < 8; i++) {
            checksum ^= packet[i];
        }
        packet[8] = checksum;

        if (sock_ >= 0) {
            sendto(sock_, packet, sizeof(packet), 0,
                   (struct sockaddr*)&destAddr_, sizeof(destAddr_));
            packetsSent_++;
        }
    }

    void Render(const OVRFW::ovrApplFrameIn& in, OVRFW::ovrRendererOutput& out) override {
        handRenderer_.Render(out.Surfaces);
        ui_.Render(in, out);
    }

    void PreProjectionAddLayer(
        xrCompositorLayerUnion* layers, int& layerCount) override {
        // Insert passthrough as the backmost layer
        if (passthroughLayer_ != XR_NULL_HANDLE) {
            XrCompositionLayerPassthroughFB ptLayer{XR_TYPE_COMPOSITION_LAYER_PASSTHROUGH_FB};
            ptLayer.flags = XR_COMPOSITION_LAYER_BLEND_TEXTURE_SOURCE_ALPHA_BIT;
            ptLayer.space = XR_NULL_HANDLE;
            ptLayer.layerHandle = passthroughLayer_;
            layers[layerCount].Passthrough = ptLayer;
            layerCount++;
        }
    }

    void SessionEnd() override {
        handRenderer_.Shutdown();
        ui_.Shutdown();

        if (handTracker_ != XR_NULL_HANDLE && xrDestroyHandTrackerEXT_) {
            xrDestroyHandTrackerEXT_(handTracker_);
            handTracker_ = XR_NULL_HANDLE;
        }
        if (leftHandTracker_ != XR_NULL_HANDLE && xrDestroyHandTrackerEXT_) {
            xrDestroyHandTrackerEXT_(leftHandTracker_);
            leftHandTracker_ = XR_NULL_HANDLE;
        }

        if (passthroughLayer_ != XR_NULL_HANDLE && xrDestroyPassthroughLayerFB_) {
            xrDestroyPassthroughLayerFB_(passthroughLayer_);
            passthroughLayer_ = XR_NULL_HANDLE;
        }

        if (passthrough_ != XR_NULL_HANDLE && xrDestroyPassthroughFB_) {
            xrDestroyPassthroughFB_(passthrough_);
            passthrough_ = XR_NULL_HANDLE;
        }

        if (sock_ >= 0) {
            close(sock_);
            sock_ = -1;
        }

        ALOG("AvatarHand: Session ended, %u packets sent total", packetsSent_);
    }

   private:
    // Hand tracking
    PFN_xrCreateHandTrackerEXT xrCreateHandTrackerEXT_ = nullptr;
    PFN_xrDestroyHandTrackerEXT xrDestroyHandTrackerEXT_ = nullptr;
    PFN_xrLocateHandJointsEXT xrLocateHandJointsEXT_ = nullptr;
    PFN_xrGetHandMeshFB xrGetHandMeshFB_ = nullptr;
    XrHandTrackerEXT handTracker_ = XR_NULL_HANDLE;  // right hand (tracking + UI)
    XrHandTrackerEXT leftHandTracker_ = XR_NULL_HANDLE;  // left hand (UI only)

    // Hand mesh storage
    XrHandTrackingMeshFB mesh_{XR_TYPE_HAND_TRACKING_MESH_FB};
    XrPosef meshBindPoses_[XR_HAND_JOINT_COUNT_EXT];
    XrHandJointEXT meshParentJoints_[XR_HAND_JOINT_COUNT_EXT];
    float meshRadii_[XR_HAND_JOINT_COUNT_EXT];
    std::vector<XrVector3f> meshVertexPositions_;
    std::vector<XrVector3f> meshVertexNormals_;
    std::vector<XrVector2f> meshVertexUVs_;
    std::vector<XrVector4sFB> meshVertexBlendIndices_;
    std::vector<XrVector4f> meshVertexBlendWeights_;
    std::vector<int16_t> meshIndices_;

    // Hand renderer
    OVRFW::HandRenderer handRenderer_;

    // TinyUI + debug panel
    OVRFW::TinyUI ui_;
    OVRFW::VRMenuObject* serverLabel_ = nullptr;
    OVRFW::VRMenuObject* valuesLabel_ = nullptr;
    OVRFW::VRMenuObject* controlLabel_ = nullptr;
    OVRFW::VRMenuObject* hintLabel_ = nullptr;
    OVRFW::VRMenuObject* controlToggle_ = nullptr;
    bool controlActive_ = true;
    bool lastPinchL_ = false;
    bool lastPinchR_ = false;

    // Passthrough
    PFN_xrCreatePassthroughFB xrCreatePassthroughFB_ = nullptr;
    PFN_xrDestroyPassthroughFB xrDestroyPassthroughFB_ = nullptr;
    PFN_xrPassthroughStartFB xrPassthroughStartFB_ = nullptr;
    PFN_xrCreatePassthroughLayerFB xrCreatePassthroughLayerFB_ = nullptr;
    PFN_xrDestroyPassthroughLayerFB xrDestroyPassthroughLayerFB_ = nullptr;
    PFN_xrPassthroughLayerResumeFB xrPassthroughLayerResumeFB_ = nullptr;
    XrPassthroughFB passthrough_ = XR_NULL_HANDLE;
    XrPassthroughLayerFB passthroughLayer_ = XR_NULL_HANDLE;

    // UDP
    int sock_ = -1;
    struct sockaddr_in destAddr_{};
    uint8_t seq_ = 0;
    float sendAccum_ = 0.0f;

    // Diagnostics
    float diagAccum_ = 0.0f;
    uint32_t packetsSent_ = 0;
    float hzAccum_ = 0.0f;
    uint32_t lastPacketCount_ = 0;
    uint32_t lastHz_ = 0;
};

ENTRY_POINT(AvatarHandApp)
