// Avatar Hand — Quest hand tracking to ESP32 UDP streaming
//
// Reads right-hand finger joint positions via OpenXR hand tracking,
// computes finger curl values, and streams them as 9-byte UDP packets
// to the ESP32 servo controller. Passthrough-only (no rendered content).

#include <openxr/openxr.h>
#include <cmath>
#include <cstring>

#include <android/log.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include "XrApp.h"
#include "Misc/Log.h"

// ---- Configuration ----
static constexpr const char* ESP32_IP = "192.168.4.1";
static constexpr int ESP32_PORT = 8266;
static constexpr float SEND_INTERVAL_SEC = 1.0f / 60.0f;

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

// Extract wrist roll (pronation/supination) from wrist quaternion.
// Maps the roll angle to 0.0 (full CCW) - 0.5 (neutral) - 1.0 (full CW).
static float wristRoll(const XrHandJointLocationEXT* joints) {
    const XrQuaternionf& q = joints[XR_HAND_JOINT_WRIST_EXT].pose.orientation;
    // Roll = atan2(2(qw*qz + qx*qy), 1 - 2(qy² + qz²))
    // This gives the rotation around the forearm axis
    float sinr = 2.0f * (q.w * q.z + q.x * q.y);
    float cosr = 1.0f - 2.0f * (q.y * q.y + q.z * q.z);
    float roll = atan2f(sinr, cosr); // -π to π
    // Map -π/2..π/2 to 0..1, clamped
    static constexpr float kHalfPi = (float)M_PI / 2.0f;
    float normalized = (roll / kHalfPi + 1.0f) * 0.5f;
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

        ALOG("AvatarHand: Extension fn ptrs: handCreate=%p handLocate=%p passCreate=%p",
             (void*)xrCreateHandTrackerEXT_, (void*)xrLocateHandJointsEXT_,
             (void*)xrCreatePassthroughFB_);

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
        if (handTracker_ == XR_NULL_HANDLE) {
            return;
        }

        XrSpace currentSpace = GetCurrentSpace();
        XrTime displayTime = ToXrTime(in.PredictedDisplayTime);

        // Locate hand joints
        XrHandJointLocationEXT jointLocations[XR_HAND_JOINT_COUNT_EXT];
        XrHandJointLocationsEXT locations{XR_TYPE_HAND_JOINT_LOCATIONS_EXT};
        locations.jointCount = XR_HAND_JOINT_COUNT_EXT;
        locations.jointLocations = jointLocations;

        XrHandJointsLocateInfoEXT locateInfo{XR_TYPE_HAND_JOINTS_LOCATE_INFO_EXT};
        locateInfo.baseSpace = currentSpace;
        locateInfo.time = displayTime;

        XrResult result = xrLocateHandJointsEXT_(handTracker_, &locateInfo, &locations);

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

        // Rate limit UDP sends
        sendAccum_ += in.DeltaSeconds;
        if (sendAccum_ < SEND_INTERVAL_SEC) {
            return;
        }
        sendAccum_ = 0.0f;

        // Compute finger curls
        float thumb = thumbCurl(jointLocations);
        float index = fingerCurl4(jointLocations, 6);   // index metacarpal = 6
        float middle = fingerCurl4(jointLocations, 11);  // middle metacarpal = 11
        float ring = fingerCurl4(jointLocations, 16);    // ring metacarpal = 16
        float pinky = fingerCurl4(jointLocations, 21);   // pinky metacarpal = 21
        float wrist = wristRoll(jointLocations);

        // Build and send UDP packet
        uint8_t packet[9];
        packet[0] = 0xAA;           // magic
        packet[1] = seq_++;         // rolling sequence
        packet[2] = toU8(thumb);
        packet[3] = toU8(index);
        packet[4] = toU8(middle);
        packet[5] = toU8(ring);
        packet[6] = toU8(pinky);
        packet[7] = toU8(wrist);

        // XOR checksum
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

    void Render(const OVRFW::ovrApplFrameIn& /*in*/, OVRFW::ovrRendererOutput& /*out*/) override {
        // Passthrough only — nothing to render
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
        if (handTracker_ != XR_NULL_HANDLE && xrDestroyHandTrackerEXT_) {
            xrDestroyHandTrackerEXT_(handTracker_);
            handTracker_ = XR_NULL_HANDLE;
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
    XrHandTrackerEXT handTracker_ = XR_NULL_HANDLE;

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
};

ENTRY_POINT(AvatarHandApp)
