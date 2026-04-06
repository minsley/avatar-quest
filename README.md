# Avatar Quest — Hand Tracking to ESP32

Native Meta Quest app that reads hand tracking data via OpenXR, computes finger curl values, and streams them over WiFi UDP to an ESP32-S3 servo controller.

Wear the Quest, see passthrough, and your right hand movements are mirrored by the InMoov robotic hand in real-time.

## Prerequisites

- Android Studio (or standalone Android SDK with NDK 27.0.12077973)
- Meta Quest 2/3/3S/Pro with developer mode enabled
- `adb` on PATH
- ESP32 firmware flashed and running (see `../avatar/`)

## Setup

Clone with submodules:

```bash
git clone --recurse-submodules <repo-url>
cd avatar-quest
```

Or if already cloned:

```bash
git submodule update --init --recursive
```

## Configuration

Edit `src/main.cpp` and change the ESP32 IP address at the top:

```cpp
static constexpr const char* ESP32_IP = "192.168.1.42";
```

Set this to your ESP32's IP. You can find it via:
- mDNS: `avatar-hand.local`
- BLE: connect and send `STATUS`, read the `ip` field
- Serial monitor: IP is printed on boot

## Build

```bash
cd Projects/Android
./gradlew assembleDebug
```

If you don't have gradlew, copy it from the SDK samples:

```bash
cp ../../deps/Meta-OpenXR-SDK/Samples/XrSamples/XrPassthrough/Projects/Android/gradlew .
cp ../../deps/Meta-OpenXR-SDK/Samples/XrSamples/XrPassthrough/Projects/Android/gradlew.bat .
cp -r ../../deps/Meta-OpenXR-SDK/Samples/XrSamples/XrPassthrough/Projects/Android/gradle/wrapper/gradle-wrapper.jar gradle/wrapper/
```

## Install & Run

```bash
adb install -r app/build/outputs/apk/debug/app-debug.apk
```

Launch "Avatar Hand" from the Quest app library (under "Unknown Sources").

## How It Works

1. App starts in passthrough mode with a teal hand mesh overlay on the right hand
2. OpenXR hand tracking provides 26 joint positions for each hand
3. Finger curl is computed from bone angles at each joint:
   - 4-bone fingers (index/middle/ring/pinky): average of MCP, PIP, DIP angles
   - Thumb (3-bone): average of 2 joint angles
   - Wrist pronation/supination: palm normal projected onto XY plane
     - Palm down (pronated) = 0, palm left (neutral) = 128, palm up (supinated) = 255
4. Curl values scaled by 1.4x so the robot reaches full close at ~70% human fist
5. Values normalized to 0-255 and packed into 9-byte UDP packets
6. Packets sent at ~60Hz to the ESP32, which drives the servos

## Controls

- **Menu button** (or left hand palm-up pinch gesture): toggle control active/inactive
  - Active: UDP packets stream to the ESP32
  - Inactive: tracking continues but no packets are sent

## Debug Panel

A floating panel appears 1.5m ahead showing:
- **Server** (blue/red): UDP socket connection status
- **Values**: live finger curl values — raw hand vs scaled robot, packet count and Hz
- **Control** (green/red): whether commands are being sent to the ESP32

## Packet Format

```
[0xAA] [seq] [thumb] [index] [middle] [ring] [pinky] [wrist] [xor checksum]
```

See `../avatar/docs/protocol.md` for full protocol documentation.

## Troubleshooting

**App crashes on launch:**
- Ensure hand tracking is enabled: Quest Settings > Movement Tracking > Hand and Body Tracking

**No servo response:**
- Verify Quest and ESP32 are on the same WiFi network
- Check ESP32 IP in `src/main.cpp` matches actual IP
- Check ESP32 serial output for incoming packet count
- Try pinging the ESP32 from another device

**Choppy movement:**
- Normal — servo smoothing is handled firmware-side
- If packet rate is low, check WiFi signal strength

**Hand tracking lost:**
- Ensure good lighting
- Keep hands in front of the headset, within view of cameras
