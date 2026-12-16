/*
 * ESP32-CAM (AI Thinker) - Can / Plastic sorter        SERVO ON GPIO 13
 *
 * Model : waste_detection_inferencing v1.0.5 (Edge Impulse)
 *         96x96 RGB image classification, int8, EON compiled
 *         Labels: "can", "none", "plastic"
 *
 * THE MIDDLE POINT = the position the servo is in when a move STARTS.
 *   - The code never sends the servo to a fixed 90 / center by itself.
 *   - Plastic seen -> turn RIGHT 90 degrees from the start point, wait 1.5 s,
 *                     then turn back LEFT 90 degrees -> exactly the start point again.
 *   - Can     seen -> turn LEFT  50 degrees from the start point, wait 1.5 s,
 *                     then turn back RIGHT 50 degrees -> exactly the start point again.
 *   - Nothing seen -> the servo does not move at all.
 *   - Every move is smooth (S-curve: gentle start, gentle stop, no knock).
 *   - Same class must be seen in 3 frames in a row -> decision.
 *   - The camera takes NO pictures while the servo moves.
 *
 * About power-up: a hobby servo has no sensor, so "where it is" = the last angle the code
 * gave it. That angle is remembered in flash, so after a restart the servo continues from
 * the same place instead of jumping. To set the start point by hand (once):
 *
 *   Serial Monitor (115200):
 *     +  = +1 degree (left)     -  = -1 degree (right)   -> move the arm to the point you want
 *     k  = SAVE the current angle as the start point (kept after power off)
 *     d  = forget the saved point (back to the default start angle)
 *     l / r / s = test can-turn / plastic-turn / both
 *
 * Wiring:
 *   Servo signal -> GPIO 13
 *   Servo red    -> external 5V (NOT the 3.3V pin)
 *   Servo GND    -> GND joined with the ESP32-CAM GND
 *   Capacitor 470-1000uF across the servo 5V / GND
 *
 * Arduino IDE settings:
 *   Board      : "AI Thinker ESP32-CAM"
 *   PSRAM      : Enabled   (REQUIRED)
 *   Partition  : "Huge APP (3MB No OTA/1MB SPIFFS)"
 *   Core       : esp32 by Espressif 2.0.17 (recommended)
 *   Upload     : FTDI, GPIO0 to GND while uploading, then remove it and press RESET.
 */

#include <waste_detection_inferencing.h>
#include "edge-impulse-sdk/dsp/image/image.hpp"
#include "esp_camera.h"
#include <Preferences.h>

/* ========================= User settings ========================= */

// Servo signal pin -> GPIO 13
#define SERVO_PIN 13

// Start angle used only the very first time (nothing saved yet). It does NOT act as a "center":
// every move starts from, and returns to, wherever the servo is.
// Needs room: at least 90 degrees below it (right turn) and 50 above it (left turn)  ->  90..130.
static const int DEFAULT_START_ANGLE = 65;    // the middle point at power-up = 65 degrees
// NOTE: from 65 a 90-degree RIGHT turn would need -25, so it is clipped at 0 (right turn = 65 degrees).

// 0 = always start at DEFAULT_START_ANGLE (115) at power-up.
// 1 = start from the angle saved with the k key (if one was saved).
#define USE_SAVED_START 0

// Relative turns, measured from the start point of each move.
// Positive = LEFT, negative = RIGHT. If the directions are reversed on your build, swap the signs.
static const int CAN_TURN_DEG     =  50;   // can     -> left  50 degrees, then back 50
static const int PLASTIC_TURN_DEG = -90;   // plastic -> right 90 degrees, then back 90

// MG995 pulse range (microseconds). If the servo buzzes at the ends, narrow it (600 / 2400).
static const int SERVO_MIN_US = 600;    // 0   degrees (narrower range = less hunting at the ends)
static const int SERVO_MAX_US = 2400;   // 180 degrees

// Detection rules
static const float    CONF_THRESHOLD     = 0.65f;  // minimum confidence to accept a class (65%)
static const uint32_t CONFIRM_MS         = 0;      // extra time requirement (0 = decide on frames only)
static const uint8_t  MIN_GOOD_FRAMES    = 3;      // decision after this many good frames in a row
static const uint8_t  ALLOWED_BAD_FRAMES = 0;      // uncertain frames tolerated (0 = must be 3 in a row)
static const uint32_t DECISION_DELAY_MS  = 2000;   // pause after the decision, before the servo moves

// Servo timing
static const uint32_t HOLD_MS         = 1500;  // wait at the side before returning (1.5 s)
static const uint32_t SETTLE_MS       = 250;   // short wait after the soft landing in the middle

// Smooth motion (ease-in / ease-out): slow start, faster middle, slow gentle stop.
static const uint32_t SMOOTH_MOVE_MS = 700;    // time for a full 90 degree move (bigger = smoother and slower)
static const uint32_t SMOOTH_TICK_MS = 10;     // update interval during the move (leave as is)

// 0 = snap fast. Bigger number = slower servo (ms between 3-degree steps, try 15..30).
static const uint32_t SERVO_STEP_DELAY_MS = 0;
static const int      SERVO_STEP_DEG      = 3;

// Smart features (1 = on, 0 = off)
#define BOOT_SELFTEST      0     // 1 = sweep left/right once at power-up (test only, makes the servo move a lot)
#define SERVO_IDLE_RELEASE 0     // 0 = keep holding the position (no sagging). 1 = stop the pulses when idle
#define SERIAL_TEST_KEYS   1     // l / r / c / s commands in Serial Monitor

// Re-arm: after a sort the view must be empty for this many frames before the next sort.
static const uint8_t  REARM_EMPTY_FRAMES = 2;
static const uint32_t REARM_TIMEOUT_MS   = 10000;  // give up waiting after this long (0 = wait forever)

// Built-in red LED on the back of the AI Thinker board (active LOW). -1 = disabled.
#define STATUS_LED_PIN 33

// Optional camera orientation (1 = upside down / mirrored)
#define CAM_VFLIP   0
#define CAM_HMIRROR 0

/* ====================== Camera pins (AI Thinker) ====================== */
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

/* ====================== Constants (do not change) ====================== */
#define EI_CAMERA_RAW_FRAME_BUFFER_COLS 320
#define EI_CAMERA_RAW_FRAME_BUFFER_ROWS 240
#define EI_CAMERA_FRAME_BYTE_SIZE       3

// The camera uses LEDC timer 0 / channel 0 for its clock, so the servo goes on
// channel 4 (timer 2) to make sure the two never collide.
#define SERVO_LEDC_CHANNEL 4
#define SERVO_FREQ_HZ      50
#define SERVO_RES_BITS     16

/* ========================== Global variables ========================== */
static bool     is_initialised = false;
static uint8_t *snapshot_buf   = nullptr;

static int idxCan     = -1;
static int idxPlastic = -1;

enum State : uint8_t { STATE_IDLE, STATE_CONFIRMING };
static State    state        = STATE_IDLE;
static int      candidate    = -1;
static uint32_t confirmStart = 0;
static uint8_t  goodFrames   = 0;
static uint8_t  badFrames    = 0;
static uint8_t  captureFails = 0;

static bool     needEmptyView = false;
static uint8_t  emptyFrames   = 0;
static uint32_t rearmSince    = 0;

static Preferences prefs;
static int      servoAngle = DEFAULT_START_ANGLE;   // always = where the servo is now
static uint32_t countCan = 0, countPlastic = 0;

static camera_config_t camera_config = {
    .pin_pwdn  = PWDN_GPIO_NUM,
    .pin_reset = RESET_GPIO_NUM,
    .pin_xclk  = XCLK_GPIO_NUM,
    .pin_sscb_sda = SIOD_GPIO_NUM,
    .pin_sscb_scl = SIOC_GPIO_NUM,

    .pin_d7 = Y9_GPIO_NUM,
    .pin_d6 = Y8_GPIO_NUM,
    .pin_d5 = Y7_GPIO_NUM,
    .pin_d4 = Y6_GPIO_NUM,
    .pin_d3 = Y5_GPIO_NUM,
    .pin_d2 = Y4_GPIO_NUM,
    .pin_d1 = Y3_GPIO_NUM,
    .pin_d0 = Y2_GPIO_NUM,
    .pin_vsync = VSYNC_GPIO_NUM,
    .pin_href  = HREF_GPIO_NUM,
    .pin_pclk  = PCLK_GPIO_NUM,

    .xclk_freq_hz = 20000000,
    .ledc_timer   = LEDC_TIMER_0,
    .ledc_channel = LEDC_CHANNEL_0,

    .pixel_format = PIXFORMAT_JPEG,
    .frame_size   = FRAMESIZE_QVGA,   // 320x240
    .jpeg_quality = 12,
    .fb_count     = 2,                // two buffers + GRAB_LATEST = always a fresh frame
    .fb_location  = CAMERA_FB_IN_PSRAM,
    .grab_mode    = CAMERA_GRAB_LATEST,
};

/* =============================== LED =============================== */
static void statusLed(bool on) {
#if STATUS_LED_PIN >= 0
    digitalWrite(STATUS_LED_PIN, on ? LOW : HIGH);   // active LOW
#endif
}

/* =============================== Servo =============================== */
static void servoInit() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcAttachChannel(SERVO_PIN, SERVO_FREQ_HZ, SERVO_RES_BITS, SERVO_LEDC_CHANNEL);
#else
    ledcSetup(SERVO_LEDC_CHANNEL, SERVO_FREQ_HZ, SERVO_RES_BITS);
    ledcAttachPin(SERVO_PIN, SERVO_LEDC_CHANNEL);
#endif
}

static void servoWriteDuty(uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(SERVO_PIN, duty);
#else
    ledcWrite(SERVO_LEDC_CHANNEL, duty);
#endif
}

static void servoWriteAngleF(float angle) {
    if (angle < 0.0f)   angle = 0.0f;
    if (angle > 180.0f) angle = 180.0f;
    float pulse_us = (float)SERVO_MIN_US + angle * (float)(SERVO_MAX_US - SERVO_MIN_US) / 180.0f;
    uint32_t duty = (uint32_t)(pulse_us * (float)((1UL << SERVO_RES_BITS) - 1UL) /
                               (1000000.0f / (float)SERVO_FREQ_HZ) + 0.5f);
    servoWriteDuty(duty);
    servoAngle = (int)(angle + 0.5f);
}

static void servoWriteAngle(int angle) {
    servoWriteAngleF((float)angle);
}

// Stop sending pulses (servo stops buzzing and drawing current).
static void servoRelease() {
#if SERVO_IDLE_RELEASE
    servoWriteDuty(0);
#endif
}

// Move to an angle: snap (delay = 0) or step by step (slow).
static void servoMoveTo(int target) {
    if (SERVO_STEP_DELAY_MS == 0) {
        servoWriteAngle(target);
        return;
    }
    while (servoAngle != target) {
        int diff = target - servoAngle;
        int step = (abs(diff) < SERVO_STEP_DEG) ? abs(diff) : SERVO_STEP_DEG;
        servoWriteAngle(servoAngle + (diff > 0 ? step : -step));
        delay(SERVO_STEP_DELAY_MS);
    }
}

// Smooth move: the speed follows an S-curve (smoothstep), so the arm starts gently,
// moves fast in the middle and stops gently. No jerk, no overshoot, no wobbling.
static void servoGoTo(int target) {
    if (SERVO_STEP_DELAY_MS > 0) {          // user chose the old slow stepping mode
        servoMoveTo(target);
        delay(150);
        return;
    }
    if (SMOOTH_MOVE_MS == 0) {              // smooth motion switched off: plain snap
        servoWriteAngle(target);
        delay(350);
        return;
    }

    const float start = (float)servoAngle;
    const float delta = (float)target - start;
    if (delta == 0.0f) return;

    uint32_t dur = (uint32_t)((float)SMOOTH_MOVE_MS * fabsf(delta) / 90.0f);
    if (dur < 250) dur = 250;

    const uint32_t t0 = millis();
    while (true) {
        uint32_t el = millis() - t0;
        if (el >= dur) break;
        float t = (float)el / (float)dur;
        float k = t * t * (3.0f - 2.0f * t);          // smoothstep 0..1
        servoWriteAngleF(start + delta * k);
        delay(SMOOTH_TICK_MS);
    }
    servoWriteAngle(target);
}

// Relative cycle: the start point is wherever the servo is now. Turn by turnDeg, hold,
// then turn back by the same amount in the opposite direction = exactly the start point.
// There is NO move to a fixed angle here.
static void servoSortCycle(int turnDeg) {
    const int home = servoAngle;                        // current position = start of the move
    int side = home + turnDeg;
    if (side < 0)   side = 0;                           // never ask for more than the servo has
    if (side > 180) side = 180;

    servoGoTo(side);
    delay(HOLD_MS);
    servoGoTo(home);                                    // opposite direction, same amount
    delay(SETTLE_MS);
    servoWriteAngle(home);                              // keep holding the start point
    delay(200);
    servoRelease();                                     // only does something if SERVO_IDLE_RELEASE = 1
}

/* =============================== Camera =============================== */
static bool ei_camera_init() {
    if (is_initialised) return true;

    esp_err_t err = esp_camera_init(&camera_config);
    if (err != ESP_OK) {
        Serial.printf("Camera init failed with error 0x%x\n", err);
        return false;
    }

    sensor_t *s = esp_camera_sensor_get();
    if (s != nullptr) {
        if (s->id.PID == OV3660_PID) {
            s->set_vflip(s, 1);
            s->set_brightness(s, 1);
            s->set_saturation(s, 0);
        }
#if CAM_VFLIP
        s->set_vflip(s, 1);
#endif
#if CAM_HMIRROR
        s->set_hmirror(s, 1);
#endif
    }

    is_initialised = true;
    return true;
}

// Throw away frames so the next capture is fresh (used after the servo moves).
static void flushCamera(uint8_t frames) {
    for (uint8_t i = 0; i < frames; i++) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (fb) esp_camera_fb_return(fb);
    }
}

// Same conversion path as the official Edge Impulse ESP32 example.
static bool ei_camera_capture(uint32_t img_width, uint32_t img_height, uint8_t *out_buf) {
    if (!is_initialised) {
        Serial.println("ERR: Camera is not initialized");
        return false;
    }

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        Serial.println("Camera capture failed");
        return false;
    }

    bool converted = fmt2rgb888(fb->buf, fb->len, PIXFORMAT_JPEG, out_buf);
    esp_camera_fb_return(fb);

    if (!converted) {
        Serial.println("JPEG to RGB888 conversion failed");
        return false;
    }

    if ((img_width != EI_CAMERA_RAW_FRAME_BUFFER_COLS) ||
        (img_height != EI_CAMERA_RAW_FRAME_BUFFER_ROWS)) {
        ei::image::processing::crop_and_interpolate_rgb888(
            out_buf,
            EI_CAMERA_RAW_FRAME_BUFFER_COLS,
            EI_CAMERA_RAW_FRAME_BUFFER_ROWS,
            out_buf,
            img_width,
            img_height);
    }
    return true;
}

static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr) {
    size_t pixel_ix    = offset * 3;
    size_t pixels_left = length;
    size_t out_ptr_ix  = 0;

    while (pixels_left != 0) {
        // Swap BGR to RGB (esp32-camera issue #379) - identical to the official example
        out_ptr[out_ptr_ix] = (snapshot_buf[pixel_ix + 2] << 16) +
                              (snapshot_buf[pixel_ix + 1] << 8) +
                               snapshot_buf[pixel_ix];
        out_ptr_ix++;
        pixel_ix += 3;
        pixels_left--;
    }
    return 0;
}

/* ============================== Labels ============================== */
// Compares a label with a wanted name, ignoring case and surrounding spaces.
static bool labelIs(const char *label, const char *want) {
    while (*label && isspace((unsigned char)*label)) label++;
    size_t n = strlen(label);
    while (n > 0 && isspace((unsigned char)label[n - 1])) n--;
    if (n != strlen(want)) return false;
    for (size_t i = 0; i < n; i++) {
        if (tolower((unsigned char)label[i]) != tolower((unsigned char)want[i])) return false;
    }
    return true;
}

/* ========================== Classification ========================== */
static bool classifyFrame(int &topIdx, float &topVal, float *allVals) {
    if (!ei_camera_capture((uint32_t)EI_CLASSIFIER_INPUT_WIDTH,
                           (uint32_t)EI_CLASSIFIER_INPUT_HEIGHT,
                           snapshot_buf)) {
        return false;
    }

    ei::signal_t signal;
    signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
    signal.get_data     = &ei_camera_get_data;

    ei_impulse_result_t result = { 0 };
    EI_IMPULSE_ERROR err = run_classifier(&signal, &result, false);
    if (err != EI_IMPULSE_OK) {
        Serial.printf("ERR: run_classifier failed (%d)\n", (int)err);
        return false;
    }

    topIdx = 0;
    topVal = result.classification[0].value;
    for (uint16_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
        allVals[i] = result.classification[i].value;
        if (result.classification[i].value > topVal) {
            topVal = result.classification[i].value;
            topIdx = i;
        }
    }
    return true;
}

/* ============================ Sort action ============================ */
static void sortItem(int cls) {
    const bool isCan = (cls == idxCan);
    if (isCan) countCan++; else countPlastic++;

    Serial.printf(">>> %s confirmed: turning %s   (cans=%lu, plastic=%lu)\n",
                  isCan ? "CAN" : "PLASTIC", isCan ? "LEFT" : "RIGHT",
                  (unsigned long)countCan, (unsigned long)countPlastic);

    statusLed(false);
    delay(DECISION_DELAY_MS);   // camera is idle during this wait and during the whole servo move
    servoSortCycle(isCan ? CAN_TURN_DEG : PLASTIC_TURN_DEG);

    flushCamera(3);   // forget frames taken during the move

    // Require an empty view before the next sort (one item = one move).
    needEmptyView = true;
    emptyFrames   = 0;
    rearmSince    = millis();

    Serial.println(">>> Back at the start position, waiting for an empty view...");
}

static void resetConfirmation() {
    state        = STATE_IDLE;
    candidate    = -1;
    goodFrames   = 0;
    badFrames    = 0;
    confirmStart = 0;
    statusLed(false);
}

/* ======================= Serial test commands ======================= */
#if SERIAL_TEST_KEYS
static void handleSerialKeys() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == 'l' || c == 'L') {
            Serial.println("TEST: LEFT");
            servoSortCycle(CAN_TURN_DEG);
        } else if (c == 'r' || c == 'R') {
            Serial.println("TEST: RIGHT");
            servoSortCycle(PLASTIC_TURN_DEG);
        } else if (c == '+') {
            servoWriteAngle(servoAngle + 1);
            Serial.printf("ANGLE = %d\n", servoAngle);
        } else if (c == '-') {
            servoWriteAngle(servoAngle - 1);
            Serial.printf("ANGLE = %d\n", servoAngle);
        } else if (c == 'k' || c == 'K') {
            prefs.putInt("start", servoAngle);
            Serial.printf("START POINT SAVED = %d\n", servoAngle);
            if (servoAngle < -PLASTIC_TURN_DEG || servoAngle > 180 - CAN_TURN_DEG) {
                Serial.println("WARNING: one turn will be clipped (keep the start point between 90 and 130)");
            }
        } else if (c == 'd' || c == 'D') {
            prefs.remove("start");
            Serial.printf("Saved start point cleared (default = %d after the next restart)\n", DEFAULT_START_ANGLE);
        } else if (c == 's' || c == 'S') {
            Serial.println("TEST: SWEEP");
            servoSortCycle(CAN_TURN_DEG);
            servoSortCycle(PLASTIC_TURN_DEG);
        }
    }
}
#endif

/* ================================ Setup ================================ */
static void fatalError(const char *msg) {
    while (true) {
        Serial.println(msg);
        delay(2000);
    }
}

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println();
    Serial.println("ESP32-CAM Waste Sorter (servo on GPIO " + String(SERVO_PIN) + ")");

#if STATUS_LED_PIN >= 0
    pinMode(STATUS_LED_PIN, OUTPUT);
    statusLed(false);
#endif

    // Servo first: continue from the last known position (saved in flash), no jump.
    prefs.begin("sorter", false);
#if USE_SAVED_START
    int startAngle = prefs.getInt("start", DEFAULT_START_ANGLE);
#else
    int startAngle = DEFAULT_START_ANGLE;
#endif
    if (startAngle < 0)   startAngle = 0;
    if (startAngle > 180) startAngle = 180;
    Serial.printf("Start point = %d\n", startAngle);
    servoInit();
    servoWriteAngle(startAngle);
    delay(600);

#if BOOT_SELFTEST
    Serial.println("Servo self-test: left, right");
    servoSortCycle(CAN_TURN_DEG);
    servoSortCycle(PLASTIC_TURN_DEG);
#else
    servoRelease();
#endif

    // Find the label positions by name (never by guessing the order).
    for (int i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
        if (labelIs(ei_classifier_inferencing_categories[i], "can"))     idxCan = i;
        if (labelIs(ei_classifier_inferencing_categories[i], "plastic")) idxPlastic = i;
    }
    if (idxCan < 0 || idxPlastic < 0) {
        fatalError("ERR: labels 'can' and 'plastic' were not found in the model");
    }
    Serial.printf("Labels: can=#%d plastic=#%d (of %d)\n", idxCan, idxPlastic, EI_CLASSIFIER_LABEL_COUNT);

    if (!psramFound()) {
        fatalError("ERR: PSRAM not found. In Arduino IDE set Tools > PSRAM > Enabled");
    }

    snapshot_buf = (uint8_t *)ps_malloc(EI_CAMERA_RAW_FRAME_BUFFER_COLS *
                                        EI_CAMERA_RAW_FRAME_BUFFER_ROWS *
                                        EI_CAMERA_FRAME_BYTE_SIZE);
    if (snapshot_buf == nullptr) {
        fatalError("ERR: failed to allocate the image buffer in PSRAM");
    }

    if (!ei_camera_init()) {
        Serial.println("ERR: camera init failed - check the camera ribbon and power, restarting...");
        delay(3000);
        ESP.restart();
    }

    // Let auto exposure settle, then drop the first frames.
    delay(500);
    flushCamera(3);

    resetConfirmation();
    Serial.println("Ready. (Serial keys: l=can-turn r=plastic-turn s=both +/-=adjust k=save start point d=clear)");
}

/* ================================ Loop ================================ */
void loop() {
#if SERIAL_TEST_KEYS
    handleSerialKeys();
#endif

    int   topIdx = 0;
    float topVal = 0.0f;
    float vals[EI_CLASSIFIER_LABEL_COUNT] = { 0 };

    if (!classifyFrame(topIdx, topVal, vals)) {
        captureFails++;
        if (captureFails >= 10) {
            Serial.println("ERR: too many capture/inference failures, restarting...");
            delay(500);
            ESP.restart();
        }
        delay(50);
        return;
    }
    captureFails = 0;

    // A frame is "valid" only if the top class is can/plastic and the confidence is high enough.
    int valid = -1;
    if ((topIdx == idxCan || topIdx == idxPlastic) && topVal >= CONF_THRESHOLD) {
        valid = topIdx;
    }

    // Log
    for (int i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
        Serial.printf("%s=%.2f ", ei_classifier_inferencing_categories[i], vals[i]);
    }
    const char *mode = (state == STATE_CONFIRMING) ? "confirming"
                     : (needEmptyView ? "waiting-empty" : "idle");
    Serial.printf("| %s\n", mode);

    const uint32_t now = millis();

    if (state == STATE_IDLE) {
        // After a sort, wait until the view is empty before accepting a new item.
        if (needEmptyView) {
            if (valid < 0) emptyFrames++; else emptyFrames = 0;
            bool timedOut = (REARM_TIMEOUT_MS > 0) && ((uint32_t)(now - rearmSince) >= REARM_TIMEOUT_MS);
            if (emptyFrames >= REARM_EMPTY_FRAMES || timedOut) {
                needEmptyView = false;
                Serial.println(timedOut ? ">>> Re-armed (timeout)" : ">>> Re-armed (view is empty)");
            }
            return;
        }

        if (valid >= 0) {
            candidate    = valid;
            confirmStart = now;
            goodFrames   = 1;
            badFrames    = 0;
            state        = STATE_CONFIRMING;
            statusLed(true);
        }
        return;   // nothing seen -> servo stays still
    }

    // STATE_CONFIRMING
    if (valid == candidate) {
        if (goodFrames < 255) goodFrames++;
    } else if (valid >= 0) {
        // The other class appeared: start counting again for it.
        candidate    = valid;
        confirmStart = now;
        goodFrames   = 1;
        badFrames    = 0;
        return;
    } else {
        badFrames++;
        if (badFrames > ALLOWED_BAD_FRAMES) {
            resetConfirmation();
            return;
        }
    }

    if (goodFrames >= MIN_GOOD_FRAMES && (uint32_t)(now - confirmStart) >= CONFIRM_MS) {
        int cls = candidate;
        resetConfirmation();
        sortItem(cls);
    }
}