/*
 * ESP32-CAM (AI Thinker) - Can / Plastic sorter        SERVO ON GPIO 13
 *
 * Model : waste_detection_inferencing v1.0.5 (Edge Impulse)
 *         96x96 RGB image classification, int8, EON compiled
 *         Labels: "can", "none", "plastic"
 *
 * Behaviour:
 *   - Nothing seen -> servo stays at the center point.
 *   - Can     seen -> turn LEFT  45 degrees from the center, then back to the center.
 *   - Plastic seen -> turn RIGHT 45 degrees from the center, then back to the center.
 *   - Same class must be seen in 3 frames in a row -> decision.
 *   - Camera takes NO pictures while the servo moves.
 *
 * CENTER CALIBRATION (from code, saved in flash memory):
 *   Serial Monitor (115200):
 *     c = go to the saved center
 *     + = +1 degree      - = -1 degree
 *     k = SAVE the current angle as the new center (kept after power off)
 *     d = reset the center to the default (135)
 *     l / r = test left / right      s = sweep
 *   The servo ALWAYS returns to the saved center after every sort.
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
 */

#include <waste_detection_inferencing.h>
#include "edge-impulse-sdk/dsp/image/image.hpp"
#include "esp_camera.h"
#include <Preferences.h>

/* ========================= User settings ========================= */

#define SERVO_PIN 13

// Default center (used only if nothing has been saved yet).
static const int MAIN_CENTER_ANGLE = 90;
static const int CENTER_OFFSET_DEG = 45;
static const int DEFAULT_CENTER    = MAIN_CENTER_ANGLE + CENTER_OFFSET_DEG;  // 135

// The real center: loaded from flash at boot, changed with the k key.
static int CENTER_ANGLE = DEFAULT_CENTER;

// Relative turns from the center. Positive = LEFT, negative = RIGHT.
static const int CAN_TURN_DEG     =  45;
static const int PLASTIC_TURN_DEG = -45;

// MG995 pulse range (microseconds).
static const int SERVO_MIN_US = 600;
static const int SERVO_MAX_US = 2400;

// Detection rules
static const float    CONF_THRESHOLD     = 0.65f;
static const uint32_t CONFIRM_MS         = 0;
static const uint8_t  MIN_GOOD_FRAMES    = 3;
static const uint8_t  ALLOWED_BAD_FRAMES = 0;
static const uint32_t DECISION_DELAY_MS  = 2000;

// Servo timing
static const uint32_t HOLD_MS         = 1000;
static const uint32_t SETTLE_MS       = 250;

// Smooth motion (ease-in / ease-out)
static const uint32_t SMOOTH_MOVE_MS = 450;
static const uint32_t SMOOTH_TICK_MS = 10;

// 0 = smooth S-curve. Bigger number = old slow stepping mode.
static const uint32_t SERVO_STEP_DELAY_MS = 0;
static const int      SERVO_STEP_DEG      = 3;

// Features (1 = on, 0 = off)
#define BOOT_SELFTEST      0
#define SERVO_IDLE_RELEASE 0     // 0 = keep holding the position (no sagging by gravity)
#define SERIAL_TEST_KEYS   1

// Re-arm: after a sort the view must be empty before the next sort.
static const uint8_t  REARM_EMPTY_FRAMES = 2;
static const uint32_t REARM_TIMEOUT_MS   = 10000;

// Built-in red LED (active LOW). -1 = disabled.
#define STATUS_LED_PIN 33

// Camera orientation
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

#define SERVO_LEDC_CHANNEL 4
#define SERVO_FREQ_HZ      50
#define SERVO_RES_BITS     16

/* ========================== Global variables ========================== */
static Preferences prefs;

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

static int      servoAngle = DEFAULT_CENTER;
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
    .frame_size   = FRAMESIZE_QVGA,
    .jpeg_quality = 12,
    .fb_count     = 2,
    .fb_location  = CAMERA_FB_IN_PSRAM,
    .grab_mode    = CAMERA_GRAB_LATEST,
};

/* =============================== LED =============================== */
static void statusLed(bool on) {
#if STATUS_LED_PIN >= 0
    digitalWrite(STATUS_LED_PIN, on ? LOW : HIGH);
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

static void servoRelease() {
#if SERVO_IDLE_RELEASE
    servoWriteDuty(0);
#endif
}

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

// Smooth move (smoothstep S-curve).
static void servoGoTo(int target) {
    if (SERVO_STEP_DELAY_MS > 0) {
        servoMoveTo(target);
        delay(150);
        return;
    }
    if (SMOOTH_MOVE_MS == 0) {
        servoWriteAngle(target);
        delay(350);
        return;
    }

    const float start = (float)servoAngle;
    const float delta = (float)target - start;
    if (delta == 0.0f) return;

    uint32_t dur = (uint32_t)((float)SMOOTH_MOVE_MS * fabsf(delta) / 90.0f);
    if (dur < 150) dur = 150;

    const uint32_t t0 = millis();
    while (true) {
        uint32_t el = millis() - t0;
        if (el >= dur) break;
        float t = (float)el / (float)dur;
        float k = t * t * (3.0f - 2.0f * t);
        servoWriteAngleF(start + delta * k);
        delay(SMOOTH_TICK_MS);
    }
    servoWriteAngle(target);
}

// Sort cycle: always starts from and returns to the saved CENTER_ANGLE.
static void servoSortCycle(int turnDeg) {
    const int home = CENTER_ANGLE;
    int side = home + turnDeg;
    if (side < 0)   side = 0;
    if (side > 180) side = 180;

    servoGoTo(home);          // make sure we start exactly from the center
    delay(100);
    servoGoTo(side);
    delay(HOLD_MS);
    servoGoTo(home);
    delay(SETTLE_MS);
    servoWriteAngle(home);
    delay(200);
    servoRelease();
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

static void flushCamera(uint8_t frames) {
    for (uint8_t i = 0; i < frames; i++) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (fb) esp_camera_fb_return(fb);
    }
}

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
    delay(DECISION_DELAY_MS);
    servoSortCycle(isCan ? CAN_TURN_DEG : PLASTIC_TURN_DEG);

    flushCamera(3);

    needEmptyView = true;
    emptyFrames   = 0;
    rearmSince    = millis();

    Serial.println(">>> Back at the center point, waiting for an empty view...");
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
        } else if (c == 'c' || c == 'C') {
            Serial.printf("TEST: CENTER (%d)\n", CENTER_ANGLE);
            servoGoTo(CENTER_ANGLE);
            delay(SETTLE_MS);
            servoRelease();
        } else if (c == 's' || c == 'S') {
            Serial.println("TEST: SWEEP");
            servoSortCycle(CAN_TURN_DEG);
            servoSortCycle(PLASTIC_TURN_DEG);
        } else if (c == '+') {
            servoWriteAngle(servoAngle + 1);
            Serial.printf("ANGLE = %d\n", servoAngle);
        } else if (c == '-') {
            servoWriteAngle(servoAngle - 1);
            Serial.printf("ANGLE = %d\n", servoAngle);
        } else if (c == 'k' || c == 'K') {
            CENTER_ANGLE = servoAngle;
            prefs.putInt("center", CENTER_ANGLE);
            Serial.printf("CENTER SAVED = %d\n", CENTER_ANGLE);
            if (CENTER_ANGLE < 45 || CENTER_ANGLE > 135) {
                Serial.println("WARNING: one side will be clipped (center should be 45..135)");
            }
        } else if (c == 'd' || c == 'D') {
            CENTER_ANGLE = DEFAULT_CENTER;
            prefs.putInt("center", CENTER_ANGLE);
            servoGoTo(CENTER_ANGLE);
            Serial.printf("CENTER RESET TO DEFAULT = %d\n", CENTER_ANGLE);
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

    // Load the saved center (falls back to the default if nothing was saved).
    prefs.begin("sorter", false);
    CENTER_ANGLE = prefs.getInt("center", DEFAULT_CENTER);
    if (CENTER_ANGLE < 0)   CENTER_ANGLE = 0;
    if (CENTER_ANGLE > 180) CENTER_ANGLE = 180;
    Serial.printf("Center point = %d\n", CENTER_ANGLE);

    // Servo first: park it at the center point.
    servoInit();
    servoWriteAngle(CENTER_ANGLE);
    delay(600);

#if BOOT_SELFTEST
    Serial.println("Servo self-test: left, right, center");
    servoSortCycle(CAN_TURN_DEG);
    servoSortCycle(PLASTIC_TURN_DEG);
#else
    servoRelease();
#endif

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

    delay(500);
    flushCamera(3);

    resetConfirmation();
    Serial.println("Ready. Keys: l=left r=right c=center s=sweep +/-=adjust k=save center d=default");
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

    int valid = -1;
    if ((topIdx == idxCan || topIdx == idxPlastic) && topVal >= CONF_THRESHOLD) {
        valid = topIdx;
    }

    for (int i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
        Serial.printf("%s=%.2f ", ei_classifier_inferencing_categories[i], vals[i]);
    }
    const char *mode = (state == STATE_CONFIRMING) ? "confirming"
                     : (needEmptyView ? "waiting-empty" : "idle");
    Serial.printf("| %s\n", mode);

    const uint32_t now = millis();

    if (state == STATE_IDLE) {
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
        return;
    }

    // STATE_CONFIRMING
    if (valid == candidate) {
        if (goodFrames < 255) goodFrames++;
    } else if (valid >= 0) {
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