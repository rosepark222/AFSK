#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_VL53L0X.h>
#include <Adafruit_SH110X.h>
#include <Audio.h>
#include <SD.h>
#include <MTP_Teensy.h>
#include <arm_math.h>
#include <arm_const_structs.h>
#include <math.h>
#include <string.h>

#if __has_include(<Watchdog_t4.h>)
  #include <Watchdog_t4.h>
  #define HAVE_WDT 1
  static WDT_T4<WDT1> g_wdt;
#else
  #define HAVE_WDT 0
#endif




#define LOG_STATS 1   // print every primitive's result + timing from Superstructure::finish()
#define TURN_DEBUG 1  // print yaw/target/error/rate every 50 ms during a gyro turn

// ============================ configuration ==================================
namespace cfg {
  // motor driver pins (PWM + DIR style). Confirm these match your wiring.
  constexpr uint8_t ENA = 14; // PWM speed control for Motor A
  constexpr uint8_t ENB = 15; // PWM speed control for Motor B
  constexpr uint8_t IN1 = 34; // Direction control 1
  constexpr uint8_t IN2 = 35; // Direction control 2
  constexpr uint8_t IN3 = 16; // Direction control 3
  constexpr uint8_t IN4 = 17; // Direction control 4
  // VL53L0X obstacle sensors: XSHUT pins and unique I2C addresses
  constexpr uint8_t FRONT_XSHUT = 2;
  constexpr uint8_t LEFT_XSHUT  = 3;
  constexpr uint8_t RIGHT_XSHUT = 4;
  constexpr uint8_t FRONT_ADDR  = 0x30;
  constexpr uint8_t LEFT_ADDR   = 0x31;
  constexpr uint8_t RIGHT_ADDR  = 0x32;
  constexpr uint16_t OBSTACLE_STOP_MM = 450;
  constexpr uint32_t OBSTACLE_DEBUG_MS = 5000;
  constexpr uint16_t SIDE_CLEAR_MM = 550;

  // gyro
  constexpr uint32_t GYRO_PERIOD_US = 2000;     // read gyro at 500 Hz
  constexpr uint32_t GYRO_MAX_DT_US = 20000;    // longer gap (e.g. mic DSP ran): don't integrate

  // gyro hardware (MPU6050 on Wire: SDA = pin 18, SCL = pin 19 on Teensy 4.x)
  constexpr uint8_t  MPU_ADDR         = 0x68;
  constexpr float    GYRO_SIGN        = 1.0f;   // set to -1.0f if left turns read negative
  constexpr float    GYRO_LSB_PER_DPS = 65.5f;  // for MPU6050_RANGE_500_DEG
  constexpr uint32_t GYRO_STALE_MS    = 100;    // no good read for this long mid-turn -> FAIL
  constexpr float    GYRO_STILL_DEADBAND_DPS = 0.15f; // ignore noise while stopped

  // gyro-closed-loop turn
  // Motors have a dead zone (no motion at PWM 137, ~90 dps at 200), so the turn uses
  // full power far away, a predicted-coast cutoff, and short min-PWM pulses near the target.


  constexpr int     TURN_PWM_MAX     = 200;     // cruise PWM while far from target
  constexpr int     TURN_PWM_MIN     = 175;     // lowest PWM that reliably moves the robot
  constexpr float   TURN_COAST_S     = 0.05f;   // coast time: effective robot turn time after power is cut off;  cut power when err < rate * this; note that a decelerating robot slows down linearly rather than staying at full speed until stopping 
  
  constexpr float   TURN_CREEP_DEG   = 12.0f;   // inside this error, use pulses (reduced power to motors) instead of cruise
  constexpr uint32_t TURN_PULSE_ON_MS     = 40; // creep pulse length; 40 out of 150, motor power on, the rest dead -- this reduced motor power
  constexpr uint32_t TURN_PULSE_PERIOD_MS = 150;// creep pulse period (off time = period - on)

  constexpr float   TURN_TOL_DEG     = 10.0f;   // user accepts this error when directing to sound source
  constexpr float   TURN_RATE_OK_DPS = 5.0f;    // must be nearly still to finish
  constexpr uint32_t TURN_HOLD_MS    = 120;     // must stay in tolerance AND still for this long (ms) after motors cut off before declaring success
  constexpr uint32_t TURN_ZERO_MS    = 150;     // before turn, stand still for this duration and re-measure gyro bias before every turn
  constexpr float   TURN_ZERO_MAX_SD_DPS = 2.0f;// skip the re-zero if standard deviation of readings are larger (gyro is noisier) than this (robot moving)
 
  // timer fallback if gyro is dead (calibrate on your floor + battery)
  constexpr int     OPENLOOP_TURN_PWM = 200;
  constexpr float   OPENLOOP_TURN_DPS = 120.0f; // degree per second?

  // drive (timer-based with gyro heading hold)
  constexpr int     DRIVE_PWM      = 200;
  constexpr float   DRIVE_FT_PER_S = 1.0f;      // calibrate
  constexpr float   HOLD_KP        = 2.0f;
  constexpr float   HOLD_CORR_MAX  = 60.0f;     // PWM counts

  // settle (quiet) time after a subsystem releases the floor
  constexpr uint32_t SETTLE_CHASSIS_MS = 300;   // motor noise + vibration
  constexpr uint32_t SETTLE_SPEAKER_MS = 150;   // speaker ring-down
  constexpr uint32_t SEND_CHIRP_GRACE_MS = 200; // deadline margin for SEND_CHIRP

  // acoustics
  constexpr float SPEED_OF_SOUND_MPS = 343.0f;
  constexpr float MIC_SPACING_M      = 0.21f;   // TODO: your mic baseline
  constexpr float BEARING_AGREE_DEG  = 30.0f;

  constexpr float DISTANCE_ADJUSTMENT  = 2.0f;  // chirp sound distance adjustment 

  // audio library memory blocks (shared by everything that uses the Audio library).
  // Shared by stereo mic queues, AFSK RX, and speaker TX queues.
  constexpr int AUDIO_MEMORY_BLOCKS = 120;

  // misc
  constexpr uint8_t  MAX_RETRIES   = 3;
  constexpr uint32_t WDT_TIMEOUT_S = 5;
}

// ================================ types ======================================
enum class Prim : uint8_t {
  WAIT, LISTEN_CHIRP, COMPUTE_TDOA, COMPUTE_BEARING, TURN, DRIVE,
  SEND_CHIRP, SEND_AFSK, LISTEN_AFSK, EXEC_RECEIVED_CMD, PLAY_WAVE, LCD1_ON, LCD1_OFF,
  COMPUTE_DISTANCE, CHECK_DISTANCE, CHECK_OBSTACLE, DISPLAY_DISTANCE_SENSORS, COUNT
};
static const char* PRIM_NAME[] = {
  "WAIT", "LISTEN_CHIRP", "COMPUTE_TDOA", "COMPUTE_BEARING", "TURN", "DRIVE",
  "SEND_CHIRP", "SEND_AFSK", "LISTEN_AFSK", "EXEC_RECEIVED_CMD", "PLAY_WAVE", "LCD1_ON", "LCD_OFF",
  "COMPUTE_DISTANCE", "CHECK_DISTANCE", "CHECK_OBSTACLE", "DISPLAY_DISTANCE_SENSORS"
};

enum class Result : uint8_t { RUNNING, SUCCESS, TIMEOUT, FAIL, REJECTED, ABORTED, BLOCKED };
static const char* RESULT_NAME[] = { "RUNNING", "SUCCESS", "TIMEOUT", "FAIL", "REJECTED", "ABORTED", "BLOCKED" };

enum class OnFail : uint8_t { ABORT, RETRY, SKIP, GOTO };

enum class Owner : uint8_t { NONE = 0, SPEAKER, MIC, CHASSIS, COUNT };

// AFSK command ids (shared by both robots)
enum Cmd : uint8_t {
  CMD_NONE = 0, CMD_STOP_CHIRP, CMD_LED_ON, CMD_LED_OFF, CMD_SEND_ACK, CMD_ACK,
  CMD_TURN_LEFT, CMD_TURN_RIGHT, CMD_TURN_180, CMD_FORWARD
};

struct Step {
  Prim     prim;
  float    param;        // TURN: degrees (NAN = use ctx.bearing) | DRIVE: feet |
                         // SEND_AFSK: command id | COMPUTE_TDOA: 1 or 2 (which measurement)
  uint32_t timeout_ms;   // limit for most prims; DURATION for WAIT and SEND_CHIRP
  OnFail   onFail;       // policy when result != SUCCESS
  uint8_t  gotoIdx;      // used when onFail == GOTO
};

struct Context {         // "blackboard": data passed between steps
  float   theta1, theta2;      // TDOA angles (deg, from robot forward axis, CCW +)
  float   heading1, heading2;  // yaw (deg) when theta1/theta2 were measured
  float   bearing;             // world bearing to source (deg)
  uint8_t rxCmd;               // last decoded AFSK command
  uint8_t retries;

  // Acoustic handshake timestamps. All are local micros() timestamps.
  uint32_t bRescueStartUs = 0;       // B: first RESCUE playback block queued
  uint32_t aFirstCrossDetectPingUs = 0;  // A: first rough-correlation crossing
  uint32_t aPongStartUs = 0;        // A: first REPLY playback block queued
  uint32_t bFirstCrossDetectPongUs = 0;   // B: first rough-correlation crossing
  uint32_t aPostprocessToPongUs = 0;// B: configured calibration copied from A
  float soundTravelTimeS = 0.0f;
  float distanceMeters = 0.0f;
  bool distanceValid = false;
};

void printContext(const Context& ctx) {
    Serial.println(F("--- Context Blackboard ---"));
    Serial.print(F("theta1: ")); Serial.println(ctx.theta1);
    Serial.print(F("theta2: ")); Serial.println(ctx.theta2);
    Serial.print(F("heading1: ")); Serial.println(ctx.heading1);
    Serial.print(F("heading2: ")); Serial.println(ctx.heading2);
    Serial.print(F("bearing: ")); Serial.println(ctx.bearing);
    Serial.print(F("rxCmd: ")); Serial.println(ctx.rxCmd);
    Serial.print(F("retries: ")); Serial.println(ctx.retries);
    
    Serial.println(F("--- Timestamps & Acoustics ---"));
    Serial.print(F("bRescueStartUs: ")); Serial.println(ctx.bRescueStartUs);
    Serial.print(F("aFirstCrossDetectPingUs: ")); Serial.println(ctx.aFirstCrossDetectPingUs);
    Serial.print(F("aPongStartUs: ")); Serial.println(ctx.aPongStartUs);
    Serial.print(F("bFirstCrossDetectPongUs: ")); Serial.println(ctx.bFirstCrossDetectPongUs);
    Serial.print(F("aPostprocessToPongUs: ")); Serial.println(ctx.aPostprocessToPongUs);
    Serial.print(F("soundTravelTimeS: ")); Serial.println(ctx.soundTravelTimeS, 6); // Extra precision for floats
    Serial.print(F("distanceMeters: ")); Serial.println(ctx.distanceMeters, 4);
    Serial.print(F("distanceValid: ")); Serial.println(ctx.distanceValid ? "true" : "false");
    Serial.println(F("--------------------------"));
}

static inline int idx(Owner o) { return (int)o; }

static inline void feedWatchdog() {
#if HAVE_WDT
  g_wdt.feed();
#endif
}

// ======================== VL53L0X obstacle sensing =========================
static Adafruit_SH1106G g_oled(128, 64, &Wire, -1);
static bool g_oledOk = false;
static void navDisplay(const char* action, const char* reason, uint16_t f, uint16_t l, uint16_t r) {
  if (!g_oledOk) return;
  g_oled.clearDisplay(); g_oled.setTextSize(1); g_oled.setTextColor(SH110X_WHITE); g_oled.setCursor(0,0);
  g_oled.println(action); g_oled.println(reason);
  g_oled.print("F/L/R mm:"); g_oled.println();
  g_oled.printf("%u / %u / %u\n", f,l,r);
  g_oled.printf("Limit: %u mm\n", cfg::OBSTACLE_STOP_MM);
  g_oled.display();
}
static Adafruit_VL53L0X g_frontToF;
static Adafruit_VL53L0X g_leftToF;
static Adafruit_VL53L0X g_rightToF;
static bool g_frontToFOk = false, g_leftToFOk = false, g_rightToFOk = false;

static void obstacleSensorsBegin() {
  Wire.begin();
  pinMode(cfg::FRONT_XSHUT, OUTPUT);
  pinMode(cfg::LEFT_XSHUT, OUTPUT);
  pinMode(cfg::RIGHT_XSHUT, OUTPUT);
  digitalWrite(cfg::FRONT_XSHUT, LOW);
  digitalWrite(cfg::LEFT_XSHUT, LOW);
  digitalWrite(cfg::RIGHT_XSHUT, LOW);
  delay(20);

  // Bring up one sensor at a time so each starts at the default 0x29 address.
  digitalWrite(cfg::FRONT_XSHUT, HIGH); delay(10);
  g_frontToFOk = g_frontToF.begin(0x29, false, &Wire);
  if (g_frontToFOk) g_frontToF.setAddress(cfg::FRONT_ADDR);
  else digitalWrite(cfg::FRONT_XSHUT, LOW);

  digitalWrite(cfg::LEFT_XSHUT, HIGH); delay(10);
  g_leftToFOk = g_leftToF.begin(0x29, false, &Wire);
  if (g_leftToFOk) g_leftToF.setAddress(cfg::LEFT_ADDR);
  else digitalWrite(cfg::LEFT_XSHUT, LOW);

  digitalWrite(cfg::RIGHT_XSHUT, HIGH); delay(10);
  g_rightToFOk = g_rightToF.begin(0x29, false, &Wire);
  if (g_rightToFOk) g_rightToF.setAddress(cfg::RIGHT_ADDR);
  else digitalWrite(cfg::RIGHT_XSHUT, LOW);

  Serial.printf("[ToF] front=%s left=%s right=%s\n",
                g_frontToFOk ? "OK" : "FAILED",
                g_leftToFOk ? "OK" : "FAILED",
                g_rightToFOk ? "OK" : "FAILED");
}

static uint16_t readToFmm(Adafruit_VL53L0X& sensor, bool ready) {
  if (!ready) return 8190;
  VL53L0X_RangingMeasurementData_t m;
  sensor.rangingTest(&m, false);
  if (m.RangeStatus == 4) return 8190; // out of range
  if (m.RangeStatus != 0 || m.RangeMilliMeter == 0) return 0; // invalid reading
  return m.RangeMilliMeter;
}

static void readObstacleDistances(uint16_t& front, uint16_t& left, uint16_t& right) {
  front = readToFmm(g_frontToF, g_frontToFOk);
  left  = readToFmm(g_leftToF, g_leftToFOk);
  right = readToFmm(g_rightToF, g_rightToFOk);
}

static float wrap180(float a) {
  while (a >  180.0f) a -= 360.0f;
  while (a <= -180.0f) a += 360.0f;
  return a;
}

// ============================ subsystem interface ============================
class Subsystem {
public:
  virtual ~Subsystem() {}
  virtual void   start(const Step& s, Context* ctx) = 0;
  virtual Result update() = 0;        // RUNNING until finished. MAY take as long as it needs.
  virtual void   abort() = 0;         // stop what you are doing NOW
  virtual bool   isIdle() const = 0;
  virtual void   forceIdle() = 0;     // hardware safe + state = IDLE
};

// Teensy Audio objects must be globals.
// Speaker AFSK transmitter settings (audible test tones; use 15000/17000 Hz
// only if the transducer and receiver support ultrasonic frequencies).
static constexpr float SPK_AFSK_FREQ_MARK = 6000.0f;
static constexpr float SPK_AFSK_FREQ_SPACE = 8000.0f;
static constexpr uint32_t SPK_AFSK_BAUD_RATE = 100;
static constexpr uint32_t SPK_AFSK_BIT_PERIOD_US = 1000000UL / SPK_AFSK_BAUD_RATE;
static constexpr float SPK_AFSK_AMPLITUDE = 0.80f;

AudioInputI2S     i2s_in;
AudioRecordQueue  queue1;                         // AFSK RX queue (left channel)
AudioConnection   patchCord1(i2s_in, 0, queue1, 0);
// Chirp detector owns independent queues; AFSK RX continues to use queue1 only.
AudioRecordQueue  chirpQueueL;
AudioRecordQueue  chirpQueueR;
AudioConnection   chirpPatchL(i2s_in, 0, chirpQueueL, 0);
AudioConnection   chirpPatchR(i2s_in, 1, chirpQueueR, 0);

// Full-duplex I2S output for the speaker; it shares the audio clock with i2s_in.
AudioSynthWaveform fskOsc;
AudioPlayQueue     chirpTxQueue;
AudioMixer4        spkMixerL;
AudioMixer4        spkMixerR;
AudioOutputI2S     i2s_out;
// Mix AFSK and chirp explicitly: AudioStream inputs should not have multiple
// sources connected directly to the same input index.
AudioConnection    fskToMixerL(fskOsc, 0, spkMixerL, 0);
AudioConnection    chirpToMixerL(chirpTxQueue, 0, spkMixerL, 1);
AudioConnection    mixerToI2sL(spkMixerL, 0, i2s_out, 0);
AudioConnection    fskToMixerR(fskOsc, 0, spkMixerR, 0);
AudioConnection    chirpToMixerR(chirpTxQueue, 0, spkMixerR, 1);
AudioConnection    mixerToI2sR(spkMixerR, 0, i2s_out, 1);

AudioPlaySdWav playWav1;
// Route left and right channels into the existing speaker mixer slots (e.g., slot 2)
AudioConnection waveToMixerL(playWav1, 0, spkMixerL, 2);
AudioConnection waveToMixerR(playWav1, 1, spkMixerR, 2);

// Chirp TX waveform copied from the standalone transmitter sketch.
static constexpr uint32_t SPK_CHIRP_SAMPLE_RATE = 44100;
static constexpr uint32_t SPK_CHIRP_SAMPLES = 8u * 4096u;
static constexpr float SPK_CHIRP_DURATION_S = (float)SPK_CHIRP_SAMPLES / SPK_CHIRP_SAMPLE_RATE;
static constexpr uint32_t SPK_CHIRP_DURATION_MS =
    (SPK_CHIRP_SAMPLES * 1000u + SPK_CHIRP_SAMPLE_RATE - 1u) / SPK_CHIRP_SAMPLE_RATE;

// Handshake tags carried in Step::param; the waveform itself is identical.
static constexpr uint8_t CHIRP_TAG_SOS = 1;
static constexpr uint8_t CHIRP_TAG_RESCUE = 2;
static constexpr uint8_t CHIRP_TAG_REPLY = 3;
static constexpr uint32_t CHIRP_DURATION_US =
    (uint64_t)SPK_CHIRP_SAMPLES * 1000000ULL / SPK_CHIRP_SAMPLE_RATE;

// Set this on Robot B to the A_postprocess_to_reply_us value printed by Robot A.
// This calibration includes all processing from A's first RESCUE crossing until
// A queues the first REPLY playback block. It is not measured remotely by B.
static constexpr uint32_t A_POSTPROCESS = 1032037; // 8383; // // UPDATE after measuring Robot A

static constexpr float SPK_CHIRP_F_START = 300.0f;
static constexpr float SPK_CHIRP_F_END = 1500.0f;
static constexpr uint8_t SPK_CHIRP_ID = 0;
static constexpr uint8_t SPK_CHIRP_NUM_SLOTS = 16;
static constexpr float SPK_CHIRP_AMPLITUDE = 0.8f;
// Keep the 64 KiB speaker waveform in ordinary static RAM (RAM1). This frees
// RAM2 for the larger dechirp work/ring buffers below. The linker checks fit.
static int16_t spkChirpBuffer[SPK_CHIRP_SAMPLES];
static bool spkChirpGenerated = false;
static constexpr uint8_t LED_1 = 1;
// ============================================================================
// SPEAKER subsystem   (SEND_CHIRP, SEND_AFSK)
// Output is assumed to play in the background (Audio library / DMA), so update()
// just checks whether the transmission has finished.
// ============================================================================
// Speaker output: the same I2S peripheral is used full-duplex for microphone
// input and speaker output. AFSK TX is intentionally kept separate from the RX
// queue and decoder. The current chirp transmitter remains a stub.
static void spkGenerateChirp() {
  const float bandwidth = SPK_CHIRP_F_END - SPK_CHIRP_F_START;
  const float slotWidth = bandwidth / (float)SPK_CHIRP_NUM_SLOTS;
  const float f0 = SPK_CHIRP_F_START + (float)SPK_CHIRP_ID * slotWidth;
  const float k = bandwidth / SPK_CHIRP_DURATION_S;
  float phase = 0.0f;

  for (uint32_t n = 0; n < SPK_CHIRP_SAMPLES; ++n) {
    const float t = (float)n / (float)SPK_CHIRP_SAMPLE_RATE;
    float freq = f0 + k * t;
    if (freq > SPK_CHIRP_F_END) freq -= bandwidth;

    phase += 2.0f * PI * freq / (float)SPK_CHIRP_SAMPLE_RATE;
    if (phase > 2.0f * PI) phase -= 2.0f * PI;

    const float signal = sinf(phase);
    const float window = 0.5f * (1.0f - cosf(2.0f * PI * (float)n /
                                               (float)(SPK_CHIRP_SAMPLES - 1u)));
    float out = SPK_CHIRP_AMPLITUDE * signal * window;
    if (out > 1.0f) out = 1.0f;
    if (out < -1.0f) out = -1.0f;
    spkChirpBuffer[n] = (int16_t)(out * 32767.0f);
  }
  spkChirpGenerated = true;
  Serial.printf("[speaker] chirp waveform generated: %lu samples, %lu ms\n",
                (unsigned long)SPK_CHIRP_SAMPLES,
                (unsigned long)SPK_CHIRP_DURATION_MS);
}

static void spkBegin() {
  fskOsc.begin(WAVEFORM_SINE);
  fskOsc.frequency(SPK_AFSK_FREQ_SPACE);
  fskOsc.amplitude(0.0f);
  spkMixerL.gain(0, 1.0f);
  spkMixerL.gain(1, 1.0f);
  spkMixerR.gain(0, 1.0f);
  spkMixerR.gain(1, 1.0f);
  spkMixerL.gain(2, 1.0f);
  spkMixerR.gain(2, 1.0f);
  if (!spkChirpGenerated) spkGenerateChirp();
}

// Queue one complete chirp. ms is the sequencer's nominal duration; the waveform
// itself is fixed at 32768 samples (~743 ms) to match the chirp detector reference.
// This routine is intentionally synchronous, like spkStartAfsk(): queue backpressure
// paces the copy at the audio sample rate while the Audio library plays the samples.
static void spkStartChirp(uint32_t ms, uint32_t* firstBlockQueuedUs = nullptr) {
  (void)ms;
  fskOsc.amplitude(0.0f);                 // never mix AFSK tones into the chirp

  if (!spkChirpGenerated) return; // spkGenerateChirp(); // do not do this 

  uint32_t idx = 0;
  while (idx < SPK_CHIRP_SAMPLES) {
    feedWatchdog();
    if (chirpTxQueue.available() <= 0) continue;

    int16_t* block = (int16_t*)chirpTxQueue.getBuffer();
    if (!block) continue;
    for (uint32_t i = 0; i < AUDIO_BLOCK_SAMPLES; ++i) {
      // The sample count is divisible by AUDIO_BLOCK_SAMPLES (128).
      block[i] = (idx < SPK_CHIRP_SAMPLES) ? spkChirpBuffer[idx++] : 0;
    }
    chirpTxQueue.playBuffer();
    if (idx == AUDIO_BLOCK_SAMPLES && firstBlockQueuedUs && *firstBlockQueuedUs == 0)
      *firstBlockQueuedUs = micros(); // first playback block submitted to Audio library
  }
  // The final block has just been enqueued; Speaker::update() waits briefly for it
  // to drain before releasing the speaker subsystem.
}

static uint16_t spkAfskCrc16CcittFalse(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t b = 0; b < 8; ++b) {
      if (crc & 0x8000) crc = (uint16_t)((crc << 1) ^ 0x1021);
      else              crc = (uint16_t)(crc << 1);
    }
  }
  return crc;
}

static void spkAfskSendBit(uint8_t bit) {
  fskOsc.frequency(bit ? SPK_AFSK_FREQ_MARK : SPK_AFSK_FREQ_SPACE);
  delayMicroseconds(SPK_AFSK_BIT_PERIOD_US);
  feedWatchdog();
}

static void spkAfskSendByte(uint8_t value) {
  for (int8_t bit = 7; bit >= 0; --bit) {
    spkAfskSendBit((value >> bit) & 0x01);
  }
}

// Transmit one command byte as the payload:
// [4x 0x55][0x7E][length=1][cmd][CRC high][CRC low][0x7F].
// The supplied sketch sends synchronously, so this call blocks for about 800 ms
// at 100 baud. It returns the measured duration for Speaker's existing timer.
static uint32_t spkStartAfsk(uint8_t cmd) {
  static const uint8_t PREAMBLE_BYTE = 0x55;
  static const uint8_t START_SYNC = 0x7E;
  static const uint8_t END_SYNC = 0x7F;
  static const uint8_t PREAMBLE_LEN = 4;
  static const uint8_t payloadLen = 1;

  uint8_t crcInput[2] = { payloadLen, cmd };
  const uint16_t crc = spkAfskCrc16CcittFalse(crcInput, sizeof(crcInput));
  const uint32_t startMs = millis();

  Serial.printf("FRAME_START: TX size=%u cmd=0x%02X start=%lu ms\n",
                payloadLen, cmd, (unsigned long)startMs);
  fskOsc.amplitude(SPK_AFSK_AMPLITUDE);

  for (uint8_t i = 0; i < PREAMBLE_LEN; ++i) spkAfskSendByte(PREAMBLE_BYTE);
  spkAfskSendByte(START_SYNC);
  spkAfskSendByte(payloadLen);
  spkAfskSendByte(cmd);
  spkAfskSendByte((uint8_t)(crc >> 8));
  spkAfskSendByte((uint8_t)(crc & 0xFF));
  spkAfskSendByte(END_SYNC);

  fskOsc.amplitude(0.0f);
  const uint32_t elapsedMs = millis() - startMs;
  Serial.printf("FRAME_END: TX size=%u cmd=0x%02X elapsed=%lu ms\n",
                payloadLen, cmd, (unsigned long)elapsedMs);
  return elapsedMs;
}

static void spkStop() {
  fskOsc.amplitude(0.0f);
  playWav1.stop();
}

class Speaker : public Subsystem {
public:
  void begin() { spkBegin(); }

  // Helper to map parameter float to a wave filename
  const char* getWaveFilename(float param) {
    if (param == 0.0f) return "B/yes.WAV";
    if (param == 1.0f) return "B/no.WAV";
    return "B/yes.WAV"; 
  }

// speaker starts
  void start(const Step& s, Context* ctx) override {
    if (s.prim == Prim::SEND_CHIRP) {
      uint32_t* txStamp = nullptr;
      const uint8_t tag = (uint8_t)s.param;
      if (tag == CHIRP_TAG_RESCUE) txStamp = &ctx->bRescueStartUs;
      else if (tag == CHIRP_TAG_REPLY) txStamp = &ctx->aPongStartUs;
      if (txStamp) *txStamp = 0;
      spkStartChirp(s.timeout_ms, txStamp);                 // fixed 32768-sample chirp
      // spkStartChirp() blocks while feeding the queue. Allow the last audio block
      // to finish after it returns; don't truncate the ~743 ms reference chirp.
      endMs_ = millis() + 10u;
      st_ = CHIRP;
    } else if (s.prim == Prim::PLAY_WAVE) {
      const char* filename = getWaveFilename(s.param);
      waveFailed_  = !playWav1.play(filename);
      waveStarted_ = false;
      waveStartMs_ = millis();
      Serial.printf("[speaker] %s: %s\n", waveFailed_ ? "FAILED to open" : "Playing file", filename);
      st_ = WAVE;
      
    } else {                                       // SEND_AFSK
      const uint32_t now = millis();
      endMs_ = now + spkStartAfsk((uint8_t)s.param);
      st_ = AFSK;
    }
  }

  Result update() override {
    if (st_ == IDLE) return Result::SUCCESS;

    if (st_ == WAVE) {
      if (waveFailed_) { st_ = IDLE; return Result::FAIL; }            // file didn't open
      if (playWav1.isPlaying()) { waveStarted_ = true; return Result::RUNNING; }
      if (!waveStarted_ && (millis() - waveStartMs_) < 500)
        return Result::RUNNING;                                        // header still being parsed
      playWav1.stop();
      st_ = IDLE;
      Serial.printf("[speaker] wave done after %lu ms, started=%d\n",
                    (unsigned long)(millis() - waveStartMs_), (int)waveStarted_);
      return waveStarted_ ? Result::SUCCESS : Result::FAIL;            // never started: bad file
    }

    if ((int32_t)(millis() - endMs_) >= 0) {       // transmission time elapsed
      spkStop();
      return Result::SUCCESS;
    }
    return Result::RUNNING;
  }

  void abort() override      { forceIdle(); }
  bool isIdle() const override { return st_ == IDLE; }
  void forceIdle() override  { spkStop(); st_ = IDLE; playWav1.stop(); }

private:
  enum St : uint8_t { IDLE, CHIRP, AFSK, WAVE} st_ = IDLE;
  uint32_t endMs_ = 0;
  bool     waveFailed_  = false;
  bool     waveStarted_ = false;
  uint32_t waveStartMs_ = 0;
};

// ============================================================================
// AFSK RECEIVER   (merged from the standalone "FSK Packet RX" test sketch)
//
// Frame: [4-byte preamble][start sync][size][payload][CRC16][end sync]
//
// How the standalone sketch maps onto the framework:
//   setup()  : AudioMemory() -> setup() below;  queue1.begin() -> start()
//              detector / parser init           -> reset() (called by start())
//   loop()   : the body                         -> decodeFrame()
//   prints   : only with AFSK_DEBUG 1 (verbose, as in the standalone sketch)
//
// The queue is started at the beginning of a listen and stopped at the end, so it
// never holds audio buffers while nobody reads them.
// ============================================================================
#define AFSK_DEBUG 0   // 1: per-byte / per-event prints, like the standalone sketch
#if AFSK_DEBUG
  #define AFSK_LOG(...) Serial.printf(__VA_ARGS__)
#else
  #define AFSK_LOG(...) ((void)0)
#endif



  // FSK tones (audible range for bench testing; use 15000 / 17000 for ultrasonic)
  constexpr float FREQ_MARK   = 6000.0f;
  constexpr float FREQ_SPACE  = 8000.0f;
  constexpr int   BAUD_RATE   = 100;
  constexpr float SAMPLE_RATE = 44100.0f;

  // Envelope LPF for the I/Q detector
  constexpr float LPF_FC = 2.0f * BAUD_RATE;
  static const float LPF_ALPHA = 1.0f - expf(-2.0f * PI * LPF_FC / SAMPLE_RATE);

  // Packet bytes
  static const uint8_t PREAMBLE_BYTE = 0x55;
  static const uint8_t START_SYNC    = 0x7E;
  static const uint8_t END_SYNC      = 0x7F;
  static const uint8_t PREAMBLE_LEN  = 4;
  static const uint8_t MAX_PAYLOAD   = 254;
  static const uint32_t FRAME_TIMEOUT_MS = 5000;

  // ─── debug counters ───────────────────────────────────────────────────────
  static uint32_t debugBitCount = 0;
  static uint32_t debugByteCount = 0;
  static uint32_t debugBlockCount = 0;
  static float    debugAvgMark = 0;
  static float    debugAvgSpace = 0;

  // ─── I/Q tone detector ────────────────────────────────────────────────────
  struct IQDetector {
    float phaseInc;
    float phase;
    float lpf_I;
    float lpf_Q;

    void init(float freq) {
      phaseInc = 2.0f * PI * freq / SAMPLE_RATE;
      phase = 0.0f;
      lpf_I = 0.0f;
      lpf_Q = 0.0f;
    }

    float process(float x) {
      float c = cosf(phase);
      float s = sinf(phase);

      float i_raw = x * c;
      float q_raw = x * s;

      lpf_I += LPF_ALPHA * (i_raw - lpf_I);
      lpf_Q += LPF_ALPHA * (q_raw - lpf_Q);

      phase += phaseInc;
      if (phase >= 2.0f * PI) phase -= 2.0f * PI;

      return lpf_I * lpf_I + lpf_Q * lpf_Q;
    }
  };

  static IQDetector markDet, spaceDet;

  // ─── clock recovery ───────────────────────────────────────────────────────
  constexpr int SAMPLES_PER_BIT = (int)(SAMPLE_RATE / BAUD_RATE);
  static int clockCounter = 0;
  static int lastSoft = -1;

static int clockRecovery(int softBit) {
    int committed = -1;

    // Static variables to track consecutive identical soft bits
    static int currentSoftRun = -1;
    static int runLength = 0;
    constexpr int DEBOUNCE_THRESHOLD = 3; // Must persist for 3 audio samples to be trusted

    if (softBit != -1) {
        if (softBit == currentSoftRun) {
            runLength++;
        } else {
            currentSoftRun = softBit;
            runLength = 1;
        }
    }

    // Only trigger transition logic if the new softBit value has persisted 
    // across multiple audio samples (ignoring isolated 1-sample noise spikes)
    bool validTransition = false;
    if (runLength == DEBOUNCE_THRESHOLD && lastSoft != -1 && currentSoftRun != lastSoft) {
        validTransition = true;
    }

    if (validTransition) {
        int mid = SAMPLES_PER_BIT / 2;
        if (clockCounter < mid) {
            clockCounter += 2; // Nudge forward
        } else {
            clockCounter -= 2; // Nudge backward
        }
    }

    // Update lastSoft only when we cross a validated boundary or update the run
    if (runLength >= DEBOUNCE_THRESHOLD && softBit != -1) {
        lastSoft = currentSoftRun;
    }

    clockCounter++;
    if (clockCounter >= SAMPLES_PER_BIT) {
        clockCounter = 0;
        if (lastSoft != -1) committed = lastSoft;
    }
    
    return committed;
}

  // ─── CRC ──────────────────────────────────────────────────────────────────
  static uint16_t crc16_ccitt_false_update(uint16_t crc, uint8_t data) {
    crc ^= ((uint16_t)data) << 8;
    for (uint8_t b = 0; b < 8; b++) {
      if (crc & 0x8000) {
        crc = (crc << 1) ^ 0x1021;
      } else {
        crc <<= 1;
      }
    }
    return crc;
  }

  static uint16_t crc16_ccitt_false(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
      crc = crc16_ccitt_false_update(crc, data[i]);
    }
    return crc;
  }

  // ─── bit-to-byte assembly ─────────────────────────────────────────────────
  struct BitAssembler {
    uint8_t currentByte = 0;
    uint8_t bitCount = 0;

    bool pushBit(int bit, uint8_t &outByte) {
      currentByte = (currentByte << 1) | (bit & 0x01);
      bitCount++;

      if (bitCount == 8) {
        outByte = currentByte;
        currentByte = 0;
        bitCount = 0;
        return true;
      }
      return false;
    }

    void reset() {
      currentByte = 0;
      bitCount = 0;
    }
  };

  static BitAssembler assembler;

  // ─── packet state machine ─────────────────────────────────────────────────
  enum RxState {
    RX_SEARCH_PREAMBLE,
    RX_SEARCH_SYNC,
    RX_READ_SIZE,
    RX_READ_PAYLOAD,
    RX_READ_CRC_HI,
    RX_READ_CRC_LO,
    RX_READ_END_SYNC
  };

#if AFSK_DEBUG
  static const char* stateNames[] = {
    "PREAMBLE", "SYNC", "SIZE", "PAYLOAD", "CRC_HI", "CRC_LO", "END_SYNC"
  };
#endif

  static RxState  rxState = RX_SEARCH_PREAMBLE;
  static uint8_t  preambleMatch = 0;
  static uint8_t  sizeByte = 0;
  static uint8_t  payload[MAX_PAYLOAD];
  static uint8_t  payloadIndex = 0;
  static uint16_t rxCrc = 0;
  static uint8_t  rxCrcHi = 0;
  static uint32_t frameStartMs = 0;

  // Sliding 8-bit window of the most recent committed bits (MSB oldest, LSB newest).
  // Used to detect START_SYNC on any bit boundary.
  static uint8_t recentBits = 0;

  // Preamble (0x55 repeated) detection at bit level: count consecutive alternating bits.
  static int lastCommittedBit = -1;
  static int altBitCount = 0;
  constexpr int PREAMBLE_BITS_REQUIRED = PREAMBLE_LEN * 8;

  // Result of the last accepted frame (a copy: the parser buffer is reused).
  static bool    frameReady = false;
  static uint8_t rxPayload[MAX_PAYLOAD];
  static uint8_t rxSize = 0;

  static void resetFrameParser() {
    rxState = RX_SEARCH_PREAMBLE;
    preambleMatch = 0;
    sizeByte = 0;
    payloadIndex = 0;
    rxCrc = 0;
    rxCrcHi = 0;
    assembler.reset();
    recentBits = 0;             // reset sliding window
    lastCommittedBit = -1;
    altBitCount = 0;
    frameStartMs = millis();
    AFSK_LOG("[RESET] State -> %s, frameStartMs=%lu\n", stateNames[rxState], (unsigned long)frameStartMs);
  }

  static void rejectFrame(const char* reason) {
    AFSK_LOG("FRAME_REJECT: %s (State: %s, elapsed: %lu ms, bytes: %lu)\n",
             reason, stateNames[rxState], (unsigned long)(millis() - frameStartMs),
             (unsigned long)debugByteCount);
    (void)reason;
    resetFrameParser();
  }

  static void acceptFrame() {
    uint8_t crcInput[1 + MAX_PAYLOAD];
    crcInput[0] = sizeByte;
    for (uint8_t i = 0; i < sizeByte; i++) {
      crcInput[1 + i] = payload[i];
    }

    uint16_t calc = crc16_ccitt_false(crcInput, 1 + sizeByte);

    if (calc != rxCrc) {
      rejectFrame("CRC_FAIL");
      return;
    }

#if AFSK_DEBUG
    Serial.print("FRAME_OK size=");
    Serial.print(sizeByte);
    Serial.print(" payload=\"");
    for (uint8_t i = 0; i < sizeByte; i++) {
      char c = (char)payload[i];
      if (c >= 32 && c <= 126) Serial.print(c);
      else Serial.print('.');
    }
    Serial.println("\"");
#endif

    // Merge change: instead of printing and blinking (delay(80) would stall the
    // audio queue), hand the frame to decodeFrame().
    rxSize = sizeByte;
    memcpy(rxPayload, payload, sizeByte);
    frameReady = true;
    resetFrameParser();
  }

  static void processByte(uint8_t b) {
    // Merge change: the frame timeout only applies once a preamble was found.
    // While just searching, silence must not generate a TIMEOUT reject every 5 s.
    if (rxState != RX_SEARCH_PREAMBLE && millis() - frameStartMs > FRAME_TIMEOUT_MS) {
      rejectFrame("TIMEOUT");
      return;
    }

    debugByteCount++;

    AFSK_LOG("[BYTE %lu] 0x%02X (%3d) | State: %s", (unsigned long)debugByteCount, b, b, stateNames[rxState]);

    switch (rxState) {
      case RX_SEARCH_PREAMBLE:
        if (b == PREAMBLE_BYTE) {
          preambleMatch++;
          AFSK_LOG(" | Preamble match %d/%d", preambleMatch, PREAMBLE_LEN);
          if (preambleMatch >= PREAMBLE_LEN) {
            rxState = RX_SEARCH_SYNC;
            AFSK_LOG(" -> Moving to SYNC");
          }
        } else {
          if (preambleMatch > 0) {
            AFSK_LOG(" | Preamble reset (was %d)", preambleMatch);
          }
          preambleMatch = 0;
        }
        break;

      case RX_SEARCH_SYNC:
        if (b == START_SYNC) {
          rxState = RX_READ_SIZE;
          AFSK_LOG(" | START_SYNC found -> SIZE");
        } else if (b != PREAMBLE_BYTE) {
          preambleMatch = 0;
          rxState = RX_SEARCH_PREAMBLE;
          AFSK_LOG(" | Not sync, back to PREAMBLE");
        }
        break;

      case RX_READ_SIZE:
        sizeByte = b;
        if (sizeByte > MAX_PAYLOAD) {
          AFSK_LOG(" | BAD_SIZE");
          rejectFrame("BAD_SIZE");
          return;
        }
        payloadIndex = 0;
        if (sizeByte == 0) {
          rxState = RX_READ_CRC_HI;
          AFSK_LOG(" | Size=0 -> CRC_HI");
        } else {
          rxState = RX_READ_PAYLOAD;
          AFSK_LOG(" | Size=%d -> PAYLOAD", sizeByte);
        }
        break;

      case RX_READ_PAYLOAD:
        payload[payloadIndex++] = b;
        AFSK_LOG(" | Payload[%d]", payloadIndex - 1);
        if (payloadIndex >= sizeByte) {
          rxState = RX_READ_CRC_HI;
          AFSK_LOG(" -> CRC_HI");
        }
        break;

      case RX_READ_CRC_HI:
        rxCrcHi = b;
        rxState = RX_READ_CRC_LO;
        AFSK_LOG(" | CRC_HI=0x%02X -> CRC_LO", rxCrcHi);
        break;

      case RX_READ_CRC_LO:
        rxCrc = ((uint16_t)rxCrcHi << 8) | b;
        rxState = RX_READ_END_SYNC;
        AFSK_LOG(" | CRC_LO, full CRC=0x%04X -> END_SYNC", rxCrc);
        break;

      case RX_READ_END_SYNC:
        if (b == END_SYNC) {
          AFSK_LOG(" | END_SYNC found -> ACCEPT");
          acceptFrame();
        } else {
          AFSK_LOG(" | Expected END_SYNC 0x%02X, got 0x%02X", END_SYNC, b);
          rejectFrame("MISSING_END_SYNC");
        }
        break;
    }

    AFSK_LOG("\n");
  }

  // ─── public interface used by the Mic subsystem ───────────────────────────

  // Fresh decoder state for a new listen (the old setup() init).
  static void afskReset() {
    markDet.init(FREQ_MARK);
    spaceDet.init(FREQ_SPACE);
    clockCounter = 0;
    lastSoft = -1;
    frameReady = false;
    resetFrameParser();
  }

  // Start a listen: drop stale audio, start collecting, fresh decoder.
  static void afskStart() {
    queue1.clear();
    queue1.begin();
    afskReset();
  }

  // End a listen: stop collecting and release buffered audio blocks.
  static void afskStop() {
    queue1.end();
    queue1.clear();
  }

  // The old loop() body. Drains the audio that has arrived; returns true when a
  // CRC-valid frame with a payload was accepted. cmd = first payload byte.
  static bool afskDecodeFrame(uint8_t& cmd) {
    while (queue1.available()) {
      debugBlockCount++;
      int16_t* block = queue1.readBuffer();
      float totalMark = 0, totalSpace = 0;

      for (int i = 0; i < 128; i++) {
        float x = block[i] / 32768.0f;

        float em = markDet.process(x);
        float es = spaceDet.process(x);
        totalMark += em;
        totalSpace += es;
        int softBit = (em > es) ? 1 : 0;

        int committed = clockRecovery(softBit);
        if (committed != -1) {
          debugBitCount++;

          // Update sliding 8-bit window (MSB oldest, LSB newest)
          recentBits = (uint8_t)(((recentBits << 1) | (committed & 0x01)) & 0xFF);

          // Bit-level alternating-run detection for preamble (0x55 repeated).
          if (lastCommittedBit == -1) {
            lastCommittedBit = committed;
            altBitCount = 1;
          } else {
            if (committed != lastCommittedBit) {
              altBitCount++;
              lastCommittedBit = committed;
            } else {
              // same bit twice breaks alternation; start new count from this bit
              altBitCount = 1;
              lastCommittedBit = committed;
            }
          }

          // Declare PREAMBLE when enough alternating bits were seen AND the
          // current 8-bit window equals PREAMBLE_BYTE (0x55).
          if (rxState == RX_SEARCH_PREAMBLE && altBitCount >= PREAMBLE_BITS_REQUIRED && recentBits == PREAMBLE_BYTE) {
            AFSK_LOG("[SLIDING] PREAMBLE detected (altBits=%d, recentBits=0x%02X) -> SYNC\n", altBitCount, recentBits);
            rxState = RX_SEARCH_SYNC;
            preambleMatch = PREAMBLE_LEN; // effectively matched the preamble
            assembler.reset();            // align assembler so next bits build START_SYNC
            recentBits = 0;               // start fresh for START_SYNC detection
            frameStartMs = millis();      // mark frame start time here
            continue;                     // this bit belongs to the preamble
          }

          // Sliding START_SYNC detection on every committed bit while searching for sync.
          if (rxState == RX_SEARCH_SYNC && recentBits == START_SYNC) {
            AFSK_LOG("[SLIDING] START_SYNC detected (recentBits=0x%02X) -> SIZE\n", recentBits);
            rxState = RX_READ_SIZE;
            assembler.reset();            // align assembler so subsequent bits build the size byte
            preambleMatch = 0;
            continue;                     // this bit was part of START_SYNC
          }

          uint8_t byteVal;
          if (assembler.pushBit(committed, byteVal)) {
            processByte(byteVal);
          }
        }
      }

      debugAvgMark = totalMark / 128.0f;
      debugAvgSpace = totalSpace / 128.0f;

      queue1.freeBuffer();

      if (frameReady) {
        frameReady = false;
        if (rxSize > 0) {
          cmd = rxPayload[0];             // first payload byte = command id
          return true;
        }
      }
    }
    return false;
  }

#if AFSK_DEBUG
  // Optional: call from the serial console code to see decoder counters.
  static void printStats() {
    Serial.printf("[afsk] blocks=%lu bits=%lu bytes=%lu avgMark=%.3f avgSpace=%.3f state=%s\n",
                  (unsigned long)debugBlockCount, (unsigned long)debugBitCount,
                  (unsigned long)debugByteCount, debugAvgMark, debugAvgSpace, stateNames[rxState]);
  }
#endif



// ============================================================================
// MIC subsystem   (LISTEN_CHIRP, COMPUTE_TDOA, LISTEN_AFSK)
// Long DSP is allowed inside update(): the loops below check their own deadline
// and feed the hardware watchdog.
// ============================================================================
// --------------------------- chirp / dechirp DSP ----------------------------
// Ported from the standalone 32,768-sample chirp detector. The SD card must
// contain B/real_300-1500hz_32k_chirp.txt and B/imag_300-1500hz_32k_chirp.txt.
constexpr uint32_t CAP_LEN = 4096; // 4096*4;

// CAP_LEN = 4096*4 region `RAM' overflowed by 48736 bytes
// CAP_LEN = 4096*8 region `RAM' overflowed by 179808 bytes

static constexpr float MIC_FS = 44100.0f;
static constexpr uint32_t CHIRP_SAMPLES = 32768;
static constexpr uint32_t FFT_N = 4096;
static constexpr uint32_t NUM_ROWS = 8;
static constexpr uint32_t SEARCH_STEP_N = 64; // hop-8=100k budget hop-64=870K budget --- measured 500K cycles
static constexpr float ROUGH_SEARCH_THRESHOLD = 0.20f;
static constexpr float FINE_SEARCH_THRESHOLD = 0.40f; 
static constexpr float PEAK_SEARCH_MAX_HZ = 300.0f;
static constexpr float DETECT_RATIO_THRESHOLD = 1.2f; // 5.0f;
static constexpr float DSP_EPS = 1.0e-12f;
static constexpr float FINE_XCORR_MAX_LAG = 100;
static constexpr char FILE_REAL_REF[] = "B/real_300-1500hz_32k_chirp.txt";
static constexpr char FILE_IMAG_REF[] = "B/imag_300-1500hz_32k_chirp.txt";

DMAMEM static float g_capL[CAP_LEN];
DMAMEM static float g_capR[CAP_LEN];
static float real_ref[CHIRP_SAMPLES];
DMAMEM static float imag_ref[CHIRP_SAMPLES];
// Fixed-size buffers: reserve these at link time instead of requiring 256 KiB
// of contiguous heap at runtime. DMAMEM places them in RAM2.
DMAMEM static float leftRingBuf[CHIRP_SAMPLES];
DMAMEM static float rightRingBuf[CHIRP_SAMPLES];
static float refEnergy = 0.0f;
static double leftRingSum = 0.0;
static double leftRingSumSq = 0.0;   // running sum of x^2 over the ring
static double refSumReal = 0.0;      // sum(real_ref), computed once at init
static double refSumImag = 0.0;      // sum(imag_ref), computed once at init
static uint32_t searchHead = 0;       // next ring write position / oldest sample
static uint32_t samplesInRing = 0;
static uint32_t samplesSinceSearch = 0;
static bool micQueueRunning = false;
static bool micDspReady = false;
static float lastRoughCorrelation = 0.0f;
static float lastBeatHz = 0.0f;
static float rowBuf[2 * FFT_N];
//static uint8_t visitedBits[CHIRP_SAMPLES / 8];
static float twLo[2 * 256];
static float twHi[2 * 128];

// static int loadFloatFile(const char *name, float *dest, uint32_t maxCount) {
//   File f = SD.open(name, FILE_READ);
//   if (!f) { Serial.printf("[mic] Cannot open reference file: %s\n", name); return -1; }
//   static char readBuf[512];
//   char token[40]; uint32_t tokenLen = 0, count = 0;
//   while (f.available() && count < maxCount) {
//     int n = f.read(readBuf, sizeof(readBuf));
//     if (n <= 0) break;
//     for (int i = 0; i < n && count < maxCount; ++i) {
//       char c = readBuf[i];
//       if (c==' ' || c=='\n' || c=='\r' || c=='\t' || c==',' || c==';') {
//         if (tokenLen) { token[tokenLen]=0; dest[count++]=strtof(token,nullptr); tokenLen=0; }
//       } else if (tokenLen < sizeof(token)-1) token[tokenLen++]=c;
//     }
//   }
//   if (tokenLen && count < maxCount) { token[tokenLen]=0; dest[count++]=strtof(token,nullptr); }
//   f.close();
//   if (count != maxCount) Serial.printf("[mic] WARNING: %s loaded %lu/%lu samples\n", name, (unsigned long)count, (unsigned long)maxCount);
//   for (uint32_t i=count; i<maxCount; ++i) dest[i]=0.0f;
//   return (int)count;
// }

static void buildTwiddles() {
  for (int b=0;b<256;b++) { double a=-2.0*M_PI*b/CHIRP_SAMPLES; twLo[2*b]=cosf(a); twLo[2*b+1]=sinf(a); }
  for (int a=0;a<128;a++) { double ang=-2.0*M_PI*(a*256)/CHIRP_SAMPLES; twHi[2*a]=cosf(ang); twHi[2*a+1]=sinf(ang); }
}
static inline void getTwiddle(uint32_t m, float &c, float &s) {
  uint32_t a=m>>8, b=m&255; float ar=twHi[2*a], ai=twHi[2*a+1], br=twLo[2*b], bi=twLo[2*b+1];
  c=ar*br-ai*bi; s=ar*bi+ai*br;
}
#define MIC_C8 0.70710678118f
static inline void dft8(float *re, float *im) {
  float er[4],ei[4],odr[4],odi[4];
  for(int p=0;p<2;p++) {
    float a0r=re[p],a0i=im[p],a1r=re[2+p],a1i=im[2+p],a2r=re[4+p],a2i=im[4+p],a3r=re[6+p],a3i=im[6+p];
    float t0r=a0r+a2r,t0i=a0i+a2i,t1r=a0r-a2r,t1i=a0i-a2i,t2r=a1r+a3r,t2i=a1i+a3i,t3r=a1r-a3r,t3i=a1i-a3i;
    float *yr=p?odr:er,*yi=p?odi:ei;
    yr[0]=t0r+t2r; yi[0]=t0i+t2i; yr[2]=t0r-t2r; yi[2]=t0i-t2i;
    yr[1]=t1r+t3i; yi[1]=t1i-t3r; yr[3]=t1r-t3i; yi[3]=t1i+t3r;
  }
  float w0r=odr[0],w0i=odi[0],w1r=MIC_C8*(odr[1]+odi[1]),w1i=MIC_C8*(odi[1]-odr[1]),w2r=odi[2],w2i=-odr[2],w3r=MIC_C8*(odi[3]-odr[3]),w3i=-MIC_C8*(odr[3]+odi[3]);
  re[0]=er[0]+w0r; im[0]=ei[0]+w0i; re[4]=er[0]-w0r; im[4]=ei[0]-w0i;
  re[1]=er[1]+w1r; im[1]=ei[1]+w1i; re[5]=er[1]-w1r; im[5]=ei[1]-w1i;
  re[2]=er[2]+w2r; im[2]=ei[2]+w2i; re[6]=er[2]-w2r; im[6]=ei[2]-w2i;
  re[3]=er[3]+w3r; im[3]=ei[3]+w3i; re[7]=er[3]-w3r; im[7]=ei[3]-w3i;
}

// static void fft32768(float *re, float *im) {
//   for(uint32_t row=0;row<NUM_ROWS;row++) {
//     for(uint32_t n=0;n<FFT_N;n++){ rowBuf[2*n]=re[NUM_ROWS*n+row]; rowBuf[2*n+1]=im[NUM_ROWS*n+row]; }
//     arm_cfft_f32(&arm_cfft_sR_f32_len4096,rowBuf,0,1);
//     for(uint32_t k=0;k<FFT_N;k++){ re[NUM_ROWS*k+row]=rowBuf[2*k]; im[NUM_ROWS*k+row]=rowBuf[2*k+1]; }
//   }
//   for(uint32_t k=0;k<FFT_N;k++) {
//     float *pr=&re[NUM_ROWS*k],*pi=&im[NUM_ROWS*k]; float xr[8],xi[8]; xr[0]=pr[0]; xi[0]=pi[0];
//     for(uint32_t r=1;r<NUM_ROWS;r++){float c,s;getTwiddle(r*k,c,s);xr[r]=pr[r]*c-pi[r]*s;xi[r]=pr[r]*s+pi[r]*c;}
//     dft8(xr,xi); for(uint32_t r=0;r<NUM_ROWS;r++){pr[r]=xr[r];pi[r]=xi[r];}
//   }
//   memset(visitedBits,0,sizeof(visitedBits));
//   for(uint32_t st=1;st<CHIRP_SAMPLES-1;st++) {
//     if(visitedBits[st>>3]&(1u<<(st&7))) continue;
//     float cr=re[st],ci=im[st]; uint32_t cur=st;
//     do { uint32_t d=(cur*FFT_N)%(CHIRP_SAMPLES-1); float tr=re[d],ti=im[d];re[d]=cr;im[d]=ci;cr=tr;ci=ti;visitedBits[d>>3]|=(uint8_t)(1u<<(d&7));cur=d; } while(cur!=st);
//   }
// }

// Analytic reference z[n] = w[n] * exp(j*phi[n]), built with the same phase law as spkGenerateChirp().
// Put this in the mic section, above micBegin().
static void buildChirpReference() {
  const double fs        = (double)SPK_CHIRP_SAMPLE_RATE;
  const double bandwidth = (double)(SPK_CHIRP_F_END - SPK_CHIRP_F_START);
  const double slotWidth = bandwidth / (double)SPK_CHIRP_NUM_SLOTS;
  const double f0        = (double)SPK_CHIRP_F_START + (double)SPK_CHIRP_ID * slotWidth;
  const double k         = bandwidth / ((double)CHIRP_SAMPLES / fs);   // sweep rate in Hz/s
  double phase = 0.0;
  for (uint32_t n = 0; n < CHIRP_SAMPLES; ++n) {
    double freq = f0 + k * ((double)n / fs);
    if (freq > (double)SPK_CHIRP_F_END) freq -= bandwidth;
    phase += 2.0 * M_PI * freq / fs;
    if (phase > 2.0 * M_PI) phase -= 2.0 * M_PI;
    const double w = 0.5 * (1.0 - cos(2.0 * M_PI * (double)n / (double)(CHIRP_SAMPLES - 1)));
    real_ref[n] = (float)(w * cos(phase));
    imag_ref[n] = (float)(w * sin(phase));
  }
}

static_assert(CHIRP_SAMPLES == SPK_CHIRP_SAMPLES, "mic reference and speaker chirp must have the same length");

static void micBegin() {
  if (!SD.begin(BUILTIN_SDCARD)) { Serial.println("[mic] SD.begin failed; chirp detection disabled"); return; }
  buildTwiddles();
  memset(leftRingBuf,0,sizeof(leftRingBuf)); memset(rightRingBuf,0,sizeof(rightRingBuf));
  leftRingSum = 0.0; leftRingSumSq = 0.0;
  // int nr=loadFloatFile(FILE_REAL_REF,real_ref,CHIRP_SAMPLES);
  // int ni=loadFloatFile(FILE_IMAG_REF,imag_ref,CHIRP_SAMPLES);
  buildChirpReference();
  refEnergy=0.0f; refSumReal=0.0; refSumImag=0.0;
  for(uint32_t i=0;i<CHIRP_SAMPLES;i++) {
    refEnergy  += real_ref[i]*real_ref[i];
    refSumReal += (double)real_ref[i];
    refSumImag += (double)imag_ref[i];
  }
  micDspReady = (refEnergy > DSP_EPS);
  Serial.printf("[mic] reference generated: energy=%.6f sumRe=%.4f sumIm=%.4f; DSP %s\n",
                refEnergy, refSumReal, refSumImag, micDspReady ? "ready" : "disabled");
}

static int16_t* pendL = nullptr;       // block currently being consumed
static int16_t* pendR = nullptr;
static uint32_t pendOff = 0;           // next unread sample in that block

static void micDrainQueues() {
  // Why readBuffer() is needed
  // available() just computes head - tail, the count of blocks waiting. It doesn’t free anything.
  // readBuffer() advances tail (the thing that makes available() drop) and stores that block in userblock.
  // freeBuffer() only releases userblock, and returns immediately if userblock == NULL. It never touches tail.
 
  // Correct way to flush a Teensy audio record queue
  // while (chirpQueueL.available() > 0) {
  //     chirpQueueL.readBuffer(); // Consume the data pointer
  //     chirpQueueL.freeBuffer(); // Release the block back to the audio memory pool
  // }
  // while (chirpQueueR.available() > 0) {
  //     chirpQueueR.readBuffer();
  //     chirpQueueR.freeBuffer();
  // }

  // Simplest fix
  // AudioRecordQueue has a clear() method for this. It releases userblock and 
  // every queued block and moves tail up to head. You already use it in afskStart() 
  // and afskStop(). Replace those loops with it:
  chirpQueueL.clear();
  chirpQueueR.clear();
  pendL = pendR = nullptr; pendOff = 0;      // clear() already released them; don't free again
}

static void micFlush() {
  micStop();
  searchHead=0; samplesInRing=0; samplesSinceSearch=0;
  leftRingSum=0.0; leftRingSumSq=0.0;
  lastRoughCorrelation=0; lastBeatHz=0;
  memset(leftRingBuf,0,sizeof(leftRingBuf));
  memset(rightRingBuf,0,sizeof(rightRingBuf));
  memset(g_capL,0,sizeof(g_capL)); memset(g_capR,0,sizeof(g_capR));
  if(micDspReady) { chirpQueueL.begin(); chirpQueueR.begin(); micQueueRunning=true; }
}



static void micDropPending() {
  if (pendL) { chirpQueueL.freeBuffer(); chirpQueueR.freeBuffer(); }
  pendL = pendR = nullptr; pendOff = 0;
}

// Copy exactly 64 samples (half a block) into the ring. Returns false if no data.
static bool micGetStep() {
  if (!micQueueRunning) return false;
  if (!pendL) {
    if (!(chirpQueueL.available() && chirpQueueR.available())) return false;
    pendL = chirpQueueL.readBuffer();
    pendR = chirpQueueR.readBuffer();
    pendOff = 0;
  }
  for (uint32_t i = pendOff; i < pendOff + 64; i++) {
    float lf = (float)pendL[i] / 32768.0f, rf = (float)pendR[i] / 32768.0f;
    const float old = leftRingBuf[searchHead];
    leftRingSum   += (double)lf - (double)old;
    leftRingSumSq += (double)lf*(double)lf - (double)old*(double)old;
    leftRingBuf[searchHead]  = lf;
    rightRingBuf[searchHead] = rf;
    searchHead = (searchHead + 1) % CHIRP_SAMPLES;
    if (samplesInRing < CHIRP_SAMPLES) samplesInRing++;
    samplesSinceSearch++;
  }
  pendOff += 64;
  if (pendOff >= AUDIO_BLOCK_SAMPLES) micDropPending();   // block fully consumed
  return true;
}

static float roughCorrelation() {
  if(samplesInRing<CHIRP_SAMPLES || refEnergy<=DSP_EPS) return 0.0f;

  const double N    = (double)CHIRP_SAMPLES;
  const double mean = leftRingSum / N;
  double energy     = leftRingSumSq - N*mean*mean;   // sum((x-mean)^2)
  if(energy <= 1.0e-9) return 0.0f;                  // silence / cancellation floor

  // Ring is oldest-first starting at searchHead. Reference index n pairs with
  // ring index (searchHead+n) % N, so split into two contiguous segments:
  //   seg1: ring[searchHead .. N-1]  <-> ref[0 .. n1-1]
  //   seg2: ring[0 .. searchHead-1]  <-> ref[n1 .. N-1]
  const uint32_t n1 = CHIRP_SAMPLES - searchHead;
  float re1=0.0f, im1=0.0f, re2=0.0f, im2=0.0f;

  arm_dot_prod_f32(&leftRingBuf[searchHead], &real_ref[0], n1, &re1);
  arm_dot_prod_f32(&leftRingBuf[searchHead], &imag_ref[0], n1, &im1);
  if(searchHead > 0) {
    arm_dot_prod_f32(&leftRingBuf[0], &real_ref[n1], searchHead, &re2);
    arm_dot_prod_f32(&leftRingBuf[0], &imag_ref[n1], searchHead, &im2);
  }
  feedWatchdog();

  // sum((x-mean)*ref) = sum(x*ref) - mean*sum(ref)
  const double accReal = (double)re1 + (double)re2 - mean*refSumReal;
  const double accImag = (double)im1 + (double)im2 - mean*refSumImag;

  const double mag = sqrt(accReal*accReal + accImag*accImag);
  return (float)(mag / (sqrt(energy*(double)refEnergy) + (double)DSP_EPS));
}
// Capture the final 4096 samples in chronological order before FFT overwrites rings.
static void captureTdoaWindow() {
  uint32_t first=(searchHead+CHIRP_SAMPLES-CAP_LEN)%CHIRP_SAMPLES;
  for(uint32_t i=0;i<CAP_LEN;i++){uint32_t at=(first+i)%CHIRP_SAMPLES;g_capL[i]=leftRingBuf[at];g_capR[i]=rightRingBuf[at];}
}
// Mix rx with the real/Hilbert reference, perform the 32768-point FFT, and
// require a dominant low-frequency beat peak before accepting the chirp.
// static bool mixFFT() {
//   float mean=(float)(leftRingSum/(double)CHIRP_SAMPLES);
//   for(uint32_t n=0;n<CHIRP_SAMPLES;n++) {
//     uint32_t at=(searchHead+n)%CHIRP_SAMPLES; float rx=leftRingBuf[at]-mean;
//     rightRingBuf[n]=rx; if((n&4095u)==0) feedWatchdog();
//   }
//   for(uint32_t n=0;n<CHIRP_SAMPLES;n++){float rx=rightRingBuf[n];leftRingBuf[n]=rx*real_ref[n];rightRingBuf[n]=-rx*imag_ref[n];}
//   fft32768(leftRingBuf,rightRingBuf);
//   uint32_t maxBin=(uint32_t)(PEAK_SEARCH_MAX_HZ*CHIRP_SAMPLES/MIC_FS);
//   float best=0.0f, second=0.0f; int32_t bestK=0;
//   for(int32_t k=-(int32_t)maxBin;k<=(int32_t)maxBin;k++) {
//     uint32_t bin=(uint32_t)((k+(int32_t)CHIRP_SAMPLES)%(int32_t)CHIRP_SAMPLES);
//     float v=sqrtf(leftRingBuf[bin]*leftRingBuf[bin]+rightRingBuf[bin]*rightRingBuf[bin]);
//     if(v>best){best=v;bestK=k;}
//   }
//   // Exclude the peak and its two adjacent bins from the competitor search;
//   // otherwise spectral leakage from the same peak makes the ratio meaningless.
//   for(int32_t k=-(int32_t)maxBin;k<=(int32_t)maxBin;k++) {
//     if(abs(k-bestK)<=2) continue;
//     uint32_t bin=(uint32_t)((k+(int32_t)CHIRP_SAMPLES)%(int32_t)CHIRP_SAMPLES);
//     float v=sqrtf(leftRingBuf[bin]*leftRingBuf[bin]+rightRingBuf[bin]*rightRingBuf[bin]);
//     if(v>second) second=v;
//   }
//   lastBeatHz=(float)bestK*MIC_FS/(float)CHIRP_SAMPLES;
//   float ratio=best/(second+DSP_EPS);
//   Serial.printf("[mic] mixFFT: rough=%.4f beat=%.3f Hz peak/runner-up=%.2f\n",lastRoughCorrelation,lastBeatHz,ratio);
//   return isfinite(best) && best>DSP_EPS && ratio>=DETECT_RATIO_THRESHOLD;
// }

#define CHIRP_DIAG 1


static constexpr int32_t DIAG_MAX_LAG = 512;
static double sumRing(const float* ring) {
  double s = 0;
  for (uint32_t i = 0; i < CHIRP_SAMPLES; i++) s += ring[i];
  return s;
}
 
static constexpr int32_t PROF_LAGS = 512;
static float profL[PROF_LAGS + 1], profR[PROF_LAGS + 1];

static void fineProfile(const float* ring, double ringSum, float* out) {   // out[lag], lag = 0..512
  const float rxMean = (float)(ringSum / (double)CHIRP_SAMPLES);
  for (int32_t lag = 0; lag <= PROF_LAGS; lag++) {
    float ii = 0, qq = 0, ee = 0;
    for (int32_t n = lag; n < (int32_t)CHIRP_SAMPLES; n++) {
      float rx = ring[(searchHead + (uint32_t)(n - lag)) % CHIRP_SAMPLES] - rxMean;
      ii += real_ref[n] * rx; qq += imag_ref[n] * rx; ee += rx * rx;
    }
    out[lag] = sqrtf(ii*ii + qq*qq) / (sqrtf(ee * refEnergy) + DSP_EPS);
    if ((lag & 15) == 0) feedWatchdog();
  }
}

static float flankMidLag(const float* mag, int32_t n, int32_t iMax, float lag0) {
  float peak = mag[iMax], sum = 0; int cnt = 0;
  for (float f = 0.97f; f >= 0.749f; f -= 0.05f) {
    float lvl = f * peak;
    int32_t a = iMax, b = iMax;
    while (a > 0     && mag[a] > lvl) a--;
    while (b < n - 1 && mag[b] > lvl) b++;
    if (a == 0 || b == n - 1) continue;               // flank left the search window
    float la = a + (lvl - mag[a]) / (mag[a+1] - mag[a]);    // linear interpolation
    float lb = b - (lvl - mag[b]) / (mag[b-1] - mag[b]);
    sum += 0.5f * (la + lb); cnt++;
  }
  return lag0 + (cnt ? sum / cnt : (float)iMax);
}

static float peakLagFromProfile(const float* mag, int32_t n, float lag0) {
  int32_t iMax = 0;
  for (int32_t i = 1; i < n; i++) if (mag[i] > mag[iMax]) iMax = i;   // coarse peak
  return flankMidLag(mag, n, iMax, lag0);                              // refined lag, in samples
}


static constexpr uint8_t ROUGH_FOLLOW_HOPS = 5;      // hops after the first crossing
static constexpr float   ROUGH_PEAK_ACCEPT = 0.20f;  // peak within the window must reach this

static bool    roughArmed  = false;
static uint8_t roughCount  = 0;      // follow-up hops done
static float   roughMax    = 0.0f;
static uint8_t roughMaxIdx = 0;      // 0 = the first crossing, 1..5 = follow-up hops
static uint8_t g_listenChirpTag = 0;

static bool dechirp(Context* ctx) {
  if(!micDspReady || samplesInRing<CHIRP_SAMPLES || samplesSinceSearch<SEARCH_STEP_N) return false;
  samplesSinceSearch=0;
  
  //uint32_t start = ARM_DWT_CYCCNT;
  lastRoughCorrelation=roughCorrelation();
  //uint32_t cycles = ARM_DWT_CYCCNT - start;
  // Serial.printf("roughCorrelation %.4f took %u cycles (870K cycles budget for hop-64 correlation)\n",lastRoughCorrelation, cycles);

  if(!roughArmed) {
    if(lastRoughCorrelation < ROUGH_SEARCH_THRESHOLD) return false;
    roughArmed  = true;                    // first crossing
    const uint32_t firstCrossUs = micros();
    if (g_listenChirpTag == CHIRP_TAG_RESCUE) ctx->aFirstCrossDetectPingUs = firstCrossUs;
    else if (g_listenChirpTag == CHIRP_TAG_REPLY) ctx->bFirstCrossDetectPongUs = firstCrossUs;
    roughCount  = 0;
    roughMax    = lastRoughCorrelation;
    roughMaxIdx = 0;
    Serial.printf("[mic] dechirp: armed, corr=%.4f\n", roughMax);
    return false;
  }

  // follow-up hop
  roughCount++;
  if(lastRoughCorrelation > roughMax) { roughMax = lastRoughCorrelation; roughMaxIdx = roughCount; }
  //Serial.printf("[mic] dechirp: follow %u/%u corr=%.4f\n", roughCount, ROUGH_FOLLOW_HOPS, lastRoughCorrelation);
  if(roughCount < ROUGH_FOLLOW_HOPS) return false;

  // window complete: decide
  roughArmed = false;
  const bool peaked = (roughMaxIdx < ROUGH_FOLLOW_HOPS);   // maximum was not the last hop, so it has fallen
  Serial.printf("[mic] dechirp: peak=%.4f at hop %u (%u hops ago), peaked=%d\n",
                roughMax, roughMaxIdx, ROUGH_FOLLOW_HOPS - roughMaxIdx, peaked);
  if(roughMax < ROUGH_PEAK_ACCEPT || !peaked) return false;



#if CHIRP_DIAG
  // static float lc[2*DIAG_MAX_LAG + 1];
  // static float rc[2*DIAG_MAX_LAG + 1];
  // diagFineProfile(leftRingBuf,  leftRingSum,           lc,  "L");
  // diagFineProfile(rightRingBuf, sumRing(rightRingBuf), rc,  "R");

  // for(int32_t i=DIAG_MAX_LAG; i<=2*DIAG_MAX_LAG; i++)
  //   Serial.printf("  %ld, %.3f, %.3f\n", (long)(i-DIAG_MAX_LAG), lc[i], rc[i]);

fineProfile(leftRingBuf,  leftRingSum,           profL);
fineProfile(rightRingBuf, sumRing(rightRingBuf), profR);   // sumRing() from before
float lagL = peakLagFromProfile(profL, PROF_LAGS + 1, 0.0f);
float lagR = peakLagFromProfile(profR, PROF_LAGS + 1, 0.0f);
float dtSamples = lagL - lagR;                  // positive: left leads
float dt = dtSamples / MIC_FS;
float dd = cfg::SPEED_OF_SOUND_MPS * dt;
float arcsin = dd / cfg::MIC_SPACING_M;
arcsin = arcsin < -1.0 ? -1.0 : arcsin;
arcsin = arcsin > 1.0 ? 1.0 : arcsin;
float angleRad = asin(arcsin); 
float angleDeg = angleRad * (180.0 / PI);

for(int32_t i=0; i<=PROF_LAGS; i++) Serial.printf("  %d, %.3f, %.3f\n", i, profL[i], profR[i]);

Serial.printf("  lagL=%.3f, lagR=%.3f, dt=%.6f,  dd=%.3f, arcsin=%.3f, angleRad=%.3f, angleDeg=%.3f\n", 
                lagL, lagR, dt, dd, arcsin, angleRad, angleDeg);

ctx->bearing = angleDeg; // negate to turn toward the sound

#endif


  // Keep both channels aligned for TDOA before mixFFT destroys the ring buffers.
  captureTdoaWindow();
  //if(!fineCorrelation()) return false;

  bool fftValid = true ; // no need to run mixFFT();

  //Serial.printf("[mic] dechirp: 1\n");
  // Restart from a clean buffer after a candidate, regardless of FFT decision.
  if(micQueueRunning) { chirpQueueL.end(); chirpQueueR.end(); micQueueRunning=false; }
  micDrainQueues();
  //Serial.printf("[mic] dechirp: 3\n");
  searchHead=0; samplesInRing=0; samplesSinceSearch=0; leftRingSum=0.0;  leftRingSumSq=0.0;
  memset(leftRingBuf,0,sizeof(leftRingBuf)); memset(rightRingBuf,0,sizeof(rightRingBuf));
  chirpQueueL.begin(); chirpQueueR.begin(); micQueueRunning=true;
  Serial.printf("[mic] dechirp: end fftValid=%d\n", fftValid);
  return fftValid;
}

// static bool micTdoaSeconds(float& dt) {
//   // Search stereo cross-correlation within +/-100 samples (2.27 ms).
//   double best=-1.0; int bestLag=0;
//   for(int lag=-(int)FINE_XCORR_MAX_LAG;lag<=(int)FINE_XCORR_MAX_LAG;lag++) {
//     double acc=0.0,el=0.0,er=0.0;
//     for(int i=FINE_XCORR_MAX_LAG;i<(int)CAP_LEN-FINE_XCORR_MAX_LAG;i++) {
//       int j=i+lag; float l=g_capL[i],r=g_capR[j]; acc+=(double)l*r; el+=(double)l*l; er+=(double)r*r;
//     }
//     double score=fabs(acc)/(sqrt(el*er)+DSP_EPS);
//     if(score>best){best=score;bestLag=lag;}
//   }
//   // Positive dt means left channel leads right: a positive lag means right is
//   // best aligned by shifting its index later, so left arrived first.
//   dt=(float)bestLag/MIC_FS;
//   return isfinite(dt) && best>0.05;
// }

static void micStop() { 
  if (micQueueRunning) { chirpQueueL.end(); chirpQueueR.end(); micQueueRunning=false; } 
  micDrainQueues(); 
}

static volatile bool g_abortReq = false;
static char    g_rxFifo[32];
static uint8_t g_rxHead = 0, g_rxTail = 0;

static void fifoPush(char c) {
  uint8_t n = (g_rxHead + 1) % sizeof(g_rxFifo);
  if (n != g_rxTail) { g_rxFifo[g_rxHead] = c; g_rxHead = n; }   // drop if full
}
static bool fifoPop(char& c) {
  if (g_rxHead == g_rxTail) return false;
  c = g_rxFifo[g_rxTail]; g_rxTail = (g_rxTail + 1) % sizeof(g_rxFifo);
  return true;
}

// Call from every long blocking loop. Returns true once an abort key has been seen.
static bool pollAbort() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == 'x' || c == 'X' || c == '!') g_abortReq = true;
    fifoPush(c);                       // loop() still processes every character, including x
  }
  return g_abortReq;
}

static void checkRefMatchesTx() {
  if (!spkChirpGenerated) spkGenerateChirp();
  double dr = 0, di = 0, e1 = 0, er = 0, ei = 0;
  for (uint32_t n = 0; n < CHIRP_SAMPLES; n++) {
    double a = spkChirpBuffer[n] / 32768.0, r = real_ref[n], q = imag_ref[n];
    dr += a*r; di += a*q; e1 += a*a; er += r*r; ei += q*q;
  }
  double cr = dr / sqrt(e1*er + 1e-30), ci = di / sqrt(e1*ei + 1e-30);
  Serial.printf("[mic] corr(TX,real)=%.4f corr(TX,imag)=%.4f  analytic match=%.4f  phase offset=%.1f deg\n",
                cr, ci, sqrt(cr*cr + ci*ci), atan2(ci, cr) * 57.29578);
}

class Mic : public Subsystem {
public:
  enum Stage : uint8_t { WAITING, ROUGH, FFT, FINE };   // diagnostics only
  Stage stage() const { return stage_; }

  void begin() { micBegin(); checkRefMatchesTx(); }

  void start(const Step& s, Context* ctx) override {
    ctx_ = ctx;
    param_ = s.param;
    deadlineMs_ = millis() + s.timeout_ms;
    stage_ = WAITING;
    switch (s.prim) {
      case Prim::LISTEN_CHIRP:
        st_ = LISTEN_CHIRP;
        g_listenChirpTag = (uint8_t)s.param;
        if (g_listenChirpTag == CHIRP_TAG_RESCUE) ctx_->aFirstCrossDetectPingUs = 0;
        if (g_listenChirpTag == CHIRP_TAG_REPLY) ctx_->bFirstCrossDetectPongUs = 0;
        break;
      case Prim::COMPUTE_TDOA: st_ = COMPUTE_TDOA; break;
      case Prim::LISTEN_AFSK:  st_ = LISTEN_AFSK;  break;
      default:                 st_ = IDLE;         break;
    }
  }

  // Runs the whole primitive; returns when done, failed, or the deadline passes.
  Result update() override {
    switch (st_) {
      case LISTEN_CHIRP: return listenChirp();
      case LISTEN_AFSK:  return listenAfsk();
      default:           return Result::FAIL;
    }
  }

  // Note: a blocking update() cannot be interrupted from outside. Abort only
  // resets state (and makes sure the AFSK queue is not left running).
  void abort() override      { afskStop(); micStop(); st_ = IDLE; }
  bool isIdle() const override { return st_ == IDLE; }
  void forceIdle() override  { afskStop(); micStop(); st_ = IDLE; }

private:
  bool deadlinePassed() const { return (int32_t)(millis() - deadlineMs_) >= 0; }

  Result listenChirp() {
    roughArmed = false; roughCount = 0; roughMax = 0.0f; roughMaxIdx = 0;
    micFlush();
  
    while (!deadlinePassed()) {
      feedWatchdog();
      if (pollAbort()) { micStop(); return Result::ABORTED; }
      stage_ = WAITING;
      if (!micGetStep()) continue;
      stage_ = ROUGH;  // Diagnostics: dechirp pipeline active
      if (!dechirp(ctx_)) continue;
      micStop();
      Serial.printf("[mic] listenChirp: end\n");
      return Result::SUCCESS;  // Capture buffers now hold the chirp
    }
    micStop();
    return Result::TIMEOUT;
  }

  Result listenAfsk() {
    afskStart();                     // flush stale audio, start queue, fresh decoder
    Result r = Result::TIMEOUT;
    while (!deadlinePassed()) {
      feedWatchdog();
      if (pollAbort()) { afskStop(); return Result::ABORTED; }
      uint8_t cmd;
      if (afskDecodeFrame(cmd)) {
        Serial.printf("Received command ID: %u\n", cmd);
        ctx_->rxCmd = cmd;
        r = Result::SUCCESS;
        break;
      }
    }
    afskStop();                      // stop collecting audio nobody reads
    return r;
  }

  enum St : uint8_t { IDLE, LISTEN_CHIRP, COMPUTE_TDOA, LISTEN_AFSK } st_ = IDLE;
  Stage    stage_ = WAITING;
  Context* ctx_ = nullptr;
  float    param_ = 0;
  uint32_t deadlineMs_ = 0;
};

// ============================================================================
// GYRO DRIVER  (MPU6050, Z axis only)
// Teensy 4.x default I2C = Wire on pin 18 (SDA) / 19 (SCL). Pins 16/17 are Wire1,
// so don't wire the gyro there (they're your IN3/IN4).
// ============================================================================
static Adafruit_MPU6050 g_mpu;
static bool g_mpuPresent = false;

static bool gyroHwInit() {
  Wire.begin();
  Wire.setClock(400000);
  if (!g_mpu.begin(cfg::MPU_ADDR, &Wire)) {
    Serial.println("[gyro] MPU6050 not detected");
    return false;
  }
  g_mpu.setAccelerometerRange(MPU6050_RANGE_8_G);   // unused, same as your test
  g_mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  g_mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  Serial.println("[gyro] MPU6050 connected");
  return true;
}

// Returns true + deg/s (CCW positive) on success. Reads only GYRO_ZOUT (0x47/0x48).
static bool readGyroZ_dps(float& dps) {
  if (!g_mpuPresent) return false;
  Wire.beginTransmission(cfg::MPU_ADDR);
  Wire.write((uint8_t)0x47);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)cfg::MPU_ADDR, (uint8_t)2) != 2) return false;
  uint8_t hi = Wire.read();                 // separate statements: evaluation order matters
  uint8_t lo = Wire.read();
  int16_t raw = (int16_t)(((uint16_t)hi << 8) | lo);
  dps = cfg::GYRO_SIGN * (float)raw / cfg::GYRO_LSB_PER_DPS;
  return true;
}

// ============================================================================
// CHASSIS subsystem   (TURN, DRIVE)
// Yaw convention: degrees, CCW (left) positive, wrapped to (-180, 180].
// Non-blocking: update() is called every loop pass and does one control step.
// ============================================================================
class Chassis : public Subsystem {
public:
  void begin() {
    pinMode(cfg::ENA, OUTPUT); pinMode(cfg::IN1, OUTPUT); pinMode(cfg::IN2, OUTPUT);
    pinMode(cfg::ENB, OUTPUT); pinMode(cfg::IN3, OUTPUT); pinMode(cfg::IN4, OUTPUT);
    analogWriteFrequency(cfg::ENA, 20000);
    analogWriteFrequency(cfg::ENB, 20000);
    setMotors(0, 0);

    g_mpuPresent = gyroHwInit();

    // Gyro bias calibration: robot must be still for ~0.5 s at boot.
    double sum = 0, sumSq = 0; int n = 0; float v;
    if (g_mpuPresent) {
      for (int i = 0; i < 500; i++) {
        if (readGyroZ_dps(v)) { sum += v; sumSq += (double)v * v; n++; }
        delay(1);
      }
    }
    gyroOk_ = (n > 400);
    bias_   = gyroOk_ ? (float)(sum / n) : 0.0f;
    if (gyroOk_) {
      float var = (float)(sumSq / n - (sum / n) * (sum / n));
      float sd  = sqrtf(var > 0 ? var : 0);
      Serial.printf("[gyro] bias=%.3f dps, noise sd=%.3f dps (%d samples)\n", bias_, sd, n);
      if (sd > 1.0f) Serial.println("[gyro] WARNING: robot moved during calibration; reboot while still");
    } else {
      Serial.println("[gyro] calibration failed -> using timer fallback for turns");
    }
    yaw_        = 0;
    rate_       = 0;
    lastUs_     = micros();
    lastGoodMs_ = millis();
  }

  // Called every loop pass (rate-limited inside). A sensor, not an "active" subsystem.
  void tickHeading() {
    if (!g_mpuPresent) return;
    uint32_t nowUs = micros();
    uint32_t dtUs  = nowUs - lastUs_;
    if (dtUs < cfg::GYRO_PERIOD_US) return;
    lastUs_ = nowUs;

    float raw;
    if (!readGyroZ_dps(raw)) {
      if (++badReads_ > 50) gyroOk_ = false;       // sustained failure -> timer fallback
      return;
    }
    badReads_ = 0; gyroOk_ = true;
    lastGoodMs_ = millis();

    if (zeroing_) {                                 // pre-turn bias measurement: collect raw samples only
      zeroSum_ += raw; zeroSumSq_ += (double)raw * raw; zeroN_++;
      rate_ = 0;
      return;
    }

    // Long gap (e.g. mic DSP / blocking TX ran): we still refreshed the reading above,
    // but dt is meaningless, so don't integrate it.
    if (dtUs > cfg::GYRO_MAX_DT_US) return;

    if (mode_ == STOPPED && fabsf(raw - bias_) < 1.0f)   // slow bias tracking while still
      bias_ += 0.001f * (raw - bias_);

    rate_ = raw - bias_;
    if (mode_ == STOPPED && fabsf(rate_) < cfg::GYRO_STILL_DEADBAND_DPS) {
      rate_ = 0;                                    // don't let noise walk the yaw while parked
      return;
    }
    yaw_ = wrap180(yaw_ + rate_ * (dtUs * 1e-6f));
  }

  float yawDeg()   const { return yaw_; }
  float rateDps()  const { return rate_; }
  bool  gyroGood() const { return gyroOk_; }

  void start(const Step& s, Context*) override {
    navDisplay(s.prim == Prim::TURN ? "TURN" : "DRIVE", "Moving / checking", 0,0,0);
    uint32_t now = millis();
    holding_ = false;
    if (s.prim == Prim::TURN) {
      float deg = wrap180(s.param);                // + = left, - = right
      useGyro_ = gyroOk_;
      if (useGyro_) {
        targetYaw_ = wrap180(yaw_ + deg);
      } else {                                     // timer fallback
        pendingDeg_  = deg;
        openLoopDir_ = (deg >= 0) ? 1 : -1;
        endMs_ = now + (uint32_t)(fabsf(deg) / cfg::OPENLOOP_TURN_DPS * 1000.0f);
      }
      mode_ = TURNING;
      lastDbgMs_ = 0;
      zeroing_ = useGyro_;                         // gyro turns begin with a short still period
      zeroEndMs_ = now + cfg::TURN_ZERO_MS;
      zeroSum_ = 0; zeroSumSq_ = 0; zeroN_ = 0;
      Serial.printf("[chassis] TURN start deg=%.1f useGyro=%d gyroOk=%d yaw=%.1f target=%.1f\n",
                    deg, (int)useGyro_, (int)gyroOk_, yaw_, targetYaw_);
    } else {                                       // DRIVE, param = feet
      holdYaw_ = yaw_;
      endMs_   = now + (uint32_t)(s.param / cfg::DRIVE_FT_PER_S * 1000.0f);
      mode_    = DRIVING;
    }
  }

  Result update() override {
    uint32_t now = millis();
    if (mode_ == NAV_BLOCKED) {
      if (now - blockedAt_ < cfg::OBSTACLE_DEBUG_MS) return Result::RUNNING;
      mode_ = STOPPED; return Result::BLOCKED;
    }
    if ((mode_ == TURNING || mode_ == DRIVING) && checkMotionObstacle()) return Result::RUNNING;
    now = millis();
    switch (mode_) {
      case TURNING: return updateTurn(now);
      case DRIVING: return updateDrive(now);

      default:      return Result::SUCCESS;
    }
  }

  void abort() override {
    if (mode_ != STOPPED)
      Serial.printf("[chassis] abort (timeout/fail) while %s: yaw=%.1f tgt=%.1f err=%.1f rate=%.1f gyroOk=%d useGyro=%d\n",
                    mode_ == TURNING ? "TURNING" : "DRIVING", yaw_, targetYaw_,
                    wrap180(targetYaw_ - yaw_), rate_, (int)gyroOk_, (int)useGyro_);
    forceIdle();
  }
  bool isIdle() const override { return mode_ == STOPPED; }
  void forceIdle() override    { setMotors(0, 0); mode_ = STOPPED; zeroing_ = false; }

private:
  enum Mode : uint8_t { STOPPED, TURNING, DRIVING, NAV_BLOCKED };

public:
  bool debugHolding() const { return mode_ == NAV_BLOCKED; }
private:
  uint32_t blockedAt_ = 0;
  bool checkMotionObstacle() {
    uint16_t f,l,r; readObstacleDistances(f,l,r);
    bool bf = !g_frontToFOk || f <= cfg::OBSTACLE_STOP_MM;
    bool bl = !g_leftToFOk || l <= cfg::OBSTACLE_STOP_MM;
    bool br = !g_rightToFOk || r <= cfg::OBSTACLE_STOP_MM;
    // Drive checks front; turn checks front and the side toward which it rotates.
    bool leftTurn = useGyro_ ? wrap180(targetYaw_ - yaw_) > 0 : openLoopDir_ > 0;
    if (mode_ == DRIVING) { bl = false; br = false; }
    else if (leftTurn) br = false; else bl = false;
    if (!(bf || bl || br)) return false;
    setMotors(0,0); zeroing_ = false;
    const char* action = mode_ == TURNING ? "TURN BLOCKED" : "DRIVE BLOCKED";
    char reason[24]; snprintf(reason,sizeof(reason),"%s%s%s",bf?"FRONT ":"",bl?"LEFT ":"",br?"RIGHT":"");
    Serial.printf("[blocked] %s %s F=%u L=%u R=%u limit=%u\n",action,reason,f,l,r,cfg::OBSTACLE_STOP_MM);
    navDisplay(action,reason,f,l,r);
    blockedAt_ = millis(); mode_ = NAV_BLOCKED; return true;
  }
  Result updateTurn(uint32_t now) {
    if (!useGyro_) {                               // open-loop timed turn, dead-reckon heading
      if ((int32_t)(now - endMs_) >= 0) {
        setMotors(0, 0);
        yaw_ = wrap180(yaw_ + pendingDeg_);
        mode_ = STOPPED;
        return Result::SUCCESS;
      }
      int p = cfg::OPENLOOP_TURN_PWM * openLoopDir_;
      setMotors(-p, +p);
      return Result::RUNNING;
    }

    // Gyro went stale mid-turn: stop rather than spin blind.
    if ((now - lastGoodMs_) > cfg::GYRO_STALE_MS) {
      setMotors(0, 0);
      mode_ = STOPPED;
      Serial.println("[chassis] gyro stale during turn -> FAIL");
      return Result::FAIL;
    }

    if (zeroing_) {                                // motors off, measure the true gyro offset
      setMotors(0, 0);
      if ((int32_t)(now - zeroEndMs_) < 0) return Result::RUNNING;
      zeroing_ = false;
      if (zeroN_ >= 20) {
        const float mean = (float)(zeroSum_ / zeroN_);
        const float var  = (float)(zeroSumSq_ / zeroN_ - (double)mean * mean);
        const float sd   = sqrtf(var > 0 ? var : 0);
        if (sd <= cfg::TURN_ZERO_MAX_SD_DPS) {
          Serial.printf("[chassis] gyro bias re-zeroed: old=%.2f new=%.2f dps (sd=%.2f, n=%u)\n",
                        bias_, mean, sd, (unsigned)zeroN_);
          bias_ = mean;
        } else {
          Serial.printf("[chassis] re-zero skipped: robot not still (sd=%.2f dps)\n", sd);
        }
      } else {
        Serial.printf("[chassis] re-zero skipped: only %u samples\n", (unsigned)zeroN_);
      }
      lastDbgMs_ = 0;
      return Result::RUNNING;
    }


    float err   = wrap180(targetYaw_ - yaw_);      // + = still need to turn left
    bool  inTol = fabsf(err) < cfg::TURN_TOL_DEG;
    bool  still = fabsf(rate_) < cfg::TURN_RATE_OK_DPS;

#if TURN_DEBUG
    if ((now - lastDbgMs_) >= 50) {
      lastDbgMs_ = now;
      Serial.printf("[turn] t=%lu yaw=%.1f tgt=%.1f err=%.1f rate=%.1f cmd=%.0f inTol=%d still=%d\n",
                    (unsigned long)now, yaw_, targetYaw_, err, rate_, lastCmd_, (int)inTol, (int)still);
    }
#endif

    if (inTol) {
      setMotors(0, 0);
      if (still) {
        if (!holding_) { holding_ = true; holdStartMs_ = now; }
        if ((now - holdStartMs_) >= cfg::TURN_HOLD_MS) {
          mode_ = STOPPED;
          return Result::SUCCESS;
        }
      } else {
        holding_ = false;
      }
      return Result::RUNNING;
    }

    holding_ = false;
    const float dir = (err > 0) ? 1.0f : -1.0f;
    float cmd = 0.0f;
    // Where would we end up if power were cut now? A sign flip means we would overshoot.
    const float remaining = err - cfg::TURN_COAST_S * rate_;
    if (remaining * err <= 0.0f) {
      cmd = 0.0f;                                  // coast to a stop
    } else if (fabsf(err) > cfg::TURN_CREEP_DEG) {
      cmd = dir * cfg::TURN_PWM_MAX;               // cruise
    } else {                                       // creep: short pulses at minimum moving PWM
      cmd = ((now % cfg::TURN_PULSE_PERIOD_MS) < cfg::TURN_PULSE_ON_MS) ? dir * cfg::TURN_PWM_MIN : 0.0f;
    }
    lastCmd_ = cmd;
    setMotors(-(int)cmd, +(int)cmd);               // err>0: left wheel back, right forward
    return Result::RUNNING;
  }

  Result updateDrive(uint32_t now) {
    if ((int32_t)(now - endMs_) >= 0) { setMotors(0, 0); mode_ = STOPPED; return Result::SUCCESS; }
    float corr = 0.0f;
    if (gyroOk_) {
      corr = cfg::HOLD_KP * wrap180(holdYaw_ - yaw_);       // + = veer left
      if (corr >  cfg::HOLD_CORR_MAX) corr =  cfg::HOLD_CORR_MAX;
      if (corr < -cfg::HOLD_CORR_MAX) corr = -cfg::HOLD_CORR_MAX;
    }
    setMotors((int)(cfg::DRIVE_PWM - corr), (int)(cfg::DRIVE_PWM + corr));
    return Result::RUNNING;
  }

  void setMotors(int left, int right) {
    // Example for separate Forward/Reverse pins instead of PWM/DIR
    auto drive = [](uint8_t pwmPin, uint8_t fwdPin, uint8_t revPin, int v) {
      if (v >  255) v =  255;
      if (v < -255) v = -255;
      analogWrite(pwmPin, abs(v));
      if (v >= 0) { // forward
        digitalWrite(fwdPin, LOW);
        digitalWrite(revPin, HIGH);
      } else { // reverse
        digitalWrite(fwdPin, HIGH);
        digitalWrite(revPin, LOW);
      }
    };
    // Map your actual pin constants here
    drive(cfg::ENA, cfg::IN1, cfg::IN2, left);
    drive(cfg::ENB, cfg::IN3, cfg::IN4, right);
  }

  Mode     mode_ = STOPPED;
  float    yaw_ = 0, bias_ = 0, rate_ = 0;
  uint32_t lastUs_ = 0, lastGoodMs_ = 0;
  uint8_t  badReads_ = 0;
  bool     gyroOk_ = false;
  bool     useGyro_ = false;
  float    targetYaw_ = 0, pendingDeg_ = 0, holdYaw_ = 0, avoidDegrees_ = 0;
  int8_t   openLoopDir_ = 1;
  bool     holding_ = false;
  uint32_t holdStartMs_ = 0;
  uint32_t lastDbgMs_ = 0;
  float    lastCmd_ = 0;
  bool     zeroing_ = false;
  uint32_t zeroEndMs_ = 0;
  double   zeroSum_ = 0, zeroSumSq_ = 0;
  uint16_t zeroN_ = 0;
  uint32_t endMs_ = 0;
};

// ============================================================================
// SUPERSTRUCTURE
//
// States:
//   IDLE              nothing running, free to accept a request
//   SUBSYSTEM_ACTIVE  one subsystem owns the floor (Speaker, Mic or Chassis)
//   INTERNAL_ACTIVE   superstructure-only step (WAIT, COMPUTE_BEARING)
//   SETTLING          quiet period after a release. A request for a DIFFERENT
//                     subsystem is refused until it ends; owner-less steps and
//                     the same subsystem are allowed.
//
//   IDLE --request--> SUBSYSTEM_ACTIVE | INTERNAL_ACTIVE --finish--> SETTLING | IDLE
//   SETTLING --timer expires--> IDLE
// ============================================================================
enum class SupState : uint8_t { IDLE, SUBSYSTEM_ACTIVE, INTERNAL_ACTIVE, SETTLING };

// Which subsystem does a primitive need? NONE = superstructure-only work.
static Owner ownerFor(Prim p) {
  switch (p) {
    case Prim::SEND_CHIRP:
    case Prim::SEND_AFSK:     
    case Prim::PLAY_WAVE:     return Owner::SPEAKER;
    case Prim::LISTEN_CHIRP:
    case Prim::COMPUTE_TDOA:
    case Prim::LISTEN_AFSK:   return Owner::MIC;
    case Prim::TURN:
    case Prim::DRIVE:

    default:                  return Owner::NONE;   // WAIT, COMPUTE_BEARING, EXEC_RECEIVED_CMD
  }
}

static uint32_t settleMsAfter(Owner o) {
  switch (o) {
    case Owner::CHASSIS: return cfg::SETTLE_CHASSIS_MS;
    case Owner::SPEAKER: return cfg::SETTLE_SPEAKER_MS;
    default:             return 0;
  }
}

// Map a decoded AFSK command to a concrete step. TODO: extend for your command set.
// Commands with no subsystem are done here and returned as WAIT(0).
static bool cmdToStep(uint8_t cmd, Step& out) {
  switch (cmd) {
    case CMD_TURN_LEFT:  out = { Prim::TURN,  90.0f, 3000, OnFail::ABORT, 0 }; return true;
    case CMD_TURN_RIGHT: out = { Prim::TURN, -90.0f, 3000, OnFail::ABORT, 0 }; return true;
    case CMD_TURN_180:   out = { Prim::TURN, 180.0f, 4000, OnFail::ABORT, 0 }; return true;
    case CMD_FORWARD:    out = { Prim::DRIVE,  1.0f, 4000, OnFail::ABORT, 0 }; return true;
    case CMD_SEND_ACK:   out = { Prim::SEND_AFSK, (float)CMD_ACK, 1500, OnFail::ABORT, 0 }; return true;
    case CMD_LED_ON:    digitalWrite(LED_1, HIGH);
                         out = { Prim::WAIT, 0, 0, OnFail::ABORT, 0 }; return true;
    case CMD_LED_OFF:    digitalWrite(LED_1, LOW);
                         out = { Prim::WAIT, 0, 0, OnFail::ABORT, 0 }; return true;
    case CMD_STOP_CHIRP: out = { Prim::WAIT, 0, 0, OnFail::ABORT, 0 }; return true;  // Robot B: ending its
                                                                                     // sequence stops chirping
    default: return false;
  }
}

struct PrimStats { uint32_t count = 0, maxUpdateUs = 0, maxTotalMs = 0; };

class Superstructure {
public:
  void begin() {
    sub_[idx(Owner::SPEAKER)] = &speaker_;
    sub_[idx(Owner::MIC)]     = &mic_;
    sub_[idx(Owner::CHASSIS)] = &chassis_;
    speaker_.begin(); mic_.begin(); chassis_.begin();
  }

  // Current gyro yaw (deg, CCW +) for debugging.
  float yawDeg() const { return chassis_.yawDeg(); }

  // ---------------------------------------------------------------------------
  // request(): the ONLY way to start work. false = "not now, ask again".
  // true = accepted; the outcome arrives through takeResult().
  // ---------------------------------------------------------------------------
  bool request(const Step& in, Context* ctx) {
    if (state_ == SupState::SUBSYSTEM_ACTIVE || state_ == SupState::INTERNAL_ACTIVE)
      return false;                                // one thing at a time, owner-less steps included

    Step s = in;
    if (!resolve(s, ctx)) {                        // e.g. unknown received command
      ctx_ = ctx; active_ = in; owner_ = Owner::NONE;
      startMs_ = millis(); state_ = SupState::INTERNAL_ACTIVE;
      finish(Result::FAIL);
      return true;                                 // accepted; result = FAIL
    }

    Owner need = ownerFor(s.prim);
    if (need != Owner::NONE) {
      if (settling() && need != lastOwner_) return false;   // quiet period for a different subsystem
      if (!allSubsystemsIdle()) return false;               // invariant check; should never fail
    }

    active_  = s;
    ctx_     = ctx;
    owner_   = need;
    startMs_ = millis();
    uint32_t grace = (s.prim == Prim::SEND_CHIRP) ? cfg::SEND_CHIRP_GRACE_MS : 0;
    deadlineMs_ = startMs_ + s.timeout_ms + grace;
    lastResult_ = Result::RUNNING;

    if (need == Owner::NONE) {
      state_ = SupState::INTERNAL_ACTIVE;
    } else {
      state_ = SupState::SUBSYSTEM_ACTIVE;
      sub_[idx(need)]->start(s, ctx);
    }
    return true;
  }

  // ---------------------------------------------------------------------------
  // update(): call every loop pass. A subsystem's update() may take a long time
  // (Mic DSP); the loops inside it enforce their own deadline and feed the watchdog.
  // ---------------------------------------------------------------------------
  void update() {
    chassis_.tickHeading();                        // heading integration always runs

    switch (state_) {
      case SupState::IDLE: return;
      case SupState::SETTLING:
        if (!settling()) { settleActive_ = false; state_ = SupState::IDLE; }
        return;
      default: break;                              // an active state: fall through to work
    }

    uint32_t now = millis();
    Result r = Result::RUNNING;

    switch (active_.prim) {
      case Prim::WAIT:                             // timeout_ms is the wait duration
        r = ((int32_t)(now - (startMs_ + active_.timeout_ms)) >= 0) ? 
          (active_.param == -1 ? Result::FAIL : Result::SUCCESS) 
          : Result::RUNNING;
        break;
      case Prim::LCD1_ON: digitalWrite(LED_1, HIGH);  r = Result::SUCCESS; break;
      case Prim::LCD1_OFF: digitalWrite(LED_1, LOW);  r = Result::SUCCESS; break;

      case Prim::COMPUTE_BEARING:                  // pure math, finishes immediately
        r = computeBearing(*ctx_) ? Result::SUCCESS : Result::FAIL;
        break;

      case Prim::COMPUTE_DISTANCE:
        r = computeDistance(*ctx_) ? Result::SUCCESS : Result::FAIL;
        break;

      case Prim::CHECK_DISTANCE: {                 // param = minimum distance (m). SUCCESS if farther.
        const bool far = ctx_->distanceValid && ctx_->distanceMeters > active_.param;
        Serial.printf("[check] distance=%.3f m (valid=%d) threshold=%.2f m -> %s\n",
                      ctx_->distanceMeters, (int)ctx_->distanceValid, active_.param,
                      far ? "far enough, continue" : "too close, skip");
        r = far ? Result::SUCCESS : Result::FAIL;
        break;
      }

      case Prim::DISPLAY_DISTANCE_SENSORS: {
        if (!g_oledOk) { r = Result::FAIL; break; }
        uint16_t f, l, rr;
        readObstacleDistances(f, l, rr);
        g_oled.clearDisplay();
        g_oled.setTextSize(1);
        g_oled.setTextColor(SH110X_WHITE);
        g_oled.setCursor(0, 0);
        g_oled.println("Distance sensors");
        const char* labels[] = {"Front: ", "Left:  ", "Right: "};
        const uint16_t values[] = {f, l, rr};
        const bool ready[] = {g_frontToFOk, g_leftToFOk, g_rightToFOk};
        for (int i = 0; i < 3; ++i) {
          g_oled.print(labels[i]);
          if (!ready[i]) g_oled.println("OFFLINE");
          else if (values[i] == 8190) g_oled.println("OUT OF RANGE");
          else if (values[i] == 0) g_oled.println("INVALID");
          else g_oled.printf("%u mm\\n", (unsigned)values[i]);
        }
        g_oled.display();
        r = Result::SUCCESS;
        break;
      }

      case Prim::CHECK_OBSTACLE: {
        uint16_t f, l, rr;
        readObstacleDistances(f, l, rr);
        Serial.printf("[obstacle] front=%u left=%u right=%u mm\n", f, l, rr);
        // A missing front sensor is treated as blocked (fail-safe).
        r = (g_frontToFOk && f > cfg::OBSTACLE_STOP_MM) ? Result::SUCCESS : Result::FAIL;
        break;
      }

      default: {                                   // subsystem-owned primitive
        uint32_t t0 = micros();
        r = sub_[idx(owner_)]->update();
        uint32_t us = micros() - t0;
        PrimStats& st = stats_[(int)active_.prim];
        if (us > st.maxUpdateUs) st.maxUpdateUs = us;      // worst-case single update() call

        if (r == Result::RUNNING && !(owner_ == Owner::CHASSIS && chassis_.debugHolding()) && (int32_t)(millis() - deadlineMs_) >= 0)
          r = Result::TIMEOUT;                     // backstop deadline for every primitive
        break;
      }
    }

    if (r == Result::SUCCESS && active_.prim == Prim::COMPUTE_TDOA) {
      // Mic stored theta1/theta2. Stamp the heading it was measured at.
      if ((int)active_.param == 1) ctx_->heading1 = chassis_.yawDeg();
      else                         ctx_->heading2 = chassis_.yawDeg();
    }

    if (r != Result::RUNNING) finish(r);
  }

  void emergencyStop() {
    chassis_.forceIdle();                          // motors off no matter what
    if (state_ == SupState::SUBSYSTEM_ACTIVE || state_ == SupState::INTERNAL_ACTIVE)
      finish(Result::ABORTED);
  }

  Result   takeResult() { Result r = lastResult_; lastResult_ = Result::RUNNING; return r; }  // one-shot
  SupState state() const { return state_; }

private:
  bool settling() const { return settleActive_ && (int32_t)(millis() - settleUntil_) < 0; }

  bool allSubsystemsIdle() const {
    for (int i = 1; i < (int)Owner::COUNT; i++)
      if (sub_[i] && !sub_[i]->isIdle()) return false;
    return true;
  }

  // The single release path: success, timeout, failure and e-stop all end here.
  void finish(Result r) {
    uint32_t now = millis();

    PrimStats& st = stats_[(int)active_.prim];     // timing stats
    uint32_t total = now - startMs_;
    st.count++;
    if (total > st.maxTotalMs) st.maxTotalMs = total;
#if LOG_STATS
    Serial.printf("[sup] %-17s %-8s total=%lums  max_total=%lums  max_update=%luus\n",
                  PRIM_NAME[(int)active_.prim], RESULT_NAME[(int)r],
                  (unsigned long)total, (unsigned long)st.maxTotalMs, (unsigned long)st.maxUpdateUs);
#endif

    if (owner_ != Owner::NONE) {
      Subsystem* sub = sub_[idx(owner_)];
      if (r != Result::SUCCESS) sub->abort();      // make hardware safe on any abnormal end
      sub->forceIdle();                            // never free the floor until truly idle
      uint32_t ms = settleMsAfter(owner_);
      settleActive_ = (ms > 0);
      if (ms) settleUntil_ = now + ms;
      lastOwner_ = owner_;
    }
    owner_      = Owner::NONE;
    lastResult_ = r;
    state_      = settling() ? SupState::SETTLING : SupState::IDLE;
  }

  // Turn "data" steps into concrete ones at the moment they run.
  bool resolve(Step& s, Context* ctx) {
    if (s.prim == Prim::EXEC_RECEIVED_CMD) {
      if (!cmdToStep(ctx->rxCmd, s)) return false;
    }
    if (s.prim == Prim::TURN && isnan(s.param))
      // s.param = wrap180(ctx->bearing - chassis_.yawDeg());   // relative turn to the world bearing
      s.param = wrap180(ctx->bearing);     // bearing is the relative turn needed from the current pose
    return true;
  }

  // B-side round-trip timing. The four timestamps are captured on B or A as
  // described in Context; A's processing interval is supplied as a calibration.
  bool computeDistance(Context& c) {
    c.distanceValid = false;
    if (!c.bRescueStartUs || !c.bFirstCrossDetectPongUs ||
        A_POSTPROCESS == 0) {
      Serial.println("[distance] missing timestamp or A_POSTPROCESS calibration");
      return false;
    }
    const uint32_t pingPongTimeUs = c.bFirstCrossDetectPongUs - c.bRescueStartUs; // wrap-safe unsigned delta
    const int64_t soundTavelTimeUs = (int64_t)pingPongTimeUs - (int64_t)A_POSTPROCESS - 2LL * (int64_t)CHIRP_DURATION_US;
    if (soundTavelTimeUs <= 0) {
      Serial.printf("[distance] invalid corrected round trip: elapsed=%lu us, A_post=%lu us, chirp=%lu us\n",
          (unsigned long)pingPongTimeUs, (unsigned long)A_POSTPROCESS,
          (unsigned long)CHIRP_DURATION_US);
      return false;
    }
    c.soundTravelTimeS = 0.5f * (float)soundTavelTimeUs * 1.0e-6f;
    c.distanceMeters = cfg::SPEED_OF_SOUND_MPS * c.soundTravelTimeS - cfg::DISTANCE_ADJUSTMENT; // adjust the final distance
    c.distanceValid = true;
    Serial.printf("[distance] pingPongTimeUs = %.3f ms; soundTavelTimeUs = %.3f ms;  A_POSTPROCESS=%.3f ms; chirp=%.3f ms; c.soundTravelTimeS=%.3f ms; distance=%.3f m\n",
        pingPongTimeUs / 1000.0f, soundTavelTimeUs / 1000.0f, A_POSTPROCESS / 1000.0f,
        CHIRP_DURATION_US / 1000.0f, c.soundTravelTimeS * 1000.0f, c.distanceMeters);
//[distance] elapsed=2535.375 ms A_post=1032.037 ms chirp=743.038 ms one_way=8.631 ms distance=2.960 m
    printContext(c);
    return true;
  }

  // Combine two TDOA angles taken at different headings to remove the front/back ambiguity.
  // theta = source angle from robot forward axis, CCW +, in [-90, 90]; mirror = 180 - theta.
  // Flip the sign of theta if your TDOA convention disagrees with the gyro's.
  bool computeBearing(Context& c) {
    float a[2] = { c.heading1 + c.theta1, c.heading1 + (180.0f - c.theta1) };
    float b[2] = { c.heading2 + c.theta2, c.heading2 + (180.0f - c.theta2) };
    float best = 1e9f; int bi = 0, bj = 0;
    for (int i = 0; i < 2; i++)
      for (int j = 0; j < 2; j++) {
        float d = fabsf(wrap180(a[i] - b[j]));
        if (d < best) { best = d; bi = i; bj = j; }
      }
    if (best > cfg::BEARING_AGREE_DEG) return false;          // measurements inconsistent
    c.bearing = wrap180(a[bi] + 0.5f * wrap180(b[bj] - a[bi])); // circular mean
    return true;
  }

  // Subsystems are private: nothing outside can call chassis.drive() / speaker.send() directly.
  Speaker    speaker_;
  Mic        mic_;
  Chassis    chassis_;
  Subsystem* sub_[(int)Owner::COUNT] = {};

  SupState state_ = SupState::IDLE;
  Owner    owner_ = Owner::NONE, lastOwner_ = Owner::NONE;
  Step     active_{};
  Context* ctx_ = nullptr;
  Result   lastResult_ = Result::RUNNING;
  uint32_t startMs_ = 0, deadlineMs_ = 0, settleUntil_ = 0;
  bool     settleActive_ = false;
  PrimStats stats_[(int)Prim::COUNT];
};

// ============================================================================
// SEQUENCER   (runs a step table through the superstructure)
// States: IDLE, REQUEST, WAIT, DONE, FAILED
// ============================================================================
class Sequencer {
public:
  enum State : uint8_t { IDLE, REQUEST, WAIT, DONE, FAILED };

  explicit Sequencer(Superstructure& s) : sup_(s) {}

  void load(const Step* steps, uint8_t n, Context* ctx) { steps_ = steps; n_ = n; ctx_ = ctx; }
  void start() { i_ = 0; ctx_->retries = 0; state_ = REQUEST; reported_ = false; }
  void abort() { sup_.emergencyStop(); state_ = FAILED; }
  State state() const { return state_; }

  void update() {
    switch (state_) {
      case REQUEST:
        if (sup_.request(steps_[i_], ctx_)) state_ = WAIT;   // may be refused: just ask again next pass
        break;

      case WAIT: {
        Result r = sup_.takeResult();
        if (r == Result::RUNNING) break;
        if (r == Result::SUCCESS) { advance(); break; }
        Serial.printf("[seq] step %u %s -> %s\n", i_, PRIM_NAME[(int)steps_[i_].prim], RESULT_NAME[(int)r]);
        if (r == Result::ABORTED) { state_ = FAILED; break; }

        const Step& s = steps_[i_];                          // TIMEOUT / FAIL: apply the step's policy
        switch (s.onFail) {
          case OnFail::GOTO:  ctx_->retries = 0; i_ = s.gotoIdx; state_ = REQUEST; break;
          case OnFail::RETRY: state_ = (++ctx_->retries < cfg::MAX_RETRIES) ? REQUEST : FAILED; break;
          case OnFail::SKIP:  advance(); break;
          default:            state_ = FAILED; break;
        }
        break;
      }

      case DONE:
      case FAILED:
        if (!reported_) {
          Serial.printf("[seq] %s at step %u\n", state_ == DONE ? "DONE" : "FAILED", i_);
          reported_ = true;
        }
        break;

      default: break;
    }
  }

private:
  void advance() {
    ctx_->retries = 0;
    if (++i_ >= n_) state_ = DONE; else state_ = REQUEST;
  }

  Superstructure& sup_;
  const Step* steps_ = nullptr;
  uint8_t  n_ = 0, i_ = 0;
  Context* ctx_ = nullptr;
  State    state_ = IDLE;
  bool     reported_ = false;
};

// ============================================================================
// SEQUENCES erp029
// Step = { prim, param, timeout_ms, onFail, gotoIdx }
// ============================================================================
#define ROBOT_ROLE 100  // 100: Rescue, 101: Request; legacy roles unchanged

static const Step CHAN_EST_A_11[] = {
  { Prim::SEND_CHIRP,      (float)CMD_LED_ON,  700, OnFail::ABORT, 0 },
  { Prim::WAIT,                            0, 10000, OnFail::ABORT, 0 },
  { Prim::SEND_CHIRP,      (float)CMD_LED_OFF, 700, OnFail::RETRY, 0 },  //
  { Prim::WAIT,                            0, 10000, OnFail::ABORT, 0 },
  { Prim::SEND_CHIRP,      (float)CMD_LED_ON,  700, OnFail::ABORT, 0 },
  { Prim::WAIT,                            0, 10000, OnFail::ABORT, 0 },
  { Prim::SEND_CHIRP,      (float)CMD_LED_OFF, 700, OnFail::RETRY, 0 },  //
  { Prim::WAIT,                            0, 10000, OnFail::ABORT, 0 },
  { Prim::SEND_CHIRP,      (float)CMD_LED_ON,  700, OnFail::ABORT, 0 },
  { Prim::WAIT,                            0, 10000, OnFail::ABORT, 0 },
  { Prim::SEND_CHIRP,      (float)CMD_LED_OFF, 700, OnFail::RETRY, 0 },  //
  { Prim::WAIT,                            0, 10000, OnFail::ABORT, 0 },
};

static const Step CHAN_EST_B_12[] = {

  { Prim::LCD1_ON,         0,  5000, OnFail::ABORT, 0 }, // play yes and abort the seq if play gets timed out
  { Prim::WAIT,            0,   1000, OnFail::ABORT, 0 },   // 3  settle (overlaps the superstructure settle)
  { Prim::LCD1_OFF,        0,  5000, OnFail::ABORT, 0 }, // play yes and abort the seq if play gets timed out
  { Prim::LISTEN_CHIRP,    0,  100000, OnFail::ABORT, 0 },   // 4
  //{ Prim::LCD1_ON,         0,  5000, OnFail::ABORT, 0 }, // play yes and abort the seq if play gets timed out
  //{ Prim::WAIT,            0,   1000, OnFail::ABORT, 0 },   // 3  settle (overlaps the superstructure settle)
  //{ Prim::TURN,            NAN,   3000, OnFail::ABORT, 0 },   // 7  NAN = use ctx.bearing
//  { Prim::LISTEN_CHIRP,    0,  100000, OnFail::ABORT, 0 },   // 4

};

static const Step CHIRP_N_MOVE_13[] = {

  { Prim::WAIT,            0,    1000, OnFail::ABORT, 0 },   // 3  settle (overlaps the superstructure settle)
  { Prim::LISTEN_CHIRP,    0,  100000, OnFail::ABORT, 0 },   // 4
  { Prim::DRIVE,        1.0f,    4000, OnFail::ABORT, 0 },   // (fixed: was "};" inside the array)

};


// ROLE 14: Robot B: handshake -> measure distance -> drive only if farther than 4 m.
// CHECK_DISTANCE fails when the robot is too close; OnFail::GOTO then jumps to step 6,
// skipping the DRIVE at step 5. (A "failed" check is expected here, not an error.)
// Needs Robot A running ROLE 1 and A_POSTPROCESS calibrated.
static const Step CHIRP_DIST_MOVE_14[] = { //erp029
  /*0*/ { Prim::LISTEN_CHIRP,     (float)CHIRP_TAG_SOS,    100000, OnFail::GOTO,  0 },
  /*1*/ { Prim::SEND_CHIRP,       (float)CHIRP_TAG_RESCUE, 1000,   OnFail::ABORT, 0 },
  /*2*/ { Prim::LISTEN_CHIRP,     (float)CHIRP_TAG_REPLY,  15000,  OnFail::GOTO,  0 },
  /*3*/ { Prim::COMPUTE_DISTANCE, 0,                       1000,   OnFail::GOTO,  0 },
  /*4*/ { Prim::TURN, NAN, 4000, OnFail::GOTO, 0 },
  /*5*/ { Prim::CHECK_DISTANCE,   1.5f,                    1000,   OnFail::GOTO,  7 },  // if dist < s.param then skip DRIVE;
  /*6*/ { Prim::DRIVE,            1.0f,                    4000,   OnFail::GOTO, 0 },  // feet
  /*7*/ { Prim::WAIT,             0,                       20,   OnFail::GOTO,  0 },  // end; sequence restarts
};

static const Step RESCUE_CHRISTMAS[] = { //erp029
  { Prim::PLAY_WAVE,          0,  5000, OnFail::ABORT, 0 },
  { Prim::DRIVE, 1.0f, 4000, OnFail::GOTO, 0 },
  { Prim::PLAY_WAVE,          1,  5000, OnFail::ABORT, 0 },
//  { Prim::DISPLAY_DISTANCE_SENSORS, 0, 5000, OnFail::GOTO, 1 },
};


// ROLE6
static const Step SEQ_GYRO_TEST[] = {
  { Prim::PLAY_WAVE,          0,  5000, OnFail::ABORT, 0 },
  { Prim::TURN, 45.0f, 3000, OnFail::ABORT, 0 },
  { Prim::PLAY_WAVE,          0,  5000, OnFail::ABORT, 0 },
};

static const Step SEQ_TALK_CHIRP_1[] = {
  // Robot A: SOS -> listen for RESCUE -> REPLY. Retry SOS if RESCUE times out.
  { Prim::SEND_CHIRP,   (float)CHIRP_TAG_SOS,    1000, OnFail::ABORT, 0 },
  { Prim::LISTEN_CHIRP, (float)CHIRP_TAG_RESCUE, 15000, OnFail::GOTO, 0 },
  { Prim::SEND_CHIRP,   (float)CHIRP_TAG_REPLY,  1000, OnFail::ABORT, 0 },
//  { Prim::WAIT, -1, 5000, OnFail::GOTO, 0 },  // param = -1 returns FAIL on timeout and GOTO step 0
  { Prim::WAIT, 0, 5000, OnFail::GOTO, 0 },  // param = -1 returns FAIL on timeout and GOTO step 0

};

static const Step REQUEST_CHRISTMAS[] = {
  // Robot A: SOS -> listen for RESCUE -> REPLY. Retry SOS if RESCUE times out.
  { Prim::SEND_CHIRP,   (float)CHIRP_TAG_SOS,    1000, OnFail::ABORT, 0 },
  { Prim::LISTEN_CHIRP, (float)CHIRP_TAG_RESCUE, 15000, OnFail::GOTO, 0 },
  { Prim::SEND_CHIRP,   (float)CHIRP_TAG_REPLY,  1000, OnFail::ABORT, 0 },
//  { Prim::WAIT, -1, 5000, OnFail::GOTO, 0 },  // param = -1 returns FAIL on timeout and GOTO step 0
  { Prim::WAIT, 0, 5000, OnFail::GOTO, 0 },  // param = -1 returns FAIL on timeout and GOTO step 0

};

static const Step SEQ_LISTEN_CHIRP_2[] = {
  // Robot B: listen SOS -> send RESCUE -> listen REPLY -> calculate distance.
  { Prim::LISTEN_CHIRP,    (float)CHIRP_TAG_SOS,    100000, OnFail::GOTO, 0 },
  { Prim::SEND_CHIRP,      (float)CHIRP_TAG_RESCUE, 1000,   OnFail::ABORT, 0 },
  { Prim::LISTEN_CHIRP,    (float)CHIRP_TAG_REPLY,  15000,  OnFail::GOTO, 0 },
  { Prim::COMPUTE_DISTANCE, 0,                      1000,   OnFail::GOTO, 0 },
  { Prim::WAIT, -1, 5000, OnFail::GOTO, 0 },
};

// ROLE 3
static const Step SEQ_TALK_AFSK[] = {


  { Prim::SEND_AFSK,       (float)CMD_SEND_ACK, 1500, OnFail::RETRY, 0 },  //
  { Prim::WAIT,                            0, 3000, OnFail::ABORT, 0 },
  { Prim::SEND_AFSK,       (float)CMD_SEND_ACK, 1500, OnFail::RETRY, 0 },  //
  { Prim::WAIT,                            0, 3000, OnFail::ABORT, 0 },
  { Prim::SEND_AFSK,       (float)CMD_SEND_ACK, 1500, OnFail::RETRY, 0 },  //
  { Prim::WAIT,                            0, 3000, OnFail::ABORT, 0 },
  { Prim::SEND_AFSK,       (float)CMD_SEND_ACK, 1500, OnFail::RETRY, 0 },  //
  { Prim::WAIT,                            0, 3000, OnFail::ABORT, 0 },
  { Prim::SEND_AFSK,       (float)CMD_SEND_ACK, 1500, OnFail::RETRY, 0 },  //
  { Prim::WAIT,                            0, 3000, OnFail::ABORT, 0 },
  { Prim::SEND_AFSK,       (float)CMD_SEND_ACK, 1500, OnFail::RETRY, 0 },  //
  { Prim::WAIT,                            0, 3000, OnFail::ABORT, 0 },

  // { Prim::SEND_AFSK,       (float)CMD_LED_ON, 1500, OnFail::RETRY, 0 },  //
  // { Prim::WAIT,                            0, 3000, OnFail::ABORT, 0 },
  // { Prim::SEND_AFSK,      (float)CMD_LED_OFF, 1500, OnFail::RETRY, 0 },  //
  // { Prim::WAIT,                            0, 3000, OnFail::ABORT, 0 },
  // { Prim::SEND_AFSK,       (float)CMD_LED_ON, 1500, OnFail::RETRY, 0 },  //
  // { Prim::WAIT,                            0, 3000, OnFail::ABORT, 0 },
  // { Prim::SEND_AFSK,      (float)CMD_LED_OFF, 1500, OnFail::RETRY, 0 },  //
  // { Prim::WAIT,                            0, 3000, OnFail::ABORT, 0 },
  // { Prim::SEND_AFSK,       (float)CMD_LED_ON, 1500, OnFail::RETRY, 0 },  //
  // { Prim::WAIT,                            0, 3000, OnFail::ABORT, 0 },
  // { Prim::SEND_AFSK,      (float)CMD_LED_OFF, 1500, OnFail::RETRY, 0 },  //
  // { Prim::WAIT,                            0, 3000, OnFail::ABORT, 0 },
};



static const Step SEQ_WAVE_TEST[] = {
  { Prim::WAIT,                            0, 3000, OnFail::ABORT, 0 },
  { Prim::PLAY_WAVE,          0,  5000, OnFail::ABORT, 0 }, // play yes and abort the seq if play gets timed out
  { Prim::WAIT,                            0, 3000, OnFail::ABORT, 0 },
  { Prim::PLAY_WAVE,          1,  5000, OnFail::ABORT, 0 }, // play yes and abort the seq if play gets timed out
  { Prim::WAIT,                            0, 3000, OnFail::ABORT, 0 },

};


// ROLE 4
static const Step SEQ_LISTEN_AFSK[] = {
  { Prim::LCD1_ON,         0,  5000, OnFail::ABORT, 0 }, // play yes and abort the seq if play gets timed out
  { Prim::WAIT,            0,   1000, OnFail::ABORT, 0 },   // 3  settle (overlaps the superstructure settle)
  { Prim::LCD1_OFF,        0,  5000, OnFail::ABORT, 0 }, // play yes and abort the seq if play gets timed out
  { Prim::LISTEN_AFSK,       0, 100000, OnFail::GOTO,  0 },
  { Prim::EXEC_RECEIVED_CMD, 0, 5000, OnFail::ABORT, 0 },
  { Prim::LISTEN_AFSK,       0, 100000, OnFail::GOTO,  0 },
  { Prim::EXEC_RECEIVED_CMD, 0, 5000, OnFail::ABORT, 0 },
  { Prim::LISTEN_AFSK,       0, 100000, OnFail::GOTO,  0 },
  { Prim::EXEC_RECEIVED_CMD, 0, 5000, OnFail::ABORT, 0 },
  { Prim::LISTEN_AFSK,       0, 100000, OnFail::GOTO,  0 },
  { Prim::EXEC_RECEIVED_CMD, 0, 5000, OnFail::ABORT, 0 },
  { Prim::LISTEN_AFSK,       0, 100000, OnFail::GOTO,  0 },
  { Prim::EXEC_RECEIVED_CMD, 0, 5000, OnFail::ABORT, 0 },

};


// ============================================================================
// MAIN
// ============================================================================
static Superstructure sup;
static Sequencer      seq(sup);
static Context        ctx{};

// -----------------------------------------------------------------------------
// Manual Serial commands. All actual work still goes through sup.request().
// This version has ONE active subsystem at a time; there is no requestGroup().
// -----------------------------------------------------------------------------
static bool manualPending = false;
static bool manualInFlight = false;
static Step manualStep{};

// 't' = turn left 90 degrees; 'd' = drive forward 1 foot; 'x' = emergency stop.
static bool userCharToStep(char ch, Step& out) {
  switch (ch) {
    case 't':
    case 'T':
      // out = { Prim::TURN, 90.0f, 3000, OnFail::ABORT, 0 };
      out = { Prim::PLAY_WAVE,          0,  5000, OnFail::ABORT, 0 };
      return true;
    case 'd':
    case 'D':
      out = { Prim::DRIVE, 1.0f, 4000, OnFail::ABORT, 0 };
      return true;
    default:
      return false;
  }
}

// A manual motion command preempts the autonomous sequence, then goes through
// the Superstructure gate. Refused requests are retried by serviceUserCommands().
static bool g_mtpMode = false;

static void onUserCommand(char ch) {
  if (g_mtpMode) {                                   // while in MTP mode, only these keys act
    //if (ch == 'r' || ch == 'R') { MTP.send_DeviceResetEvent(); Serial.println("[mtp] reset event sent"); }
    if (ch == 'q' || ch == 'Q') { Serial.println("[mtp] rebooting"); delay(100); SCB_AIRCR = 0x05FA0004; }
    return;
  }
  if (ch == '\r' || ch == '\n' || ch == ' ' || ch == '\t') return;

  if (ch == 'x' || ch == 'X' || ch == '!') {
    g_abortReq = false;
    manualPending = false;
    manualInFlight = false;
    seq.abort();                 // motors off, sequence FAILED
    playWav1.stop();             // don't leave a WAV streaming from the SD card
    micStop();                   // stop and clear the chirp queues
    g_mtpMode = true;
    Serial.println("[mtp] MTP mode: SD available to host. 'r' = refresh host view, 'q' = reboot");
    return;
  }

  // 'g' = print current gyro yaw (for sign / scale checks)
  if (ch == 'g' || ch == 'G') { Serial.printf("[gyro] yaw=%.2f deg\n", sup.yawDeg()); return; }

  Serial.printf("\n\n [user] command '%c' pressed  \n", ch);
  Step requested{};
  if (!userCharToStep(ch, requested)) {
    if (ch == '?' || ch == 'h' || ch == 'H') {
      Serial.println("Commands: t=turn left 90 deg, d=drive forward 1 ft, g=print gyro yaw, x=emergency stop, ?=help");
    } else {
      Serial.printf("[user] Unknown command '%c'. Type ? for help.\n", ch);
    }
    return;
  }

  // The sequencer and manual control share sup.takeResult(), so stop the
  // sequencer before manual control takes ownership of that result channel.
  seq.abort();
  manualStep = requested;
  manualPending = true;       // newest motion command replaces any pending one
  manualInFlight = false;     // any previous manual action was preempted
  Serial.printf("[user] Queued manual command: %s\n",
                requested.prim == Prim::TURN ? "turn left 90 degrees" : "drive forward 1 foot");
}

// Call after sup.update(). A request can be refused during settling; retry it.
// Since seq is FAILED after manual takeover, it will not consume manual results.
static void serviceUserCommands() {
  if (manualPending && !manualInFlight) {
    if (sup.request(manualStep, &ctx)) {
      manualPending = false;
      manualInFlight = true;
      Serial.printf("[user] Accepted by Superstructure: %s\n",
                    manualStep.prim == Prim::TURN ? "TURN" : "DRIVE");
    }
  }

  if (manualInFlight) {
    Result r = sup.takeResult();
    if (r != Result::RUNNING) {
      Serial.printf("[user] Manual command finished: %s\n", RESULT_NAME[(int)r]);
      manualInFlight = false;
    }
  }
}

void setup() {
  Serial.begin(115200);

  MTP.begin();
  MTP.addFilesystem(SD, "Teensy SD");

  Serial.println("--- BOOT / RESTART DETECTED ---");
  pinMode(LED_1, OUTPUT);
  digitalWrite(LED_1, LOW);

  AudioMemory(cfg::AUDIO_MEMORY_BLOCKS);           // once, before any Audio object is used

  obstacleSensorsBegin();                         // initialize the three ToF sensors
  g_oledOk = g_oled.begin(0x3C, true);
  navDisplay("READY", "Navigation debug", 0,0,0);
  sup.begin();                                     // init pins, gyro calibration, audio in/out

  #if ROBOT_ROLE == 1 
    seq.load(SEQ_TALK_CHIRP_1, sizeof(SEQ_TALK_CHIRP_1) / sizeof(SEQ_TALK_CHIRP_1[0]), &ctx);
  #elif ROBOT_ROLE == 2
    seq.load(SEQ_LISTEN_CHIRP_2, sizeof(SEQ_LISTEN_CHIRP_2) / sizeof(SEQ_LISTEN_CHIRP_2[0]), &ctx);
  #elif ROBOT_ROLE == 3
    seq.load(SEQ_TALK_AFSK, sizeof(SEQ_TALK_AFSK) / sizeof(SEQ_TALK_AFSK[0]), &ctx);
  #elif ROBOT_ROLE == 4
    seq.load(SEQ_LISTEN_AFSK, sizeof(SEQ_LISTEN_AFSK) / sizeof(SEQ_LISTEN_AFSK[0]), &ctx);
  #elif ROBOT_ROLE == 5
    seq.load(SEQ_WAVE_TEST, sizeof(SEQ_WAVE_TEST) / sizeof(SEQ_WAVE_TEST[0]), &ctx);
 #elif ROBOT_ROLE == 6
    seq.load(SEQ_GYRO_TEST, sizeof(SEQ_GYRO_TEST) / sizeof(SEQ_GYRO_TEST[0]), &ctx);
 #elif ROBOT_ROLE == 11
    seq.load(CHAN_EST_A_11, sizeof(CHAN_EST_A_11) / sizeof(CHAN_EST_A_11[0]), &ctx);
 #elif ROBOT_ROLE == 12
    seq.load(CHAN_EST_B_12, sizeof(CHAN_EST_B_12) / sizeof(CHAN_EST_B_12[0]), &ctx);
 #elif ROBOT_ROLE == 13
    seq.load(CHIRP_N_MOVE_13, sizeof(CHIRP_N_MOVE_13) / sizeof(CHIRP_N_MOVE_13[0]), &ctx);
 #elif ROBOT_ROLE == 14
    seq.load(CHIRP_DIST_MOVE_14, sizeof(CHIRP_DIST_MOVE_14) / sizeof(CHIRP_DIST_MOVE_14[0]), &ctx);
 #elif ROBOT_ROLE == 100
    seq.load(RESCUE_CHRISTMAS, sizeof(RESCUE_CHRISTMAS) / sizeof(RESCUE_CHRISTMAS[0]), &ctx);
 #elif ROBOT_ROLE == 101
    seq.load(REQUEST_CHRISTMAS, sizeof(REQUEST_CHRISTMAS) / sizeof(REQUEST_CHRISTMAS[0]), &ctx);
  #else
    #error "invalid"

  #endif

#if HAVE_WDT
  WDT_timings_t wdtCfg;
  wdtCfg.timeout = cfg::WDT_TIMEOUT_S;             // reset if nothing feeds it for this long
  g_wdt.begin(wdtCfg);
#endif

  seq.start();
  Serial.println("Robot ready. Serial commands: t=left 90 deg, d=forward 1 ft, g=gyro yaw, x=stop, ?=help");
}

void loop() {
  feedWatchdog();

  // // 1) Read user input first so manual commands can preempt autonomous work.
  // while (Serial.available() > 0) {
  //   onUserCommand((char)Serial.read());
  // }
  pollAbort();                                   // Serial -> FIFO
  char c;
  while (fifoPop(c)) onUserCommand(c);

  if (g_mtpMode) { MTP.loop(); return; } // need to be called continously (polled)

  // 2) Advance the currently active primitive / settling timer.
  sup.update();

  // 3) Start/retry manual work and collect its result through the same gate.
  serviceUserCommands();

  // 4) Advance the autonomous sequence. After manual takeover it stays FAILED.
  seq.update();

  // Repeat the handshake continuously on either role after a completed exchange.
  static bool reportedHandshake = false;
  if (seq.state() == Sequencer::DONE && !reportedHandshake) {
#if ROBOT_ROLE == 1 || ROBOT_ROLE == 101
    if (ctx.aFirstCrossDetectPingUs && ctx.aPongStartUs) {
      const uint32_t aPostUs = ctx.aPongStartUs - ctx.aFirstCrossDetectPingUs;
      Serial.printf("[handshake] A_POSTPROCESS=%lu (copy this value to Robot B calibration) ctx.aFirstCrossDetectPingUs=%lu  ctx.aPongStartUs=%lu \n",
                    (unsigned long)aPostUs,
                    ctx.aFirstCrossDetectPingUs,
                    ctx.aPongStartUs);

    }
#endif
    reportedHandshake = true;
  }
  // if sequencer done, go to step 0
   if (seq.state() == Sequencer::DONE) { reportedHandshake = false; seq.start(); }

  // Other input sources should follow the same pattern: decode -> sup.request()
  // for work, or sup.emergencyStop() for an emergency.
}
