// --------------------------------------------------
// RP2040 8-bit R-2R wavetable synth + ADSR envelope, using Mozzi for the
// oscillator, wavetables and audio timing
// with an MPR121 touch keyboard and rotary-encoder control of the ADSR values
//
// The envelope is Mozzi's built-in ADSR (no extra library). Attack, decay and release
// are times in milliseconds; sustain is a level (0-255) that is held until the last
// key is released. The rotary encoder edits them (click = next parameter).
//
// Mozzi (v2.0 or newer, with the arduino-pico RP2040 core) is installed from the
// Arduino Library Manager. It runs in "external timed" output mode: Mozzi calls
// audioOutput() at a steady audio rate and we write each 8-bit sample to the
// R-2R ladder on GPIO 0-7. No delay() / delayMicroseconds() is used anywhere.
//
// Pins (from the schematic; encoder module powered from 3.3V, NOT 5V):
//   GPIO 0-7   -> R-2R ladder (D0-D7)
//   GPIO 8, 9  -> SDA, SCL (I2C)
//   GPIO 10-14 -> LED1-LED5        GPIO 19-21 -> LED6-LED8 (extra LEDs)
//   GPIO 15    -> WAVE button (to GND, internal pull-up)
//   GPIO 16    -> encoder CLK (A)
//   GPIO 17    -> encoder DT  (B)
//   GPIO 18    -> encoder SW  (push button)
//   GPIO 22-24 -> RGB LED (R, G, B)   GPIO 25 -> status LED (LED_BUILTIN)
//   GPIO 26, 27, 28 -> Pot1, Pot2, Pot3 (ADC0-ADC2)
//
// Notes come from an MPR121 touch controller on I2C (address 0x5A). Key N on the
// keyboard is electrode N-1 (see electrodeFreq[]).
//
// Use:
//   Press a note key    -> sets the pitch AND starts the envelope (attack/decay/sustain)
//   Release the key     -> starts the release stage (once ALL note keys are up)
//   Click the encoder   -> cycle Attack -> Decay -> Sustain -> Release
//   Turn the encoder    -> change the selected value
//   Serial Monitor (9600): every encoder CLICK and every TURN prints a labeled
//   line with all four ADSR values; the one being edited is in [brackets].
// --------------------------------------------------
// ---------- Mozzi configuration ----------
// All Mozzi options must be defined BEFORE <Mozzi.h> is included.
#include <MozziConfigValues.h>                       // named option values
#define MOZZI_AUDIO_MODE MOZZI_OUTPUT_EXTERNAL_TIMED // we send samples to the R-2R DAC ourselves
#define MOZZI_AUDIO_BITS 8                           // 8-bit ladder -> samples are -128..127
#define MOZZI_AUDIO_RATE 32768                       // samples per second (power of two)
#define MOZZI_CONTROL_RATE 256                       // updateControl() calls per second (power of two); also the envelope's time resolution (~4 ms)

#include <Mozzi.h>
#include <Oscil.h>
#include <tables/sin2048_int8.h>             // SIN2048_DATA
#include <tables/triangle2048_int8.h>        // TRIANGLE2048_DATA
#include <tables/saw2048_int8.h>             // SAW2048_DATA
#include <tables/square_no_alias_2048_int8.h> // SQUARE_NO_ALIAS_2048_DATA
#include <ADSR.h>                       // Mozzi's envelope generator
#include <Wire.h>                       // I2C, for the MPR121 touch keyboard

// Must stay above the first function: the Arduino IDE auto-generates
// function prototypes there, and appendParam() uses this type.
enum Param { P_ATTACK, P_DECAY, P_SUSTAIN, P_RELEASE, NUM_PARAMS };

// Noise-tolerant input filter used for the three encoder pins.
struct Debounced {
  uint8_t stable;        // last accepted (debounced) level
  unsigned long acc;     // time (us) the pin has disagreed with 'stable' (net of agreement)
  unsigned long last;    // time (us) of the previous poll
};

// ---------- Waveform (Mozzi wavetables) ----------
enum WaveType { SINE, SQUARE, TRIANGLE, SAWTOOTH };
WaveType currentWave = SINE;    // Change this to change the wave shape

// Wave-select button (to GND, internal pull-up). Each press steps Sine -> Square -> Triangle -> Saw.
const int WAVE_BTN_PIN = 15;
const unsigned long WAVE_BTN_DEBOUNCE_US = 20000;   // 20 ms
const char* waveReportTags[4] = { "WAVE Sine", "WAVE Square", "WAVE Triangle", "WAVE Saw" };

// 2048-point table, played back at the audio rate
Oscil<2048, MOZZI_AUDIO_RATE> aOsc(SIN2048_DATA);
float pitch = 880;              // Hz

// ---------- MPR121 touch keyboard (I2C) ----------
const int     I2C_SDA_PIN  = 8;            // GPIO 8 = I2C0 SDA
const int     I2C_SCL_PIN  = 9;            // GPIO 9 = I2C0 SCL
const uint8_t MPR121_ADDR  = 0x5A;         // 0x5A when the ADDR pin is tied to GND (0x5B/5C/5D otherwise)
const uint8_t TOUCH_THRESH   = 12;         // lower = more sensitive
const uint8_t RELEASE_THRESH = 6;

// Frequency for each electrode ELE0..ELE11 (the key number on your keyboard is electrode + 1).
// Edit this table if your keys are wired to different electrodes.
//   key:  1     2      3      4      5      6      7    8      9       10     11     12
const float electrodeFreq[12] = {
  523.25,  // ELE0  key 1   C
  554.37,  // ELE1  key 2   C#
  587.33,  // ELE2  key 3   D
  659.26,  // ELE3  key 4   E
  698.46,  // ELE4  key 5   F
  783.99,  // ELE5  key 6   G
  880.00,  // ELE6  key 7   A
  987.77,  // ELE7  key 8   B
  1046.50, // ELE8  key 9   high C
  622.25,  // ELE9  key 10  D#
  739.99,  // ELE10 key 11  F#
  830.61   // ELE11 key 12  G#
};
// Key 13 (A#, 932.33 Hz) has no electrode: the MPR121 only has 12 inputs. See notes.

bool     mprOk = false;                    // true once the chip answered at start-up
uint16_t lastTouched = 0;                  // electrodes that were touched at the previous poll

// ---------- ADSR settings (starting values) ----------
unsigned int adsr_attack  = 50;              // attack time in milliseconds
unsigned int adsr_decay   = 100;             // decay time in milliseconds
int          adsr_sustain = 150;             // sustain level, 0..255
unsigned int adsr_release = 300;             // release time in milliseconds

// Limits and step sizes for the encoder
const unsigned int MIN_TIME_MS = 5;          // about one control tick
const unsigned int MAX_TIME_MS = 5000;       // 5 s
const int SUSTAIN_STEP = 5;                  // sustain change per detent
// Times change by about 12.5% per detent (fine when short, fast when long)

// Mozzi's ADSR holds the sustain stage for a set time, then releases by itself.
// A long time makes it hold until you let go of the key.
const unsigned int SUSTAIN_HOLD_MS = 60000;

// ---------- Rotary encoder ----------
const int ENC_CLK_PIN = 16;
const int ENC_DT_PIN  = 17;
const int ENC_SW_PIN  = 18;
// Quadrature edges per detent = (pulses x 4) / detents.
// Alps EC11E parts in the catalog (9/18, 15/30, 18/36 pulses/detents) are all 2.
// A part with as many pulses as detents (e.g. 18/18) would be 4.
#define ENC_COUNTS_PER_DETENT 2
#define ENC_REVERSE 0             // set to 1 if turning clockwise lowers the value
#define SERIAL_FEEDBACK 1         // 0 = no Serial output (avoids any tiny print glitch)
#define ENC_DEBUG 0               // 1 = also print raw pin changes and decoded steps (prints at audio rate: debugging only, expect clicks)
#define ENC_EARLY_FIRE 0          // 1 = act on the FIRST edge of a detent (snappier, less noise-proof)
const unsigned long ENC_DEBOUNCE_US    = 1000;    // A/B must disagree with the old level for this long (1 ms); 0 = no filter
const unsigned long ENC_SW_DEBOUNCE_US = 20000;   // same for the push switch (20 ms)

const char* paramNames[NUM_PARAMS] = { "Attack", "Decay", "Sustain", "Release" };
Param selected = P_ATTACK;

// Quadrature decode table: index = (previous 2 bits << 2) | current 2 bits
const int8_t ENC_TABLE[16] = { 0, -1, 1, 0,  1, 0, 0, -1,  -1, 0, 0, 1,  0, 1, -1, 0 };
uint8_t encState = 0;
int8_t  encAccum = 0;
int8_t  encLock = 0;          // early-fire only: direction already acted on in this detent
bool    encSwLast = true;
Debounced dbA, dbB, dbSw, dbWave;
bool waveBtnLast = true;

// Poll the encoder every 8 audio samples (4096 Hz at 32768 Hz audio rate)
#define ENC_POLL_MASK 0x07

// ---------- Internal state ----------
// update() runs at control rate, next() at audio rate (smooth, click-free steps)
ADSR<MOZZI_CONTROL_RATE, MOZZI_AUDIO_RATE> adsrEnv;
const char* volatile pendingReport = nullptr;   // set from updateAudio(), printed from updateControl()

// Send the current attack / decay / sustain / release values to the envelope
void applyEnvelope() {
  adsrEnv.setADLevels(255, (byte)adsr_sustain);   // peak level, then decay down to the sustain level
  adsrEnv.setTimes(adsr_attack, adsr_decay, SUSTAIN_HOLD_MS, adsr_release);
}

void setup() {
  // Initialize GPIO 0 through 7 as Outputs
  for (int pin = 0; pin < 8; pin++) {
    pinMode(pin, OUTPUT);
  }

  pinMode(LED_BUILTIN, OUTPUT);

  pinMode(ENC_CLK_PIN, INPUT_PULLUP);
  pinMode(ENC_DT_PIN, INPUT_PULLUP);
  pinMode(ENC_SW_PIN, INPUT_PULLUP);
  pinMode(WAVE_BTN_PIN, INPUT_PULLUP);
  uint8_t a0 = digitalRead(ENC_CLK_PIN);
  uint8_t b0 = digitalRead(ENC_DT_PIN);
  uint8_t s0 = digitalRead(ENC_SW_PIN);
  dbA  = { a0, 0, 0 };
  dbB  = { b0, 0, 0 };
  dbSw = { s0, 0, 0 };
  uint8_t w0 = digitalRead(WAVE_BTN_PIN);
  dbWave = { w0, 0, 0 };
  waveBtnLast = w0;
  encState = (((a0 << 1) | b0) << 2) | ((a0 << 1) | b0);   // start with "no movement"
  encSwLast = s0;

#if SERIAL_FEEDBACK
  Serial.begin(9600);
#endif

  // I2C on GPIO 8/9, then wake up the MPR121
  Wire.setSDA(I2C_SDA_PIN);
  Wire.setSCL(I2C_SCL_PIN);
  Wire.begin();
  Wire.setClock(400000);
  mprOk = mprInit();

  applyEnvelope();

  setWave(currentWave);
  setPitch(pitch);

  startMozzi();   // starts the audio timer and the control-rate timer
}

// Mozzi calls this MOZZI_CONTROL_RATE times a second: the slow, non-audio work goes here.
void updateControl() {
  adsrEnv.update();   // envelope bookkeeping, once per control tick

  keyboardPoll();   // read the touch keys over I2C

#if SERIAL_FEEDBACK
  // Print the starting values once, as soon as the Serial Monitor is open
  static bool announced = false;
  if (!announced && Serial) {
    announced = true;
    reportValue("READY");
    if (!mprOk) Serial.println("MPR121 not found on I2C (check SDA/SCL, power and MPR121_ADDR)");
  }

  // The encoder is polled inside updateAudio(), but Serial is only touched here
  // (printing at audio rate can block and cause clicks).
  if (pendingReport) {
    const char* tag = pendingReport;
    pendingReport = nullptr;
    reportValue(tag);
  }
#endif
}

// Mozzi calls this once per audio sample. Keep it lean.
AudioOutput_t updateAudio() {
  static uint8_t sampleCount = 0;

  // Poll the encoder every few samples
  if ((sampleCount++ & ENC_POLL_MASK) == 0) {
    updateEncoder(micros());
  }

  // Wavetable sample (-128..127, already centered on 0) scaled by the envelope (0..255).
  // Silence sits at the middle of the ladder, so no DC moves as the envelope changes.
  int scaled = (aOsc.next() * adsrEnv.next()) >> 8;   // still -128..127
  return MonoOutput::from8Bit(scaled);
}

// Mozzi calls this at MOZZI_AUDIO_RATE with each finished sample.
void audioOutput(const AudioOutput f) {
  uint8_t out = (uint8_t)(f.l() + MOZZI_AUDIO_BIAS);   // -128..127 -> 0..255
  // RP2040 direct register write to GPIO 0-7
  sio_hw->gpio_out = (sio_hw->gpio_out & ~0xFF) | out;
}

void loop() {
  audioHook();   // Mozzi fills its audio buffer here; keep everything else out of loop()
}

// ---------- Wave / pitch ----------
void setWave(WaveType w) {
  currentWave = w;
  switch (w) {
    case SINE:     aOsc.setTable(SIN2048_DATA);              break;
    case SQUARE:   aOsc.setTable(SQUARE_NO_ALIAS_2048_DATA); break;
    case TRIANGLE: aOsc.setTable(TRIANGLE2048_DATA);         break;
    case SAWTOOTH: aOsc.setTable(SAW2048_DATA);              break;
  }
}

void setPitch(float hz) {
  pitch = hz;
  aOsc.setFreq(hz);
}

// ---------- Gate (driven by the touch keyboard) ----------
void gateOn() {
  adsrEnv.noteOn();
  digitalWrite(LED_BUILTIN, HIGH);
}

void gateOff() {
  adsrEnv.noteOff();
  digitalWrite(LED_BUILTIN, LOW);
}

// ---------- MPR121 driver (plain Wire, no extra library) ----------
bool mprWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPR121_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool mprRead(uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(MPR121_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;        // repeated start
  if (Wire.requestFrom((uint8_t)MPR121_ADDR, (size_t)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

// Same start-up sequence as the Adafruit MPR121 library.
bool mprInit() {
  mprWrite(0x80, 0x63);                       // soft reset
  delay(1);                                   // fine here: Mozzi has not started yet
  mprWrite(0x5E, 0x00);                       // stop mode, so the settings below can be written

  uint8_t c2;
  if (!mprRead(0x5D, &c2, 1) || c2 != 0x24) return false;   // CONFIG2 resets to 0x24

  for (uint8_t i = 0; i < 12; i++) {          // per-electrode touch / release thresholds
    mprWrite(0x41 + 2 * i, TOUCH_THRESH);
    mprWrite(0x42 + 2 * i, RELEASE_THRESH);
  }

  mprWrite(0x2B, 0x01); mprWrite(0x2C, 0x01); mprWrite(0x2D, 0x00); mprWrite(0x2E, 0x00);  // baseline filter, rising
  mprWrite(0x2F, 0x01); mprWrite(0x30, 0x01); mprWrite(0x31, 0xFF); mprWrite(0x32, 0x02);  // falling
  mprWrite(0x33, 0x00); mprWrite(0x34, 0x00); mprWrite(0x35, 0x00);                        // touched

  mprWrite(0x5B, 0x00);                       // debounce
  mprWrite(0x5C, 0x10);                       // CONFIG1: 16 uA charge current
  mprWrite(0x5D, 0x20);                       // CONFIG2: 0.5 us charge time, 4x filter, 1 ms sample

  mprWrite(0x7B, 0x0B);                       // auto-configure charge settings per electrode
  mprWrite(0x7D, 200);
  mprWrite(0x7E, 130);
  mprWrite(0x7F, 180);

  mprWrite(0x5E, 0x8F);                       // run mode: electrodes ELE0-ELE11 on
  return true;
}

// One bit per electrode (bit 0 = ELE0 ... bit 11 = ELE11)
bool mprTouched(uint16_t& touched) {
  uint8_t b[2];
  if (!mprRead(0x00, b, 2)) return false;
  touched = (((uint16_t)b[1] << 8) | b[0]) & 0x0FFF;
  return true;
}

// Called from updateControl(). A new touch sets the pitch and (re)starts the envelope.
// Mozzi's ADSR does not count keys, so the release only starts once ALL keys are up.
// The newest key sets the pitch.
void keyboardPoll() {
  if (!mprOk) return;
  uint16_t now;
  if (!mprTouched(now)) return;               // I2C hiccup: try again next time

  uint16_t changed = now ^ lastTouched;
  if (!changed) return;
  lastTouched = now;

  uint16_t pressed = changed & now;
  if (pressed) {
    for (uint8_t e = 0; e < 12; e++) {
      if (pressed & (1u << e)) {
        setPitch(electrodeFreq[e]);
#if SERIAL_FEEDBACK
        if (Serial) { Serial.print("KEY "); Serial.println(e + 1); }
#endif
      }
    }
    gateOn();
  } else if (now == 0) {
    gateOff();                                // last key released
  }
}

// ---------- Encoder ----------
// Integrating debounce: the time the pin spends disagreeing with the accepted level is
// added up, and time spent agreeing is subtracted. The level flips only once the net
// disagreement reaches holdUs. Contact chatter averages out, and a stray noise glitch
// can't flip the level or stall it the way a "must stay perfectly quiet" timer would.
uint8_t debounce(Debounced &d, uint8_t reading, unsigned long t, unsigned long holdUs) {
  unsigned long dt = t - d.last;
  d.last = t;
  unsigned long cap = holdUs / 4 + 1;       // polls are ~250 us apart; one poll after a long gap can't count for much
  if (dt > cap) dt = cap;

  if (reading != d.stable) {
    d.acc += dt;
    if (d.acc >= holdUs) {                  // disagreed long enough: accept the new level
      d.stable = reading;
      d.acc = 0;
    }
  } else {
    d.acc = (d.acc > dt) ? d.acc - dt : 0;  // agreeing drains the evidence
  }
  return d.stable;
}

void updateEncoder(unsigned long t) {
#if SERIAL_FEEDBACK && ENC_DEBUG
  // Show every change on the raw pins, before filtering (a flood while the knob is still means noise)
  static uint8_t lastRaw = 0xFF;
  uint8_t rawNow = (digitalRead(ENC_CLK_PIN) << 1) | digitalRead(ENC_DT_PIN);
  if (rawNow != lastRaw) {
    lastRaw = rawNow;
    if (Serial) {
      Serial.print("raw CLK/DT ");
      Serial.print((int)(rawNow >> 1));
      Serial.print("/");
      Serial.print((int)(rawNow & 1));
      Serial.print(" @");
      Serial.println(t);
    }
  }
#endif

  // Knob: debounce A and B separately, then decode only when the debounced state changes
  uint8_t a = debounce(dbA, digitalRead(ENC_CLK_PIN), t, ENC_DEBOUNCE_US);
  uint8_t b = debounce(dbB, digitalRead(ENC_DT_PIN),  t, ENC_DEBOUNCE_US);
  uint8_t cur  = (a << 1) | b;
  uint8_t prev = encState & 0x03;

  if (cur != prev) {
    encState = ((encState << 2) | cur) & 0x0F;
    int8_t step = ENC_TABLE[encState];
#if SERIAL_FEEDBACK && ENC_DEBUG
    if (Serial) {
      Serial.print("enc step ");
      Serial.print((int)step);
      Serial.print("  accum ");
      Serial.print((int)(encAccum + step));
      Serial.print(" @");
      Serial.println(t);
    }
#endif

#if ENC_EARLY_FIRE
    // Act on the first edge out of a detent instead of waiting for the next one.
    // encLock stops a bounce back through the same detent from firing twice.
    if (step == 0) {
      encAccum = 0;               // skipped a state: sync lost
      encLock = 0;
    } else {
      if (encAccum == 0 && encLock != step) {
        encLock = step;
        adjustValue(ENC_REVERSE ? -step : step);
      }
      encAccum += step;
      if (encAccum >= ENC_COUNTS_PER_DETENT || encAccum <= -ENC_COUNTS_PER_DETENT) {
        encAccum = 0;             // arrived at the next detent
        encLock = 0;
      }
    }
#else
    // Act when the detent is complete (default)
    if (step == 0) {
      encAccum = 0;               // skipped a state: sync lost, drop the partial count
    } else {
      encAccum += step;
    }
    if (encAccum >= ENC_COUNTS_PER_DETENT) {
      encAccum = 0;
      adjustValue(ENC_REVERSE ? -1 : +1);
    } else if (encAccum <= -ENC_COUNTS_PER_DETENT) {
      encAccum = 0;
      adjustValue(ENC_REVERSE ? +1 : -1);
    }
#endif
  }

  // Button: a click selects the next parameter (filtered over 20 ms)
  bool sw = debounce(dbSw, digitalRead(ENC_SW_PIN), t, ENC_SW_DEBOUNCE_US);
  if (sw != encSwLast) {
    encSwLast = sw;
    if (sw == LOW) {                                // pressed
      selected = (Param)((selected + 1) % NUM_PARAMS);
      pendingReport = "CLICK";                      // printed later from updateControl()
    }
  }

  // Wave button: a press steps to the next waveform (filtered over 20 ms)
  bool wb = debounce(dbWave, digitalRead(WAVE_BTN_PIN), t, WAVE_BTN_DEBOUNCE_US);
  if (wb != waveBtnLast) {
    waveBtnLast = wb;
    if (wb == LOW) {                                // pressed
      WaveType next = (WaveType)((currentWave + 1) % 4);
      setWave(next);                                // same context as aOsc.next(), so no race
      pendingReport = waveReportTags[next];
    }
  }
}

unsigned int adjustTime(unsigned int v, int dir) {
  unsigned int step = v / 8;
  if (step < 1) step = 1;
  if (dir > 0) v += step;
  else         v = (v > step) ? v - step : 0;
  if (v < MIN_TIME_MS) v = MIN_TIME_MS;
  if (v > MAX_TIME_MS) v = MAX_TIME_MS;
  return v;
}

void adjustValue(int dir) {
  switch (selected) {
    case P_ATTACK:
      adsr_attack = adjustTime(adsr_attack, dir);
      break;
    case P_DECAY:
      adsr_decay = adjustTime(adsr_decay, dir);
      break;
    case P_SUSTAIN:
      adsr_sustain += dir * SUSTAIN_STEP;
      if (adsr_sustain < 0) adsr_sustain = 0;
      if (adsr_sustain > 255) adsr_sustain = 255;
      break;
    case P_RELEASE:
      adsr_release = adjustTime(adsr_release, dir);
      break;
    default:
      break;
  }
  applyEnvelope();
  pendingReport = (dir > 0) ? "TURN +" : "TURN -";   // printed later from updateControl()
}

// Append one parameter to buf; the one being edited is wrapped in [ ]. Returns the new length.
size_t appendParam(char *buf, size_t len, size_t cap, Param p) {
  const char *open  = (p == selected) ? "[" : "";
  const char *close = (p == selected) ? "]" : "";
  int n;
  if (p == P_SUSTAIN) {
    n = snprintf(buf + len, cap - len, "%s%s %d/255%s", open, paramNames[p], adsr_sustain, close);
  } else {
    unsigned int ms = (p == P_ATTACK) ? adsr_attack : (p == P_DECAY) ? adsr_decay : adsr_release;
    n = snprintf(buf + len, cap - len, "%s%s %u ms%s", open, paramNames[p], ms, close);
  }
  if (n < 0) return len;
  len += (size_t)n;
  return (len < cap) ? len : cap - 1;
}

// Print a label plus all four ADSR values on one line, e.g.
//   CLICK:   Attack 50 ms  [Decay 100 ms]  Sustain 150/255  Release 300 ms
//   TURN +:  Attack 50 ms  [Decay 112 ms]  Sustain 150/255  Release 300 ms
// The whole line is built first and sent in ONE write, so the audio loop is held up
// for a single USB transfer instead of dozens of tiny ones.
void reportValue(const char* tag) {
#if SERIAL_FEEDBACK
  if (!Serial) return;                              // nobody listening
  char buf[128];
  size_t len = (size_t)snprintf(buf, sizeof(buf), "%s:  ", tag);
  for (int p = 0; p < NUM_PARAMS; p++) {
    len = appendParam(buf, len, sizeof(buf) - 2, (Param)p);
    if (p < NUM_PARAMS - 1 && len + 2 < sizeof(buf) - 2) {
      buf[len++] = ' ';
      buf[len++] = ' ';
      buf[len] = 0;
    }
  }
  buf[len++] = '\n';
  Serial.write((const uint8_t*)buf, len);
#endif
}