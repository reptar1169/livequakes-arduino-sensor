// livequakes_arduino_sensor.ino -- Arduino Uno R4 WiFi port of the LiveQuakes
// Pico seismometer firmware. Faithfully ported from the tuned, working
// MicroPython version (livequakes-pico-sensor/main.py) -- same algorithm,
// same tunable values, same comments explaining *why* each one is set the
// way it is. If you're tuning this board, the companion repo's README has
// the full story of how these values were arrived at.
//
// What this does: polls the LSM6DSOX as fast as I2C allows, and runs a
// classic seismology-style STA/LTA (short-term-average / long-term-average)
// trigger on the deviation of the acceleration vector's magnitude from its
// resting value. STA/LTA is what real seismometer software (e.g. ObsPy's
// recursive_sta_lta) uses too: a short EMA tracks "what's happening right
// now," a long EMA tracks "the ambient noise floor," and a trigger fires
// when the ratio between them spikes -- which adapts to your specific
// mounting location's normal vibration level instead of using one fixed
// threshold that might be too twitchy in a noisy spot or too dead in a
// quiet one.
//
// Using the acceleration vector's *magnitude* (not a single axis) means the
// sensor doesn't need to be mounted perfectly level or in any particular
// orientation -- at rest, |x,y,z| is always ~1g regardless of which way is
// "up" for the board.

#include <Wire.h>
#include <WiFiS3.h>
#include <R4HttpClient.h>
#include "lsm6dsox.h"
#include "config.h"

// ---- Tunables ---------------------------------------------------------
static const float STA_TAU_S = 0.5f;        // short-term average time constant (seconds)
static const float LTA_TAU_S = 30.0f;        // long-term average time constant (seconds)
static const float BASELINE_TAU_S = 120.0f;  // very slow EMA tracking the resting ~1g offset
static const unsigned long WARMUP_S = 90;    // ignore triggers for this long after boot, while STA/LTA settle

// STA/LTA ratio that starts an event. On the reference Pico board, idle
// ratio settled around 1.0-1.5 at rest, and 4.0 was the confirmed-good
// value there. This Arduino board measured quieter -- idle ratio mostly
// 0.85-1.2, with rare brief spikes up to ~1.8 -- so 3.0 leaves solid
// headroom (~65% margin above the observed noise ceiling) while being
// meaningfully more sensitive to a genuine small/weak tremor than 4.0 was.
// Watch DEBUG_STATUS if your own board's idle noise looks different.
static const float TRIGGER_RATIO = 3.0f;
// STA/LTA ratio that ends an event -- comfortably below TRIGGER_RATIO and
// above the ~1.0-1.5 idle range, so a real event fully de-triggers once it
// settles back to normal instead of flapping.
static const float DETRIGGER_RATIO = 1.3f;
static const int TRIGGER_CONFIRM_SAMPLES = 3;  // consecutive over-threshold samples required to fire
// Basic floor against instant one-sample blips; note that STA smoothing
// itself stretches a brief tap into a longer-looking event (a single knock
// can still end up reported as ~1s long), so this alone won't cleanly
// separate "someone bumped the table" from a real quake -- amplitude is the
// more reliable signal for that: a tap is a low peak-g event, a real quake
// is not.
static const unsigned long MIN_EVENT_MS = 150;
static const float AMPLITUDE_SCALE = 3000.0f;  // peak g-deviation * this = reported amplitude (0-1000, clipped)
static const bool DEBUG_STATUS = true;  // print the live STA/LTA ratio every few seconds -- turn
// this on while tuning so you can see how close ambient noise sits to
// TRIGGER_RATIO, then turn it off (or just ignore the extra print) once happy.
static const unsigned long DEBUG_STATUS_INTERVAL_S = 3;

// ---- Impulsive-event rejection (door slams, taps, footsteps) ------------
// STA/LTA amplitude alone can't tell a sharp mechanical knock from a real
// tremor -- a knock can produce just as high (often higher) peak-g as a
// gentle real shake. The real physical difference is duration/shape: a
// knock is a single brief impulse that the board's structure absorbs and
// stops ringing from almost immediately, while real ground shaking keeps
// the raw signal meaningfully elevated for a sustained stretch (multiple
// oscillation cycles), not just one spike. STA smoothing itself can't be
// used to tell these apart -- it stretches a single sharp knock into a
// ~1s-long-looking event on its own -- so this checks the *raw* deviation
// signal directly, before STA/LTA smoothing blurs the two together.
static const float RAW_ELEVATED_MULT = 2.0f;  // a raw sample counts as "elevated" once dev
// exceeds this multiple of the (frozen, pre-event) lta noise floor
static const unsigned long SUSTAINED_MS = 200;  // raw dev must stay elevated for at least this many
// consecutive milliseconds somewhere during the event to be treated as real
// shaking rather than a single impulsive knock. This is the main knob to
// retune here -- if real small tremors are getting rejected as "impulsive,"
// lower it; if taps/door slams still slip through, raise it.
// -------------------------------------------------------------------------

// IMPORTANT while testing: WARMUP_S above only blocks *triggering* -- the
// LTA (ambient noise floor) and baseline keep updating the entire time,
// warmup included. If you shake the board hard during those first 90s to see
// if it "works," that shake gets absorbed into LTA as if it were normal
// background noise, which raises your effective threshold for the next
// ~30-90s (LTA's own time constant) even after warmup ends -- so a second
// test shake right after can look like it "doesn't trigger" when really the
// first shake poisoned the baseline. Power-cycle, leave it completely still
// for the full warmup, *then* do your test shake.

// First HTTPS request after boot (or after a while idle) can fail once with
// a low-level socket error even when WiFi/DNS/TLS are all fine -- this has
// been observed in practice on the Pico build and isn't specific to that
// board, so a real trigger gets a couple of quick retries rather than being
// dropped.
static const int REPORT_RETRIES = 3;
static const unsigned long REPORT_RETRY_DELAY_MS = 1500;

// WiFi reconnection. This runs unattended for days/weeks at a time, so it
// needs to get its own network connection back without anyone noticing it
// dropped -- rather than only trying to reconnect reactively, right when an
// event needs reporting (which risks losing that one report to however long
// reconnecting takes). WIFI_RESET_AFTER_MS is a last-resort fallback: if
// WiFi stays down this long despite repeated reconnect attempts, something
// about the WiFi co-processor itself is likely wedged (a known quirk on some
// boards), and a full reset recovers it rather than leaving the station
// silently offline indefinitely.
static const unsigned long WIFI_RECONNECT_INTERVAL_MS = 15000; // try again at most this often while down
static const unsigned long WIFI_RESET_AFTER_MS = 15UL * 60 * 1000; // reset if still down after this long

LSM6DSOX sensor;
WiFiSSLClient wifiSslClient;  // R4HttpClient's README: this must always be declared globally
R4HttpClient http;

float baseline = 1.0f;
float sta = 0.0f;
float lta = 0.0f;
bool triggered = false;
unsigned long triggerStart = 0;
float peakDev = 0.0f;
int confirmCount = 0;
float elevatedRunMs = 0.0f;
float maxElevatedRunMs = 0.0f;

unsigned long bootTime = 0;
unsigned long lastT = 0;
unsigned long lastDebugPrint = 0;

unsigned long wifiDownSince = 0; // 0 means "currently connected" (or not yet tracked)
unsigned long lastWifiAttempt = 0;

static inline float emaAlpha(float dt, float tau) {
  return dt / (tau + dt);
}

void connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;
  Serial.println("Connecting to WiFi...");
  // Clearing any half-open prior connection before re-trying has fixed
  // reconnect-gets-stuck cases on other WiFiS3-based sketches -- cheap
  // insurance, and a no-op if there was nothing to clear.
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  for (int i = 0; i < 30 && WiFi.status() != WL_CONNECTED; i++) {
    delay(1000);
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("WiFi connected: ");
    Serial.println(WiFi.localIP());
    wifiDownSince = 0;
  } else {
    Serial.println("WiFi did not connect -- check config.h. Will retry before the next report.");
  }
}

// Non-blocking -- call once per loop() iteration. Kicks off a reconnect at
// most once every WIFI_RECONNECT_INTERVAL_MS while disconnected (so WiFi is
// usually already back by the time a real trigger needs to report, instead
// of making that moment wait out a fresh connect attempt), and resets the
// board as a last resort if it's been down continuously for too long.
void maintainWiFi() {
  unsigned long now = millis();
  if (WiFi.status() == WL_CONNECTED) {
    wifiDownSince = 0;
    return;
  }
  if (wifiDownSince == 0) wifiDownSince = now;
  if (now - wifiDownSince > WIFI_RESET_AFTER_MS) {
    Serial.println("WiFi has been down for too long -- resetting the board to recover.");
    Serial.flush();
    delay(100);
    NVIC_SystemReset();
  }
  if (now - lastWifiAttempt < WIFI_RECONNECT_INTERVAL_MS) return;
  lastWifiAttempt = now;
  Serial.println("WiFi disconnected -- reconnecting in the background...");
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

// Returns true and fills responseOut on success; false on a transport-level
// failure (caller handles retries).
bool postEvent(float amplitude, unsigned long durationMs, String &responseOut) {
  char body[96];
  snprintf(body, sizeof(body), "{\"amplitude\":%.2f,\"durationMs\":%lu}",
           amplitude, durationMs);

  http.begin(wifiSslClient, INGEST_URL, INGEST_PORT);
  http.setTimeout(5000);
  http.addHeader("Content-Type: application/json");
  http.addHeader(String("X-Api-Key: ") + STATION_API_KEY);

  int statusCode = http.POST(body);
  if (statusCode <= 0) {
    // R4HttpClient returns a negative error code (connection refused, lost,
    // etc.) on a transport-level failure rather than throwing -- treat that
    // as the retryable failure case, same role as the Python version's
    // exception catch.
    http.close();
    return false;
  }
  responseOut = String(statusCode) + " " + http.getBody();
  http.close();
  return true;
}

void reportEvent(float amplitude, unsigned long durationMs) {
  if (WiFi.status() != WL_CONNECTED) connectWiFi();
  for (int attempt = 1; attempt <= REPORT_RETRIES; attempt++) {
    String response;
    if (postEvent(amplitude, durationMs, response)) {
      Serial.print("Reported event: ");
      Serial.println(response);
      return;
    }
    Serial.print("Report attempt ");
    Serial.print(attempt);
    Serial.print("/");
    Serial.print(REPORT_RETRIES);
    Serial.println(" failed");
    if (attempt < REPORT_RETRIES) delay(REPORT_RETRY_DELAY_MS);
  }
  Serial.print("Giving up on this report after ");
  Serial.print(REPORT_RETRIES);
  Serial.println(" attempts.");
}

void setup() {
  Serial.begin(115200);
  delay(1000);  // brief grace period for USB serial to enumerate; doesn't block operation if no monitor is attached

  connectWiFi();

  Wire.begin();
  Wire.setClock(400000);
  if (!sensor.begin()) {
    Serial.println("LSM6DSOX init failed -- check wiring. Halting.");
    while (true) delay(1000);
  }
  Serial.println("LSM6DSOX ready.");

  // Calibrate the resting baseline from real readings instead of assuming
  // exactly 1.000g. Board tilt and per-unit sensor offset error mean the
  // true resting |acceleration| is almost never exactly 1g -- starting from
  // a wrong guess creates a large fake "dev" that BASELINE_TAU_S (120s)
  // takes a long time to settle out of, which swamps the real ambient noise
  // floor for minutes and makes low-ratio tuning meaningless during that
  // window. Don't touch the board during this 1s calibration.
  Serial.println("Calibrating resting baseline (keep the board still)...");
  double calibSum = 0.0;
  unsigned long calibN = 0;
  unsigned long calibStart = millis();
  while (millis() - calibStart < 1000) {
    float cx, cy, cz;
    sensor.acceleration(cx, cy, cz);
    calibSum += sqrt((double)(cx * cx + cy * cy + cz * cz));
    calibN++;
  }
  baseline = (float)(calibSum / calibN);
  Serial.print("Baseline calibrated: ");
  Serial.print(baseline, 5);
  Serial.print("g (");
  Serial.print(calibN);
  Serial.print(" samples). Warming up for ");
  Serial.print(WARMUP_S);
  Serial.println("s...");

  bootTime = millis();
  lastT = bootTime;
  lastDebugPrint = bootTime;
}

void loop() {
  maintainWiFi();

  float x, y, z;
  sensor.acceleration(x, y, z);
  float mag = sqrt(x * x + y * y + z * z);

  unsigned long now = millis();
  float dt = (now - lastT) / 1000.0f;  // unsigned subtraction wraps correctly even across millis() rollover
  lastT = now;
  if (dt <= 0) return;

  float dev = fabs(mag - baseline);

  sta += (dev - sta) * emaAlpha(dt, STA_TAU_S);
  if (!triggered) {
    // Freeze LTA/baseline while an event is in progress, so a real
    // earthquake doesn't get absorbed into "the new normal" mid-shake.
    lta += (dev - lta) * emaAlpha(dt, LTA_TAU_S);
    baseline += (mag - baseline) * emaAlpha(dt, BASELINE_TAU_S);
  }

  // NOTE: this guard used to sit at 0.0005 on the Pico build -- fine back
  // when a baseline seeding bug made lta run 10-20x too high, but with
  // baseline calibrated correctly, real quiet-room lta legitimately settles
  // well below that old floor, which would force ratio to a permanent 0.00
  // and make triggering impossible. This value only needs to be small
  // enough to dodge a literal divide-by-near-zero at boot.
  float ratio = (lta > 0.00002f) ? (sta / lta) : 0.0f;
  bool warmedUp = (now - bootTime) > WARMUP_S * 1000UL;

  if (DEBUG_STATUS && !triggered) {
    if (now - lastDebugPrint >= DEBUG_STATUS_INTERVAL_S * 1000UL) {
      lastDebugPrint = now;
      Serial.print("status: ratio=");
      Serial.print(ratio, 2);
      Serial.print(" sta=");
      Serial.print(sta, 5);
      Serial.print(" lta=");
      Serial.print(lta, 5);
      Serial.print(" dev=");
      Serial.print(dev, 5);
      Serial.println(warmedUp ? "" : " (warming up)");
    }
  }

  if (!triggered) {
    if (warmedUp && ratio > TRIGGER_RATIO) {
      confirmCount++;
      if (confirmCount >= TRIGGER_CONFIRM_SAMPLES) {
        triggered = true;
        triggerStart = now;
        peakDev = dev;
        elevatedRunMs = 0.0f;
        maxElevatedRunMs = 0.0f;
        Serial.print("TRIGGER (ratio=");
        Serial.print(ratio, 2);
        Serial.println(")");
      }
    } else {
      confirmCount = 0;
    }
  } else {
    peakDev = max(peakDev, dev);

    if (dev > lta * RAW_ELEVATED_MULT) {
      elevatedRunMs += dt * 1000.0f;
    } else {
      elevatedRunMs = 0.0f;
    }
    maxElevatedRunMs = max(maxElevatedRunMs, elevatedRunMs);

    if (ratio < DETRIGGER_RATIO) {
      unsigned long durationMs = now - triggerStart;
      triggered = false;
      confirmCount = 0;
      bool isImpulsive = maxElevatedRunMs < SUSTAINED_MS;
      Serial.print("de-trigger: peak=");
      Serial.print(peakDev, 4);
      Serial.print("g duration=");
      Serial.print(durationMs);
      Serial.print("ms sustained=");
      Serial.print((unsigned long)maxElevatedRunMs);
      Serial.print("ms");
      if (isImpulsive) {
        Serial.println(" -> IMPULSIVE, not reporting (looks like a knock/door/tap)");
      } else {
        Serial.println();
      }
      if (durationMs >= MIN_EVENT_MS && !isImpulsive) {
        float amplitude = min(1000.0f, peakDev * AMPLITUDE_SCALE);
        reportEvent(amplitude, durationMs);
      }
    }
  }
}
