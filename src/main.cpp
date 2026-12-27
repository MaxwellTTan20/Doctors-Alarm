
#include <Arduino.h>
#include <esp_system.h>
#include <SPI.h>
#include <SD.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <TM1637Display.h>
#include <TJpg_Decoder.h>
#include <AudioFileSourcePROGMEM.h>
#include <AudioFileSourceSD.h>
#include <new>
#include <AudioGeneratorMP3.h>
#include <AudioOutputI2S.h>
#include <AudioOutput.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <atomic>

// ========== PIN DEFINITIONS ==========

constexpr int TFT_CS  = 5;
constexpr int TFT_DC  = 17;
constexpr int TFT_RST = 16;

constexpr int BTN_PINS[4] = {13, 12, 4, 15};

constexpr int ENC_CLK = 32;
constexpr int ENC_DT  = 33;
constexpr int ENC_SW  = 14;

constexpr int TM_CLK = 21;
constexpr int TM_DIO = 22;

constexpr int SD_CS   = 2;
constexpr int SD_SCK  = 18;
constexpr int SD_MISO = 19;
constexpr int SD_MOSI = 23;

// MAX98357A I2S amplifier
constexpr int AMP_BCLK = 26;
constexpr int AMP_LRC  = 25;
constexpr int AMP_DIN  = 27;

// ========== DEVICES ==========

Adafruit_ST7735 tft(TFT_CS, TFT_DC, TFT_RST);
TM1637Display tmDisplay(TM_CLK, TM_DIO);

// ========== CLOCK SETTINGS ==========

constexpr int MINUTES_PER_DAY = 1440;

constexpr unsigned long MINUTE_MS = 60000;
constexpr unsigned long HOLD_MS = 3000;
constexpr unsigned long CLOCK_BLINK_MS = 500;
constexpr unsigned long ALARM_BLINK_MS = 125;

enum ClockMode {
  NORMAL,
  SET_CLOCK,
  SET_ALARM
};

ClockMode mode = NORMAL;

int clockMinutes = 720;
int alarmMinutes = 420;
int editingMinutes = 0;

bool alarmEnabled = false;
bool alarmRinging = false;

// Four-button alarm toggle (only outside the active quiz).
constexpr unsigned long ALARM_TOGGLE_HOLD_MS = 2000;
constexpr unsigned long ALARM_NOTICE_MS = 1600;
bool alarmToggleTiming = false;
bool alarmToggleLatched = false;
bool alarmNoticeVisible = false;
unsigned long alarmToggleStart = 0;
unsigned long alarmNoticeStart = 0;

unsigned long lastMinuteTick = 0;

// ========== DISPLAY BRIGHTNESS SETTINGS ==========
//                       K1   K2   K3  K4
constexpr uint8_t TFT_BRIGHTNESS_PERCENT[4] = {100, 35,  8,  0};
constexpr uint8_t CLOCK_BRIGHTNESS[4]       = {  5,  3,  1,  0};
// TM1637: 0 = dimmest visible, 7 = brightest. K4 turns it OFF separately.
// TFT: 100 = original image; 0 = black (physical backlight stays powered).
constexpr uint8_t DISPLAY_NORMAL = 0; // K1
constexpr uint8_t DISPLAY_OFF = 3;    // K4
uint8_t brightnessLevel = DISPLAY_NORMAL;

bool blinkVisible = true;
unsigned long lastBlink = 0;

// ========== BUTTON STATE ==========

bool swPressed = false;
bool lastRawSW = false;
bool longPressHandled = false;

unsigned long pressStart = 0;
unsigned long lastSWChange = 0;

// ========== ENCODER STATE ==========

volatile int encoderDelta = 0;
volatile int encoderAccumulator = 0;
volatile uint8_t previousAB = 0;

portMUX_TYPE encoderMux = portMUX_INITIALIZER_UNLOCKED;

DRAM_ATTR const int8_t transitionTable[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

void IRAM_ATTR encoderISR() {
  portENTER_CRITICAL_ISR(&encoderMux);

  uint8_t currentAB =
    (digitalRead(ENC_CLK) << 1) |
     digitalRead(ENC_DT);

  uint8_t index = (previousAB << 2) | currentAB;

  encoderAccumulator += transitionTable[index];
  previousAB = currentAB;

  if (encoderAccumulator >= 4) {
    encoderDelta++;
    encoderAccumulator = 0;
  } else if (encoderAccumulator <= -4) {
    encoderDelta--;
    encoderAccumulator = 0;
  }

  portEXIT_CRITICAL_ISR(&encoderMux);
}

// ========== PHOTO VIEWER STATE ==========

bool sdReady = false;

constexpr int MAX_PHOTOS = 100;

String photoPaths[MAX_PHOTOS];

int photoCount = 0;
int currentPhoto = 0;
constexpr unsigned long PHOTO_SETTLE_MS = 150;
bool photoPending = false;
unsigned long lastPhotoMovement = 0;

uint16_t imageWidth = 0;
uint16_t imageHeight = 0;

int fittedWidth = 0;
int fittedHeight = 0;

int imageOffsetX = 0;
int imageOffsetY = 0;

// Temporary buffer for resized pixel rows
uint16_t resizedRow[160];

// ========== UI SOUND ==========
// Diagnostic: leave false for the first SD/photo test; set true to restore UI beeps.
constexpr bool ENABLE_UI_BEEPS = true;
constexpr char BEEP_PATH[] = "/sounds/beep.mp3";
constexpr float BEEP_GAIN = 0.65f;  // 0.0 = mute, 1.0 = full volume
constexpr size_t MAX_BEEP_BYTES = 48 * 1024;
std::atomic<bool> beepBusy{false};
std::atomic<bool> alarmAudioPriority{false};
uint8_t* beepData = nullptr;
size_t beepSize = 0;
QueueHandle_t beepQueue = nullptr;

// The beep task uses RAM only, never the shared SPI bus.
// Alarm playback takes exclusive ownership of I2S after this task releases it.
void beepTask(void*) {
  uint8_t request;
  for (;;) {
    if (xQueueReceive(beepQueue, &request, portMAX_DELAY) != pdTRUE) continue;
    if (alarmAudioPriority.load()) {
      beepBusy.store(false);
      continue;
    }
    // Keep the busy flag set until all audio objects have been cleaned up.
    {
      AudioFileSourcePROGMEM source(beepData, beepSize);
      AudioOutputI2S output;
      output.SetPinout(AMP_BCLK, AMP_LRC, AMP_DIN);
      output.SetGain(BEEP_GAIN);
      output.SetOutputModeMono(true);
      AudioGeneratorMP3 decoder;
      if (decoder.begin(&source, &output)) {
        while (!alarmAudioPriority.load() && decoder.isRunning() && decoder.loop()) {
          vTaskDelay(1);
        }
        if (!alarmAudioPriority.load() && decoder.isRunning()) output.flush();
        decoder.stop();
      } else {
        Serial.println("Beep: MP3 playback could not start");
        output.stop();
      }
    }
    beepBusy.store(false);
  }
}

void requestBeep() {
  if (!ENABLE_UI_BEEPS || !beepQueue || alarmAudioPriority.load()) return;
  // Drop new requests while a beep is pending or playing.
  // Reserve the slot atomically before notifying the other CPU core.
  bool expected = false;
  if (!beepBusy.compare_exchange_strong(expected, true)) return;
  const uint8_t request = 1;
  if (xQueueSend(beepQueue, &request, 0) != pdTRUE) {
    beepBusy.store(false);
  }
}

void loadBeep() {
  if (!ENABLE_UI_BEEPS || !sdReady) return;
  File file = SD.open(BEEP_PATH);
  if (!file || file.isDirectory()) {
    Serial.println("Beep missing: /sounds/beep.mp3");
    return;
  }
  size_t size = file.size();
  if (size == 0 || size > MAX_BEEP_BYTES) {
    file.close();
    Serial.println("Beep must be a nonempty MP3 under 48 KiB");
    return;
  }
  beepData = static_cast<uint8_t*>(malloc(size));
  if (!beepData) {
    file.close();
    Serial.println("Not enough RAM for beep");
    return;
  }
  size_t received = file.read(beepData, size);
  file.close();
  if (received != size) {
    free(beepData);
    beepData = nullptr;
    Serial.println("Beep read failed");
    return;
  }
  beepSize = size;
  beepQueue = xQueueCreate(1, sizeof(uint8_t));
  if (!beepQueue ||
      xTaskCreatePinnedToCore(beepTask, "uiBeep", 8192, nullptr, 2,
                             nullptr, 0) != pdPASS) {
    if (beepQueue) vQueueDelete(beepQueue);
    beepQueue = nullptr;
    free(beepData);
    beepData = nullptr;
    beepSize = 0;
    Serial.println("Beep task initialization failed");
    return;
  }
  Serial.printf("Beep cached: %u bytes\n", (unsigned)beepSize);
}

// ========== ALARM / QUIZ AUDIO ==========
// One live MP3 decoder and one predecoded PCM effect share a single I2S output.
// All SD/TFT access stays on the Arduino main loop (no competing SPI tasks).
constexpr float ALARM_GAIN = 1.0f;
constexpr char ALARM_PATH[] = "/sounds/amazing.mp3";
constexpr char INCORRECT_PATH[] = "/sounds/incorrect.mp3";
constexpr char CONGRATS_PATH[] = "/sounds/congratulations.mp3";
constexpr char KERMIT_PATH[] = "/sounds/kermit_alarm.mp3";
constexpr unsigned long ALARM_RETRY_MS = 2000;
constexpr int MIX_RATE = 44100;
constexpr unsigned PCM_CAPACITY = 2048; // 4 KiB background PCM FIFO

// Decode each file at its own sample rate. Convert to a fixed-rate mono
// stream using a fractional sample counter (no assumptions about MP3 rates).
class MixInput : public AudioOutput {
public:
  void clear() {
    head = tail = used = 0;
    sourceRate = MIX_RATE;
    sourceChannels = 2;
    phase = 0;
    produced = 0;
  }
  bool begin() override { return true; }
  bool stop() override { return true; } // Keep decoded tail for playback.
  bool SetRate(int rate) override {
    if (rate <= 0 || rate > 192000) return false;
    if (sourceRate != rate) {
      sourceRate = rate;
      phase = 0;
    }
    return true;
  }
  bool SetChannels(int channels) override {
    if (channels != 1 && channels != 2) return false;
    sourceChannels = channels;
    return true;
  }
  bool ConsumeSample(int16_t sample[2]) override {
    unsigned nextPhase = phase + MIX_RATE;
    unsigned copies = nextPhase / sourceRate;
    // Returning false tells the MP3 decoder to retry the SAME sample.
    // Do not advance the phase or FIFO if there's insufficient room.
    if (copies > PCM_CAPACITY - used) return false;
    phase = nextPhase % sourceRate;
    int16_t mono = sourceChannels == 1 ? sample[0] :
      static_cast<int16_t>((static_cast<int32_t>(sample[0]) + sample[1]) / 2);
    for (unsigned i = 0; i < copies; ++i) {
      pcm[tail] = mono;
      tail = (tail + 1) % PCM_CAPACITY;
      ++used;
      ++produced;
    }
    return true;
  }
  unsigned available() const { return used; }
  uint32_t totalProduced() const { return produced; }
  int16_t peek() const { return used ? pcm[head] : 0; }
  void pop() {
    if (used) {
      head = (head + 1) % PCM_CAPACITY;
      --used;
    }
  }
private:
  int16_t pcm[PCM_CAPACITY];
  unsigned head = 0, tail = 0, used = 0;
  int sourceRate = MIX_RATE, sourceChannels = 2;
  unsigned phase = 0;
  uint32_t produced = 0;
};

class MixedMP3Track {
public:
  MixInput samples;
  bool active() const { return decoder || samples.available(); }

  bool start(const char* path) {
    cancel();
    if (!sdReady) {
      Serial.printf("SD unavailable: %s\n", path);
      return false;
    }
    digitalWrite(TFT_CS, HIGH);
    source = new (std::nothrow) AudioFileSourceSD(path);
    if (!source || !source->isOpen() || !source->getSize()) {
      Serial.printf("Audio missing or empty: %s\n", path);
      cancel();
      return false;
    }
    decoder = new (std::nothrow) AudioGeneratorMP3();
    if (!decoder || !decoder->begin(source, &samples)) {
      Serial.printf("MP3 failed to start: %s (free heap: %u)\n",
                    path, (unsigned)ESP.getFreeHeap());
      cancel();
      return false;
    }
    Serial.printf("Playing: %s\n", path);
    return true;
  }

  void refill() {
    // Low watermark: keep the FIFO ahead of hardware playback.
    if (!decoder || samples.available() >= PCM_CAPACITY / 2) return;
    if (!decoder->isRunning() || !decoder->loop()) {
      // Free the decoder at EOF but keep its remaining PCM samples.
      closeDecoder();
    }
  }

  void cancel() {
    closeDecoder();
    samples.clear();
  }

private:
  AudioFileSourceSD* source = nullptr;
  AudioGeneratorMP3* decoder = nullptr;

  void closeDecoder() {
    if (decoder && decoder->isRunning()) decoder->stop();
    if (source && source->isOpen()) source->close();
    delete decoder;
    delete source;
    decoder = nullptr;
    source = nullptr;
  }
};

// The incorrect sound is converted off-device to signed 16-bit mono PCM
// at 22050 Hz. The ESP32 opens existing files read-only, never creating
// or deleting an SD cache. One live MP3 decoder still handles alarm music.
constexpr int EFFECT_RATE = MIX_RATE / 2;
constexpr size_t EFFECT_RAM_LIMIT = 48 * 1024;
constexpr char EFFECT_CACHE_PATH[] = "/sounds/incorrect.pcm";

class CachedIncorrectAudio {
public:
  void prepare() {
    if (!sdReady) return;
    digitalWrite(TFT_CS, HIGH);
    File input = SD.open(EFFECT_CACHE_PATH, FILE_READ);
    if (!input || input.isDirectory() || input.size() < 64 || (input.size() % 2)) {
      Serial.println("Incorrect sound missing or invalid: /sounds/incorrect.pcm");
      if (input) input.close();
      return;
    }
    totalBytes = input.size();

    // Use RAM for short effects when enough space remains for the live MP3.
    if (totalBytes <= EFFECT_RAM_LIMIT &&
        ESP.getFreeHeap() > totalBytes + 85 * 1024) {
      memory = static_cast<uint8_t*>(malloc(totalBytes));
      if (memory && input.read(memory, totalBytes) != totalBytes) {
        free(memory);
        memory = nullptr;
      }
    }
    input.close();
    Serial.printf("Incorrect audio READY: %u ms, %s, free heap %u\n",
                  (unsigned)(totalBytes / 2 * 1000ULL / EFFECT_RATE),
                  memory ? "RAM cache" : "SD PCM cache",
                  (unsigned)ESP.getFreeHeap());
  }

  void start() {
    cancel();
    if (!totalBytes) {
      Serial.println("Incorrect sound not ready; check startup messages");
      return;
    }
    if (!memory) {
      if (!stream) stream = SD.open(EFFECT_CACHE_PATH, FILE_READ);
      if (!stream || !stream.seek(0)) {
        Serial.println("Cannot read incorrect PCM cache");
        return;
      }
      chunkLength = chunkPosition = 0;
    }
    position = 0;
    repeat = 0;
    playing = true;
    refill();
    Serial.println("Incorrect effect triggered (alarm continues)");
  }

  void cancel() {
    playing = false;
    position = 0;
    repeat = 0;
  }

  void closeStream() {
    cancel();
    if (stream) stream.close();
  }

  bool available() const { return playing; }

  void refill() {
    if (!playing || memory || chunkPosition < chunkLength) return;
    if (position >= totalBytes) { playing = false; return; }
    size_t remaining = totalBytes - position;
    size_t wanted = remaining < sizeof(chunk) ? remaining : sizeof(chunk);
    chunkLength = stream.read(chunk, wanted);
    chunkPosition = 0;
    if (chunkLength != wanted || chunkLength < 2) {
      Serial.println("Incorrect PCM read failed");
      playing = false;
    }
  }

  int16_t peek() const {
    if (!playing) return 0;
    const uint8_t* p = memory ? memory + position : chunk + chunkPosition;
    return static_cast<int16_t>(static_cast<uint16_t>(p[0]) |
                                (static_cast<uint16_t>(p[1]) << 8));
  }

  void pop() {
    if (!playing) return;
    if (++repeat < 2) return; // 22.05 kHz PCM -> 44.1 kHz mixer.
    repeat = 0;
    position += 2;
    if (!memory) chunkPosition += 2;
    if (position >= totalBytes) playing = false;
  }
private:
  uint8_t* memory = nullptr;
  size_t totalBytes = 0, position = 0;
  File stream;
  uint8_t chunk[2048];
  size_t chunkLength = 0, chunkPosition = 0;
  unsigned repeat = 0;
  bool playing = false;
};

enum AlarmAudioStage {
  ALARM_AUDIO_IDLE,
  ALARM_AUDIO_REPEAT,
  ALARM_AUDIO_CONGRATS,
  ALARM_AUDIO_KERMIT,
  ALARM_AUDIO_DONE
};

AlarmAudioStage alarmAudioStage = ALARM_AUDIO_IDLE;
MixedMP3Track mainAudio;
CachedIncorrectAudio incorrectAudio;
AudioOutputI2S* alarmOutput = nullptr;
bool mainTrackStarted = false;
bool incorrectPending = false;
bool alarmTrackRetry = false;
unsigned long alarmTrackFailedAt = 0;

void releaseAlarmOutput(bool drain) {
  if (alarmOutput) {
    if (drain) alarmOutput->flush();
    alarmOutput->stop();
    delete alarmOutput;
    alarmOutput = nullptr;
  }
}

void setAlarmAudioStage(AlarmAudioStage stage) {
  // Called for actual alarm/success transitions only, never for wrong answers.
  mainAudio.cancel();
  incorrectAudio.closeStream();
  incorrectPending = false;
  mainTrackStarted = false;
  alarmTrackRetry = false;
  alarmAudioStage = stage;
  if (stage == ALARM_AUDIO_IDLE || stage == ALARM_AUDIO_DONE) {
    releaseAlarmOutput(stage == ALARM_AUDIO_DONE);
  }
}

void requestIncorrectSound() {
  if (alarmAudioStage == ALARM_AUDIO_REPEAT) {
    incorrectPending = true;
  }
}

const char* alarmTrackPath() {
  switch (alarmAudioStage) {
    case ALARM_AUDIO_REPEAT:   return ALARM_PATH;
    case ALARM_AUDIO_CONGRATS: return CONGRATS_PATH;
    case ALARM_AUDIO_KERMIT:   return KERMIT_PATH;
    default:                  return nullptr;
  }
}

bool ensureAlarmOutput() {
  if (alarmOutput) return true;
  alarmOutput = new (std::nothrow) AudioOutputI2S(0, 0, 16, 0);
  if (!alarmOutput) return false;
  alarmOutput->SetPinout(AMP_BCLK, AMP_LRC, AMP_DIN);
  alarmOutput->SetGain(ALARM_GAIN);
  alarmOutput->SetOutputModeMono(true);
  alarmOutput->SetChannels(2);
  alarmOutput->SetRate(MIX_RATE);
  if (!alarmOutput->begin()) {
    Serial.println("Alarm I2S output could not start");
    releaseAlarmOutput(false);
    return false;
  }
  return true;
}

void advanceSuccessAudio() {
  if (alarmAudioStage == ALARM_AUDIO_CONGRATS) {
    setAlarmAudioStage(ALARM_AUDIO_KERMIT);
  } else if (alarmAudioStage == ALARM_AUDIO_KERMIT) {
    setAlarmAudioStage(ALARM_AUDIO_DONE);
  }
}

void scheduleAlarmRetry() {
  alarmTrackRetry = true;
  alarmTrackFailedAt = millis();
}

bool retryWaiting() {
  return alarmTrackRetry && millis() - alarmTrackFailedAt < ALARM_RETRY_MS;
}

// Keep the background stream running; never reopen it for an incorrect answer.
void prepareMainAudio() {
  if (mainAudio.active()) return;
  if (mainTrackStarted) {
    bool decodedAudio = mainAudio.samples.totalProduced() > 32;
    mainTrackStarted = false;
    if (alarmAudioStage != ALARM_AUDIO_REPEAT) {
      advanceSuccessAudio();
      return;
    }
    if (!decodedAudio) scheduleAlarmRetry();
  }
  if (retryWaiting()) return;
  const char* path = alarmTrackPath();
  if (!path) return;
  alarmTrackRetry = false;
  mainTrackStarted = mainAudio.start(path);
  if (!mainTrackStarted) {
    if (alarmAudioStage == ALARM_AUDIO_REPEAT) scheduleAlarmRetry();
    else advanceSuccessAudio();
  }
}

int16_t mixSample(int16_t a, int16_t b) {
  // Unity gain for each recording, with peak saturation instead of
  // integer overflow when their combined level exceeds full scale.
  int32_t sum = static_cast<int32_t>(a) + b;
  if (sum > 32767) sum = 32767;
  if (sum < -32768) sum = -32768;
  return static_cast<int16_t>(sum);
}

void serviceAlarmAudio() {
  if (!alarmTrackPath() || beepBusy.load()) return;
  if (!alarmOutput && retryWaiting()) return;
  if (!ensureAlarmOutput()) {
    if (alarmAudioStage == ALARM_AUDIO_REPEAT) scheduleAlarmRetry();
    else advanceSuccessAudio();
    return;
  }

  if (incorrectPending) {
    incorrectPending = false;
    // Restart only the effect if another wrong answer is selected quickly.
    // The background file, decoder, FIFO and I2S output are untouched.
    incorrectAudio.start();
  }

  // Bound work per call so the quiz and clock remain responsive.
  // Hardware backpressure usually ends this loop much sooner.
  for (unsigned i = 0; i < PCM_CAPACITY; ++i) {
    if (!mainAudio.active()) prepareMainAudio();
    if (!alarmOutput || !alarmTrackPath()) return;

    mainAudio.refill();
    incorrectAudio.refill();
    // Reopen the background at natural EOF, not when a button is pressed.
    if (!mainAudio.samples.available() && !mainAudio.active()) {
      prepareMainAudio();
      if (!alarmOutput || !alarmTrackPath()) return;
      mainAudio.refill();
    }
    if (!mainAudio.samples.available() && !incorrectAudio.available()) break;

    int16_t mono = mixSample(mainAudio.samples.peek(), incorrectAudio.peek());
    int16_t stereo[2] = {mono, mono};
    // Only consume samples after the I2S driver has accepted them.
    if (!alarmOutput->ConsumeSample(stereo)) break;
    mainAudio.samples.pop();
    incorrectAudio.pop();
  }
}

// Independent debouncer for audible feedback. Alarm audio overrides UI beeps.
bool soundButtonRaw[4] = {};
bool soundButtonStable[4] = {};
unsigned long soundButtonChanged[4] = {};

void updateButtonSounds(unsigned long now) {
  for (int i = 0; i < 4; ++i) {
    bool pressed = digitalRead(BTN_PINS[i]) == LOW;
    if (pressed != soundButtonRaw[i]) {
      soundButtonRaw[i] = pressed;
      soundButtonChanged[i] = now;
    }
    if (pressed != soundButtonStable[i] &&
        now - soundButtonChanged[i] >= 30) {
      soundButtonStable[i] = pressed;
      if (pressed) requestBeep();
    }
  }
}

// The TFT backlight is not connected to a controllable GPIO in this wiring.
// Dim the RGB565 pixels instead, preserving their hue without changing pins.
uint16_t dimTftColor(uint16_t color) {
  uint8_t percent = TFT_BRIGHTNESS_PERCENT[brightnessLevel];
  if (percent >= 100) return color;
  uint16_t r = ((color >> 11) & 31) * percent / 100;
  uint16_t g = ((color >> 5) & 63) * percent / 100;
  uint16_t b = (color & 31) * percent / 100;
  return (r << 11) | (g << 5) | b;
}

// ========== JPEG RESIZING ==========

// Called automatically for each decoded JPEG block
bool jpegOutput(
  int16_t x,
  int16_t y,
  uint16_t w,
  uint16_t h,
  uint16_t* bitmap
) {
  if (imageWidth == fittedWidth && imageHeight == fittedHeight &&
      imageOffsetX == 0 && imageOffsetY == 0) {
    if (TFT_BRIGHTNESS_PERCENT[brightnessLevel] < 100) {
      // The JPEG decoder gives us a writable block which it reuses later.
      for (uint32_t i = 0; i < static_cast<uint32_t>(w) * h; ++i) {
        bitmap[i] = dimTftColor(bitmap[i]);
      }
    }
    tft.drawRGBBitmap(x, y, bitmap, w, h);
    return true;
  }

  // Calculate the corresponding destination area
  int dxStart =
    ((int32_t)x * fittedWidth + imageWidth - 1)
    / imageWidth;

  int dxEnd =
    ((int32_t)(x + w) * fittedWidth + imageWidth - 1)
    / imageWidth;

  int dyStart =
    ((int32_t)y * fittedHeight + imageHeight - 1)
    / imageHeight;

  int dyEnd =
    ((int32_t)(y + h) * fittedHeight + imageHeight - 1)
    / imageHeight;

  dxStart = max<int>(dxStart, -imageOffsetX);
  dxEnd = min<int>(dxEnd, (int)tft.width() - imageOffsetX);

  dyStart = max<int>(dyStart, -imageOffsetY);
  dyEnd = min<int>(dyEnd, (int)tft.height() - imageOffsetY);

  int rowWidth = dxEnd - dxStart;

  if (rowWidth <= 0 || dyEnd <= dyStart) {
    return true;
  }

  // Resize the decoded block using nearest-neighbor
  for (int dy = dyStart; dy < dyEnd; dy++) {

    int sourceY =
      ((int32_t)dy * imageHeight) / fittedHeight - y;

    sourceY = constrain(sourceY, 0, (int)h - 1);

    for (int dx = dxStart; dx < dxEnd; dx++) {

      int sourceX =
        ((int32_t)dx * imageWidth) / fittedWidth - x;

      sourceX = constrain(sourceX, 0, (int)w - 1);

      resizedRow[dx - dxStart] =
        dimTftColor(bitmap[sourceY * w + sourceX]);
    }

    tft.drawRGBBitmap(
      imageOffsetX + dxStart,
      imageOffsetY + dy,
      resizedRow,
      rowWidth,
      1
    );
  }

  return true;
}

// ========== PHOTO ERROR MESSAGE ==========

void showPhotoError(const char* message) {
  tft.fillScreen(ST77XX_BLACK);
  tft.setTextSize(1);
  tft.setTextWrap(true);

  tft.setTextColor(dimTftColor(ST77XX_RED));
  tft.setCursor(6, 35);
  tft.println("PHOTO ERROR");

  tft.setTextColor(dimTftColor(ST77XX_WHITE));
  tft.setCursor(6, 55);
  tft.println(message);

  Serial.println(message);
}

// ========== DISPLAY PHOTO ==========

void loadPhotos() {
  photoCount = 0;

  File folder = SD.open("/photos");

  if (!folder || !folder.isDirectory()) {
    Serial.println("Photos folder not found!");
    return;
  }

  File file = folder.openNextFile();

  while (file && photoCount < MAX_PHOTOS) {

    String name = String(file.name());

    // Extract filename
    name = name.substring(name.lastIndexOf('/') + 1);

    String lowerName = name;
    lowerName.toLowerCase();

    if (!file.isDirectory() &&
        !name.startsWith(".") &&
        (lowerName.endsWith(".jpeg") ||
         lowerName.endsWith(".jpg"))) {

      photoPaths[photoCount] = "/photos/" + name;

      Serial.println(photoPaths[photoCount]);

      photoCount++;
    }

    file.close();
    file = folder.openNextFile();
  }

  file.close();
  folder.close();

  currentPhoto = 0;
  for (int i = 0; i < photoCount; i++) {
    if (photoPaths[i] == "/photos/01.jpeg") {
      currentPhoto = i;
      break;
    }
  }

  Serial.printf("Found %d photos\n", photoCount);
}

bool renderPhoto() {
  tft.setRotation(3);
  tft.fillScreen(ST77XX_BLACK);

  if (!sdReady) {
    showPhotoError("SD card not detected");
    return false;
  }

  if (photoCount == 0) {
  showPhotoError("No photos found");
  return false;
  }

  currentPhoto = ((currentPhoto % photoCount) + photoCount) % photoCount;

  const char* PHOTO_PATH =
    photoPaths[currentPhoto].c_str();

  if (!SD.exists(PHOTO_PATH)) {
    showPhotoError("Photo not found");
    return false;
  }

  Serial.printf(
    "Showing photo %d/%d: %s\n",
    currentPhoto + 1,
    photoCount,
    PHOTO_PATH
  );

  imageWidth = 0;
  imageHeight = 0;

  // Read original image dimensions
  JRESULT result = TJpgDec.getSdJpgSize(
    &imageWidth,
    &imageHeight,
    PHOTO_PATH
  );

  if (result != JDR_OK ||
      imageWidth == 0 ||
      imageHeight == 0) {

    showPhotoError("Invalid JPEG image");
    return false;
  }

  // Calculate a uniform scale factor
  float scaleX =
    (float)tft.width() / imageWidth;

  float scaleY =
    (float)tft.height() / imageHeight;

  float scale = max(scaleX, scaleY);

  fittedWidth = max(1, (int)(imageWidth * scale));
  fittedHeight = max(1, (int)(imageHeight * scale));

  // Center image on TFT
  imageOffsetX = (tft.width() - fittedWidth) / 2;
  imageOffsetY = (tft.height() - fittedHeight) / 2;

  Serial.printf(
    "Original image: %u x %u\n",
    imageWidth,
    imageHeight
  );

  Serial.printf(
    "Fitted image: %d x %d\n",
    fittedWidth,
    fittedHeight
  );

  // Decode image at original resolution.
  // jpegOutput() handles resizing.
  TJpgDec.setJpgScale(1);

  result = TJpgDec.drawSdJpg(
    0,
    0,
    PHOTO_PATH
  );

  if (result != JDR_OK) {
    showPhotoError("JPEG decoding failed");
    return false;
  }
  return true;
}

// Recover from transient SD failures and try the requested photo again.
void showPhoto() {
  photoPending = false;
  if (alarmRinging) return; // Quiz owns the TFT.
  if (brightnessLevel == DISPLAY_OFF) {
    // No need to read photos from SD while the screen is black.
    tft.fillScreen(ST77XX_BLACK);
    return;
  }
  if (renderPhoto()) return;

  String wanted = (currentPhoto >= 0 && currentPhoto < photoCount)
                    ? photoPaths[currentPhoto] : String("/photos/01.jpeg");
  Serial.println("Recovering SD card...");
  digitalWrite(TFT_CS, HIGH);
  SD.end();
  digitalWrite(SD_CS, HIGH);
  delay(30);
  sdReady = SD.begin(SD_CS, SPI, 2000000);
  if (sdReady) {
    loadPhotos();
    for (int i = 0; i < photoCount; i++) {
      if (photoPaths[i] == wanted) { currentPhoto = i; break; }
    }
    if (renderPhoto()) return;
    // Skip an unreadable photo if another one is available.
    if (photoCount > 1) {
      currentPhoto = (currentPhoto + 1) % photoCount;
      renderPhoto();
    }
  } else {
    showPhotoError("SD unavailable. Turn to retry.");
  }
}

// ========== CLOCK FUNCTIONS ==========

int wrapTime(int minutes) {
  return ((minutes % MINUTES_PER_DAY)
          + MINUTES_PER_DAY) % MINUTES_PER_DAY;
}

int displayedMinutes() {
  if (mode != NORMAL) {
    return editingMinutes;
  }

  return clockMinutes;
}

uint8_t rotateDigit(uint8_t s) {
  return ((s & 0x07) << 3) |
         ((s & 0x38) >> 3) |
         (s & 0x40);
}

void updateClockDisplay() {
  tmDisplay.setBrightness(CLOCK_BRIGHTNESS[brightnessLevel],
                          brightnessLevel != DISPLAY_OFF);
  if (brightnessLevel == DISPLAY_OFF) {
    tmDisplay.clear(); // Send display-off state. Clock time still advances.
    return;
  }
  if ((mode != NORMAL || alarmRinging)
      && !blinkVisible) {

    tmDisplay.clear();
    return;
  }

  int value = displayedMinutes();

  int hours = value / 60;
  int minutes = value % 60;

  uint8_t digits[4] = {
    tmDisplay.encodeDigit(hours / 10),
    tmDisplay.encodeDigit(hours % 10),
    tmDisplay.encodeDigit(minutes / 10),
    tmDisplay.encodeDigit(minutes % 10)
  };

  uint8_t rotated[4];

  for (int i = 0; i < 4; i++) {
    rotated[3 - i] = rotateDigit(digits[i]);
  }

  rotated[1] |= 0x80;

  tmDisplay.setSegments(rotated);
}

// ========== ALARM QUIZ ==========

String quizQuestion;
String quizOptions[4];
int correctOption = -1;
bool wrongOption[4] = {};
bool answerRaw[4] = {};
bool answerStable[4] = {};
unsigned long answerChanged[4] = {};
bool quizSolved = false;
unsigned long solvedAt = 0;
unsigned long lastConfetti = 0;
int previousQuestion = -1;
int questionBoxHeight;
int answerRowHeight[2];

// Parse one line: question|A|B|C|D|correct letter.
bool parseQuizLine(String line, String fields[6]) {
  line.trim();
  int start = 0;
  for (int i = 0; i < 5; i++) {
    int end = line.indexOf('|', start);
    if (end < 0) return false;
    fields[i] = line.substring(start, end);
    fields[i].trim();
    if (!fields[i].length()) return false;
    start = end + 1;
  }
  fields[5] = line.substring(start);
  fields[5].trim();
  fields[5].toUpperCase();
  return fields[5].length() == 1 &&
         fields[5][0] >= 'A' && fields[5][0] <= 'D';
}

void loadRandomQuestion() {
  // Reservoir sampling: every valid question has equal probability.
  // Only one question is retained in RAM.
  int seen = 0;
  int index = 0;
  int selected = -1;
  File file;
  if (sdReady) file = SD.open("/quiz.txt");
  if (file) {
    while (file.available()) {
      String fields[6];
      if (!parseQuizLine(file.readStringUntil('\n'), fields)) continue;
      int thisIndex = index++;
      if (thisIndex == previousQuestion) continue;
      seen++;
      if (esp_random() % seen == 0) {
        quizQuestion = fields[0];
        for (int i = 0; i < 4; i++) quizOptions[i] = fields[i + 1];
        correctOption = fields[5][0] - 'A';
        selected = thisIndex;
      }
    }
    file.close();
  }
  previousQuestion = selected;
  if (selected < 0) {
    // Keep the alarm usable even if the SD file is missing or invalid.
    quizQuestion = "What is the formula for water?";
    quizOptions[0] = "CO2";
    quizOptions[1] = "H2O";
    quizOptions[2] = "NaCl";
    quizOptions[3] = "O2";
    correctOption = 1;
    Serial.println("No eligible quiz question; using fallback.");
  }
}

// Word wrap for the built-in 6x8 pixel font. Also used to measure
// the text before drawing, so all four choices fit on the display.
int wrappedText(const String& text, int x, int y, int columns,
                uint16_t color, bool draw) {
  int start = 0;
  int lines = 0;
  int length = text.length();
  while (start < length) {
    int end = min<int>(start + columns, length);
    if (end < length && text[end] != ' ') {
      int split = end;
      while (split > start && text[split] != ' ') split--;
      if (split > start) end = split;
    }
    if (draw) {
      tft.setTextColor(color);
      tft.setCursor(x, y + lines * 8);
      tft.print(text.substring(start, end));
    }
    lines++;
    start = end;
    while (start < length && text[start] == ' ') start++;
  }
  return lines * 8;
}

// Compact card layout for the 160 x 128 landscape display.
constexpr uint16_t QUIZ_BG = 0x0863;
constexpr uint16_t CARD_BG = 0x1947;
constexpr uint16_t CARD_BORDER = 0x5B2D;
constexpr uint16_t QUIZ_ACCENT = 0x5DFF;
constexpr int CARD_W = 75;
constexpr int CARD_GAP = 3;
constexpr int ANSWER_COLUMNS = 11;

void drawQuizOption(int i) {
  int row = i / 2;
  int x = 3 + (i % 2) * (CARD_W + CARD_GAP);
  int y = 15 + questionBoxHeight + CARD_GAP;
  if (row == 1) y += answerRowHeight[0] + CARD_GAP;
  int h = answerRowHeight[row];
  bool wrong = wrongOption[i];
  bool right = quizSolved && i == correctOption;
  uint16_t accent = wrong ? ST77XX_RED : right ? ST77XX_GREEN : QUIZ_ACCENT;
  uint16_t fill = wrong ? 0x3800 : right ? 0x0320 : CARD_BG;
  tft.fillRoundRect(x, y, CARD_W, h, 4, fill);
  tft.drawRoundRect(x, y, CARD_W, h, 4,
                    (wrong || right) ? accent : CARD_BORDER);
  tft.setTextColor(accent);
  tft.setCursor(x + 4, y + 3);
  tft.print("Option ");
  tft.print(i + 1);
  if (wrong) {
    tft.drawLine(x + 63, y + 3, x + 69, y + 9, accent);
    tft.drawLine(x + 69, y + 3, x + 63, y + 9, accent);
  } else if (right) {
    tft.drawLine(x + 62, y + 6, x + 65, y + 9, accent);
    tft.drawLine(x + 65, y + 9, x + 70, y + 3, accent);
  }
  wrappedText(quizOptions[i], x + 4, y + 13, ANSWER_COLUMNS,
              (wrong || right) ? accent : ST77XX_WHITE, true);
}

// Mark incorrect answers with a red border, label and X without repainting
// the whole answer card, which otherwise interrupts audio servicing.
void markWrongAnswerFast(int i) {
  int row = i / 2;
  int x = 3 + (i % 2) * (CARD_W + CARD_GAP);
  int y = 15 + questionBoxHeight + CARD_GAP;
  if (row == 1) y += answerRowHeight[0] + CARD_GAP;
  tft.drawRoundRect(x, y, CARD_W, answerRowHeight[row], 4, ST77XX_RED);
  tft.setCursor(x + 4, y + 3);
  tft.setTextColor(ST77XX_RED);
  tft.print("Option ");
  tft.print(i + 1);
  tft.drawLine(x + 63, y + 3, x + 69, y + 9, ST77XX_RED);
  tft.drawLine(x + 69, y + 3, x + 63, y + 9, ST77XX_RED);
}

void drawQuiz() {
  tft.setRotation(3);
  tft.fillScreen(QUIZ_BG);
  tft.setTextSize(1);
  tft.setTextWrap(false);
  tft.setTextColor(QUIZ_ACCENT);
  tft.setCursor(4, 3);
  tft.print("RISE N SHINE WITH AN EARLY QUIZ!!");
  tft.setCursor(112, 3);
  tft.print("K1-K4");

  questionBoxHeight = wrappedText(quizQuestion, 0, 0, 24,
                                  ST77XX_WHITE, false) + 8;
  for (int row = 0; row < 2; row++) {
    int a = wrappedText(quizOptions[row * 2], 0, 0, ANSWER_COLUMNS,
                        ST77XX_WHITE, false);
    int b = wrappedText(quizOptions[row * 2 + 1], 0, 0, ANSWER_COLUMNS,
                        ST77XX_WHITE, false);
    answerRowHeight[row] = max<int>(a, b) + 16;
  }
  int spare = 128 - 3 - 15 - questionBoxHeight - 2 * CARD_GAP
              - answerRowHeight[0] - answerRowHeight[1];
  if (spare > 0) {
    answerRowHeight[0] += spare / 2;
    answerRowHeight[1] += spare - spare / 2;
  }
  tft.fillRoundRect(3, 15, 154, questionBoxHeight, 4, CARD_BG);
  tft.drawRoundRect(3, 15, 154, questionBoxHeight, 4, QUIZ_ACCENT);
  wrappedText(quizQuestion, 8, 19, 24, ST77XX_WHITE, true);
  for (int i = 0; i < 4; i++) drawQuizOption(i);
}

void startQuiz() {
  // Alarm always restores normal brightness, including after success.
  brightnessLevel = DISPLAY_NORMAL;
  tmDisplay.setBrightness(CLOCK_BRIGHTNESS[DISPLAY_NORMAL], true);
  photoPending = false; // Cancel a queued photo change.
  // Preempt any ordinary beep; the alarm decoder waits for I2S to be released.
  alarmAudioPriority.store(true);
  setAlarmAudioStage(ALARM_AUDIO_REPEAT);
  quizSolved = false;
  for (int i = 0; i < 4; i++) wrongOption[i] = false;
  loadRandomQuestion();
  drawQuiz();
  // A button already held at alarm onset must be released first.
  for (int i = 0; i < 4; i++) {
    answerRaw[i] = answerStable[i] = digitalRead(BTN_PINS[i]) == LOW;
    answerChanged[i] = millis();
  }
  longPressHandled = true;
}

void updateQuiz(unsigned long now) {
  if (quizSolved) {
    // Show the green answer briefly, then animate colorful confetti.
    if (now - solvedAt >= 1600 && alarmAudioStage == ALARM_AUDIO_DONE) {
      setAlarmAudioStage(ALARM_AUDIO_IDLE);
      alarmAudioPriority.store(false);
      quizSolved = false;
      alarmRinging = false;
      mode = NORMAL;
      blinkVisible = true;
      longPressHandled = true;
      updateClockDisplay();
      showPhoto();
      return;
    }
    if (now - solvedAt >= 450 && now - solvedAt < 1600 &&
        now - lastConfetti >= 45) {
      lastConfetti = now;
      const uint16_t colors[] = {ST77XX_RED, ST77XX_GREEN, ST77XX_BLUE,
        ST77XX_YELLOW, ST77XX_CYAN, ST77XX_MAGENTA, ST77XX_WHITE};
      for (int j = 0; j < 12; j++) {
        int x = esp_random() % 157;
        int y = esp_random() % 125;
        tft.fillRect(x, y, 3, 3, colors[esp_random() % 7]);
      }
    }
    return;
  }
  for (int i = 0; i < 4; i++) {
    bool raw = digitalRead(BTN_PINS[i]) == LOW;
    if (raw != answerRaw[i]) {
      answerRaw[i] = raw;
      answerChanged[i] = now;
    }
    if (now - answerChanged[i] >= 30 && raw != answerStable[i]) {
      answerStable[i] = raw;
      if (!raw || wrongOption[i]) continue;
      if (i == correctOption) {
        quizSolved = true;
        solvedAt = now;
        lastConfetti = now;
        setAlarmAudioStage(ALARM_AUDIO_CONGRATS);
        drawQuizOption(i);
        return;
      }
      wrongOption[i] = true;
      requestIncorrectSound();
      serviceAlarmAudio();
      markWrongAnswerFast(i);
      serviceAlarmAudio();
    }
  }
}

// ========== ALARM ENABLE / DISABLE ==========

void showAlarmNotice() {
  tft.setRotation(3);
  tft.fillScreen(dimTftColor(QUIZ_BG));
  tft.setTextWrap(false);
  uint16_t color = dimTftColor(alarmEnabled ? ST77XX_GREEN : ST77XX_RED);
  tft.fillRoundRect(5, 22, 150, 84, 6, dimTftColor(CARD_BG));
  tft.drawRoundRect(5, 22, 150, 84, 6, color);
  tft.setTextSize(2);
  tft.setTextColor(color);
  tft.setCursor(50, 36);
  tft.print("ALARM");
  tft.setCursor(alarmEnabled ? 68 : 62, 57);
  tft.print(alarmEnabled ? "ON" : "OFF");
  tft.setTextSize(1);
  tft.setTextColor(dimTftColor(ST77XX_WHITE));
  tft.setCursor(20, 87);
  tft.print(alarmEnabled ? "Alarm is enabled" : "Alarm is disabled");
  alarmNoticeVisible = true;
  alarmNoticeStart = millis();
}

void updateAlarmToggle(unsigned long now) {
  bool allHeld = true;
  bool allReleased = true;
  for (int i = 0; i < 4; i++) {
    bool pressed = digitalRead(BTN_PINS[i]) == LOW;
    allHeld &= pressed;
    allReleased &= !pressed;
  }
  if (allReleased) alarmToggleLatched = false;

  if (alarmRinging || mode != NORMAL || !allHeld || alarmToggleLatched) {
    alarmToggleTiming = false;
  } else if (!alarmToggleTiming) {
    alarmToggleTiming = true;
    alarmToggleStart = now;
  } else if (now - alarmToggleStart >= ALARM_TOGGLE_HOLD_MS) {
    alarmEnabled = !alarmEnabled;
    alarmToggleLatched = true;
    alarmToggleTiming = false;
    showAlarmNotice();
    Serial.println(alarmEnabled ? "Alarm enabled" : "Alarm disabled");
  }

  if (alarmNoticeVisible && millis() - alarmNoticeStart >= ALARM_NOTICE_MS) {
    alarmNoticeVisible = false;
    if (!alarmRinging) showPhoto();
  }
}

// ========== DEFAULT-MODE BRIGHTNESS BUTTONS ==========
// Reuse the already-debounced K1-K4 state. A single press/release selects
// a fixed preset. Overlapping button presses do not change brightness.
uint8_t brightnessGestureMask = 0;
bool brightnessWaitRelease = false;

bool updateBrightnessButtons() {
  uint8_t rawMask = 0;
  uint8_t stableMask = 0;
  for (int i = 0; i < 4; ++i) {
    if (soundButtonRaw[i]) rawMask |= (1u << i);
    if (soundButtonStable[i]) stableMask |= (1u << i);
  }
  if (mode != NORMAL || alarmRinging || alarmNoticeVisible) {
    brightnessGestureMask = 0;
    brightnessWaitRelease = (rawMask | stableMask) != 0;
    return false;
  }
  if (brightnessWaitRelease) {
    if (!(rawMask | stableMask)) brightnessWaitRelease = false;
    return false;
  }
  // Start only after a debounced press, but include overlapping raw presses
  // to recognize the four-button shortcut even if not pressed simultaneously.
  if (stableMask || brightnessGestureMask) {
    brightnessGestureMask |= (stableMask | rawMask);
  }
  if (!brightnessGestureMask || rawMask || stableMask) return false;

  uint8_t completed = brightnessGestureMask;
  brightnessGestureMask = 0;
  if (completed & (completed - 1)) return false; // More than one K button.

  uint8_t selected = 0;
  while (!(completed & (1u << selected))) ++selected;
  if (brightnessLevel == selected) return false; // No toggle; already selected.
  brightnessLevel = selected;

  // Refresh the currently selected photo through the existing safe render path.
  photoPending = true;
  lastPhotoMovement = millis() - PHOTO_SETTLE_MS;
  Serial.printf("Brightness preset K%u\n", (unsigned)(brightnessLevel + 1));
  return true;
}

// ========== ROTARY BUTTON FUNCTIONS ==========

void resetBlink() {
  blinkVisible = true;
  lastBlink = millis();
}

void handleShortClick() {

  if (alarmRinging) {
    return; // Only a correct quiz answer dismisses the alarm.

  } else if (mode == NORMAL) {

    editingMinutes = alarmMinutes;
    mode = SET_ALARM;

  } else if (mode == SET_ALARM) {

    alarmMinutes = editingMinutes;
    alarmEnabled = true;
    mode = NORMAL;

  } else if (mode == SET_CLOCK) {

    clockMinutes = editingMinutes;
    lastMinuteTick = millis();
    mode = NORMAL;
  }

  resetBlink();
  updateClockDisplay();

}

void handleLongPress() {
  if (mode == NORMAL && !alarmRinging) {

    editingMinutes = clockMinutes;
    mode = SET_CLOCK;

    resetBlink();
    updateClockDisplay();

  }
}

// ========== SETUP ==========

void setup() {
  Serial.begin(115200);

  for (int i = 0; i < 4; i++) pinMode(BTN_PINS[i], INPUT_PULLUP);
  pinMode(ENC_CLK, INPUT_PULLUP);
  pinMode(ENC_DT, INPUT_PULLUP);
  pinMode(ENC_SW, INPUT_PULLUP);

  previousAB =
    (digitalRead(ENC_CLK) << 1) |
     digitalRead(ENC_DT);

  attachInterrupt(
    digitalPinToInterrupt(ENC_CLK),
    encoderISR,
    CHANGE
  );

  attachInterrupt(
    digitalPinToInterrupt(ENC_DT),
    encoderISR,
    CHANGE
  );

  // Deselect both SPI devices
  pinMode(TFT_CS, OUTPUT);
  pinMode(SD_CS, OUTPUT);

  digitalWrite(TFT_CS, HIGH);
  digitalWrite(SD_CS, HIGH);

  // Shared SPI bus
  SPI.begin(
    SD_SCK,
    SD_MISO,
    SD_MOSI
  );

  // Initialize TFT
  tft.initR(INITR_BLACKTAB);
  tft.setRotation(3);

  // Initialize SD card
  sdReady = SD.begin(
    SD_CS,
    SPI,
    4000000
  );

  if (sdReady) {
  Serial.println("SD card initialized!");
  loadPhotos();
  } else {
    Serial.println("SD card initialization failed!");
  }

  // Initialize JPEG decoder
  TJpgDec.setSwapBytes(false);
  TJpgDec.setCallback(jpegOutput);

  // Initialize seven-segment clock
  tmDisplay.setBrightness(CLOCK_BRIGHTNESS[DISPLAY_NORMAL], true);

  lastMinuteTick = millis();

  updateClockDisplay();
  showPhoto();
  loadBeep();
  Serial.println(ENABLE_UI_BEEPS ? "UI beeps enabled" : "UI beeps disabled for SD test");
  incorrectAudio.prepare();
  lastMinuteTick = millis();
}

// ========== MAIN LOOP ==========

void loop() {

  unsigned long now = millis();

  bool timeChanged = false;

  updateButtonSounds(now);
  updateAlarmToggle(now);
  now = millis();

  // Read rotary button
  bool rawSW = digitalRead(ENC_SW) == LOW;

  if (rawSW != lastRawSW) {
    lastSWChange = now;
    lastRawSW = rawSW;
  }

  if (now - lastSWChange >= 30 &&
      rawSW != swPressed) {

    swPressed = rawSW;

    if (swPressed) {

      requestBeep();
      pressStart = now;
      longPressHandled = alarmRinging;

    } else {

      if (!longPressHandled) {
        handleShortClick();
      }
    }
  }

  // Detect three-second hold
  if (swPressed &&
      !longPressHandled &&
      mode == NORMAL &&
      !alarmRinging &&
      now - pressStart >= HOLD_MS) {

    longPressHandled = true;
    handleLongPress();
  }

  // Read accumulated encoder movement
  portENTER_CRITICAL(&encoderMux);

  int movement = encoderDelta;
  encoderDelta = 0;

  portEXIT_CRITICAL(&encoderMux);

  // Rotary encoder behavior depends on clock state
  if (movement != 0 && !alarmRinging) {

    if (mode == SET_CLOCK || mode == SET_ALARM) {

      // Beep for manual time changes in either direction.
      requestBeep();
      // Adjust time instead of changing photos
      editingMinutes =
        wrapTime(editingMinutes + movement);

      resetBlink();
      timeChanged = true;

    } else if (mode == NORMAL) {

      // Collect movement without reading the SD card on every detent.
      if (photoCount > 0) {
        currentPhoto = ((currentPhoto + movement % photoCount) % photoCount
                        + photoCount) % photoCount;
        if (photoCount > 1) requestBeep();
      }
      photoPending = true;
      lastPhotoMovement = millis();
    }
  }

  // Keep clock running
  now = millis();

  while (now - lastMinuteTick >= MINUTE_MS) {

    lastMinuteTick += MINUTE_MS;
    clockMinutes = wrapTime(clockMinutes + 1);

    // Trigger alarm
    if (alarmEnabled && !alarmRinging &&
        clockMinutes == alarmMinutes) {

      alarmRinging = true;
      mode = NORMAL;

      resetBlink();
      alarmNoticeVisible = false;
      alarmToggleTiming = false;
      startQuiz();

    }

    if (mode == NORMAL) {
      timeChanged = true;
    }
  }

  now = millis();

  if (alarmRinging) {
    serviceAlarmAudio();
    updateQuiz(now);
    serviceAlarmAudio();
  }
  now = millis();

  if (updateBrightnessButtons()) timeChanged = true;
  now = millis();

  if (photoPending && mode == NORMAL && !alarmRinging &&
      !alarmNoticeVisible && now - lastPhotoMovement >= PHOTO_SETTLE_MS) {
    showPhoto();
  }
  now = millis();

  // Different blinking speeds
  if (mode != NORMAL || alarmRinging) {

    unsigned long blinkInterval =
      (mode == SET_ALARM || alarmRinging)
        ? ALARM_BLINK_MS
        : CLOCK_BLINK_MS;

    if (now - lastBlink >= blinkInterval) {

      lastBlink = now;
      blinkVisible = !blinkVisible;
      timeChanged = true;
    }

  } else {
    blinkVisible = true;
  }

  // Update displays
  if (timeChanged) {
    updateClockDisplay();

  }

  delay(1);
}
