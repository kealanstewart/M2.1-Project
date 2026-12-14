#include <driver/i2s_std.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <Adafruit_NeoPixel.h>

#include "AudioFileSourcePROGMEM.h"
#include "AudioFileSourceID3.h"
#include "AudioGeneratorMP3.h"
#include "AudioOutputI2S.h"

// ================= SETTINGS =================
const char* WIFI_SSID = "iotroam";
const char* WIFI_PASS = "xwRUNiOBai";
const char* API_KEY   = "df-djI6XzltTEVSN01mMzhScDhTRjR0RGZXdEZRejNpdjRqOTM2V1ItdTZCUkU2NE9lS0tubk8xM2NLY28wRVJOYTI1NQ==";

const String BASE_URL  = "https://datafoundry.id.tue.nl/v1";
const char* CHAT_MODEL = "hermes-2-pro-llama-3-8b";
const char* STT_MODEL  = "whisper-1";
const char* TTS_MODEL  = "tts-1";
const char* TTS_VOICE  = "fable";

const char* SYSTEM_PROMPT =
  "Rules: "
  "1. Always respond in English. "
  "2. Keep responses short (under 20 words). "
  "3. NEVER output brackets like [ ] or template labels. "
  "4. You MUST end every single message with a sharp question mark (?) to interrogate the user. "
  "5. Don't be too forward, but try to get to know the person. "
  "6. Basically have the personality of a serial killer, psychopath or somebody who is just a bit nosy. "
  "7. Dont take yourself too seriously. "
  "Examples: "
  "User: Hello? "
  "Response: Hello, I'm Lumin your home smart speaker, I like the sound of your voice, how are you?";

// ================= PINS =================
const int MIC_WS     = 16;
const int MIC_SD     = 17;
const int MIC_SCK    = 15;   // Shared with speaker BCLK

const int BUTTON_PIN = 3;    // Physical push button on GPIO 3

const int SPK_BCLK   = 6;
const int SPK_LRC    = 5;
const int SPK_DIN    = 7;
const float SPEAKER_GAIN = 2.5f;

// ================= LED STRIP SETTINGS =================
const int LED_PIN    = 12;    // NeoPixel LED strip data line on GPIO 4
const int NUM_LEDS   = 4;   // Change to match your exact LED count

Adafruit_NeoPixel strip(NUM_LEDS, LED_PIN, NEO_GRB + NEO_KHZ800);

const int SAMPLE_RATE       = 16000;
const int MAX_RECORD_SEC    = 15;
const int BUFFER_LEN        = 1024;
const size_t TTS_MAX_BYTES  = (400 * 1024);
const int MIC_GAIN          = 4;
const int WARMUP_READS      = 16;
const int SILENCE_THRESHOLD = 50;

// ================= GLOBALS =================
int32_t rawBuffer[BUFFER_LEN];
int16_t* recordingBuffer = NULL;
size_t recordingBufferSize = 0;
size_t recordedSamples = 0;
uint8_t* ttsBuffer = NULL;

i2s_chan_handle_t rx_handle = NULL;

class MemStream : public Stream {
public:
  MemStream(uint8_t* b, size_t c) : buf(b), cap(c), len(0) {}
  size_t length() { return len; }
  size_t write(uint8_t b) override {
    if (len < cap) { buf[len++] = b; return 1; }
    return 0;
  }
  size_t write(const uint8_t* data, size_t n) override {
    size_t room = cap - len;
    size_t m = (n < room) ? n : room;
    memcpy(buf + len, data, m);
    len += m;
    return m;
  }
  int available() override { return 0; }
  int read() override { return -1; }
  int peek() override { return -1; }
  void flush() override {}
private:
  uint8_t* buf;
  size_t cap;
  size_t len;
};

void setLedColor(uint8_t r, uint8_t g, uint8_t b) {
  for (int i = 0; i < NUM_LEDS; i++) {
    strip.setPixelColor(i, strip.Color(r, g, b));
  }
  strip.show();
}

void setState(const char* s) {
  Serial.printf("\n[STATE] %s\n", s);

  if (strcmp(s, "IDLE") == 0 || strcmp(s, "DONE") == 0) {
    setLedColor(255, 0, 0);   // CONSTANT RED
  } else if (strcmp(s, "LISTENING") == 0) {
    setLedColor(0, 255, 0);   // GREEN
  } else if (strcmp(s, "SPEAKING") == 0) {
    setLedColor(0, 0, 255);   // BLUE
  } else if (strcmp(s, "TRANSCRIBING") == 0 || strcmp(s, "THINKING") == 0) {
    setLedColor(150, 0, 255); // PURPLE
  }
}

void connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) return;
  WiFi.disconnect(true);
  delay(200);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Connecting to WiFi");
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 40) {
    delay(500);
    Serial.print(".");
    attempts++;
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.println(" connected.");
    Serial.println(WiFi.localIP());
  } else {
    Serial.printf("\nWiFi failed, status code %d\n", WiFi.status());
  }
}

void waitForButtonRelease() {
  while (digitalRead(BUTTON_PIN) == HIGH) {
    delay(10);
  }
  delay(100);
}

bool initMicI2S() {
  i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  esp_err_t err = i2s_new_channel(&chan_cfg, NULL, &rx_handle);
  if (err != ESP_OK) {
    Serial.printf("i2s_new_channel failed: %s\n", esp_err_to_name(err));
    rx_handle = NULL;
    return false;
  }

  i2s_std_config_t std_cfg = {
    .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
    .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
    .gpio_cfg = {
      .mclk = I2S_GPIO_UNUSED,
      .bclk = (gpio_num_t)MIC_SCK,
      .ws   = (gpio_num_t)MIC_WS,
      .dout = I2S_GPIO_UNUSED,
      .din  = (gpio_num_t)MIC_SD,
      .invert_flags = { .mclk_inv = false, .bclk_inv = false, .ws_inv = false }
    }
  };

  err = i2s_channel_init_std_mode(rx_handle, &std_cfg);
  if (err != ESP_OK) {
    Serial.printf("i2s_channel_init_std_mode failed: %s\n", esp_err_to_name(err));
    i2s_del_channel(rx_handle);
    rx_handle = NULL;
    return false;
  }

  err = i2s_channel_enable(rx_handle);
  if (err != ESP_OK) {
    Serial.printf("i2s_channel_enable failed: %s\n", esp_err_to_name(err));
    i2s_del_channel(rx_handle);
    rx_handle = NULL;
    return false;
  }
  return true;
}

void closeMic() {
  if (rx_handle) {
    i2s_channel_disable(rx_handle);
    i2s_del_channel(rx_handle);
    rx_handle = NULL;
  }
}

bool recordAudio() {
  recordedSamples = 0;
  if (!initMicI2S()) return false;

  size_t bytesRead = 0;
  long long energy[2] = {0, 0};

  for (int warm = 0; warm < WARMUP_READS; warm++) {
    esp_err_t err = i2s_channel_read(rx_handle, rawBuffer, sizeof(rawBuffer), &bytesRead, 2000);
    if (err != ESP_OK) {
      Serial.printf("i2s read failed: %s\n", esp_err_to_name(err));
      closeMic();
      return false;
    }
    if (warm >= WARMUP_READS / 2) {
      int count = bytesRead / sizeof(int32_t);
      for (int i = 0; i + 1 < count; i += 2) {
        energy[0] += llabs((long long)(rawBuffer[i] >> 8));
        energy[1] += llabs((long long)(rawBuffer[i + 1] >> 8));
      }
    }
  }

  if (energy[0] == 0 && energy[1] == 0) {
    Serial.println("Mic returned zeros on BOTH slots.");
    closeMic();
    return false;
  }

  int slot = (energy[1] > energy[0]) ? 1 : 0;
  waitForButtonRelease();
  Serial.println("Recording... Press button again to stop.");

  int maxVal = 0;
  bool readOk = true;

  while (recordedSamples < recordingBufferSize) {
    if (digitalRead(BUTTON_PIN) == HIGH) {
      Serial.println("\nStop button detected.");
      waitForButtonRelease();
      break;
    }

    esp_err_t err = i2s_channel_read(rx_handle, rawBuffer, sizeof(rawBuffer), &bytesRead, 100);
    if (err != ESP_OK && err != ESP_ERR_TIMEOUT) {
      readOk = false;
      break;
    }

    if (bytesRead > 0) {
      int count = bytesRead / sizeof(int32_t);
      for (int i = 0; i + 1 < count && recordedSamples < recordingBufferSize; i += 2) {
        int32_t s = (rawBuffer[i + slot] >> 16) * MIC_GAIN;
        if (s > 32767)  s = 32767;
        if (s < -32768) s = -32768;
        recordingBuffer[recordedSamples++] = (int16_t)s;
        int a = abs((int)s);
        if (a > maxVal) maxVal = a;
      }
    }
  }

  closeMic();
  if (!readOk || recordedSamples == 0 || maxVal < SILENCE_THRESHOLD) {
    Serial.printf("Audio rejected (readOk=%d, samples=%u, maxVal=%d)\n", readOk, (unsigned)recordedSamples, maxVal);
    return false;
  }
  return true;
}

void writeLE32(uint8_t* p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }
void writeLE16(uint8_t* p, uint16_t v) { p[0] = v; p[1] = v >> 8; }

void buildWavHeader(uint8_t* h, uint32_t dataSize) {
  memcpy(h, "RIFF", 4);
  writeLE32(h + 4, dataSize + 36);
  memcpy(h + 8, "WAVE", 4);
  memcpy(h + 12, "fmt ", 4);
  writeLE32(h + 16, 16);
  writeLE16(h + 20, 1);
  writeLE16(h + 22, 1);
  writeLE32(h + 24, SAMPLE_RATE);
  writeLE32(h + 28, SAMPLE_RATE * 2);
  writeLE16(h + 32, 2);
  writeLE16(h + 34, 16);
  memcpy(h + 36, "data", 4);
  writeLE32(h + 40, dataSize);
}

String transcribe() {
  if (recordedSamples == 0) return "";

  uint32_t dataSize = recordedSamples * sizeof(int16_t);
  uint8_t wavHeader[44];
  buildWavHeader(wavHeader, dataSize);

  String boundary = "----Probe4Boundary";
  String bodyStart = "--" + boundary + "\r\n";
  bodyStart += "Content-Disposition: form-data; name=\"model\"\r\n\r\n";
  bodyStart += String(STT_MODEL) + "\r\n";
  bodyStart += "--" + boundary + "\r\n";
  bodyStart += "Content-Disposition: form-data; name=\"file\"; filename=\"rec.wav\"\r\n";
  bodyStart += "Content-Type: audio/wav\r\n\r\n";
  String bodyEnd = "\r\n--" + boundary + "--\r\n";

  size_t totalLen = bodyStart.length() + 44 + dataSize + bodyEnd.length();
  uint8_t* payload = (uint8_t*) ps_malloc(totalLen);
  if (!payload) return "";

  size_t pos = 0;
  memcpy(payload + pos, bodyStart.c_str(), bodyStart.length()); pos += bodyStart.length();
  memcpy(payload + pos, wavHeader, 44); pos += 44;
  memcpy(payload + pos, recordingBuffer, dataSize); pos += dataSize;
  memcpy(payload + pos, bodyEnd.c_str(), bodyEnd.length());

  String result = "";
  for (int attempt = 1; attempt <= 3; attempt++) {
    if (WiFi.status() != WL_CONNECTED) connectWiFi();

    HTTPClient http;
    http.setReuse(false);
    http.setTimeout(30000);
    http.begin(BASE_URL + "/audio/transcriptions");
    http.addHeader("Authorization", String("Bearer ") + API_KEY);
    http.addHeader("Content-Type", "multipart/form-data; boundary=" + boundary);

    int code = http.POST(payload, totalLen);
    if (code == 200) {
      String resp = http.getString();
      JsonDocument doc;
      if (!deserializeJson(doc, resp)) {
        result = doc["text"].as<String>();
      }
      http.end();
      break;
    }

    Serial.printf("STT attempt %d failed with HTTP %d\n", attempt, code);
    http.end();
    delay(1000);
  }

  free(payload);
  result.trim();
  return result;
}

String askLLM(const String& userText) {
  JsonDocument doc;
  doc["model"] = CHAT_MODEL;
  doc["max_tokens"] = 100;

  JsonArray msgs = doc["messages"].to<JsonArray>();
  JsonObject sys = msgs.add<JsonObject>();
  sys["role"] = "system";
  sys["content"] = SYSTEM_PROMPT;
  JsonObject usr = msgs.add<JsonObject>();
  usr["role"] = "user";
  usr["content"] = userText;

  String body;
  serializeJson(doc, body);

  String result = "";
  for (int attempt = 1; attempt <= 3; attempt++) {
    if (WiFi.status() != WL_CONNECTED) connectWiFi();

    HTTPClient http;
    http.setReuse(false);
    http.setTimeout(30000);
    http.begin(BASE_URL + "/chat/completions");
    http.addHeader("Authorization", String("Bearer ") + API_KEY);
    http.addHeader("Content-Type", "application/json");

    int code = http.POST(body);
    if (code == 200) {
      String resp = http.getString();
      JsonDocument r;
      if (!deserializeJson(r, resp)) {
        result = r["choices"][0]["message"]["content"].as<String>();
      }
      http.end();
      break;
    }

    Serial.printf("LLM attempt %d failed with HTTP %d\n", attempt, code);
    http.end();
    delay(1000);
  }

  return result;
}

String cleanReply(String t) {
  t.trim();
  t.replace("[Dry observation].", "");
  t.replace("[Probing question]?", "");
  t.trim();

  int nl = t.indexOf('\n');
  if (nl > 0) t = t.substring(0, nl);

  if (t.length() > 0 && !t.endsWith("?")) {
    t += " What are you trying to hide?";
  }
  t.trim();
  return t;
}

bool speakText(const String& text) {
  JsonDocument doc;
  doc["model"] = TTS_MODEL;
  doc["input"] = text;
  doc["voice"] = TTS_VOICE;
  doc["speed"] = 0.85;

  String body;
  serializeJson(doc, body);

  int code = 0;
  HTTPClient http;

  for (int attempt = 1; attempt <= 3; attempt++) {
    if (WiFi.status() != WL_CONNECTED) connectWiFi();

    http.setReuse(false);
    http.setTimeout(30000);
    http.begin(BASE_URL + "/audio/speech");
    http.addHeader("Authorization", String("Bearer ") + API_KEY);
    http.addHeader("Content-Type", "application/json");

    code = http.POST(body);
    if (code == 200) break;

    Serial.printf("TTS attempt %d failed with HTTP %d\n", attempt, code);
    http.end();
    delay(1000);
  }

  if (code != 200) return false;

  MemStream ms(ttsBuffer, TTS_MAX_BYTES);
  http.writeToStream(&ms);
  http.end();

  if (ms.length() < 1000) return false;

  AudioFileSourcePROGMEM* file = new AudioFileSourcePROGMEM(ttsBuffer, ms.length());
  AudioFileSourceID3* id3 = new AudioFileSourceID3(file);
  AudioOutputI2S* out = new AudioOutputI2S(1);
  out->SetPinout(SPK_BCLK, SPK_LRC, SPK_DIN);
  out->SetGain(SPEAKER_GAIN);
  AudioGeneratorMP3* mp3 = new AudioGeneratorMP3();
  mp3->begin(id3, out);

  while (mp3->isRunning()) {
    if (!mp3->loop()) mp3->stop();
    yield();
  }

  delete mp3;
  delete out;
  delete id3;
  delete file;
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  audioLogger = &Serial;

  pinMode(BUTTON_PIN, INPUT_PULLDOWN);

  strip.begin();
  strip.setBrightness(150);
  setLedColor(255, 0, 0);

  recordingBufferSize = SAMPLE_RATE * MAX_RECORD_SEC;
  recordingBuffer = (int16_t*) ps_malloc(recordingBufferSize * sizeof(int16_t));
  ttsBuffer = (uint8_t*) ps_malloc(TTS_MAX_BYTES);

  connectWiFi();
  setState("IDLE");

  Serial.println("\nLumin is online at Ketelhuisplein. Press button on GPIO 3 to start.");
}

void loop() {
  if (digitalRead(BUTTON_PIN) == HIGH) {
    if (WiFi.status() != WL_CONNECTED) connectWiFi();

    setState("LISTENING");
    if (recordAudio()) {
      setState("TRANSCRIBING");
      String heard = transcribe();
      Serial.println("Heard: " + heard);

      if (heard.length() > 0) {
        setState("THINKING");
        String reply = cleanReply(askLLM(heard));
        Serial.println("Reply: " + reply);
        if (reply.length() > 0) {
          setState("SPEAKING");
          speakText(reply);
        }
      }
    }

    setState("DONE");
    delay(300);
    waitForButtonRelease();
    setState("IDLE");
  }
}