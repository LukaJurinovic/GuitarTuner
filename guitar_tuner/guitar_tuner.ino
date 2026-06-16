#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <math.h>

LiquidCrystal_I2C lcd(0x27, 16, 2); //displays the string name, measured frequency, and tuning indication

constexpr int MIC_PIN = A0; //analog input for the microphone module
constexpr int JACK_PIN = A1; //analog input for the audio jack
constexpr int STRING_BUTTONS[] = {2, 3, 4, 5, 6, 7}; //buttons for selecting a string
constexpr int NUM_STRINGS = 6; //number of strings

constexpr const char* NOTES[NUM_STRINGS] = {"E2","A2","D3","G3","B3","E4"}; //string labels shown on the LCD
constexpr float TARGET_FREQ[NUM_STRINGS] = {82.41f,110.00f,146.83f,196.00f,246.94f,329.63f}; //reference string frequencies in Hz

constexpr int MIN_LAG = 8, MAX_LAG = 220; //limit the range of the period search
constexpr float IN_TUNE_CENTS = 5.0f; //tolerance for "perfectly tuned"
int16_t samples[360]; //circular buffer of signal samples

constexpr int SAMPLE_COUNT[NUM_STRINGS] = {360, 360, 300, 340, 280, 240}; // number of samples for each string
constexpr float LAG_WINDOW[NUM_STRINGS] = {0.08f, 0.08f, 0.06f, 0.08f, 0.06f, 0.04f}; //period search tolerance
constexpr float MIC_ALPHA[NUM_STRINGS] = {0.6f, 0.55f, 0.55f, 0.6f, 0.55f, 0.55f}; //smoothing factor for the microphone
constexpr int SAMPLE_DELAY_US[NUM_STRINGS] = {150, 150, 125, 125, 90, 90}; //delay between samples

constexpr int JACK_SQUELCH[NUM_STRINGS] = {10, 10, 9, 8, 6, 5}; //minimum signal amplitude for each string

int currentString = 0; //currently selected string
int prevString = -1; //previous string
float smoothedFreq = 0.0f; //smoothed frequency
bool hasSmoothed = false; //indicates whether a valid value exists
unsigned long lastGoodFreqTime = 0; //time of the last valid signal
int jackDebounce = 0; //debounce for mic/jack switching

void readStringButtons(); //the button state determines which guitar string is currently selected
int  chooseInputSource();  //automatically selects the signal source (microphone or audio jack) based on signal strength
float detectMic(float expected, int pin, int stringIdx); //detects the string frequency using the microphone input and the autocorrelation method
float detectJack(float expected, int pin, int stringIdx); //detects the string frequency from the audio jack input with noise and harmonic filtering
float refineLagParabolic(int bestLag, int minLag, int maxLag, int SC); //improves period detection accuracy by interpolating the autocorrelation peak
float correctJackHarmonics(float measured, float expected); //corrects erroneous detection of higher harmonics on the jack input

void setup() {
  lcd.init();
  lcd.backlight();
  lcd.print("Guitar Tuner");
  for (int pin : STRING_BUTTONS)
    pinMode(pin, INPUT_PULLUP);
  Serial.begin(115200);
  delay(1200);
}

void loop() {
  readStringButtons();

  /* Reset filtering if the string changes */
  if (currentString != prevString) {
    hasSmoothed = false;
    prevString = currentString;
  }

  const float target = TARGET_FREQ[currentString];
  const char* note = NOTES[currentString];

  int inputPin = chooseInputSource();

  /* Reset if there was silence */
  if (hasSmoothed && millis() - lastGoodFreqTime > 350)
    hasSmoothed = false;

  float rawFreq = 0.0f;

  if (inputPin == JACK_PIN) {
    float f1 = detectJack(target, JACK_PIN, currentString);
    float f2 = detectJack(target, JACK_PIN, currentString);

    rawFreq = (f1 > 0 && f2 > 0) ? 0.5f * (f1 + f2) : max(f1, f2);
    if (rawFreq > 0) rawFreq = correctJackHarmonics(rawFreq, target);
  }

  else {
    rawFreq = detectMic(target, MIC_PIN, currentString);
    while (rawFreq > target * 1.8f) rawFreq *= 0.5f;
    while (rawFreq < target * 0.55f) rawFreq *= 2.0f;
  }

  /* Smoothing */
  float freq = 0.0f;
  if (rawFreq > 0) {
    float alpha = (inputPin == JACK_PIN) ? 0.72f : MIC_ALPHA[currentString];
    smoothedFreq = hasSmoothed ? alpha * rawFreq + (1 - alpha) * smoothedFreq : rawFreq;
    hasSmoothed = true;
    freq = smoothedFreq;
  }

  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print("Standard ");
  lcd.print(note);

  lcd.setCursor(0,1);
  if (freq <= 0) {
    lcd.print("No signal");
    return;
  }

  lastGoodFreqTime = millis();
  lcd.print(freq,1);
  lcd.print(" Hz");
}

void readStringButtons() {
  for (int i = 0; i < NUM_STRINGS; i++) {
    if (digitalRead(STRING_BUTTONS[i]) == LOW) {
      currentString = i;
      delay(160);
      break;
    }
  }
}

int chooseInputSource() {
  int minV = 1023, maxV = 0;
  for (int i = 0; i < 80; i++) {
    int v = analogRead(JACK_PIN);
    minV = min(minV, v);
    maxV = max(maxV, v);
  }

  int amp = maxV - minV;
  jackDebounce = (amp > 6) ? min(jackDebounce + 6, 24) : max(jackDebounce - 2, 0);

  return (jackDebounce > 10) ? JACK_PIN : MIC_PIN;
}

float detectMic(float expected, int pin, int idx) {
  int SC = SAMPLE_COUNT[idx];
  int dUs = SAMPLE_DELAY_US[idx];
  float window = LAG_WINDOW[idx];

  unsigned long start = micros();
  int minV=1023,maxV=0;

  for(int i = 0; i < SC;i++){
    int v = analogRead(pin);
    minV = min(minV, v); 
    maxV = max(maxV, v);
    samples[i % 360] = v - 512;
    delayMicroseconds(dUs);
  }

  if((maxV - minV) < 4) return 0;

  float fs = SC * 1e6f / (micros() - start);
  float lag = fs / expected;

  int minLag = max((int)(lag * (1 - window)), MIN_LAG);
  int maxLag = min((int)(lag * (1 + window)), MAX_LAG);

  long best = 0; int bestLag = -1;
  for(int l = minLag; l <= maxLag; l++){
    long sum=0;
    for(int i=0;i<SC-l;i++) sum += (long)samples[i % 360] * samples[(i + l) % 360];
    if(sum > best){
      best = sum; 
      bestLag = l;
    }
  }

  if(bestLag <= 0) return 0;
  return fs / refineLagParabolic(bestLag, minLag, maxLag, SC);
}

float detectJack(float expected, int pin, int idx) {
  int SC = (idx <= 2) ? 360 : ((idx >= 4) ? 340 : SAMPLE_COUNT[idx]);
  int dUs = SAMPLE_DELAY_US[idx];
  float window = min(LAG_WINDOW[idx] * 1.9f, 0.22f);

  unsigned long start = micros();
  int minV = 1023, maxV = 0;

  for(int i=0; i<SC; i++) {
    int v = analogRead(pin);
    minV = min(minV, v); 
    maxV = max(maxV, v);
    samples[i % 360] = v;
    delayMicroseconds(dUs);
  }

  if(maxV - minV < JACK_SQUELCH[idx]) return 0;

  float fs = SC * 1e6f / (micros() - start);
  int mid = (minV + maxV) / 2;
  for(int i = 0; i <SC; i++) samples[i % 360] -= mid;

  float lag = fs / expected;
  int minLag = max((int)(lag * (1 - window)), MIN_LAG);
  int maxLag = min((int)(lag * (1 + window)), MAX_LAG);

  long best = 0; int bestLag = -1;
  for(int l = minLag; l <= maxLag; l++) {
    long sum = 0;
    for(int i = 0; i < SC - l; i++) sum += (long)samples[i % 360] * samples[(i + l) % 360];
    if(sum > best) {
      best = sum;
      bestLag = l;
    }
  }

  if(bestLag <= 0) return 0;
  return fs / refineLagParabolic(bestLag, minLag, maxLag, SC);
}

float refineLagParabolic(int l, int mn, int mx, int SC) {
  if(l <= mn || l >= mx) return l;
  float y0 = 0, y1 = 0, y2 = 0;
  for(int i=0; i < SC - l; i++){
    y0 += (long)samples[i % 360] * samples[(i + l - 1) % 360];
    y1 += (long)samples[i % 360] * samples[(i + l) % 360];
    y2 += (long)samples[i % 360] * samples[(i + l + 1) % 360];
  }
  float d= (y0 - 2 * y1 + y2);
  if(fabs(d) < 1e-9) return l;
  return l + 0.5f * (y0 - y2) / d;
}

float correctJackHarmonics(float f,float ref) {
  float c[] = {f, f * 0.5f, f / 3.0f, f * 2.0f};
  float best = f,err = fabs(f - ref);
  for(float x:c) {
    float e=fabs(x-ref);
    if(e<err) err=e;best=x;
  }
  float r = best / ref; 
  r = (r < 1) ? 1 / r : r;
  return (r > 1.03f) ? f : best;
}