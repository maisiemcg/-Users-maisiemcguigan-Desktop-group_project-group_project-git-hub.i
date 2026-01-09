#include <Adafruit_NeoPixel.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>

/* -------------------------------------------------
   BNO055 SETUP
------------------------------------------------- */
Adafruit_BNO055 bno = Adafruit_BNO055(55);

const float ALPHA = 0.18;  // smoothing factor
float roll_offset = 0.0, pitch_offset = 0.0;
float roll_smooth = 0.0, pitch_smooth = 0.0;

/* -------------------------------------------------
   FSR + LED SETUP
------------------------------------------------- */

// FSR pins
#define FSR0 A0
#define FSR1 A1
#define FSR2 A2
#define FSR3 A3
#define FSR4 A4
#define FSR5 A5
#define FSR6 A6
#define FSR7 A7

// NeoPixel pin
#define LED_PIN 6

// LED sections (6 LEDs per FSR, no gaps)
#define LED_START0 0
#define LED_START1 10
#define LED_START2 21
#define LED_START3 31
#define LED_START4 42
#define LED_START5 52
#define LED_START6 63
#define LED_START7 73


#define LEDS_PER_SECTION 11
#define TOTAL_LEDS 84

 Adafruit_NeoPixel strip(TOTAL_LEDS, LED_PIN, NEO_GRB + NEO_KHZ800);

/* -------------------------------------------------
   BNO055: Quaternion → Euler angles (degrees)
------------------------------------------------- */
void quaternionToEulerDegrees(const imu::Quaternion &q, float &rollDeg, float &pitchDeg, float &yawDeg) {
  float w = q.w(), x = q.x(), y = q.y(), z = q.z();
  float sinr_cosp = 2.0f * (w * x + y * z);
  float cosr_cosp = 1.0f - 2.0f * (x * x + y * y);
  float roll = atan2f(sinr_cosp, cosr_cosp);

  float sinp = 2.0f * (w * y - z * x);
  float pitch = (fabs(sinp) >= 1) ? copysignf(M_PI / 2.0f, sinp) : asinf(sinp);

  float siny_cosp = 2.0f * (w * z + x * y);
  float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
  float yaw = atan2f(siny_cosp, cosy_cosp);

  rollDeg  = roll  * 180.0f / M_PI;
  pitchDeg = pitch * 180.0f / M_PI;
  yawDeg   = yaw   * 180.0f / M_PI;
}


void setup() {
  Serial.begin(115200);

  // Initialize LEDs
  strip.begin();
  strip.setBrightness(70);
  strip.show();

  // Initialize BNO055
  Wire.begin();
  delay(500);
  if (!bno.begin()) {
    Serial.println("BNO055 not detected! Check wiring.");
    while (1);
  }

  delay(1000);
  bno.setExtCrystalUse(true);

  // Baseline calibration (keep sensor still)
  Serial.println("Calibrating... Keep sensor still.");
  unsigned long start = millis();
  unsigned long count = 0;
  double sumRoll = 0, sumPitch = 0;

  while (millis() - start < 2000) {
    imu::Quaternion q = bno.getQuat();
    float r, p, y;
    quaternionToEulerDegrees(q, r, p, y);
    if (r > 180) r -= 360;
    if (p > 180) p -= 360;
    sumRoll += r;
    sumPitch += p;
    count++;
    delay(20);
  }

  roll_offset = sumRoll / count;
  pitch_offset = sumPitch / count;

  roll_smooth = 0.0;
  pitch_smooth = 0.0;

  Serial.println("Calibration done.");
}


void loop() {
  /* ----------- READ FSRs ----------- */
  int fsr0 = analogRead(FSR0);
  int fsr1 = analogRead(FSR1);
  int fsr2 = analogRead(FSR2);
  int fsr3 = analogRead(FSR3);
  int fsr4 = analogRead(FSR4);
  int fsr5 = analogRead(FSR5);
  int fsr6 = analogRead(FSR6);
  int fsr7 = analogRead(FSR7);

  /* ----------- SERIAL PRINT FSR VALUES ----------- */
  Serial.print(fsr0); Serial.print(",");
  Serial.print(fsr1); Serial.print(",");
  Serial.print(fsr2); Serial.print(",");
  Serial.print(fsr3); Serial.print(",");
  Serial.print(fsr4); Serial.print(",");
  Serial.print(fsr5); Serial.print(",");
  Serial.print(fsr6); Serial.print(",");
  Serial.print(fsr7); Serial.println(",");


  /* ----------- MAP FSR VALUES TO LED COUNT ----------- */
  int leds0 = constrain(map(fsr0, 0, 855, 0, LEDS_PER_SECTION), 0, LEDS_PER_SECTION);
  int leds1 = constrain(map(fsr1, 0, 855, 0, LEDS_PER_SECTION), 0, LEDS_PER_SECTION);
  int leds2 = constrain(map(fsr2, 0, 855, 0, LEDS_PER_SECTION), 0, LEDS_PER_SECTION);
  int leds3 = constrain(map(fsr3, 0, 855, 0, LEDS_PER_SECTION), 0, LEDS_PER_SECTION);
  int leds4 = constrain(map(fsr4, 0, 855, 0, LEDS_PER_SECTION), 0, LEDS_PER_SECTION);
  int leds5 = constrain(map(fsr5, 0, 855, 0, LEDS_PER_SECTION), 0, LEDS_PER_SECTION);
  int leds6 = constrain(map(fsr6, 0, 855, 0, LEDS_PER_SECTION), 0, LEDS_PER_SECTION);
  int leds7 = constrain(map(fsr7, 0, 855, 0, LEDS_PER_SECTION), 0, LEDS_PER_SECTION);

  strip.clear();

  /* ----------- UPDATE LED COLORS ----------- */
  for(int i = 0; i < leds0; i++) strip.setPixelColor(LED_START0 + i, strip.Color(255, 0, 0));
  for(int i = 0; i < leds1; i++) strip.setPixelColor(LED_START1 + i, strip.Color(255, 0 , 0));
  for(int i = 0; i < leds2; i++) strip.setPixelColor(LED_START2 + i, strip.Color(0, 0, 255));
  for(int i = 0; i < leds3; i++) strip.setPixelColor(LED_START3 + i, strip.Color(0, 0, 255));
  for(int i = 0; i < leds4; i++) strip.setPixelColor(LED_START4 + i, strip.Color(0, 255, 255));
  for(int i = 0; i < leds5; i++) strip.setPixelColor(LED_START5 + i, strip.Color(0, 255, 255));
  for(int i = 0; i < leds6; i++) strip.setPixelColor(LED_START6 + i, strip.Color(0, 255, 0));
  for(int i = 0; i < leds7; i++) strip.setPixelColor(LED_START7 + i, strip.Color(0, 255, 0));

  strip.show();

  /* ----------- READ BNO055 ----------- */
  imu::Quaternion q = bno.getQuat();
  float roll, pitch, yaw;
  quaternionToEulerDegrees(q, roll, pitch, yaw);

  if (roll > 180) roll -= 360;
  if (pitch > 180) pitch -= 360;

  float corr_roll = roll - roll_offset;
  float corr_pitch = pitch - pitch_offset;

  roll_smooth  = ALPHA * corr_roll  + (1 - ALPHA) * roll_smooth;
  pitch_smooth = ALPHA * corr_pitch + (1 - ALPHA) * pitch_smooth;

  const float DEADZONE = 0.5;
  float disp_roll  = (fabs(roll_smooth) < DEADZONE) ? 0 : roll_smooth;
  float disp_pitch = (fabs(pitch_smooth) < DEADZONE) ? 0 : pitch_smooth;

  /* ----------- SERIAL OUTPUT: BNO055 ----------- */
Serial.print(disp_roll, 2); Serial.print(",");
Serial.println(disp_pitch, 2);

  delay(20);
}
