// Test fuer BEIDE N20-Motoren mit Encoder am TB6612FNG (Kanal A = links, Kanal B = rechts)
// Arduino IDE, Board "ESP32 Dev Module", Serieller Monitor: 115200 Baud
//
// Anleitung, Verkabelung und Sicherheit: docs/08_motor_test.md (Abschnitt "Zwei Motoren")
// Wichtig: Ordner und Datei muessen beide "motor_test_2" heissen.
//
// Bedienung ueber den Seriellen Monitor (Buchstabe eintippen, Enter):
//   f = beide vorwaerts (2 s)      b = beide rueckwaerts (2 s)     s = Stopp
//   l = auf der Stelle nach links  r = auf der Stelle nach rechts  (je 2 s)
//   1 = nur linker Motor vor       2 = nur rechter Motor vor       (zum Zuordnen)
//   + = Staerke +10 %   - = Staerke -10 %   z = beide Encoder-Zaehler auf 0
//   i = Drehrichtung rechter Motor umkehren   j = Drehrichtung linker Motor umkehren
//
// Start mit 30 % Staerke, maximal 70 %. Motoren im eingebauten Zustand oder ohne Rad testen,
// Wellen nicht festhalten.

#include <Arduino.h>
#include "driver/gpio.h"

// ---------------- Pins (siehe docs/07_pinbelegung.md) ----------------
const uint8_t PIN_STBY = 13;  // TB6612 STBY (HIGH = Treiber aktiv)

struct Motor {
  uint8_t pwm, in1, in2, channel;
  bool invert;  // true = Drehrichtung umgekehrt (falls ein Rad rueckwaerts dreht)
};
Motor motorL = {18, 19, 23, 0, false};  // PWMA, AIN1, AIN2
Motor motorR = {16, 17, 4, 1, false};   // PWMB, BIN1, BIN2

struct Encoder {
  uint8_t pinA, pinB;
  volatile int32_t count;
  volatile uint8_t state;
};
Encoder encL = {34, 35, 0, 0};  // C1, C2 links  (nur Eingang-Pins)
Encoder encR = {36, 39, 0, 0};  // C1, C2 rechts (VP, VN)

// ---------------- Einstellungen ----------------
const uint32_t PWM_FREQ_HZ = 20000;
const uint8_t PWM_BITS = 8;
const int DUTY_START_PCT = 30;
const int DUTY_MAX_PCT = 70;
const uint32_t RUN_MS = 2000;
const uint32_t PRINT_MS = 200;

// ---------------- Encoder (Quadratur, x4) ----------------
// Index = (vorheriger Zustand << 2) | neuer Zustand (je 2 Bit: A,B)
DRAM_ATTR const int8_t QEM[16] = {0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0};

void IRAM_ATTR encIsr(void* arg) {
  Encoder* e = (Encoder*)arg;
  const uint8_t s = (gpio_get_level((gpio_num_t)e->pinA) << 1) | gpio_get_level((gpio_num_t)e->pinB);
  e->state = ((e->state << 2) | s) & 0x0F;
  e->count = e->count + QEM[e->state];
}

void encoderBegin(Encoder& e) {
  pinMode(e.pinA, INPUT);
  pinMode(e.pinB, INPUT);
  e.state = (digitalRead(e.pinA) << 1) | digitalRead(e.pinB);
  attachInterruptArg(digitalPinToInterrupt(e.pinA), encIsr, &e, CHANGE);
  attachInterruptArg(digitalPinToInterrupt(e.pinB), encIsr, &e, CHANGE);
}

int32_t encoderRead(Encoder& e) {
  noInterrupts();
  const int32_t c = e.count;
  interrupts();
  return c;
}

// ---------------- PWM (Core 2.x und 3.x unterscheiden sich) ----------------
void pwmBegin(Motor& m) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(m.pwm, PWM_FREQ_HZ, PWM_BITS);
#else
  ledcSetup(m.channel, PWM_FREQ_HZ, PWM_BITS);
  ledcAttachPin(m.pwm, m.channel);
#endif
}

void pwmWrite(Motor& m, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(m.pwm, duty);
#else
  ledcWrite(m.channel, duty);
#endif
}

// ---------------- Motoren ----------------
int dutyPct = DUTY_START_PCT;
int8_t dirL = 0;  // 1 vorwaerts, -1 rueckwaerts, 0 Stopp
int8_t dirR = 0;
uint32_t runUntil = 0;

void motorDrive(Motor& m, int8_t dir) {
  if (dir == 0) {
    pwmWrite(m, 0);
    digitalWrite(m.in1, LOW);
    digitalWrite(m.in2, LOW);
    return;
  }
  if (m.invert) dir = -dir;
  digitalWrite(m.in1, dir > 0 ? HIGH : LOW);
  digitalWrite(m.in2, dir > 0 ? LOW : HIGH);
  pwmWrite(m, (uint32_t)dutyPct * 255 / 100);
}

void applyMotors() {
  digitalWrite(PIN_STBY, (dirL != 0 || dirR != 0) ? HIGH : LOW);
  motorDrive(motorL, dirL);
  motorDrive(motorR, dirR);
}

void run(int8_t l, int8_t r) {
  dirL = l;
  dirR = r;
  runUntil = millis() + RUN_MS;
  applyMotors();
}

const char* stateText() {
  if (dirL == 0 && dirR == 0) return "Stopp";
  if (dirL > 0 && dirR > 0) return "beide VORWAERTS";
  if (dirL < 0 && dirR < 0) return "beide RUECKWAERTS";
  if (dirL < 0 && dirR > 0) return "Drehung LINKS";
  if (dirL > 0 && dirR < 0) return "Drehung RECHTS";
  if (dirL != 0) return "nur links";
  return "nur rechts";
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, LOW);  // zuerst aus
  Motor* motors[] = {&motorL, &motorR};
  for (Motor* m : motors) {
    pinMode(m->in1, OUTPUT);
    pinMode(m->in2, OUTPUT);
    pwmBegin(*m);
  }
  applyMotors();

  encoderBegin(encL);
  encoderBegin(encR);

  Serial.println();
  Serial.println("=== Zwei-Motoren-Test (TB6612FNG) ===");
  Serial.println("f/b = beide vor/zurueck, l/r = auf der Stelle drehen, s = Stopp (je 2 s)");
  Serial.println("1 = nur links, 2 = nur rechts, + / - = Staerke (Start 30 %, max 70 %)");
  Serial.println("z = Zaehler auf 0, i / j = Richtung rechts / links umkehren");
  Serial.println("Wellen nicht festhalten!");
  Serial.println();
}

void loop() {
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == 'f') {
      run(1, 1);
    } else if (c == 'b') {
      run(-1, -1);
    } else if (c == 'l') {
      run(-1, 1);
    } else if (c == 'r') {
      run(1, -1);
    } else if (c == '1') {
      run(1, 0);
    } else if (c == '2') {
      run(0, 1);
    } else if (c == 's') {
      dirL = 0;
      dirR = 0;
      applyMotors();
    } else if (c == '+') {
      dutyPct = min(dutyPct + 10, DUTY_MAX_PCT);
      applyMotors();
    } else if (c == '-') {
      dutyPct = max(dutyPct - 10, 10);
      applyMotors();
    } else if (c == 'z') {
      noInterrupts();
      encL.count = 0;
      encR.count = 0;
      interrupts();
      Serial.println("-- Zaehler = 0 --");
    } else if (c == 'i') {
      motorR.invert = !motorR.invert;
      applyMotors();
      Serial.printf("-- rechter Motor Richtung umgekehrt: %s --\n", motorR.invert ? "JA" : "nein");
    } else if (c == 'j') {
      motorL.invert = !motorL.invert;
      applyMotors();
      Serial.printf("-- linker Motor Richtung umgekehrt: %s --\n", motorL.invert ? "JA" : "nein");
    }
  }

  if ((dirL != 0 || dirR != 0) && (int32_t)(millis() - runUntil) >= 0) {
    dirL = 0;
    dirR = 0;
    applyMotors();
  }

  static uint32_t lastPrint = 0;
  static int32_t lastL = 0;
  static int32_t lastR = 0;
  const uint32_t now = millis();
  if (now - lastPrint >= PRINT_MS) {
    const int32_t cl = encoderRead(encL);
    const int32_t cr = encoderRead(encR);
    const float dt = (float)(now - lastPrint) / 1000.0f;
    const float rl = (cl - lastL) / dt;
    const float rr = (cr - lastR) / dt;
    lastL = cl;
    lastR = cr;
    lastPrint = now;
    Serial.printf("L %8ld (%6.0f/s)  R %8ld (%6.0f/s)  Diff %5.0f/s  Staerke %2d %%  %s\n", (long)cl,
                  rl, (long)cr, rr, fabsf(fabsf(rl) - fabsf(rr)), dutyPct, stateText());
  }
}
