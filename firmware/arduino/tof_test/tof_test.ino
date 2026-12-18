// Test und Kalibrierung der ToF-Abstandssensoren VL53L0X (GY-530), 1 bis 4 Stueck
// Arduino IDE, Board "ESP32 Dev Module", Serieller Monitor: 115200 Baud
// Bibliothek: "VL53L0X" von Pololu (Werkzeuge/Sketch > Bibliotheken verwalten, Suche "VL53L0X", Autor Pololu)
//
// Anleitung, Verkabelung und Messtabelle: docs/10_tof_test.md, Bild: electronics/tof_test_aufbau.png
// Wichtig: Ordner und Datei muessen beide "tof_test" heissen.
//
// Warum XSHUT? Alle VL53L0X haben ab Werk dieselbe I2C-Adresse 0x29. Beim Start schaltet der Sketch
// darum alle Sensoren ueber ihren XSHUT-Pin aus, dann einzeln wieder ein und gibt jedem eine eigene
// Adresse (0x30, 0x31, 0x32, 0x33). Jeder angeschlossene Sensor braucht deshalb seinen XSHUT-Draht.
// Die neue Adresse gilt nur bis zum Ausschalten, sie wird bei jedem Start neu vergeben.
//
// Bedienung ueber den Seriellen Monitor (eintippen, Enter):
//   m        Messreihe: 50 Messungen, Mittelwert, Min, Max, Standardabweichung, alle Einzelwerte
//   m100     dasselbe, dazu die Abweichung vom wahren Abstand (hier 100 mm)
//   k100     KALIBRIEREN: Wand steht genau 100 mm vor dem Sensor
//            1 Punkt  -> fester Versatz wird korrigiert
//            2 Punkte -> (z. B. k50 und k200) Versatz und Steigung werden korrigiert
//   l        Kalibrierung des gewaehlten Sensors loeschen
//   1 2 3 4  Sensor waehlen, fuer den k, l und die Einzelwerte gelten
//   p        Ausgabe anhalten / weiter
//   s        I2C-Bus absuchen
//   n        Sensoren neu starten (z. B. nach dem Umstecken)
//   ?        Hilfe und gespeicherte Kalibrierung anzeigen
// Die Kalibrierung bleibt im ESP32 gespeichert, auch nach dem Ausschalten.

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <VL53L0X.h>

// ---------------- Pins (siehe docs/07_pinbelegung.md) ----------------
const uint8_t PIN_SDA = 21;  // Aufdruck D21
const uint8_t PIN_SCL = 22;  // Aufdruck D22
const uint8_t ANZAHL = 4;
const uint8_t PIN_XSHUT[ANZAHL] = {25, 26, 27, 32};  // D25, D26, D27, D32
const char* KURZ[ANZAHL] = {"VL", "VR", "SL", "SR"};
const char* NAME[ANZAHL] = {"1 vorne links", "2 vorne rechts", "3 seitlich links", "4 seitlich rechts"};

// ---------------- Einstellungen ----------------
const uint8_t STANDARD_ADRESSE = 0x29;
const uint8_t NEUE_ADRESSE[ANZAHL] = {0x30, 0x31, 0x32, 0x33};
const uint16_t ZU_WEIT_MM = 2000;  // darueber: keine Wand in Reichweite (Sensor meldet dann meist 8190/8191)
const uint32_t AUSGABE_MS = 200;
const uint8_t MESSREIHE_N = 50;

// ---------------- Kalibrierung ----------------
// richtiger Wert = a * Rohwert + b
struct Kalibrierung {
  float a, b;
  float roh[2], soll[2];  // die Messpunkte, aus denen a und b berechnet wurden
  uint8_t punkte;         // 0 = nicht kalibriert
};

struct Statistik {
  uint8_t gueltig, fehler;
  uint16_t kleinster, groesster;
  float mittel, abweichung;  // abweichung = Standardabweichung
};

VL53L0X sensor[ANZAHL];
bool aktiv[ANZAHL];
Kalibrierung kal[ANZAHL];
Preferences speicher;
uint8_t gewaehlt = 0;
bool angehalten = false;
uint32_t letzteAusgabe = 0;

bool antwortet(uint8_t adresse) {
  Wire.beginTransmission(adresse);
  return Wire.endTransmission() == 0;
}

void kalZuruecksetzen(uint8_t i) {
  kal[i] = {1.0f, 0.0f, {0, 0}, {0, 0}, 0};
}

void kalLaden() {
  speicher.begin("tofkal", false);
  for (uint8_t i = 0; i < ANZAHL; i++) {
    char schluessel[3] = {'k', (char)('0' + i), 0};
    kalZuruecksetzen(i);
    if (speicher.isKey(schluessel)) speicher.getBytes(schluessel, &kal[i], sizeof(Kalibrierung));
  }
  speicher.end();
}

void kalSpeichern(uint8_t i) {
  char schluessel[3] = {'k', (char)('0' + i), 0};
  speicher.begin("tofkal", false);
  speicher.putBytes(schluessel, &kal[i], sizeof(Kalibrierung));
  speicher.end();
}

uint16_t korrigiere(uint8_t i, float roh) {
  float v = kal[i].a * roh + kal[i].b;
  return v < 0 ? 0 : (uint16_t)(v + 0.5f);
}

void kalZeigen(uint8_t i) {
  Serial.printf("  %-17s ", NAME[i]);
  if (kal[i].punkte == 0) {
    Serial.println(F("nicht kalibriert"));
    return;
  }
  Serial.printf("richtig = %.4f * roh %+.1f mm   (aus ", kal[i].a, kal[i].b);
  for (uint8_t p = 0; p < kal[i].punkte; p++)
    Serial.printf("%s%.0f mm: roh %.1f", p ? ", " : "", kal[i].soll[p], kal[i].roh[p]);
  Serial.println(F(")"));
}

void scan() {
  Serial.println(F("I2C-Scan:"));
  uint8_t gefunden = 0;
  for (uint8_t a = 1; a < 127; a++) {
    if (!antwortet(a)) continue;
    gefunden++;
    Serial.printf("  0x%02X", a);
    if (a == STANDARD_ADRESSE) Serial.print(F("  VL53L0X mit Standardadresse (noch nicht umadressiert)"));
    else if (a >= NEUE_ADRESSE[0] && a <= NEUE_ADRESSE[ANZAHL - 1]) Serial.printf("  VL53L0X Sensor %s", NAME[a - NEUE_ADRESSE[0]]);
    else if (a == 0x68 || a == 0x69) Serial.print(F("  vermutlich MPU6050"));
    Serial.println();
  }
  if (gefunden == 0) Serial.println(F("  nichts gefunden: SDA/SCL vertauscht? VIN an 3V3? GND? Pins angeloetet?"));
}

void ausschalten(uint8_t i) {
  pinMode(PIN_XSHUT[i], OUTPUT);
  digitalWrite(PIN_XSHUT[i], LOW);
}

void starteSensoren() {
  // 1. Alle Sensoren aus (XSHUT auf LOW), dadurch vergessen sie auch alte Adressen
  for (uint8_t i = 0; i < ANZAHL; i++) {
    ausschalten(i);
    aktiv[i] = false;
  }
  delay(20);
  if (antwortet(STANDARD_ADRESSE)) {
    Serial.println(F("WARNUNG: Ein Sensor antwortet, obwohl alle XSHUT auf LOW sind."));
    Serial.println(F("         Bei mindestens einem Sensor fehlt der XSHUT-Draht oder er steckt am falschen Pin."));
  }

  // 2. Einzeln einschalten und umadressieren
  for (uint8_t i = 0; i < ANZAHL; i++) {
    // Loslassen statt HIGH: der Pull-up auf dem Modul schaltet den Sensor ein.
    // So bekommt der XSHUT-Eingang nicht die vollen 3,3 V vom ESP32.
    pinMode(PIN_XSHUT[i], INPUT);
    delay(10);
    Serial.printf("Sensor %-17s (XSHUT D%d): ", NAME[i], PIN_XSHUT[i]);
    if (!antwortet(STANDARD_ADRESSE)) {
      Serial.println(F("nicht gefunden"));
      ausschalten(i);
      continue;
    }
    sensor[i] = VL53L0X();  // frisches Objekt mit Standardadresse 0x29 (wichtig beim Neustart mit 'n')
    sensor[i].setTimeout(500);
    if (!sensor[i].init()) {
      Serial.println(F("antwortet, aber Start (init) fehlgeschlagen"));
      ausschalten(i);
      continue;
    }
    sensor[i].setAddress(NEUE_ADRESSE[i]);
    sensor[i].startContinuous(0);  // misst ununterbrochen, ca. alle 33 ms ein Wert
    aktiv[i] = true;
    Serial.printf("ok, neue Adresse 0x%02X\n", NEUE_ADRESSE[i]);
  }

  // gewaehlten Sensor auf einen angeschlossenen setzen
  if (!aktiv[gewaehlt])
    for (uint8_t i = 0; i < ANZAHL; i++)
      if (aktiv[i]) {
        gewaehlt = i;
        break;
      }
}

// Liest einen Rohwert. Rueckgabe: Abstand in mm, 0 = Timeout, 0xFFFF = keine Wand in Reichweite
uint16_t lies(uint8_t i) {
  uint16_t mm = sensor[i].readRangeContinuousMillimeters();
  if (sensor[i].timeoutOccurred()) return 0;
  if (mm > ZU_WEIT_MM) return 0xFFFF;
  return mm;
}

void zeile() {
  uint8_t anzahlAktiv = 0;
  for (uint8_t i = 0; i < ANZAHL; i++) anzahlAktiv += aktiv[i];

  for (uint8_t i = 0; i < ANZAHL; i++) {
    if (anzahlAktiv == 1 && !aktiv[i]) continue;  // bei einem Sensor nur diesen zeigen
    Serial.printf("%s ", KURZ[i]);
    if (!aktiv[i]) {
      Serial.print(F("   --    "));
    } else {
      uint16_t mm = lies(i);
      if (mm == 0) Serial.print(F("TIMEOUT  "));
      else if (mm == 0xFFFF) Serial.print(F("zu weit  "));
      else if (anzahlAktiv == 1) Serial.printf("roh %4u mm  ->  kalibriert %4u mm%s", mm, korrigiere(i, mm), kal[i].punkte ? "" : "  (noch nicht kalibriert)");
      else Serial.printf("%4u mm  ", korrigiere(i, mm));
    }
    if (anzahlAktiv > 1 && i < ANZAHL - 1) Serial.print(F("| "));
  }
  Serial.println();
}

// 50 Messungen eines Sensors; werte[] bekommt die gueltigen Rohwerte
Statistik messe(uint8_t i, uint16_t* werte) {
  Statistik st = {0, 0, 0xFFFF, 0, 0, 0};
  float summe = 0;
  for (uint8_t k = 0; k < MESSREIHE_N; k++) {
    uint16_t mm = lies(i);
    if (mm == 0 || mm == 0xFFFF) {
      st.fehler++;
      continue;
    }
    werte[st.gueltig++] = mm;
    summe += mm;
    if (mm < st.kleinster) st.kleinster = mm;
    if (mm > st.groesster) st.groesster = mm;
  }
  if (st.gueltig == 0) return st;
  st.mittel = summe / st.gueltig;
  float q = 0;
  for (uint8_t k = 0; k < st.gueltig; k++) q += (werte[k] - st.mittel) * (werte[k] - st.mittel);
  st.abweichung = st.gueltig > 1 ? sqrtf(q / (st.gueltig - 1)) : 0;
  return st;
}

void messreihe(float soll) {  // soll <= 0: wahrer Abstand unbekannt
  Serial.printf("\nMessreihe: %d Messungen, Sensor und Wand nicht bewegen ...\n", MESSREIHE_N);
  uint16_t werte[MESSREIHE_N];
  for (uint8_t i = 0; i < ANZAHL; i++) {
    if (!aktiv[i]) continue;
    Statistik st = messe(i, werte);
    Serial.printf("Sensor %s\n", NAME[i]);
    if (st.gueltig == 0) {
      Serial.println(F("  keine gueltigen Werte (zu weit oder Timeout)"));
      continue;
    }
    float korr = kal[i].a * st.mittel + kal[i].b;
    if (i == gewaehlt) {
      Serial.println(F("  Nr;Rohwert_mm;Kalibriert_mm"));
      for (uint8_t k = 0; k < st.gueltig; k++) Serial.printf("  %u;%u;%u\n", k + 1, werte[k], korrigiere(i, werte[k]));
    }
    Serial.printf("  Gueltig %u, Fehlmessungen %u\n", st.gueltig, st.fehler);
    Serial.printf("  Roh:         Mittel %.1f mm  Min %u  Max %u  Standardabweichung %.1f mm\n",
                  st.mittel, st.kleinster, st.groesster, st.abweichung);
    Serial.printf("  Kalibriert:  Mittel %.1f mm%s\n", korr, kal[i].punkte ? "" : "  (noch nicht kalibriert, gleich Rohwert)");
    if (soll > 0) {
      Serial.printf("  Wahrer Abstand %.0f mm: Abweichung roh %+.1f mm (%+.1f %%), kalibriert %+.1f mm (%+.1f %%)\n",
                    soll, st.mittel - soll, (st.mittel - soll) / soll * 100, korr - soll, (korr - soll) / soll * 100);
    }
  }
}

void kalibriere(float soll) {
  uint8_t i = gewaehlt;
  if (!aktiv[i]) {
    Serial.println(F("Kein Sensor aktiv."));
    return;
  }
  if (soll < 30 || soll > 1000) {
    Serial.println(F("Abstand angeben, 30 bis 1000 mm, z. B. k100"));
    return;
  }
  Serial.printf("\nKalibriere Sensor %s bei %.0f mm, nichts bewegen ...\n", NAME[i], soll);
  uint16_t werte[MESSREIHE_N];
  Statistik st = messe(i, werte);
  if (st.gueltig < MESSREIHE_N - 10) {
    Serial.printf("Abgebrochen: nur %u gueltige Werte. Wand in Reichweite?\n", st.gueltig);
    return;
  }

  Kalibrierung neu = kal[i];
  int8_t stelle = -1;
  for (uint8_t p = 0; p < neu.punkte; p++)
    if (fabsf(neu.soll[p] - soll) < 20) stelle = p;  // gleicher Abstand: Punkt ersetzen
  if (stelle < 0) {
    if (neu.punkte < 2) {
      stelle = neu.punkte++;
    } else {  // aelteren Punkt verwerfen
      neu.soll[0] = neu.soll[1];
      neu.roh[0] = neu.roh[1];
      stelle = 1;
    }
  }
  neu.soll[stelle] = soll;
  neu.roh[stelle] = st.mittel;

  if (neu.punkte == 1) {
    neu.a = 1.0f;
    neu.b = neu.soll[0] - neu.roh[0];
  } else {
    float d = neu.roh[1] - neu.roh[0];
    neu.a = d != 0 ? (neu.soll[1] - neu.soll[0]) / d : 0;
    neu.b = neu.soll[0] - neu.a * neu.roh[0];
    if (neu.a < 0.7f || neu.a > 1.3f) {
      Serial.printf("Abgebrochen: Steigung %.2f ist unplausibel. Abstaende pruefen, mit l loeschen und neu.\n", neu.a);
      return;
    }
  }
  kal[i] = neu;
  kalSpeichern(i);
  Serial.printf("Rohwert im Mittel %.1f mm (Standardabweichung %.1f mm)\n", st.mittel, st.abweichung);
  Serial.println(F("Gespeichert:"));
  kalZeigen(i);
  if (st.abweichung > 5) Serial.println(F("Hinweis: Werte streuen stark, Aufbau pruefen (wackelt etwas? Wand hell und glatt?)."));
}

void hilfe() {
  Serial.println(F("Befehle: m oder m100 = Messreihe, k100 = bei 100 mm kalibrieren, l = Kalibrierung loeschen,"));
  Serial.println(F("         1-4 = Sensor waehlen, p = anhalten/weiter, s = Scan, n = neu starten, ? = Hilfe"));
  Serial.printf("Gewaehlt: Sensor %s\n", NAME[gewaehlt]);
  for (uint8_t i = 0; i < ANZAHL; i++)
    if (aktiv[i]) kalZeigen(i);
}

void befehl(const String& zeichen) {
  char c = zeichen[0];
  String rest = zeichen.substring(1);
  rest.trim();
  float zahl = rest.toFloat();

  if (c == 'p') {
    angehalten = !angehalten;
    Serial.println(angehalten ? F("angehalten (p = weiter)") : F("weiter"));
    return;
  }
  if (c == 'm' || c == 'k') {
    if (c == 'm') messreihe(zahl);
    else kalibriere(zahl);
    angehalten = true;  // damit das Ergebnis stehen bleibt
    Serial.println(F("Ausgabe angehalten (p = weiter)"));
    return;
  }
  if (c >= '1' && c <= '4') {
    gewaehlt = c - '1';
    Serial.printf("Gewaehlt: Sensor %s%s\n", NAME[gewaehlt], aktiv[gewaehlt] ? "" : " (nicht angeschlossen)");
  } else if (c == 'l') {
    kalZuruecksetzen(gewaehlt);
    kalSpeichern(gewaehlt);
    Serial.printf("Kalibrierung geloescht: Sensor %s\n", NAME[gewaehlt]);
  } else if (c == 's') {
    scan();
  } else if (c == 'n') {
    starteSensoren();
    scan();
  } else if (c == '?') {
    hilfe();
    angehalten = true;
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(200);
  delay(500);
  Serial.println(F("\n=== ToF-Test und Kalibrierung VL53L0X ==="));
  kalLaden();
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(400000);
  starteSensoren();
  scan();
  hilfe();
}

void loop() {
  if (Serial.available()) {
    String eingabe = Serial.readStringUntil('\n');
    eingabe.trim();
    if (eingabe.length() > 0) befehl(eingabe);
  }
  if (!angehalten && millis() - letzteAusgabe >= AUSGABE_MS) {
    letzteAusgabe = millis();
    zeile();
  }
}
