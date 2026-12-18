// Sentinelle v3 - compatible avec l'appli web GitHub (BLE) ET MIT App Inventor (Bluetooth classique)
// Carte : ESP32 Dev Module, Partition Scheme = "Huge APP" (obligatoire : les deux Bluetooth ensemble sont gros)
// Si ca plante au demarrage : mets USE_BLE ou USE_SPP a 0 pour n'utiliser qu'un seul Bluetooth.
// ESP32 + MPU6050 + buzzer + bouton
// Reconnait : CHUTE, nid de poule, bosse, choc lateral, choc fort
#include <Wire.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#define USE_BLE 1   // 1 = appli web GitHub
#define USE_SPP 1   // 1 = appli MIT App Inventor
#if USE_SPP
#include "BluetoothSerial.h"
#endif

#define SDA_PIN 21
#define SCL_PIN 22
#define BTN_PIN 4
#define BUZ_PIN 25
#define LED_PIN 2
#define MPU 0x68
#define MAXH 10
#define SVC_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define RX_UUID  "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define TX_UUID  "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"
enum { CHUTE, NID, BOSSE, LATERAL, CHOC };

float seuilG = 3.0; uint16_t dureeS = 15; bool armed = true, confirmOn = true;
Preferences prefs;
bool alarmOn, inEvent, bleOn, pHist, pCfg, synced, lastBtn, btnIgn;
unsigned long alarmStart, lockUntil, evStart, ffLast, lowStart, lastSample, lastLive, btnStart, durLast;
uint32_t tOff;
float rx = 0, ry = 0, rz = 1, lx = 0, ly = 0, lz = 1;   // rx..rz = gravite au repos (reference)
float peak, vf, sx, sy, sz, sg, sg2, livePeak;
int sn; uint8_t over;
BLECharacteristic *txC;
bool bleC, sppC;
#if USE_SPP
BluetoothSerial SerialBT;
#endif
bool theft; unsigned long theftArm; uint8_t tcount, fails; unsigned long resendAt; String resendMsg;
uint8_t pre[100], rec[250], preI, half, recType; int recN; bool recOn, recReady, pRec; float pairMax;

uint32_t epoch() { return synced ? tOff + millis() / 1000 : 0; }
void tx(String s) {
#if USE_BLE
  if (bleC) { txC->setValue((uint8_t*)s.c_str(), s.length()); txC->notify(); }
#endif
#if USE_SPP
  if (sppC) { SerialBT.print(s); SerialBT.write('\n'); }
#endif
}
void sendCfg() { tx("C:" + String(seuilG, 1) + "," + String(dureeS) + "," + String(armed ? 1 : 0) + "," + String(confirmOn ? 1 : 0) + "," + String(theft ? 1 : 0)); }
void beep(int ms) { digitalWrite(BUZ_PIN, HIGH); delay(ms); digitalWrite(BUZ_PIN, LOW); }
void saveCfg() {
  prefs.putFloat("seuil", seuilG); prefs.putUShort("duree", dureeS);
  prefs.putBool("armed", armed); prefs.putBool("conf", confirmOn);
}

// ---- historique des chutes (memoire flash) ----
void saveEvent(float g) {
  uint8_t n = prefs.getUChar("n", 0);
  if (n >= MAXH) {
    for (uint8_t i = 1; i < n; i++) {
      prefs.putULong(("t" + String(i - 1)).c_str(), prefs.getULong(("t" + String(i)).c_str(), 0));
      prefs.putFloat(("g" + String(i - 1)).c_str(), prefs.getFloat(("g" + String(i)).c_str(), 0));
    }
    n = MAXH - 1;
  }
  prefs.putULong(("t" + String(n)).c_str(), epoch());
  prefs.putFloat(("g" + String(n)).c_str(), g);
  prefs.putUChar("n", n + 1);
}
void sendHist() {
  uint8_t n = prefs.getUChar("n", 0);
  tx("N:" + String(n));
  for (uint8_t i = 0; i < n; i++) {
    delay(40);
    tx("H:" + String(prefs.getULong(("t" + String(i)).c_str(), 0)) + "," +
       String(prefs.getFloat(("g" + String(i)).c_str(), 0), 1));
  }
}

// ---- alarme ----
void startAlarm(float g, bool save) {
  if (alarmOn) return;
  alarmOn = true; alarmStart = millis();
  if (save) { saveEvent(g); resendMsg = "E:0," + String(epoch()) + "," + String(g, 1); tx(resendMsg); resendAt = millis() + 800; }
  else tx("E:T");
}
void endAlarm(bool user);
void stopAlarm() { endAlarm(true); }
void endAlarm(bool user) {
  alarmOn = false; digitalWrite(BUZ_PIN, LOW); digitalWrite(LED_PIN, LOW);
  lockUntil = millis() + 3000; over = 0; tx(user ? "OFF" : "END");   // OFF = coupee par une personne, END = fin de duree
}
void startTheft(float g) {   // antivol : le velo gare a bouge
  alarmOn = true; alarmStart = millis();
  tx("E:5," + String(epoch()) + "," + String(g, 1));
}
void updAlarm() {
  if (!alarmOn) return;
  unsigned long t = millis() - alarmStart;
  if (t > (unsigned long)dureeS * 1000UL) { endAlarm(false); return; }
  bool on = (t % 400) < 250;
  digitalWrite(BUZ_PIN, on); digitalWrite(LED_PIN, on);
}

// ---- capteur ----
bool initMPU() {
  Wire.beginTransmission(MPU); Wire.write(0x6B); Wire.write(0x00);
  if (Wire.endTransmission() != 0) return false;
  Wire.beginTransmission(MPU); Wire.write(0x1C); Wire.write(0x18); Wire.endTransmission(); // +-16 g
  Wire.beginTransmission(MPU); Wire.write(0x1A); Wire.write(0x03); Wire.endTransmission(); // filtre
  return true;
}
bool readAccel(float &ax, float &ay, float &az) {
  Wire.beginTransmission(MPU); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, 6) != 6) return false;
  int16_t v[3];
  for (int i = 0; i < 3; i++) { uint8_t h = Wire.read(), l = Wire.read(); v[i] = (h << 8) | l; }
  ax = v[0] / 2048.0; ay = v[1] / 2048.0; az = v[2] / 2048.0;
  return true;
}

// ---- reconnaissance du choc ----
float fracVert(float ax, float ay, float az, float g) {   // 1 = choc vertical, 0 = choc de cote
  float rn = sqrt(rx * rx + ry * ry + rz * rz);
  return fabs(ax * rx + ay * ry + az * rz) / (rn * g + 1e-6);
}

void finishEvent() {
  inEvent = false; lockUntil = millis() + 500;
  float tilt = 0, sd = 1;
  if (sn > 10) {                                  // etat du velo apres le choc
    float mx = sx / sn, my = sy / sn, mz = sz / sn, mg = sg / sn;
    sd = sqrt(fmaxf(sg2 / sn - mg * mg, 0));      // 0 = immobile
    float mn = sqrt(mx * mx + my * my + mz * mz) + 1e-6;
    float rn = sqrt(rx * rx + ry * ry + rz * rz) + 1e-6;
    tilt = acos(constrain((mx * rx + my * ry + mz * rz) / (mn * rn), -1.0f, 1.0f)) * 57.3;
  }
  bool ff = ffLast > 0 && (long)(evStart - ffLast) < 400;   // chute libre juste avant
  bool still = sd < 0.05;
  unsigned long dur = durLast - evStart;
  uint8_t type;
  if (peak >= seuilG) type = (tilt > 40 || (ff && still)) ? CHUTE : CHOC;
  else if (vf > 0.7) type = dur < 80 ? NID : BOSSE;
  else type = LATERAL;
  recOn = false; recReady = true; recType = type;
  Serial.printf("type=%d pic=%.1fg incl=%.0f vert=%.2f duree=%lums immobile=%d chutelibre=%d\n",
                type, peak, tilt, vf, dur, still, ff);
  if (type == CHUTE) startAlarm(peak, true);
  else tx("E:" + String(type) + "," + String(epoch()) + "," + String(peak, 1));
}

void process(float ax, float ay, float az) {
  float g = sqrt(ax * ax + ay * ay + az * az);
  unsigned long now = millis();
  lx = ax; ly = ay; lz = az;
  if (g > livePeak) livePeak = g;
  if (theft) {   // mode antivol : le moindre deplacement declenche l'alarme
    if (now > theftArm && !alarmOn && now > lockUntil) {
      tcount = fabs(g - 1) > 0.25 ? tcount + 1 : 0;
      if (tcount >= 3) { tcount = 0; startTheft(g); }
    }
    return;
  }
  pairMax = fmaxf(pairMax, g);   // enregistrement brut : 1 valeur / 10 ms, en 1/10 de g
  if (++half >= 2) {
    half = 0; uint8_t v = (uint8_t)fminf(pairMax * 10, 255); pairMax = 0;
    pre[preI] = v; preI = (preI + 1) % 100;
    if (recOn && recN < 250) rec[recN++] = v;
  }
  if (g < 0.5) { if (!lowStart) lowStart = now; if (now - lowStart >= 30) ffLast = now; }
  else lowStart = 0;

  if (!inEvent) {
    if (fabs(g - 1) < 0.08) { rx += (ax - rx) * 0.002; ry += (ay - ry) * 0.002; rz += (az - rz) * 0.002; }
    if (!armed || alarmOn || now < lockUntil) { over = 0; return; }
    over = g > 1.8 ? over + 1 : 0;
    if (over < 2) return;
    over = 0;
    if (!confirmOn && g >= seuilG) { startAlarm(g, true); return; }   // mode immediat
    inEvent = true; evStart = now; durLast = now; peak = g; vf = fracVert(ax, ay, az, g);
    sx = sy = sz = sg = sg2 = 0; sn = 0;
    for (int i = 0; i < 100; i++) rec[i] = pre[(preI + i) % 100];   // 1 s avant le choc
    recN = 100; recOn = true; recReady = false;
  } else {
    unsigned long t = now - evStart;
    if (g > peak) { peak = g; vf = fracVert(ax, ay, az, g); }
    if (t < 250 && g > 1.5) durLast = now;
    if (t >= 800) { sx += ax; sy += ay; sz += az; sg += g; sg2 += g * g; sn++; }
    if (t >= 1500) finishEvent();
  }
}

// ---- envoi de l'enregistrement (2,5 s : 1 s avant + 1,5 s apres le choc) ----
void sendRec() {
  if (!recReady) { tx("R:N"); return; }
  tx("R:" + String(recType) + "," + String(recN));
  for (int i = 0; i < recN; i += 9) {
    String m = "D:";
    for (int j = i; j < i + 9 && j < recN; j++) { char h[3]; sprintf(h, "%02x", rec[j]); m += h; }
    delay(30); tx(m);
  }
  tx("R:E");
}

// ---- Bluetooth ----
void handleCmd(String m) {   // commandes recues des 2 appli
    if (m.startsWith("S:")) { seuilG = constrain(m.substring(2).toFloat(), 1.5, 15.0); saveCfg(); pCfg = true; }
    else if (m.startsWith("D:")) { dureeS = constrain(m.substring(2).toInt(), 3, 120); saveCfg(); pCfg = true; }
    else if (m.startsWith("A:")) { armed = m.substring(2).toInt() == 1; saveCfg(); pCfg = true; }
    else if (m.startsWith("M:")) { confirmOn = m.substring(2).toInt() == 1; saveCfg(); pCfg = true; }
    else if (m.startsWith("V:")) { theft = m.substring(2).toInt() == 1; tcount = 0; if (theft) theftArm = millis() + 10000; pCfg = true; }
    else if (m.startsWith("T:")) { tOff = strtoul(m.substring(2).c_str(), NULL, 10) - millis() / 1000; synced = true; }
    else if (m == "STOP") { if (alarmOn) stopAlarm(); }
    else if (m == "TEST") startAlarm(0, false);
    else if (m == "CAL") { rx = lx; ry = ly; rz = lz; }
    else if (m == "H?") pHist = true;
    else if (m == "R?") pRec = true;
    else if (m == "C?") pCfg = true;
    else if (m == "CLR") { prefs.putUChar("n", 0); pHist = true; }
}

#if USE_BLE
class SrvCB : public BLEServerCallbacks {
  void onConnect(BLEServer *s) { bleC = true; pCfg = true; }
  void onDisconnect(BLEServer *s) { bleC = false; BLEDevice::startAdvertising(); }
};
class RxCB : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) {
    String m = String(c->getValue().c_str()); m.trim();
    handleCmd(m);
  }
};
void initBLE() {
  BLEDevice::init("Sentinelle");
  BLEServer *srv = BLEDevice::createServer();
  srv->setCallbacks(new SrvCB());
  BLEService *svc = srv->createService(SVC_UUID);
  txC = svc->createCharacteristic(TX_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  txC->addDescriptor(new BLE2902());
  BLECharacteristic *r = svc->createCharacteristic(RX_UUID, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  r->setCallbacks(new RxCB());
  svc->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SVC_UUID); adv->setScanResponse(true);
  BLEDevice::startAdvertising();
}
#endif

// ---- bouton : appui = stop alarme ; appui long 2 s = activer/desactiver ----
void handleButton() {
  bool p = digitalRead(BTN_PIN) == LOW;
  if (p && !lastBtn) { btnStart = millis(); btnIgn = false; if (alarmOn) { stopAlarm(); btnIgn = true; } }
  if (p && !btnIgn && millis() - btnStart >= 2000) {
    armed = !armed; saveCfg(); pCfg = true; btnIgn = true;
    if (armed) { beep(150); delay(100); beep(150); } else beep(600);
  }
  if (!p && lastBtn && !btnIgn && millis() - btnStart < 1000) {   // appui court : etat de la detection
    if (armed) { beep(150); delay(100); beep(150); } else beep(600);
  }
  lastBtn = p;
}

void setup() {
  Serial.begin(115200);
  pinMode(BUZ_PIN, OUTPUT); pinMode(LED_PIN, OUTPUT); pinMode(BTN_PIN, INPUT_PULLUP);
  prefs.begin("chute", false);
  seuilG = prefs.getFloat("seuil", 3.0); dureeS = prefs.getUShort("duree", 15);
  armed = prefs.getBool("armed", true); confirmOn = prefs.getBool("conf", true);
  Wire.begin(SDA_PIN, SCL_PIN); Wire.setClock(400000);
  while (!initMPU()) { Serial.println("MPU6050 introuvable"); for (int i = 0; i < 3; i++) { beep(100); delay(100); } delay(1000); }
  float ax, ay, az, a = 0, b = 0, c = 0;          // calibrage : velo droit et immobile au demarrage
  for (int i = 0; i < 100; i++) { if (readAccel(ax, ay, az)) { a += ax; b += ay; c += az; } delay(5); }
  rx = a / 100; ry = b / 100; rz = c / 100; lx = rx; ly = ry; lz = rz;
#if USE_SPP
  SerialBT.begin("Sentinelle"); SerialBT.setTimeout(20);
#endif
#if USE_BLE
  initBLE();
#endif
  beep(100); delay(100); beep(100);
}

void loop() {
#if USE_SPP
  sppC = SerialBT.hasClient();
  while (SerialBT.available()) { String l = SerialBT.readStringUntil('\n'); l.trim(); if (l.length()) handleCmd(l); }
#endif
  { bool c = bleC || sppC; if (c && !bleOn) pCfg = true; bleOn = c; }
  handleButton(); updAlarm();
  if (millis() - lastSample >= 5) {
    lastSample = millis();
    float ax, ay, az;
    if (readAccel(ax, ay, az)) { fails = 0; process(ax, ay, az); }
    else if (++fails > 50) { fails = 0; initMPU(); }   // capteur bloque : on le relance
    if (bleOn && millis() - lastLive >= 200) { lastLive = millis(); tx("G:" + String(livePeak, 2)); livePeak = 0; }
  }
  if (resendAt && millis() > resendAt) { resendAt = 0; if (alarmOn) tx(resendMsg); }   // 2e envoi de l'alerte, par securite
  if (!alarmOn) digitalWrite(LED_PIN, armed && (millis() % 2000) < 60);                // LED : flash = detection active
  if (pCfg) { pCfg = false; sendCfg(); }
  if (pHist) { pHist = false; sendHist(); }
  if (pRec) { pRec = false; sendRec(); }
}
