// ============================================================
//  FIRMWARE - Surveillance IoT d'une serre pilote      v1.0
//  Carte   : Arduino UNO R4 WiFi (carte "Arduino UNO R4 WiFi")
//  Capteurs passifs (excitation par une broche numerique) :
//     - NTC 10 kohm   (temperature)   excitation D8, lecture A0
//     - LDR           (lumiere)       excitation D9, lecture A1
//     - Sonde de sol  (humidite)      excitation D7, lecture A2
//  Sortie : LED "irrigation conseillee" sur D6 (resistance 470 ohm)
//  Chaine : Capteurs -> Arduino -> Wi-Fi -> ThingSpeak -> application web
//
//  Champs ThingSpeak :
//     field1 = temperature (C)          field5 = RSSI Wi-Fi (dBm)
//     field2 = lumiere (indice 0-100)   field6 = echecs d'envoi cumules
//     field3 = humidite du sol (%)      field7 = code defaut capteurs
//     field4 = irrigation conseillee    field8 = duree de l'envoi (ms)
//
//  Commandes serie (115200 bauds) : t = cycle immediat, i = infos reseau
// ============================================================

#include <WiFiS3.h>

// ---------------- A ADAPTER ----------------
const char WIFI_SSID[]  = "VOTRE_SSID";
const char WIFI_PASS[]  = "VOTRE_MOT_DE_PASSE";
const char TS_HOST[]    = "api.thingspeak.com";
const char TS_API_KEY[] = "VOTRE_WRITE_API_KEY";

// Compte gratuit ThingSpeak : intervalle minimal 15 s entre deux envois.
// 30 s pour la validation ; passer a 300000 (5 min) en exploitation.
const unsigned long PERIODE_CYCLE = 30000;

// ---------------- Broches ----------------
const byte PIN_NTC = A0;
const byte PIN_LDR = A1;
const byte PIN_SOL = A2;
const byte EXC_NTC = 8;
const byte EXC_LDR = 9;
const byte EXC_SOL = 7;
const byte PIN_LED_IRRIG = 6;

// ---------------- Convertisseur ----------------
const int   ADC_BITS = 12;
const int   ADC_MAX  = 4095;          // 2^12 - 1
const float VREF     = 5.0;           // alimentation de la carte
const int   ADC_TOL  = 20;            // marge pour detecter 0 ou pleine echelle
const byte  NB_ECHANTILLONS = 16;

// ---------------- Thermistance NTC ----------------
const float R_REF  = 10000.0;         // resistance fixe du diviseur
const float R0_NTC = 10000.0;         // NTC a 25 C
const float B_NTC  = 3950.0;          // coefficient beta (fiche technique)
const float T0_K   = 298.15;          // 25 C en kelvin

// ---------------- Etalonnage sonde de sol ----------------
// A mesurer : valeur brute sonde a l'air (sec) et plongee dans l'eau (humide)
const int SOL_ADC_SEC    = 150;
const int SOL_ADC_HUMIDE = 2300;

// Seuils d'irrigation avec hysteresis (%)
const float SEUIL_SEC    = 35.0;      // en dessous : irrigation conseillee
const float SEUIL_HUMIDE = 55.0;      // au dessus : arret du conseil

// ---------------- Etat ----------------
unsigned long dernierCycle = 0;
unsigned long nbEnvoisOk = 0;
unsigned long nbEchecs = 0;
bool irrigationConseillee = false;
int  codeHttp = 0;
unsigned long dureeEnvoi = 0;

WiFiClient client;

// ============================================================
//  Mesures
// ============================================================

// Excite le capteur, attend la stabilisation, moyenne N lectures, coupe l'excitation
int lireBrut(byte brocheExc, byte brocheAdc, unsigned int stabilisationMs) {
  digitalWrite(brocheExc, HIGH);
  delay(stabilisationMs);
  analogRead(brocheAdc);                // lecture a vide (stabilise l'echantillonneur)
  long somme = 0;
  for (byte i = 0; i < NB_ECHANTILLONS; i++) {
    somme += analogRead(brocheAdc);
    delay(2);
  }
  digitalWrite(brocheExc, LOW);
  return (int)(somme / NB_ECHANTILLONS);
}

// Diviseur : Vout = Vexc * Rntc / (R_REF + Rntc)  ->  Rntc = R_REF * adc / (ADC_MAX - adc)
float calculerTemperature(int adc) {
  if (adc <= ADC_TOL || adc >= ADC_MAX - ADC_TOL) return NAN;   // circuit ouvert ou court-circuit
  float r = R_REF * (float)adc / (float)(ADC_MAX - adc);
  float inv = 1.0 / T0_K + log(r / R0_NTC) / B_NTC;
  float t = 1.0 / inv - 273.15;
  if (t < -30.0 || t > 90.0) return NAN;                        // valeur non plausible
  return t;
}

float calculerLumiere(int adc) {
  return 100.0 * (float)adc / (float)ADC_MAX;                   // indice relatif, non etalonne en lux
}

float calculerHumiditeSol(int adc) {
  float pct = 100.0 * (float)(adc - SOL_ADC_SEC) / (float)(SOL_ADC_HUMIDE - SOL_ADC_SEC);
  if (pct < 0.0) pct = 0.0;
  if (pct > 100.0) pct = 100.0;
  return pct;
}

float enVolts(int adc) {
  return VREF * (float)adc / (float)ADC_MAX;
}

// ============================================================
//  Reseau
// ============================================================
bool connecterWifi() {
  if (WiFi.status() == WL_CONNECTED) return true;

  Serial.print("[WIFI] connexion a ");
  Serial.println(WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long debut = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - debut < 15000) {
    delay(500);
    Serial.print('.');
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[WIFI] connecte, IP = ");
    Serial.print(WiFi.localIP());
    Serial.print(", RSSI = ");
    Serial.print(WiFi.RSSI());
    Serial.println(" dBm");
    return true;
  }
  Serial.print("[WIFI] echec, code statut = ");
  Serial.println(WiFi.status());
  return false;
}

// Envoi HTTP vers ThingSpeak. Retourne vrai si le serveur renvoie un identifiant > 0.
// HTTP/1.0 : evite la reponse "chunked" et simplifie la lecture.
bool envoyerThingSpeak(float temp, float lum, float sol, int irrig, int defauts) {
  String url = String("/update?api_key=") + TS_API_KEY;
  if (!isnan(temp)) url += "&field1=" + String(temp, 1);
  url += "&field2=" + String(lum, 1);
  url += "&field3=" + String(sol, 1);
  url += "&field4=" + String(irrig);
  url += "&field5=" + String(WiFi.RSSI());
  url += "&field6=" + String(nbEchecs);
  url += "&field7=" + String(defauts);
  url += "&field8=" + String(dureeEnvoi);

  unsigned long debut = millis();
  codeHttp = 0;

  if (!client.connect(TS_HOST, 80)) {
    Serial.println("[HTTP] connexion au serveur impossible (DNS, pare-feu ou acces internet ?)");
    return false;
  }

  client.print("GET ");
  client.print(url);
  client.println(" HTTP/1.0");
  client.print("Host: ");
  client.println(TS_HOST);
  client.println("Connection: close");
  client.println();

  unsigned long attente = millis();
  while (!client.available() && millis() - attente < 5000) delay(10);

  String ligne = client.readStringUntil('\n');          // ex. "HTTP/1.1 200 OK"
  if (ligne.length() >= 12) codeHttp = ligne.substring(9, 12).toInt();

  while (client.available()) {                           // saute les en-tetes
    ligne = client.readStringUntil('\n');
    if (ligne.length() <= 1) break;
  }
  String corps = client.readString();
  corps.trim();
  client.stop();

  dureeEnvoi = millis() - debut;
  long idEntree = corps.toInt();

  Serial.print("[HTTP] code = ");
  Serial.print(codeHttp);
  Serial.print(", reponse = ");
  Serial.print(corps);
  Serial.print(", duree = ");
  Serial.print(dureeEnvoi);
  Serial.println(" ms");

  if (codeHttp != 200) return false;
  if (idEntree <= 0) {
    Serial.println("[HTTP] reponse 0 : cle API fausse, ou envoi trop rapide (< 15 s)");
    return false;
  }
  return true;
}

// ============================================================
//  Cycle complet : mesure, decision, envoi
// ============================================================
void cycle() {
  Serial.println("------------------------------------------");

  int brutNtc = lireBrut(EXC_NTC, PIN_NTC, 5);
  int brutLdr = lireBrut(EXC_LDR, PIN_LDR, 5);
  int brutSol = lireBrut(EXC_SOL, PIN_SOL, 50);   // sonde de sol : lecture breve pour limiter la corrosion

  float temp = calculerTemperature(brutNtc);
  float lum  = calculerLumiere(brutLdr);
  float sol  = calculerHumiditeSol(brutSol);

  int defauts = 0;
  if (isnan(temp)) defauts |= 1;                           // NTC debranchee ou en court-circuit
  if (brutSol >= ADC_MAX - ADC_TOL) defauts |= 2;          // sonde de sol en court-circuit

  Serial.print("[ADC] NTC = "); Serial.print(brutNtc);
  Serial.print(" ("); Serial.print(enVolts(brutNtc), 2); Serial.println(" V)");
  Serial.print("[ADC] LDR = "); Serial.print(brutLdr);
  Serial.print(" ("); Serial.print(enVolts(brutLdr), 2); Serial.println(" V)");
  Serial.print("[ADC] SOL = "); Serial.print(brutSol);
  Serial.print(" ("); Serial.print(enVolts(brutSol), 2); Serial.println(" V)");

  Serial.print("[MESURE] T = ");
  if (isnan(temp)) Serial.print("DEFAUT"); else Serial.print(temp, 1);
  Serial.print(" C | Lumiere = "); Serial.print(lum, 1);
  Serial.print(" | Sol = "); Serial.print(sol, 1);
  Serial.println(" %");
  if (defauts & 1) Serial.println("[DEFAUT] NTC : circuit ouvert ou court-circuit (verifier D8, A0, 10 kohm)");
  if (defauts & 2) Serial.println("[DEFAUT] Sonde de sol : valeur pleine echelle (court-circuit ?)");

  // Decision d'irrigation avec hysteresis
  if (!irrigationConseillee && sol < SEUIL_SEC) irrigationConseillee = true;
  else if (irrigationConseillee && sol > SEUIL_HUMIDE) irrigationConseillee = false;
  digitalWrite(PIN_LED_IRRIG, irrigationConseillee ? HIGH : LOW);
  Serial.print("[IRRIGATION] conseillee = ");
  Serial.println(irrigationConseillee ? "OUI" : "non");

  // Reseau et cloud
  if (!connecterWifi()) {
    nbEchecs++;
    Serial.println("[CHAINE] arret a l'etape Wi-Fi");
    return;
  }

  bool ok = envoyerThingSpeak(temp, lum, sol, irrigationConseillee ? 1 : 0, defauts);
  if (ok) {
    nbEnvoisOk++;
    Serial.println("[CHAINE] envoi reussi, donnees disponibles dans le cloud");
    digitalWrite(LED_BUILTIN, HIGH);                       // clignotement bref = envoi reussi
    delay(150);
    digitalWrite(LED_BUILTIN, LOW);
  } else {
    nbEchecs++;
    Serial.println("[CHAINE] echec de l'envoi");
  }
  Serial.print("[BILAN] envois reussis = "); Serial.print(nbEnvoisOk);
  Serial.print(", echecs = "); Serial.println(nbEchecs);
}

void afficherReseau() {
  Serial.print("[INFO] statut Wi-Fi = "); Serial.println(WiFi.status());
  Serial.print("[INFO] IP = "); Serial.println(WiFi.localIP());
  Serial.print("[INFO] RSSI = "); Serial.print(WiFi.RSSI()); Serial.println(" dBm");
  Serial.print("[INFO] firmware du module Wi-Fi = "); Serial.println(WiFi.firmwareVersion());
}

// ============================================================
//  setup / loop
// ============================================================
void setup() {
  Serial.begin(115200);
  unsigned long t0 = millis();
  while (!Serial && millis() - t0 < 3000) { }

  analogReadResolution(ADC_BITS);

  pinMode(EXC_NTC, OUTPUT);
  pinMode(EXC_LDR, OUTPUT);
  pinMode(EXC_SOL, OUTPUT);
  pinMode(PIN_LED_IRRIG, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(EXC_NTC, LOW);
  digitalWrite(EXC_LDR, LOW);
  digitalWrite(EXC_SOL, LOW);
  digitalWrite(PIN_LED_IRRIG, LOW);
  digitalWrite(LED_BUILTIN, LOW);

  Serial.println();
  Serial.println("Surveillance IoT serre - firmware 1.0");

  if (WiFi.status() == WL_NO_MODULE) {
    Serial.println("[WIFI] module Wi-Fi introuvable : verifier la carte selectionnee");
    while (true) { }
  }
  afficherReseau();
  Serial.println("Commandes : t = cycle immediat, i = infos reseau");

  dernierCycle = millis() - PERIODE_CYCLE;                 // premier cycle immediat
}

void loop() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == 't') dernierCycle = millis() - PERIODE_CYCLE;
    if (c == 'i') afficherReseau();
  }

  if (millis() - dernierCycle >= PERIODE_CYCLE) {
    dernierCycle = millis();
    cycle();
  }
}
