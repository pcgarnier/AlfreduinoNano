// Arduino Nano 33 BLE Sense Rev2 : capteurs -> USB et Bluetooth, LED RGB <- USB et Bluetooth
#include <Arduino_BMI270_BMM150.h>
#include <Arduino_HS300x.h>
#include <Arduino_LPS22HB.h>
#include <Arduino_APDS9960.h>
#include <PDM.h>
#include <ArduinoBLE.h>

char nomBle[10] = "Arduino_Nano_????";             // nom unique, complété au démarrage

BLEService service("6e400001-b5a3-f393-e0a9-e50e24dcca9e");
BLECharacteristic rx("6e400002-b5a3-f393-e0a9-e50e24dcca9e", BLEWrite | BLEWriteWithoutResponse, 20);
BLECharacteristic tx("6e400003-b5a3-f393-e0a9-e50e24dcca9e", BLENotify, 20);

// Bluetooth : un octet de type + des entiers 16 bits + état des capteurs (20 octets max)
uint8_t paquet[20];
void mettre(int i, float v) {
  int16_t e = (int16_t)constrain(v, -32767.0f, 32767.0f);
  memcpy(paquet + 1 + 2 * i, &e, 2);
}

// Dernières valeurs lues, communes à l'USB et au Bluetooth
float ax, ay, az, gx, gy, gz, mx, my, mz, niveau = 0;
float temperature = 0, humidite = 0, pression = 0;        // °C, %, kPa
int r = 0, g = 0, b = 0, c = 0, prox = -1;

bool okImu, okHs, okBaro, okApds, okMic, okBle;
short son[256];
volatile int nSon = 0;
unsigned long tUsb = 0, tBle = 0, tLent = 0;
char ligne[32];                             // commande reçue par USB
byte n = 0;

void lireMicro() {
  int octets = min(PDM.available(), (int)sizeof(son));
  PDM.read(son, octets);
  nSon = octets / 2;
}

// La LED intégrée est active à l'état bas
void led(int rv, int vv, int bv) {
  analogWrite(LEDR, 255 - constrain(rv, 0, 255));
  analogWrite(LEDG, 255 - constrain(vv, 0, 255));
  analogWrite(LEDB, 255 - constrain(bv, 0, 255));
}

// Commande "L rouge vert bleu", identique en USB et en Bluetooth
void commande(const char *texte) {
  int rv, vv, bv;
  if (sscanf(texte, "L %d %d %d", &rv, &vv, &bv) == 3) led(rv, vv, bv);
}

void triplet(const char *cle, float x, float y, float z) {
  Serial.print(",\""); Serial.print(cle); Serial.print("\":[");
  Serial.print(x, 3); Serial.print(',');
  Serial.print(y, 3); Serial.print(',');
  Serial.print(z, 3); Serial.print(']');
}

void valeur(const char *cle, float v) {
  Serial.print(",\""); Serial.print(cle); Serial.print("\":");
  Serial.print(v, 2);
}

void lireMouvement() {
  if (!okImu) return;
  if (IMU.accelerationAvailable()) IMU.readAcceleration(ax, ay, az);
  if (IMU.gyroscopeAvailable()) IMU.readGyroscope(gx, gy, gz);
  if (IMU.magneticFieldAvailable()) IMU.readMagneticField(mx, my, mz);
}

void lireSon() {                            // amplitude efficace, sans la composante continue
  if (!okMic || nSon <= 0) return;
  float moy = 0, somme = 0;
  int N = nSon;
  for (int i = 0; i < N; i++) moy += son[i];
  moy /= N;
  for (int i = 0; i < N; i++) somme += (son[i] - moy) * (son[i] - moy);
  niveau = sqrt(somme / N);
}

void setup() {
  Serial.begin(115200);                     // on n'attend pas l'USB : la carte marche aussi sur batterie
  pinMode(LEDR, OUTPUT); pinMode(LEDG, OUTPUT); pinMode(LEDB, OUTPUT);
  led(0, 0, 0);
  okImu = IMU.begin();
  okHs = HS300x.begin();
  okBaro = BARO.begin();
  okApds = APDS.begin();
  PDM.onReceive(lireMicro);
  okMic = PDM.begin(1, 16000);

  okBle = BLE.begin();
  if (!okBle) {                             // LED rouge : Bluetooth indisponible, l'USB reste utilisable
    led(255, 0, 0);
    return;
  }
  String adresse = BLE.address();           // propre à chaque carte, ex. "a1:b2:c3:d4:3f:7a"
  adresse.toUpperCase();
  snprintf(nomBle, sizeof(nomBle), "Nano_%c%c%c%c",
           adresse[12], adresse[13], adresse[15], adresse[16]);
  BLE.setDeviceName(nomBle);
  BLE.setLocalName(nomBle);
  BLE.setAdvertisedService(service);
  service.addCharacteristic(rx);
  service.addCharacteristic(tx);
  BLE.addService(service);
  BLE.advertise();
}

void loop() {
  if (okBle) {
    BLE.poll();
    if (rx.written()) {
      char texte[21] = {0};
      memcpy(texte, rx.value(), min(rx.valueLength(), 20));
      commande(texte);
    }
  }
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n') {
      ligne[n] = 0; n = 0;
      commande(ligne);
    } else if (n < sizeof(ligne) - 1) ligne[n++] = ch;
  }

  if (okApds) {
    if (APDS.colorAvailable()) APDS.readColor(r, g, b, c);
    if (APDS.proximityAvailable()) prox = APDS.readProximity();
  }

  bool usb = Serial;                        // la page (ou le moniteur série) est connectée en USB
  bool ble = okBle && BLE.connected() && tx.subscribed();
  if (!usb && !ble) return;

  // Mouvement et son : 20 Hz en USB, 10 Hz en Bluetooth
  bool envoiUsb = usb && millis() - tUsb >= 50;
  bool envoiBle = ble && millis() - tBle >= 100;
  if (envoiUsb || envoiBle) {
    lireMouvement();
    lireSon();
  }
  if (envoiUsb) {
    tUsb = millis();
    Serial.print("{\"ms\":"); Serial.print(tUsb);
    if (okImu) {
      triplet("a", ax, ay, az);
      triplet("g", gx, gy, gz);
      triplet("m", mx, my, mz);
    }
    if (okMic) valeur("s", niveau);
    Serial.println("}");
  }
  if (envoiBle) {
    tBle = millis();
    if (okImu) {
      paquet[0] = 1;
      mettre(0, ax * 1000); mettre(1, ay * 1000); mettre(2, az * 1000);
      mettre(3, gx * 10);   mettre(4, gy * 10);   mettre(5, gz * 10);
      mettre(6, mx * 10);   mettre(7, my * 10);   mettre(8, mz * 10);
      tx.writeValue(paquet, 19);
    }
  }

  if (millis() - tLent < 500) return;       // environnement et lumière : 2 Hz
  tLent = millis();
  if (okHs) {
    temperature = HS300x.readTemperature();
    humidite = HS300x.readHumidity();
  }
  if (okBaro) pression = BARO.readPressure();

  if (usb) {
    Serial.print("{\"ms\":"); Serial.print(tLent);
    if (okBle) {                            // nom lisible dans le moniteur série
      Serial.print(",\"nom\":\""); Serial.print(nomBle); Serial.print('"');
    }
    if (okHs) {
      valeur("t", temperature);
      valeur("h", humidite);
    }
    if (okBaro) valeur("p", pression * 10); // kPa -> hPa
    if (okApds) {
      triplet("c", r, g, b);
      valeur("cl", c);
      if (prox >= 0) valeur("x", prox);
    }
    Serial.print(",\"err\":\"");
    if (!okImu) Serial.print("IMU ");
    if (!okHs) Serial.print("HS300x ");
    if (!okBaro) Serial.print("LPS22HB ");
    if (!okApds) Serial.print("APDS9960 ");
    if (!okMic) Serial.print("micro ");
    Serial.println("\"}");
  }
  if (ble) {
    paquet[0] = 2;
    mettre(0, niveau);
    mettre(1, temperature * 100);
    mettre(2, humidite * 100);
    mettre(3, pression * 100);              // kPa -> hPa x 10
    mettre(4, r); mettre(5, g); mettre(6, b); mettre(7, c); mettre(8, prox);
    paquet[19] = (!okImu) | (!okHs << 1) | (!okBaro << 2) | (!okApds << 3) | (!okMic << 4);
    tx.writeValue(paquet, 20);
  }
}
