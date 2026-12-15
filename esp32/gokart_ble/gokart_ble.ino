/*
  GoKart BLE: RPM + inclinación para el teléfono
  ----------------------------------------------
  El ESP32 mide:
    - RPM con un cable enrollado al cable de bujía (pasa por un optoacoplador PC817)
    - Inclinación lateral (roll) y frontal (pitch) con el MPU6050
  y lo manda por Bluetooth (BLE) 10 veces por segundo al teléfono,
  donde lo muestra la página tablero.html (abierta en Chrome).

  Conexiones:
    MPU6050:  VCC -> 3V3   GND -> GND   SDA -> GPIO21   SCL -> GPIO22
    PC817 (lado transistor):  pin 4 (colector) -> GPIO27 y resistencia 10k a 3V3
                              pin 3 (emisor)   -> GND
    PC817 (lado LED): ver el circuito en el documento del kit
                      (cable enrollado -> 1k -> pin 1;  pin 2 -> chasis/tierra motor;
                       diodo 1N4148 entre pin 1 y pin 2, al revés)
    Pilas 4 AA: + -> interruptor -> VIN    - -> GND   (NUNCA al pin 3V3)

  Montaje del MPU6050: plano, flecha X hacia el FRENTE, Y hacia la IZQUIERDA.
  Al encender, deja el kart quieto y en piso plano 2 segundos (se calibra).

  Placa: "ESP32 Dev Module" (paquete "esp32 by Espressif").
  No necesita librerías extra: BLE y Wire vienen con el paquete del ESP32.
*/

#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLE2902.h>

// ---------- Ajustes ----------
const char* NOMBRE_BLE = "GoKart";
#define UUID_SERVICIO "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define UUID_DATOS    "6e400003-b5a3-f393-e0a9-e50e24dcca9e"

const int PIN_RPM = 27;
const uint32_t PULSO_MIN_US = 4000;      // ignora pulsos más seguidos (rebote de la chispa)
const uint32_t SIN_PULSO_US = 500000;    // 0.5 s sin chispa = motor apagado
const float PULSOS_POR_VUELTA = 1.0;     // clones GX: 1 chispa por vuelta
const uint8_t MPU_DIR = 0x68;

// ---------- RPM (interrupción) ----------
volatile uint32_t ultimoPulso = 0;
volatile uint32_t periodo = 0;

void IRAM_ATTR alPulso() {
  uint32_t ahora = micros();
  uint32_t dt = ahora - ultimoPulso;
  if (dt < PULSO_MIN_US) return;
  periodo = dt;
  ultimoPulso = ahora;
}

float rpmFiltrada = 0;

float leerRpm() {
  noInterrupts();
  uint32_t p = periodo;
  uint32_t u = ultimoPulso;
  interrupts();
  if (p == 0 || micros() - u > SIN_PULSO_US) { rpmFiltrada = 0; return 0; }
  float rpm = 60000000.0 / (p * PULSOS_POR_VUELTA);
  rpmFiltrada += 0.3 * (rpm - rpmFiltrada);
  return rpmFiltrada;
}

// ---------- MPU6050 ----------
bool mpuOk = false;
float roll = 0, pitch = 0;            // grados
float offRoll = 0, offPitch = 0;      // calibración
float biasGx = 0, biasGy = 0;         // deriva del giroscopio
unsigned long ultimoMpu = 0;

void mpuEscribir(uint8_t reg, uint8_t valor) {
  Wire.beginTransmission(MPU_DIR);
  Wire.write(reg);
  Wire.write(valor);
  Wire.endTransmission();
}

bool mpuLeer(float &ax, float &ay, float &az, float &gx, float &gy) {
  Wire.beginTransmission(MPU_DIR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_DIR, (uint8_t)14) != 14) return false;
  int16_t rax = (Wire.read() << 8) | Wire.read();
  int16_t ray = (Wire.read() << 8) | Wire.read();
  int16_t raz = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();                       // temperatura (no se usa)
  int16_t rgx = (Wire.read() << 8) | Wire.read();
  int16_t rgy = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();                       // giro en Z (no se usa)
  ax = rax / 8192.0;  ay = ray / 8192.0;  az = raz / 8192.0;   // ±4 g
  gx = rgx / 65.5;    gy = rgy / 65.5;                         // ±500 °/s
  return true;
}

float rollAcel(float ax, float ay, float az)  { return atan2(ay, az) * 57.2958; }
float pitchAcel(float ax, float ay, float az) { return atan2(-ax, sqrt(ay * ay + az * az)) * 57.2958; }

void mpuIniciar() {
  Wire.begin(21, 22);
  mpuEscribir(0x6B, 0x00);   // despertar
  mpuEscribir(0x1B, 0x08);   // giroscopio ±500 °/s
  mpuEscribir(0x1C, 0x08);   // acelerómetro ±4 g
  mpuEscribir(0x1A, 0x04);   // filtro interno ~20 Hz contra vibración
  delay(100);

  float sr = 0, sp = 0, sgx = 0, sgy = 0, ax, ay, az, gx, gy;
  int buenas = 0;
  for (int i = 0; i < 200; i++) {
    if (mpuLeer(ax, ay, az, gx, gy)) {
      sr += rollAcel(ax, ay, az);  sp += pitchAcel(ax, ay, az);
      sgx += gx;  sgy += gy;  buenas++;
    }
    delay(5);
  }
  mpuOk = buenas > 100;
  if (mpuOk) {
    offRoll = sr / buenas;  offPitch = sp / buenas;
    biasGx = sgx / buenas;  biasGy = sgy / buenas;
  }
  ultimoMpu = millis();
}

void mpuActualizar() {
  unsigned long ahora = millis();
  if (ahora - ultimoMpu < 10) return;          // 100 lecturas por segundo
  float dt = (ahora - ultimoMpu) / 1000.0;
  ultimoMpu = ahora;
  float ax, ay, az, gx, gy;
  if (!mpuLeer(ax, ay, az, gx, gy)) return;
  // Filtro complementario: giroscopio para lo rápido, acelerómetro para no derivar
  float rA = rollAcel(ax, ay, az) - offRoll;
  float pA = pitchAcel(ax, ay, az) - offPitch;
  roll  = 0.98 * (roll  + (gx - biasGx) * dt) + 0.02 * rA;
  pitch = 0.98 * (pitch + (gy - biasGy) * dt) + 0.02 * pA;
}

// ---------- Bluetooth ----------
BLECharacteristic* caracteristica = nullptr;
bool conectado = false;

class Eventos : public BLEServerCallbacks {
  void onConnect(BLEServer* s) override { conectado = true; }
  void onDisconnect(BLEServer* s) override {
    conectado = false;
    BLEDevice::startAdvertising();   // vuelve a estar visible para reconectar
  }
};

void bleIniciar() {
  BLEDevice::init(NOMBRE_BLE);
  BLEServer* servidor = BLEDevice::createServer();
  servidor->setCallbacks(new Eventos());
  BLEService* servicio = servidor->createService(UUID_SERVICIO);
  caracteristica = servicio->createCharacteristic(
      UUID_DATOS, BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ);
  caracteristica->addDescriptor(new BLE2902());
  servicio->start();
  BLEAdvertising* anuncio = BLEDevice::getAdvertising();
  anuncio->addServiceUUID(UUID_SERVICIO);
  anuncio->setScanResponse(true);
  BLEDevice::startAdvertising();
}

// ---------- Programa ----------
unsigned long ultimoEnvio = 0;

void setup() {
  Serial.begin(115200);
  pinMode(PIN_RPM, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_RPM), alPulso, FALLING);
  mpuIniciar();
  bleIniciar();
  Serial.println(mpuOk ? "MPU OK" : "MPU no detectado");
}

void loop() {
  if (mpuOk) mpuActualizar();

  if (millis() - ultimoEnvio >= 100) {         // 10 veces por segundo
    ultimoEnvio = millis();
    float rpm = leerRpm();
    char txt[40];
    // Formato: "rpm,roll,pitch,mpuOk"  ej. "2450,3.2,-1.0,1"
    snprintf(txt, sizeof(txt), "%d,%.1f,%.1f,%d", (int)rpm, roll, pitch, mpuOk ? 1 : 0);
    if (conectado) {
      caracteristica->setValue((uint8_t*)txt, strlen(txt));
      caracteristica->notify();
    }
    Serial.println(txt);   // también se ve en el Monitor Serie para probar
  }
}
