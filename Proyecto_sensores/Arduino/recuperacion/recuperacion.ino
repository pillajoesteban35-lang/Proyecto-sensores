/*
 * ============================================================
 *  MONITOR DE ALCOHOL (MQ3) Y AMBIENTE (BME280)
 *  Plataforma: Arduino UNO (Simulino UNO en Proteus 8)
 * ============================================================
 *  Qué hace:
 *   1. Lee el sensor de alcohol MQ3 por la entrada analógica A0.
 *   2. Lee temperatura, humedad y presión del BME280 por I2C.
 *   3. Corrige la lectura del MQ3 con la temperatura y la
 *      humedad medidas por el BME280.
 *   4. Calcula la concentración de alcohol en mg/L.
 *   5. Muestra todo por el puerto serie (Virtual Terminal) y
 *      enciende un LED si se supera un umbral de alcohol.
 *
 *  NO necesita librerías externas: solo usa Wire, que ya viene
 *  incluida en el Arduino IDE. El BME280 se maneja directamente
 *  por I2C leyendo sus registros.
 *
 *  Conexiones:
 *   MQ3    : OUT -> A0, 5V -> +5V, GND -> GND
 *   BME280 : SDI -> A4 (SDA), SCK -> A5 (SCL), CSB -> +5V,
 *            SDO -> GND (dirección 0x76), VDDIO -> +5V
 *   LED    : D8 -> resistencia 220 ohm -> LED -> GND
 *   Terminal virtual: RXD -> D1 (TX), 9600 baudios
 * ============================================================
 */

#include <Wire.h>              // Comunicación I2C (incluida en el IDE)

// ---------------- PINES ----------------
const uint8_t PIN_MQ3 = A0;    // Salida analógica del MQ3
const uint8_t PIN_LED = 8;     // LED indicador de alarma

// ---------------- PARÁMETROS ELÉCTRICOS DEL MQ3 ----------------
const float VCC     = 5.0;     // Voltaje de alimentación del sensor (V)
const float RL_KOHM = 10.0;    // Resistencia de carga RLOAD (kOhm), igual a la
                               // propiedad "Load Resistor Value" del sensor.
const float R0_KOHM = 100.0;   // Resistencia en aire limpio R0 (kOhm), igual a la
                               // propiedad "Resistance in clean air" (100000 ohm).

// ---------------- CURVA DE CALIBRACIÓN DEL MQ3 ----------------
// Concentración (mg/L) = CURVA_A * (Rs/R0) ^ CURVA_B  -  1
// Es la expresión del modelo de simulación del sensor (archivo .MDF)
// despejada para la concentración.
const float CURVA_A =  0.3934;
const float CURVA_B = -1.504;

// ---------------- ALARMA Y MUESTREO ----------------
const float UMBRAL_MGL = 0.40;          // Concentración que activa el LED (mg/L)
const uint8_t N_MUESTRAS = 10;          // Lecturas que se promedian
const unsigned long PERIODO_MS = 1000;  // Tiempo entre mediciones (ms)

// ---------------- VARIABLES DEL BME280 ----------------
uint8_t bmeDir = 0x76;                  // Dirección I2C (0x76 o 0x77)
bool bmeOk = false;                     // true si el BME280 respondió

// Coeficientes de calibración que el sensor guarda en su memoria.
// Se leen una vez al inicio y se usan para convertir los datos crudos.
uint16_t dig_T1;  int16_t dig_T2, dig_T3;
uint16_t dig_P1;  int16_t dig_P2, dig_P3, dig_P4, dig_P5, dig_P6, dig_P7, dig_P8, dig_P9;
uint8_t  dig_H1, dig_H3;
int16_t  dig_H2, dig_H4, dig_H5;
int8_t   dig_H6;
int32_t  t_fine;                        // Variable intermedia de la compensación

unsigned long ultimaMedicion = 0;       // Marca de tiempo de la última medición

// ============================================================
//  FUNCIONES DE BAJO NIVEL I2C PARA EL BME280
// ============================================================

// Escribe un byte "valor" en el registro "reg" del BME280
void bmeEscribir(uint8_t reg, uint8_t valor) {
  Wire.beginTransmission(bmeDir);
  Wire.write(reg);
  Wire.write(valor);
  Wire.endTransmission();
}

// Lee un byte del registro "reg"
uint8_t bmeLeer8(uint8_t reg) {
  Wire.beginTransmission(bmeDir);
  Wire.write(reg);
  Wire.endTransmission();
  Wire.requestFrom(bmeDir, (uint8_t)1);
  return Wire.read();
}

// Lee un número de 16 bits (el BME280 envía primero el byte bajo)
uint16_t bmeLeer16LE(uint8_t reg) {
  uint8_t lo = bmeLeer8(reg);
  uint8_t hi = bmeLeer8(reg + 1);
  return ((uint16_t)hi << 8) | lo;
}

// Igual que la anterior pero interpretando el número con signo
int16_t bmeLeerS16LE(uint8_t reg) {
  return (int16_t)bmeLeer16LE(reg);
}

/*
 * bmeIniciar()
 * Comprueba que el sensor responda (registro ID = 0x60),
 * carga los coeficientes de calibración y lo pone en modo
 * de medición continua. Devuelve true si todo salió bien.
 */
bool bmeIniciar() {
  if (bmeLeer8(0xD0) != 0x60) return false;   // 0x60 = identificador del BME280

  // Coeficientes de temperatura y presión
  dig_T1 = bmeLeer16LE(0x88);  dig_T2 = bmeLeerS16LE(0x8A);  dig_T3 = bmeLeerS16LE(0x8C);
  dig_P1 = bmeLeer16LE(0x8E);  dig_P2 = bmeLeerS16LE(0x90);  dig_P3 = bmeLeerS16LE(0x92);
  dig_P4 = bmeLeerS16LE(0x94); dig_P5 = bmeLeerS16LE(0x96);  dig_P6 = bmeLeerS16LE(0x98);
  dig_P7 = bmeLeerS16LE(0x9A); dig_P8 = bmeLeerS16LE(0x9C);  dig_P9 = bmeLeerS16LE(0x9E);

  // Coeficientes de humedad (algunos están empaquetados en 12 bits)
  dig_H1 = bmeLeer8(0xA1);
  dig_H2 = bmeLeerS16LE(0xE1);
  dig_H3 = bmeLeer8(0xE3);
  dig_H4 = ((int16_t)(int8_t)bmeLeer8(0xE4) << 4) | (bmeLeer8(0xE5) & 0x0F);
  dig_H5 = ((int16_t)(int8_t)bmeLeer8(0xE6) << 4) | (bmeLeer8(0xE5) >> 4);
  dig_H6 = (int8_t)bmeLeer8(0xE7);

  // Configuración: humedad x1, temperatura x1, presión x1, modo normal
  bmeEscribir(0xF2, 0x01);   // ctrl_hum  (debe escribirse antes que ctrl_meas)
  bmeEscribir(0xF5, 0x00);   // config
  bmeEscribir(0xF4, 0x27);   // ctrl_meas
  return true;
}

/*
 * bmeMedir(temp, pres, hum)
 * Lee los 8 bytes de datos crudos y los convierte a unidades reales
 * con las fórmulas de compensación del fabricante (Bosch).
 *   temp -> grados Celsius
 *   pres -> hectopascales (hPa)
 *   hum  -> humedad relativa en %
 */
void bmeMedir(float &temp, float &pres, float &hum) {
  // Lectura en ráfaga desde el registro 0xF7
  Wire.beginTransmission(bmeDir);
  Wire.write(0xF7);
  Wire.endTransmission();
  Wire.requestFrom(bmeDir, (uint8_t)8);
  uint8_t d[8];
  for (uint8_t i = 0; i < 8; i++) d[i] = Wire.read();

  // Datos crudos del convertidor interno del sensor
  int32_t adc_P = ((int32_t)d[0] << 12) | ((int32_t)d[1] << 4) | (d[2] >> 4);
  int32_t adc_T = ((int32_t)d[3] << 12) | ((int32_t)d[4] << 4) | (d[5] >> 4);
  int32_t adc_H = ((int32_t)d[6] << 8)  |  d[7];

  // ---- Temperatura ----
  float v1 = (adc_T / 16384.0 - dig_T1 / 1024.0) * dig_T2;
  float v2 = (adc_T / 131072.0 - dig_T1 / 8192.0);
  v2 = v2 * v2 * dig_T3;
  t_fine = (int32_t)(v1 + v2);
  temp = (v1 + v2) / 5120.0;

  // ---- Presión ----
  v1 = (t_fine / 2.0) - 64000.0;
  v2 = v1 * v1 * dig_P6 / 32768.0;
  v2 = v2 + v1 * dig_P5 * 2.0;
  v2 = (v2 / 4.0) + (dig_P4 * 65536.0);
  v1 = (dig_P3 * v1 * v1 / 524288.0 + dig_P2 * v1) / 524288.0;
  v1 = (1.0 + v1 / 32768.0) * dig_P1;
  if (v1 == 0.0) {
    pres = 0.0;                       // Evita dividir entre cero
  } else {
    float p = 1048576.0 - adc_P;
    p = (p - (v2 / 4096.0)) * 6250.0 / v1;
    v1 = dig_P9 * p * p / 2147483648.0;
    v2 = p * dig_P8 / 32768.0;
    p = p + (v1 + v2 + dig_P7) / 16.0;
    pres = p / 100.0;                 // Pa -> hPa
  }

  // ---- Humedad ----
  float h = t_fine - 76800.0;
  h = (adc_H - (dig_H4 * 64.0 + dig_H5 / 16384.0 * h)) *
      (dig_H2 / 65536.0 * (1.0 + dig_H6 / 67108864.0 * h *
      (1.0 + dig_H3 / 67108864.0 * h)));
  h = h * (1.0 - dig_H1 * h / 524288.0);
  if (h > 100.0) h = 100.0;           // Limita el resultado a 0-100 %
  if (h < 0.0)   h = 0.0;
  hum = h;
}

// ============================================================
//  FUNCIONES DEL SENSOR MQ3
// ============================================================

/*
 * leerVoltajeMQ3()
 * Lee el pin A0 varias veces y devuelve el promedio en voltios.
 * Promediar reduce el ruido de la conversión analógica-digital.
 */
float leerVoltajeMQ3() {
  long suma = 0;
  for (uint8_t i = 0; i < N_MUESTRAS; i++) {
    suma += analogRead(PIN_MQ3);        // Valor entre 0 y 1023
    delay(5);
  }
  float promedio = suma / (float)N_MUESTRAS;
  return promedio * VCC / 1023.0;       // Conversión a voltios
}

/*
 * calcularRs(vout)
 * Calcula la resistencia del sensor Rs (kOhm) a partir del divisor
 * de tensión formado por Rs y la resistencia de carga RL:
 *     Vout = VCC * RL / (Rs + RL)   =>   Rs = RL * (VCC - Vout) / Vout
 * Devuelve -1 si el voltaje es demasiado bajo para calcular.
 */
float calcularRs(float vout) {
  if (vout < 0.01) return -1.0;
  return RL_KOHM * (VCC - vout) / vout;
}

/*
 * factorCompensacion(temp, hum)
 * El MQ3 cambia su resistencia con la temperatura y la humedad.
 * Este factor modela ese efecto, tomando como referencia 25 °C y
 * 60 % de humedad (misma expresión que usa el modelo del sensor).
 */
float factorCompensacion(float tempC, float humRel) {
  return 1.0 + (-0.01108 * (tempC - 25.0) + (60.0 - humRel) / 135.0);
}

/*
 * calcularConcentracion(rs, factor)
 * 1. Quita el efecto ambiental: Rs corregida = Rs / factor
 * 2. Calcula la relación Rs/R0
 * 3. Aplica la curva del modelo: C = A * (Rs/R0)^B - 1
 *    (el resultado nunca es menor que cero)
 */
float calcularConcentracion(float rs, float factor) {
  float rsCorregida = rs / factor;
  float relacion = rsCorregida / R0_KOHM;
  float c = CURVA_A * pow(relacion, CURVA_B) - 1.0;
  if (c < 0.0) c = 0.0;
  return c;
}

// ============================================================
//  SETUP: se ejecuta una sola vez al iniciar
// ============================================================
void setup() {
  Serial.begin(9600);                   // Puerto serie hacia el Virtual Terminal
  Wire.begin();                         // Inicia el bus I2C (A4 = SDA, A5 = SCL)
  pinMode(PIN_LED, OUTPUT);             // LED como salida
  digitalWrite(PIN_LED, LOW);

  // Se prueban las dos direcciones I2C posibles del BME280
  bmeDir = 0x76;
  bmeOk = bmeIniciar();
  if (!bmeOk) {
    bmeDir = 0x77;
    bmeOk = bmeIniciar();
  }

  Serial.println(F("=== Monitor MQ3 + BME280 ==="));
  if (bmeOk) {
    Serial.println(F("BME280 detectado."));
  } else {
    Serial.println(F("ERROR: BME280 no responde. Revise conexiones I2C."));
  }
}

// ============================================================
//  LOOP: se repite continuamente
// ============================================================
void loop() {
  // Se mide cada PERIODO_MS sin bloquear el programa (uso de millis)
  if (millis() - ultimaMedicion < PERIODO_MS) return;
  ultimaMedicion = millis();

  // ---- 1. Variables ambientales (BME280) ----
  float temp = 25.0, hum = 60.0, pres = 0.0;   // Valores de referencia por defecto
  if (bmeOk) {
    bmeMedir(temp, pres, hum);
  }

  // ---- 2. Medición del MQ3 ----
  float vout = leerVoltajeMQ3();
  float rs   = calcularRs(vout);

  // ---- 3. Concentración de alcohol con compensación ----
  float conc = 0.0;
  if (rs > 0) {
    conc = calcularConcentracion(rs, factorCompensacion(temp, hum));
  }

  // ---- 4. Alarma ----
  bool alarma = (conc >= UMBRAL_MGL);
  digitalWrite(PIN_LED, alarma ? HIGH : LOW);

  // ---- 5. Salida por el puerto serie ----
  Serial.print(F("Temp: "));    Serial.print(temp, 1);  Serial.print(F(" C | "));
  Serial.print(F("Hum: "));     Serial.print(hum, 1);   Serial.print(F(" % | "));
  Serial.print(F("Pres: "));    Serial.print(pres, 1);  Serial.print(F(" hPa | "));
  Serial.print(F("Vmq3: "));    Serial.print(vout, 2);  Serial.print(F(" V | "));
  Serial.print(F("Alcohol: ")); Serial.print(conc, 2);  Serial.print(F(" mg/L"));
  Serial.println(alarma ? F("  <-- ALERTA") : F(""));
}