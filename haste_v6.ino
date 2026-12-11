// =====================================================================
//  Haste com roda de reacao - v4 (zig-zag, roda limitada)
//  LGT8F328P MiniEVB (Internal 32 MHz, divider 1, 328P-LQFP32)
//  Motor Nidec 24H055M020 (velocidade pela FREQUENCIA do PFM), MPU6050
//
//  v6: igual a v5 (config da tentativa de 37,7 s), mas o ZERO e medido ao
//  ligar, como o grupo do cubo: ligue com a haste SEGURA EM PE no ponto de
//  equilibrio; LED (D13) pisca 2 s, fica ACESO 4 s medindo, apaga e o
//  controle liga. Solte devagar. O zero vale ate desligar a placa.
//
//  v5: lei de controle e parametros do codigo do cubo que equilibrou
//  (mesmo motor, ESP32):  acel = K1*erro + K2*giro - K3*vel, K1 7000, K2 1300,
//  K3 -0,45, ACEL_MAX 8000, V_MAX 12000, filtro complementar TAU 0,04 s,
//  giro cru no termo D, queda em 20 graus. Aqui escrito no nosso formato:
//    acc = -(Kp*erro + Kd*giro - Kw*vel), Kp 7000, Kd 1300, Kw 0,45.
//  Mantem da v4: telemetria, protecao pelo fio laranja, comandos.
//  Modo zig-zag (c1) e Kalman (o0) continuam disponiveis por comando.
//
//  Serial 250000. Telemetria a 125 Hz: T Ang Ref Giro Vel Vs U Aa Arm St
//  St = fio LARANJA (D4): 1 = driver ligado com freio solto, 0 = sem 12 V,
//  freio ou driver desligado por protecao. Nao arma com St = 0.
//
//  Ligacoes: PFM D9 | freio D7 (LOW liga, HIGH solta) | DIR D10 |
//            laranja D4 com pull-up de 10k | SDA A4 | SCL A5. NUNCA use o A7.
// =====================================================================
#include <Arduino.h>
#include <Wire.h>

enum Mode : uint8_t { PARADA, PRONTA, ARMADA, DESACELERANDO };

// ---------------- Pinos ----------------
#define PIN_BRAKE 7
#define PIN_PFM   9       // OC1A (Timer1)
#define PIN_DIR   10
#define PIN_ST    4       // fio laranja: status do driver
#define BRAKE_ON  LOW
#define BRAKE_OFF HIGH

#define BAUD 250000UL

// ---------------- Motor ----------------
const float FREQ_MIN = 200.0;      // Hz: abaixo disso PFM desligado (roda livre)
float FREQ_MAX = 2500.0;           // m. Cubo usava 12000; aqui o motor falha acima de ~2500           // m: limite da roda. Teste de faixa: com a roda pesada o
                                   // driver vai-e-volta a partir de ~2500 Hz e desliga em 3000-4000
const uint8_t PFM_DUTY = 50;       // % (o duty nao muda a velocidade)
const unsigned long COAST_MS = 1000;  // roda solta antes de frear, depois de cair
// Velocidade de BASE: a roda gira sempre num sentido, em torno de wheelBias.
// Evita a faixa perto de zero (motor sem forca, troca de sentido) e a faixa
// alta (> ~10000 Hz, motor nao acelera mais). Comando b (b0 = dois sentidos).
float wheelBias = 0.0;     // sessao5: base 5000 piorou (motor responde ~100 ms atrasado)
const float WHEEL_MIN_BIAS = 600.0;   // com base: nunca desce disso
const float SPIN_RATE = 3000.0;       // Hz/s: rampa para chegar na base

// ---------------- Controle (ajustavel pela serial) ----------------
// Ganhos projetados por simulacao do modelo identificado (sessao2, 10/12):
// driver do motor com ressonancia em ~8 Hz (zeta ~0,1) -> filtro notch abaixo.
float Kp = 7000.0;      // [Hz/s por grau]      cubo: K1 = 7000
float Ki = 0.0;         // [Hz/s por grau*s]
float Kd = 1300.0;      // [Hz/s por grau/s]    cubo: K2 = 1300
float Kw = 1.5;         // [Hz/s por Hz]        cubo: 0,45; com o limite de 2500 Hz a roda
                        // travava no limite -> 1,5 (sessao6: 37,7 s em pe)
float accMax = 8000.0;  // [Hz/s]               cubo: ACEL_MAX = 8000
// MODO ZIG-ZAG (c1, padrao): forca maxima para um lado ou outro assim que a haste sai de
// +-zzFaixa graus em volta do setpoint (antecipando pelo giro com zzAntec segundos).
// Equivale a um PD de ganho alto (Kp = accMax/zzFaixa) saturado. c0 = PID linear (Kp, Kd).
bool  zigzag  = false;  // v5: desligado (lei do cubo = PID linear)
float zzFaixa = 1.0;    // h: graus (simulacao: 1,0 com antec 0,08 foi o mais robusto)
float zzAntec = 0.08;   // e: segundos (termo do giro)
const float I_MAX = 3.0;
float integ = 0;

// ---------------- Equilibrio ----------------
float trimDeg  = -0.40;   // sessao6: zero no meio da tentativa de 37,7 s
float trimBase = -0.40;
bool  autoTrim = false;   // y (o cubo nao tem)
float velAlvo  = 0.0;     // q: velocidade media da roda desejada (0 = parada)
const float AUTO_TAU = 4.0, AUTO_MAXDEV = 1.0;
// medicao do zero (z): media de 2 s
uint16_t zN = 0; float zSum = 0;
const float NEAR_DEG = 10.0;    // perto do zero por 0,5 s -> solta o freio
const float ARM_DEG  = 1.0;     // arma quando |erro| < isso ...
const float ARM_RATE = 20.0;    // ... e |giro| < isso
const float FALL_DEG = 20.0;    // caiu (cubo: ANG_CAIU = 20)
const float LIE_DEG  = 25.0;    // deitada por 2 s -> freia
const unsigned long BRAKE_MIN_MS = 800;

// ---------------- Sinais ----------------
int8_t motorSign = -1;     // x
int8_t gyroSignUser = 1;   // g

// ---------------- Tempos ----------------
const unsigned long LOOP_US = 4000;   // 250 Hz
const uint8_t PRINT_EVERY = 2;        // telemetria a 125 Hz

// ---------------- MPU6050 ----------------
const uint8_t MPU_ADDR = 0x68;
const float GYRO_LSB = 65.5;          // +-500 graus/s
#define UP_AXIS 0                     // 0 = X, 1 = Y: eixo ao longo da haste
#define UP_SIGN -1                    // -X aponta para cima com a haste em pe

// =====================================================================
//  Filtro notch no comando de velocidade (compensa a ressonancia do driver)
//  F(s) = (s^2 + 2*ZN*w*s + w^2) / (s^2 + 2*ZD*w*s + w^2), bilinear a 250 Hz
// =====================================================================
// Filtro do angulo (o): complementar com constante de tempo compTau [s], como o cubo
// (TAU = 0,04: confia muito no acelerometro). o0 = volta ao Kalman da v3/v4.
float compTau = 0.04;
float rateRaw = 0;
float notchHz = 0;              // n9.5 liga / n0 desliga (v4: desligado; atrasa a resposta)
const float NOTCH_ZN = 0.1, NOTCH_ZD = 1.0;
float nb0 = 1, nb1 = 0, nb2 = 0, na1 = 0, na2 = 0, nz1 = 0, nz2 = 0;

void notchDesign() {
  nz1 = nz2 = 0;
  if (notchHz <= 0) { nb0 = 1; nb1 = nb2 = na1 = na2 = 0; return; }
  const float T = LOOP_US * 1e-6;
  float w = 2 * PI * notchHz;
  float K = w / tan(w * T / 2);            // pre-warp: acerta a frequencia exata
  float K2 = K * K, w2 = w * w;
  float d0 = K2 + 2 * NOTCH_ZD * w * K + w2;
  nb0 = (K2 + 2 * NOTCH_ZN * w * K + w2) / d0;
  nb1 = (2 * w2 - 2 * K2) / d0;
  nb2 = (K2 - 2 * NOTCH_ZN * w * K + w2) / d0;
  na1 = (2 * w2 - 2 * K2) / d0;
  na2 = (K2 - 2 * NOTCH_ZD * w * K + w2) / d0;
}

// prepara o estado para a saida ja comecar igual a entrada x (sem transitorio)
void notchReset(float x) {
  // regime: y = x ; DF2T: z1 = b1 x - a1 y + z2 ; z2 = b2 x - a2 y
  nz2 = (nb2 - na2) * x;
  nz1 = (nb1 - na1) * x + nz2;
}

float notchStep(float x) {
  float y = nb0 * x + nz1;
  nz1 = nb1 * x - na1 * y + nz2;
  nz2 = nb2 * x - na2 * y;
  return y;
}

// =====================================================================
//  Kalman 1D (angulo + bias do giroscopio)
// =====================================================================
class Kalman {
public:
  float Q_angle = 0.001, Q_bias = 0.003, R_measure = 1.0;
  void setAngle(float a) { angle = a; }
  float getBias() const { return bias; }
  float update(float newAngle, float newRate, float dt) {
    float rate = newRate - bias;
    angle += dt * rate;
    P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
    P[0][1] -= dt * P[1][1];
    P[1][0] -= dt * P[1][1];
    P[1][1] += Q_bias * dt;
    float S = P[0][0] + R_measure;
    float K0 = P[0][0] / S, Kb = P[1][0] / S;/
    float y = newAngle - angle;
    angle += K0 * y;
    bias  += Kb * y;
    float P00 = P[0][0], P01 = P[0][1];
    P[0][0] -= K0 * P00; P[0][1] -= K0 * P01;
    P[1][0] -= Kb * P00; P[1][1] -= Kb * P01;
    return angle;
  }
private:
  float angle = 0, bias = 0;
  float P[2][2] = {{1, 0}, {0, 1}};
};
Kalman kalman;

// =====================================================================
//  Estado
// =====================================================================
float gzOffset = 0;
uint8_t upAxis = 0; int8_t upSign = 1; int8_t gyroSignAuto = 1;
float angle = 0, accAng = 0, rateF = 0, err = 0;
float wheel = 0;          // velocidade comandada [Hz, com sinal]
float accCmd = 0;         // aceleracao pedida [Hz/s]
float wheelOut = 0;       // velocidade enviada ao motor (depois do notch) [Hz]

Mode mode = PARADA;
bool enabled = true;
unsigned long modeSince = 0, brakeSince = 0, nearSince = 0, lieSince = 0;
bool dirHigh = true;
uint16_t lastFreq = 0;
unsigned long tLoop = 0;
uint8_t printCnt = 0, i2cFails = 0;
uint16_t overruns = 0;
unsigned long stWarn = 0;
uint8_t stLow = 0;

// =====================================================================
//  Motor
// =====================================================================
void pfmOff() {
  TCCR1A &= ~_BV(COM1A1);
  digitalWrite(PIN_PFM, LOW);
  lastFreq = 0;
}

void pfmSet(uint16_t freq) {
  if (freq == lastFreq) return;
  uint32_t top = (F_CPU / 8UL) / freq;
  if (top > 65535UL) top = 65535UL;
  if (top < 10) top = 10;
  top -= 1;
  uint16_t ocr = (uint32_t)top * PFM_DUTY / 100;
  uint8_t s = SREG; cli();
  ICR1 = (uint16_t)top;
  OCR1A = ocr;
  if (TCNT1 >= top) TCNT1 = 0;
  TCCR1A |= _BV(COM1A1);
  SREG = s;
  lastFreq = freq;
}

void setWheel(float hz) {
  float f = hz * motorSign;
  float mag = fabs(f);
  if (mag < FREQ_MIN) { pfmOff(); return; }
  bool high = (f > 0);
  if (high != dirHigh) { digitalWrite(PIN_DIR, high ? HIGH : LOW); dirHigh = high; }
  if (mag > FREQ_MAX) mag = FREQ_MAX;
  pfmSet((uint16_t)mag);
}

void brakeSet(bool on) { digitalWrite(PIN_BRAKE, on ? BRAKE_ON : BRAKE_OFF); }

void motorInit() {
  digitalWrite(PIN_BRAKE, BRAKE_ON);
  digitalWrite(PIN_PFM, LOW);
  digitalWrite(PIN_DIR, HIGH);
  pinMode(PIN_BRAKE, OUTPUT); pinMode(PIN_PFM, OUTPUT); pinMode(PIN_DIR, OUTPUT);
  pinMode(PIN_ST, INPUT);     // pull-up externo de 10k
  dirHigh = true;
  TCCR1A = _BV(WGM11);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);   // fast PWM, TOP = ICR1, /8
  ICR1 = 19999; OCR1A = 0; TCNT1 = 0;
}

// =====================================================================
//  Modos
// =====================================================================
void setMode(Mode m) {
  mode = m;
  modeSince = millis();
  wheelOut = 0; accCmd = 0;
  switch (m) {
    case PARADA:
      pfmOff(); wheel = 0; brakeSet(true); brakeSince = millis();
      Serial.println(F("# PARADA")); break;
    case PRONTA:
      pfmOff(); wheel = 0; brakeSet(false);
      Serial.println(F("# PRONTA: leve a haste ao zero")); break;
    case ARMADA:
      integ = 0; wheelOut = wheel; stLow = 0; notchReset(wheel); brakeSet(false);
      Serial.println(F("# ARMADA")); break;
    case DESACELERANDO:
      pfmOff(); wheel = 0;
      Serial.println(F("# CAIU: roda solta, depois freio")); break;
  }
}

// =====================================================================
//  MPU6050
// =====================================================================
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}

bool readMPU(int16_t &ax, int16_t &ay, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) return false;
  uint8_t b[14];
  for (uint8_t i = 0; i < 14; i++) b[i] = Wire.read();
  ax = (int16_t)((b[0] << 8) | b[1]);
  ay = (int16_t)((b[2] << 8) | b[3]);
  gz = (int16_t)((b[12] << 8) | b[13]);
  return true;
}

float accAngleOf(int16_t ax, int16_t ay) {
  float along = (upAxis == 0) ? ax : ay;
  float perp  = (upAxis == 0) ? ay : ax;
  return atan2(perp, along * upSign) * RAD_TO_DEG;
}

void i2cBusRecover() {
  pinMode(SDA, INPUT_PULLUP); pinMode(SCL, INPUT_PULLUP);
  delayMicroseconds(10);
  for (uint8_t i = 0; i < 9 && digitalRead(SDA) == LOW; i++) {
    pinMode(SCL, OUTPUT); digitalWrite(SCL, LOW); delayMicroseconds(10);
    pinMode(SCL, INPUT_PULLUP); delayMicroseconds(10);
  }
}

bool mpuInit() {
  i2cBusRecover();
  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) return false;
  mpuWrite(0x6B, 0x00);
  mpuWrite(0x1A, 0x03);   // DLPF ~44 Hz
  mpuWrite(0x1B, 0x08);   // +-500 graus/s
  mpuWrite(0x1C, 0x00);   // +-2 g
  delay(100);
  return true;
}

void calibrate() {
  Serial.println(F("# Calibrando: NAO mexa na haste (~2 s)..."));
  const int N = 500;
  long sx = 0, sy = 0, sz = 0; int ok = 0;
  int16_t gzMin = 32767, gzMax = -32768, ax, ay, gz;
  for (int i = 0; i < N; i++) {
    if (readMPU(ax, ay, gz)) {
      sx += ax; sy += ay; sz += gz; ok++;
      if (gz < gzMin) gzMin = gz;
      if (gz > gzMax) gzMax = gz;
    }
    delay(4);
  }
  if (ok < N / 2) {
    Serial.println(F("# ERRO: MPU6050 nao responde."));
    while (true) delay(1000);
  }
  float mx = (float)sx / ok, my = (float)sy / ok;
  gzOffset = (float)sz / ok;
  // Eixo FIXO: com a haste em pe, o -X do MPU aponta para cima (medido no
  // teste de 10/12). A deteccao automatica errava com a haste deitada.
  upAxis = UP_AXIS; upSign = UP_SIGN;
  gyroSignAuto = (upAxis == 0) ? -upSign : upSign;
  Serial.print(F("# Eixo: ")); Serial.print(upSign > 0 ? '+' : '-'); Serial.println(upAxis == 0 ? 'X' : 'Y');
  Serial.print(F("# gzOffset: ")); Serial.print(gzOffset, 1);
  Serial.print(F(" ruido: ")); Serial.println(gzMax - gzMin);
  if (gzMax - gzMin > 400) Serial.println(F("# AVISO: a haste mexeu na calibracao. Reinicie."));
  kalman.setAngle(accAngleOf((int16_t)mx, (int16_t)my));
  angle = accAngleOf((int16_t)mx, (int16_t)my);
}

// =====================================================================
//  Serial
// =====================================================================
void printValues() {
  Serial.print(F("# CFG Kp=")); Serial.print(Kp, 1);
  Serial.print(F(" Ki=")); Serial.print(Ki, 1);
  Serial.print(F(" Kd=")); Serial.print(Kd, 1);
  Serial.print(F(" Kw=")); Serial.print(Kw, 3);
  Serial.print(F(" accMax=")); Serial.print(accMax, 0);
  Serial.print(F(" R=")); Serial.print(kalman.R_measure, 3);
  Serial.print(F(" trim=")); Serial.print(trimDeg, 2);
  Serial.print(F(" auto=")); Serial.print(autoTrim ? 1 : 0);
  Serial.print(F(" alvo=")); Serial.print(velAlvo, 0);
  Serial.print(F(" notch=")); Serial.print(notchHz, 1);
  Serial.print(F(" max=")); Serial.print(FREQ_MAX, 0);
  Serial.print(F(" tau=")); Serial.print(compTau, 3);
  Serial.print(F(" zigzag=")); Serial.print(zigzag ? 1 : 0);
  Serial.print(F(" faixa=")); Serial.print(zzFaixa, 2);
  Serial.print(F(" antec=")); Serial.print(zzAntec, 3);
  Serial.print(F(" base=")); Serial.print(wheelBias, 0);
  Serial.print(F(" motorSign=")); Serial.print(motorSign);
  Serial.print(F(" gyroSign=")); Serial.print(gyroSignUser);
  Serial.print(F(" overruns=")); Serial.println(overruns);
}

void printHelp() {
  Serial.println(F("# c1/c0 zigzag/PID  h faixa  e antec  m max  a acel  w Kw  p d i  z [ ] r y q  n notch"));
  Serial.println(F("# x g: sinais  f/s: pausa/automatico  t: teste motor  v ?"));
}

float scaleGain(float g, char c, float minUp) {
  if (c == '+') return (g < minUp) ? minUp : g * 1.1;
  if (c == '-') return g * 0.9;
  return g;
}

void motorTest() {
  if (mode != PARADA && mode != PRONTA) { Serial.println(F("# So com a haste parada")); return; }
  Serial.println(F("# TESTE: segure a haste em pe, de leve"));
  delay(1500);
  brakeSet(false);
  float f = 0;
  while (f < 3000) { f += accMax * 0.01; if (f > 3000) f = 3000; setWheel(f); delay(10); }
  delay(1500);
  pfmOff();
  delay(2500);
  setMode(PARADA);
  Serial.println(F("# TESTE fim: o empurrao do arranque deve levar o Ang para POSITIVO; se nao, x"));
}

void execCommand(char *buf) {
  char c = buf[0];
  char *arg = buf + 1;
  bool hasNum = (arg[0] != 0 && arg[0] != '+' && arg[0] != '-') ||
                (arg[0] == '-' && arg[1] >= '0' && arg[1] <= '9');
  switch (c) {
    case 'p': Kp = hasNum ? atof(arg) : scaleGain(Kp, arg[0], 100); break;
    case 'i': Ki = hasNum ? atof(arg) : scaleGain(Ki, arg[0], 50); integ = 0; break;
    case 'd': Kd = hasNum ? atof(arg) : scaleGain(Kd, arg[0], 10); break;
    case 'w': Kw = hasNum ? atof(arg) : scaleGain(Kw, arg[0], 0.1); break;
    case 'a': accMax = hasNum ? atof(arg) : scaleGain(accMax, arg[0], 1000); break;
    case 'k': kalman.R_measure = hasNum ? atof(arg) : scaleGain(kalman.R_measure, arg[0], 0.01); break;
    case 'z': zN = 500; zSum = 0; Serial.println(F("# medindo o zero: segure parado 2 s")); return;
    case 'm': if (hasNum) FREQ_MAX = constrain(atof(arg), 500.0, 14000.0); break;
    case 'c': if (hasNum) zigzag = atof(arg) > 0.5; break;
    case 'o': if (hasNum) compTau = constrain(atof(arg), 0.0, 5.0); break;
    case 'h': if (hasNum) zzFaixa = constrain(atof(arg), 0.05, 5.0); break;
    case 'e': if (hasNum) zzAntec = constrain(atof(arg), 0.0, 0.5); break;
    case 'r': if (hasNum) { trimDeg = atof(arg); trimBase = trimDeg; } break;
    case '[': trimDeg -= 0.1; trimBase = trimDeg; break;
    case ']': trimDeg += 0.1; trimBase = trimDeg; break;
    case 'y': autoTrim = !autoTrim; break;
    case 'b': if (hasNum) { if (mode == ARMADA) { Serial.println(F("# espere cair")); return; }
                wheelBias = constrain(atof(arg), 0.0, 9000.0); if (wheelBias < 500) wheelBias = 0; } break;
    case 'n': if (hasNum) { notchHz = atof(arg); notchDesign(); notchReset(wheel); } break;
    case 'q': if (hasNum) velAlvo = constrain(atof(arg), -FREQ_MAX, FREQ_MAX); break;
    case 'x': if (mode == ARMADA) { Serial.println(F("# espere cair")); return; } motorSign = -motorSign; break;
    case 'g': if (mode == ARMADA) setMode(DESACELERANDO); gyroSignUser = -gyroSignUser; break;
    case 'f': enabled = false; Serial.println(F("# PAUSADO")); break;
    case 's': enabled = true; Serial.println(F("# AUTOMATICO")); break;
    case 't': motorTest(); return;
    case 'v': break;
    case '?': printHelp(); break;
    default: return;
  }
  printValues();
}

void handleSerial() {
  static char buf[20]; static uint8_t len = 0; static unsigned long tLast = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    tLast = millis();
    if (ch == '\n' || ch == '\r') { if (len) { buf[len] = 0; execCommand(buf); len = 0; } }
    else if (ch != ' ' && len < sizeof(buf) - 1) buf[len++] = ch;
  }
  if (len && millis() - tLast > 80) { buf[len] = 0; execCommand(buf); len = 0; }
}

// numero com casas decimais fixas, rapido (sem printf de float)
void printFix(float v, uint8_t dec) {
  long scale = 1; for (uint8_t i = 0; i < dec; i++) scale *= 10;
  long n = lround(v * scale);
  if (n < 0) { Serial.write('-'); n = -n; }
  Serial.print(n / scale);
  if (dec) {
    Serial.write('.');
    long fr = n % scale;
    for (long s = scale / 10; s > 1 && fr < s; s /= 10) Serial.write('0');
    Serial.print(fr);
  }
}

void telemetry(unsigned long ms) {
  Serial.print(F("T:"));     Serial.print(ms);
  Serial.print(F(",Ang:"));  printFix(angle, 2);
  Serial.print(F(",Ref:"));  printFix(trimDeg, 2);
  Serial.print(F(",Giro:")); printFix(rateF, 1);
  Serial.print(F(",Vel:"));  printFix(wheel, 0);
  Serial.print(F(",Vs:"));   printFix(wheelOut, 0);
  Serial.print(F(",U:"));    printFix(accCmd, 0);
  Serial.print(F(",Aa:"));   printFix(accAng, 2);
  Serial.print(F(",Arm:"));  Serial.print(mode == ARMADA ? 1 : 0);
  Serial.print(F(",St:"));   Serial.println(digitalRead(PIN_ST));
}

// =====================================================================
//  Zero pelo metodo do grupo do cubo: liga a placa com a haste SEGURA EM PE
//  no ponto de equilibrio. LED pisca rapido 2 s (ajeitar), depois fica ACESO
//  4 s medindo (ficar parado). A media vira o zero e o offset do giroscopio.
//  Se a haste sair do lugar (> 3 graus) durante a medicao, recomeca.
// =====================================================================
#define PIN_LED 13
void zeroCubo() {
  pinMode(PIN_LED, OUTPUT);
  upAxis = UP_AXIS; upSign = UP_SIGN;
  gyroSignAuto = (upAxis == 0) ? -upSign : upSign;
  int16_t ax, ay, gz;
  unsigned long tMsg = 0;
  while (true) {
    // 1) espera a haste ficar perto da vertical
    while (true) {
      if (readMPU(ax, ay, gz) && fabs(accAngleOf(ax, ay)) < 8.0) break;
      digitalWrite(PIN_LED, (millis() / 500) & 1);
      if (millis() - tMsg > 2000) {
        tMsg = millis();
        Serial.println(F("# ZERO: segure a haste EM PE no ponto de equilibrio"));
      }
      delay(10);
    }
    // 2) 2 s para ajeitar (LED pisca rapido)
    Serial.println(F("# ZERO: ajeite a haste (2 s)..."));
    for (int i = 0; i < 20; i++) { digitalWrite(PIN_LED, i & 1); delay(100); }
    // 3) 4 s medindo (LED aceso)
    Serial.println(F("# ZERO: medindo 4 s, fique PARADO"));
    digitalWrite(PIN_LED, HIGH);
    float sa = 0, sg = 0, first = 0; int n = 0; bool moved = false;
    unsigned long t0 = millis();
    while (millis() - t0 < 4000) {
      if (readMPU(ax, ay, gz)) {
        float a = accAngleOf(ax, ay);
        if (n == 0) first = a;
        if (fabs(a - first) > 3.0) { moved = true; break; }
        sa += a; sg += gz; n++;
      }
      delay(4);
    }
    digitalWrite(PIN_LED, LOW);
    if (moved || n < 500) {
      Serial.println(F("# ZERO: a haste mexeu demais, medindo de novo"));
      delay(500);
      continue;
    }
    trimDeg = trimBase = sa / n;
    gzOffset = sg / n;
    kalman.setAngle(trimDeg);
    angle = trimDeg;
    Serial.print(F("# ZERO medido: ")); Serial.print(trimDeg, 2);
    Serial.print(F(" graus | gzOffset: ")); Serial.println(gzOffset, 1);
    Serial.println(F("# Controle LIGADO: solte a haste devagar"));
    return;
  }
}

// =====================================================================
//  setup / loop
// =====================================================================
void setup() {
  motorInit();
  notchDesign();
  Serial.begin(BAUD);
  Serial.println();
  Serial.println(F("# haste_v6 (v5 + zero pelo metodo do cubo)"));
  bool ok = false;
  for (uint8_t t = 1; t <= 5 && !ok; t++) { ok = mpuInit(); if (!ok) delay(300); }
  if (!ok) { Serial.println(F("# ERRO: MPU6050 nao responde")); while (true) delay(1000); }
  delay(300);
  zeroCubo();               // v6: zero e giroscopio medidos com a haste segura em pe
  printValues();
  setMode(PRONTA);          // controle ligado: arma assim que estiver perto do zero
  tLoop = micros();
}

void loop() {
  handleSerial();

  unsigned long now = micros();
  if (now - tLoop < LOOP_US) return;
  float dt = (now - tLoop) * 1e-6;
  if (now - tLoop > LOOP_US + 1500) overruns++;
  tLoop = now;
  if (dt > 0.02) dt = 0.02;

  int16_t ax, ay, gz;
  if (!readMPU(ax, ay, gz)) {
    if (++i2cFails >= 5) { if (mode != PARADA) setMode(DESACELERANDO); Serial.println(F("# ERRO I2C")); i2cFails = 0; }
    return;
  }
  i2cFails = 0;

  float rate = gyroSignAuto * gyroSignUser * (gz - gzOffset) / GYRO_LSB;
  accAng = accAngleOf(ax, ay);
  float kAng = kalman.update(accAng, rate, dt);
  if (compTau > 0) {
    // igual ao cubo: alpha = TAU/(TAU+dt); previsto pelo giro, corrigido pelo acelerometro
    float alpha = compTau / (compTau + dt);
    float prev = angle + rate * dt;
    angle = prev + (1.0 - alpha) * (accAng - prev);
    rateRaw = rate;                       // cubo: giro cru no termo D
  } else {
    angle = kAng;
    rateRaw = rate - kalman.getBias();
  }
  rateF = 0.4 * (rate - kalman.getBias()) + 0.6 * rateF;   // so para armar e telemetria
  err = angle - trimDeg;
  if (zN) {
    zSum += angle;
    if (--zN == 0) {
      trimDeg = trimBase = zSum / 500.0;
      Serial.print(F("# zero medido: ")); Serial.println(trimDeg, 2);
      printValues();
    }
  }

  unsigned long ms = millis();
  if (fabs(err) > LIE_DEG) { if (!lieSince) lieSince = ms; } else lieSince = 0;
  bool lying = lieSince && (ms - lieSince > 2000);
  accCmd = 0;

  switch (mode) {
    case PARADA:
      if (enabled && fabs(err) < NEAR_DEG && ms - brakeSince >= BRAKE_MIN_MS) {
        if (!nearSince) nearSince = ms;
        if (ms - nearSince > 500) setMode(PRONTA);
      } else nearSince = 0;
      break;

    case PRONTA:
      if (!enabled || lying) setMode(wheel != 0 ? DESACELERANDO : PARADA);
      else if (digitalRead(PIN_ST) == LOW) {
        // laranja em 0 com o freio solto = motor sem 12 V: nao arma
        if (ms - modeSince > 1000 && ms - stWarn > 3000) {
          stWarn = ms;
          Serial.println(F("# Motor sem energia (laranja em 0): ligue o 12 V"));
        }
      }
      else {
        // sobe a roda devagar ate a base (segure a haste)
        if (wheel < wheelBias) wheel = min(wheel + SPIN_RATE * dt, wheelBias);
        else                   wheel = max(wheel - SPIN_RATE * dt, wheelBias);
        setWheel(wheel);
        if (fabs(err) < ARM_DEG && fabs(rateF) < ARM_RATE && fabs(wheel - wheelBias) < 1 &&
            ms - modeSince > 300) setMode(ARMADA);
      }
      break;

    case ARMADA: {
      if (!enabled || fabs(err) > FALL_DEG) { setMode(DESACELERANDO); break; }
      if (digitalRead(PIN_ST) == LOW) {
        if (++stLow > 25) {                 // 100 ms com o driver desligado
          Serial.println(F("# Driver desligou (laranja em 0)"));
          setMode(DESACELERANDO); break;
        }
      } else stLow = 0;
      float acc;
      if (zigzag) {
        // s em graus: erro + antecipacao pelo giro - parcela da roda (mesmo sinal do PID)
        float kpz = accMax / zzFaixa;
        float sz = err + zzAntec * rateF - Kw * (wheel - wheelBias) / kpz;
        acc = -accMax * constrain(sz / zzFaixa, -1.0, 1.0);
      } else {
        acc = -(Kp * err + Ki * integ + Kd * rateRaw - Kw * (wheel - wheelBias));
      }
      if (acc > accMax || acc < -accMax) acc = constrain(acc, -accMax, accMax);
      else integ = constrain(integ + err * dt, -I_MAX, I_MAX);
      accCmd = acc;
      if (wheelBias > 0) wheel = constrain(wheel + acc * dt, WHEEL_MIN_BIAS, FREQ_MAX);
      else               wheel = constrain(wheel + acc * dt, -FREQ_MAX, FREQ_MAX);
      wheelOut = constrain(notchStep(wheel), -FREQ_MAX, FREQ_MAX);
      setWheel(wheelOut);
      if (autoTrim && fabs(err) < 1.5 && fabs(wheel) < 0.8 * FREQ_MAX) {
        float alvo = (wheelBias > 0) ? wheelBias : velAlvo;
        float kpE = zigzag ? accMax / zzFaixa : Kp;
        trimDeg += (Kw / kpE) * (wheel - alvo) * dt / AUTO_TAU;
        trimDeg = constrain(trimDeg, trimBase - AUTO_MAXDEV, trimBase + AUTO_MAXDEV);
      }
      break;
    }

    case DESACELERANDO:
      if (ms - modeSince > COAST_MS) setMode(PARADA);
      break;
  }

  if (++printCnt >= PRINT_EVERY) { printCnt = 0; telemetry(ms); }
}
