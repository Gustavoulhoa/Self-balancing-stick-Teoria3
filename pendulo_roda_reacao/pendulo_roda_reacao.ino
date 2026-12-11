// =====================================================================
//  Pendulo invertido com roda de reacao (One Axis Reaction Wheel Stick)
//
//  Motor : Nidec 24H055M020 -> velocidade comandada pela FREQUENCIA (PFM)
//  Placa : LGT8F328P MiniEVB (Board LGT8F328, Clock Source "Internal 32MHz",
//          Clock Divider 1, Variant "328P-LQFP32 MiniEVB nano-style")
//  Sensor: MPU6050 (SDA = A4, SCL = A5), montado na face da haste
//  Serial: 9600 baud (Monitor Serial ou Serial Plotter)
//
//  Ligacoes:
//    D9  -> PFM do motor        (fio 1)
//    D7  -> BRAKE do motor      (LOW = freio LIGADO, HIGH = freio SOLTO)
//    D10 -> DIRECTION do motor  (HIGH = CCW, LOW = CW)
//    D4  <- FG do motor (opcional): mede a velocidade REAL da roda
//    ENABLE do motor em 12 V, GND do motor comum com o GND da placa
//
//  Baseado em remrc/One-Axis-Reaction-Wheel-Stick (motor Nidec 24H de PWM).
//
//  DIFERENCA PRINCIPAL PARA O PROJETO ORIGINAL
//  No motor do projeto original, o PWM se comporta como um comando de
//  "forca" (torque). No 24H055M020, a frequencia do PFM e um comando de
//  VELOCIDADE: o driver interno do motor persegue a rotacao pedida.
//  Mas o que empurra a haste e a ACELERACAO da roda, e nao a velocidade.
//  Por isso este codigo calcula a aceleracao desejada da roda (mesma lei de
//  controle do original), integra essa aceleracao para obter a velocidade
//  da roda e manda ESSA velocidade para o motor como frequencia.
//
//  VELOCIDADE DE BASE: a roda gira SEMPRE no mesmo sentido, em torno de uma
//  velocidade de base (wheelBias). O controle acelera ou freia em torno dela.
//  Assim o motor nunca inverte o sentido nem passa pela faixa lenta em que
//  ele nao gira direito (isso causava o "zigue-zague" perto do equilibrio).
//
//  Sequencia automatica:
//    PARADA  -> haste levantada perto do zero -> ACELERANDO ate a base
//    PRONTA  -> haste a menos de 1 grau do zero -> ARMADA (controle ligado)
//    caiu (> 12 graus) -> volta a PRONTA (roda segue na base, pode tentar de novo)
//    haste deitada por 2 s ou comando f -> DESACELERANDO -> PARADA (freio)
// =====================================================================
#include <Arduino.h>
#include <Wire.h>

// ===================== Pinos =====================
#define PIN_BRAKE  7
#define PIN_PFM    9      // OC1A (Timer1)
#define PIN_DIR    10
#define PIN_FG     4      // PD4 / PCINT20 (opcional). Fio LARANJA do motor (tacometro),
                          // com resistor de pull-up de 10k do pino 4 ao 5V da placa.

// Polaridade confirmada no teste: LOW trava o eixo, HIGH deixa a roda livre.
#define BRAKE_ON   LOW    // freio ligado
#define BRAKE_OFF  HIGH   // freio solto
// 1 = solta o freio deixando o pino 7 como ENTRADA (alta impedancia), como no codigo
//     do cubo. Mais suave para a entrada do motor. Teste antes: o freio deve soltar.
#define BRAKE_RELEASE_INPUT 0

// 1 = usa o freio quando a haste cai | 0 = nunca freia (pino 7 sempre HIGH)
#define USE_BRAKE  1
#if USE_BRAKE
  #define BRAKE_IDLE BRAKE_ON
#else
  #define BRAKE_IDLE BRAKE_OFF
#endif

// ===================== Motor =====================
const float   FREQ_MIN = 200.0;     // Hz: abaixo disso o PFM e desligado (roda livre)
const float   FREQ_MAX = 14000.0;   // Hz: velocidade maxima da roda (~2100 RPM)
float         wheelBias = 0.0;      // Hz: velocidade de base da roda (comando b). Padrao 0.
                                    // b0 = sem base: a roda gira para os dois lados
                                    // em torno de zero (como no projeto original).
const unsigned long COAST_MS = 1000; // ms de roda solta antes de frear, depois de cair
const float   SPIN_RATE = 3000.0;   // Hz/s: rampa suave para subir/descer da base
const float   SPIN_DEG  = 10.0;     // haste a menos disso do zero (por 0,5 s) -> acelera a roda
const float   LIE_DEG   = 15.0;     // haste deitada (mais que isso por 2 s) -> para a roda
float         accMax   = 15000.0;   // Hz/s: maior aceleracao pedida (comando a).
                                    // 15000 foi o valor do teste de 39 s. Se a fonte der
                                    // trancos, diminua (ex.: a10000).
const uint8_t PFM_DUTY = 80;        // duty fixo do PFM, em %

// ===================== Controle PID (ajustavel pelo serial) =====================
// A saida do PID e a ACELERACAO da roda [Hz/s]:
//   acel = -( Kp*erro + Ki*integral(erro) + Kd*giro  -  Kw*vel_roda )
//   erro = angulo - setpoint [graus]
//   D: usa a velocidade angular medida pelo GIROSCOPIO (derivada do angulo sem
//      derivar numericamente, que amplificaria o ruido).
//   Kw: termo de velocidade da roda. Nao faz parte do PID classico, mas e
//      necessario: sem ele a roda acelera ate o limite e a haste cai.
float Kp = 7000.0;   // proporcional       (comando p)  -> teste de 39 s: p7000 d180 w0.6
float Ki = 0.0;      // integral           (comando i)  -> teste 100 a 500; alto atrapalha
float Kd = 180.0;    // derivativo         (comando d)
float Kw = 0.6;      // velocidade da roda (comando w)
const float I_MAX = 3.0;   // limite da integral [graus*s] (anti-windup)
float integ = 0;           // integral do erro

// ---- Freio no controle ----
// Os testes mostraram: o driver so ACELERA a roda direito. Quando a frequencia
// cai abaixo da velocidade real, ele acelera e para sozinho, sem dar torque.
// Entao, quando o controle pede para DESACELERAR, o PFM e desligado e o freio
// da pulsos (4 ms cada) com a proporcao |acc| / brakeRate.
bool  brakeCtl   = false;     // comando e: liga/desliga o freio no controle
float brakeRate  = 20000.0;   // Hz/s: quanto o freio desacelera a roda (comando r)
const float DECEL_ON  = 2000.0;   // Hz/s: pedido de desaceleracao para entrar no modo freio
const float DECEL_OFF = 1000.0;   // Hz/s: pedido de aceleracao para voltar ao PFM
bool  decelMode  = false;
float brakeAcc   = 0;         // acumulador dos pulsos de freio

// ===================== Equilibrio e seguranca =====================
float trimDeg = -1.71;                    // angulo de equilibrio (comandos z, [ e ]). -1,71 = teste de 39 s

// ZERO AUTOMATICO (comando y liga/desliga, q define o alvo)
// Em equilibrio, a roda para numa velocidade  vel = (Kp*erro_do_zero)/Kw. Se o zero estiver
// errado, essa velocidade fica alta (ou passa do limite) e sobra pouca forca para corrigir.
// O zero automatico corrige o trim DEVAGAR para levar a roda a velocidade-alvo (velAlvo).
// O alvo fica longe de zero de proposito: perto de zero o motor da trancos.
bool  autoTrim   = true;
float velAlvo    = 3000.0;                // Hz: velocidade da roda desejada em equilibrio (comando q)
const float AUTO_TAU    = 4.0;            // s: tempo de resposta do ajuste (lento de proposito)
const float AUTO_MAXDEV = 3.0;            // graus: o ajuste nao se afasta mais que isso do trim inicial
float trimBase = -1.71;                   // trim de referencia (muda com z, [ e ])
const float ARM_RATE = 20.0;              // so arma se a haste estiver quase parada (graus/s)
const float ARM_DEG  = 1.0;               // liga o controle quando |erro| < ARM_DEG
const float FALL_DEG = 12.0;              // desliga e freia quando |erro| > FALL_DEG
const unsigned long BRAKE_MIN_MS = 800;   // tempo minimo freado antes de religar

// ===================== Sinais (comandos x e g) =====================
int8_t motorSign    = -1;   // inverte o sentido da correcao (-1 confirmado no teste com x)
int8_t gyroSignUser = 1;    // inverte o giroscopio (normalmente nao precisa)

// ===================== Tempos =====================
const unsigned long LOOP_US  = 4000;   // controle a 250 Hz (como o cubo dos colegas: menos atraso)
const unsigned long PRINT_MS = 60;     // impressao a ~17 Hz (limite pratico a 9600 baud)

// ===================== MPU6050 =====================
const uint8_t MPU_ADDR = 0x68;
const float   GYRO_LSB = 65.5;         // LSB por grau/s na escala +-500 graus/s

// =====================================================================
//  Filtro de Kalman 1D (estado: angulo e bias do giroscopio)
// =====================================================================
class Kalman {
public:
  float Q_angle   = 0.001;
  float Q_bias    = 0.003;
  float R_measure = 1.0;    // alto = confia mais no giroscopio (comando k).
                            // O acelerometro sente os trancos da roda; com 0,03
                            // o angulo saltava ~0,6 grau a cada 50 ms no seu teste.

  void  setAngle(float a) { angle = a; }
  float getAngle() const  { return angle; }
  float getBias() const   { return bias; }   // desvio estimado do giroscopio (graus/s)

  float update(float newAngle, float newRate, float dt) {
    float rate = newRate - bias;
    angle += dt * rate;

    P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
    P[0][1] -= dt * P[1][1];
    P[1][0] -= dt * P[1][1];
    P[1][1] += Q_bias * dt;

    float S  = P[0][0] + R_measure;
    float K0 = P[0][0] / S;
    float Kb = P[1][0] / S;

    float y = newAngle - angle;
    angle += K0 * y;
    bias  += Kb * y;

    float P00 = P[0][0], P01 = P[0][1];
    P[0][0] -= K0 * P00;
    P[0][1] -= K0 * P01;
    P[1][0] -= Kb * P00;
    P[1][1] -= Kb * P01;
    return angle;
  }

private:
  float angle = 0, bias = 0;
  float P[2][2] = {{1, 0}, {0, 1}};
};

// =====================================================================
//  Variaveis globais
// =====================================================================
Kalman kalman;

float   gzOffset = 0;          // offset do giroscopio Z (calibrado no boot)
uint8_t upAxis   = 0;          // 0 = X, 1 = Y: eixo do MPU que aponta ao longo da haste
int8_t  upSign   = 1;          // +1 ou -1
int8_t  gyroSignAuto = 1;      // calculado a partir do eixo detectado

float angle = 0;               // angulo estimado (graus)
float rateF = 0;               // velocidade angular filtrada (graus/s)
float wheel = 0;               // velocidade comandada da roda (Hz, com sinal)
float outFreq = 0;             // frequencia realmente aplicada (Hz, com sinal)

enum Mode : uint8_t { PARADA, ACELERANDO, PRONTA, ARMADA, DESACELERANDO };
Mode mode = PARADA;
bool armed   = false;          // = (mode == ARMADA)
bool enabled = true;           // modo automatico (s liga, f desliga)
unsigned long brakeSince = 0, modeSince = 0, nearSince = 0, lieSince = 0, zeroSince = 0;

bool     dirHigh  = true;
uint16_t lastFreq = 0;

unsigned long tLoop = 0, tPrint = 0;
uint8_t i2cFails = 0;

// =====================================================================
//  FG: velocidade real da roda (contagem de pulsos no pino 4)
// =====================================================================
volatile uint16_t fgCount = 0;
volatile uint32_t fgLastUs = 0;
volatile bool     fgLevel = true;
uint32_t fgRefUs = 0;            // ultimo pulso da janela anterior
unsigned long fgSeenMs = 0;
float fgHz    = 0;               // frequencia do FG (Hz)
float fgScale = 0;               // Hz de PFM por Hz de FG (medido no teste t; 0 = desconhecido)
int8_t lastDirSign = 1;          // sentido do ultimo comando (o FG nao diz o sentido)

ISR(PCINT2_vect) {
  bool lvl = PIND & _BV(PD4);
  if (fgLevel && !lvl) {         // borda de descida
    fgLastUs = micros();
    if (fgCount < 65535) fgCount++;
  }
  fgLevel = lvl;
}

void fgInit() {
  pinMode(PIN_FG, INPUT_PULLUP);
  fgLevel = digitalRead(PIN_FG);
  PCICR  |= _BV(PCIE2);
  PCMSK2 |= _BV(PCINT20);
}

// Atualiza fgHz com os pulsos desde a ultima chamada
void fgUpdate() {
  uint8_t s = SREG; cli();
  uint16_t n = fgCount; uint32_t last = fgLastUs; fgCount = 0;
  SREG = s;
  if (n > 0) {
    if (fgRefUs != 0 && last != fgRefUs) fgHz = n * 1e6 / (float)(last - fgRefUs);
    fgRefUs = last;
    fgSeenMs = millis();
  } else if (millis() - fgSeenMs > 250) {
    fgHz = 0;
    fgRefUs = 0;
  }
}

// Velocidade real em "Hz de PFM" (com sinal), comparavel com Vel
float fgAsPfm() {
  float v = (fgScale > 0) ? fgHz * fgScale : fgHz;
  return lastDirSign * v;
}

// =====================================================================
//  MPU6050
// =====================================================================
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

int16_t read16() {
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (int16_t)((hi << 8) | lo);
}

// Le acelerometro X, Y e giroscopio Z de uma vez (14 bytes a partir de 0x3B)
bool readMPU(int16_t &ax, int16_t &ay, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) return false;
  ax = read16();
  ay = read16();
  read16();            // az (nao usado)
  read16();            // temperatura
  read16();            // gx
  read16();            // gy
  gz = read16();
  return true;
}

// Angulo pelo acelerometro: 0 grau com a haste na vertical
float accAngle(int16_t ax, int16_t ay) {
  float along = (upAxis == 0) ? ax : ay;     // componente ao longo da haste
  float perp  = (upAxis == 0) ? ay : ax;     // componente de lado
  return atan2(perp, along * upSign) * RAD_TO_DEG;
}

float gyroRate(int16_t gz) {
  return gyroSignAuto * gyroSignUser * (gz - gzOffset) / GYRO_LSB;
}

// =====================================================================
//  Motor: PFM no Timer1 (pino 9), prescaler 8
// =====================================================================
void pfmOff() {
  TCCR1A &= ~_BV(COM1A1);        // desconecta o timer do pino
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

  uint8_t s = SREG;
  cli();
  ICR1  = (uint16_t)top;
  OCR1A = ocr;
  if (TCNT1 >= top) TCNT1 = 0;   // ICR1 nao tem buffer: evita perder o TOP
  TCCR1A |= _BV(COM1A1);
  SREG = s;
  lastFreq = freq;
}

// hz > 0 e hz < 0 sao os dois sentidos da roda (ja com motorSign aplicado)
void setWheel(float hz) {
  float f = hz * motorSign;
  float mag = fabs(f);
  if (mag < FREQ_MIN) {          // velocidade muito baixa: roda livre
    pfmOff();
    outFreq = 0;
    return;
  }
  bool high = (f > 0);
  if (high != dirHigh) {
    digitalWrite(PIN_DIR, high ? HIGH : LOW);
    dirHigh = high;
  }
  if (mag > FREQ_MAX) mag = FREQ_MAX;
  pfmSet((uint16_t)mag);
  outFreq = high ? mag : -mag;
  lastDirSign = (hz > 0) ? 1 : -1;
}

// Liga (true) ou solta (false) o freio
void brakeSet(bool on) {
#if BRAKE_RELEASE_INPUT
  if (!on) { pinMode(PIN_BRAKE, INPUT); return; }
#endif
  digitalWrite(PIN_BRAKE, on ? BRAKE_ON : BRAKE_OFF);
  pinMode(PIN_BRAKE, OUTPUT);
}

void motorInit() {
  // niveis seguros ANTES de virar saida: freio ligado, PFM parado
  digitalWrite(PIN_BRAKE, BRAKE_IDLE);
  digitalWrite(PIN_PFM, LOW);
  digitalWrite(PIN_DIR, HIGH);
  pinMode(PIN_BRAKE, OUTPUT);
  pinMode(PIN_PFM, OUTPUT);
  pinMode(PIN_DIR, OUTPUT);
  dirHigh = true;

  // Timer1: Fast PWM modo 14 (TOP = ICR1), prescaler 8, saida desconectada
  TCCR1A = _BV(WGM11);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11);
  ICR1   = 19999;
  OCR1A  = 0;
  TCNT1  = 0;
}

// =====================================================================
//  Liga / desliga o controle
// =====================================================================
void setMode(Mode m) {
  mode = m;
  armed = (m == ARMADA);
  modeSince = millis();
  zeroSince = 0;
  switch (m) {
    case PARADA:        Serial.println(F("# PARADA: roda parada e freada")); break;
    case ACELERANDO:    Serial.println(F("# ACELERANDO a roda ate a base (segure a haste)")); break;
    case PRONTA:        Serial.println(F("# PRONTA: leve a haste ao zero e solte")); break;
    case ARMADA:        Serial.println(F("# ARMADA: controle ligado")); break;
    case DESACELERANDO:
      // Os testes mostraram que BAIXAR a frequencia faz o driver acelerar e parar
      // varias vezes. Entao: corta o PFM (roda solta, que e limpo) e depois freia.
      pfmOff(); outFreq = 0; wheel = 0;
      Serial.println(F("# DESACELERANDO: roda solta, depois freio")); break;
  }
}

// Para e freia na hora (so usado com a roda ja parada)
void brakeNow() {
  pfmOff();
  outFreq = 0;
  wheel = 0;
  brakeSet(BRAKE_IDLE == BRAKE_ON);
  brakeSince = millis();
}

// Aproxima a velocidade comandada de um alvo com rampa suave
void rampTo(float target, float dt) {
  float step = SPIN_RATE * dt;
  if (wheel < target) wheel = min(wheel + step, target);
  else                wheel = max(wheel - step, target);
  setWheel(wheel);
}

// =====================================================================
//  Teste do motor (comando t): acelera a roda no sentido "+" e para
// =====================================================================
void motorTest() {
  if (mode != PARADA) { Serial.println(F("# Envie f e espere a roda parar (PARADA) para testar")); return; }
  Serial.println(F("# TESTE: segure a haste em pe, de leve. Observe para que"));
  Serial.println(F("#        lado ela e empurrada no ARRANQUE da roda."));
  delay(1500);
  brakeSet(false);
  float f = 0;
  while (f < 3000) {                         // 0 -> 3000 Hz no limite accMax
    f += accMax * 0.01;
    if (f > 3000) f = 3000;
    setWheel(f);
    delay(10);
  }
  delay(700);                                // espera a roda estabilizar
  fgUpdate();
  delay(600);
  fgUpdate();                                // FG medido nos ultimos 600 ms
  float fgMeas = fgHz;
  pfmOff(); outFreq = 0; wheel = 0;          // roda livre ate parar
  delay(2500);
  brakeNow();
  Serial.print(F("# TESTE fim (rampa a ")); Serial.print(accMax, 0); Serial.println(F(" Hz/s)."));
  Serial.println(F("#   O empurrao do arranque deve ser para o lado em que o Ang fica"));
  Serial.println(F("#   POSITIVO. Se foi para o outro lado, envie x."));
  Serial.println(F("#   Se a roda deu trancos para os dois lados, diminua o a (ex.: a10000)."));
  if (fgMeas > 1) {
    fgScale = 3000.0 / fgMeas;
    Serial.print(F("#   FG a 3000 Hz de PFM: ")); Serial.print(fgMeas, 1);
    Serial.print(F(" Hz -> escala ")); Serial.println(fgScale, 2);
  } else {
    Serial.println(F("#   FG sem pulsos: fio do FG nao ligado ao pino 4 (opcional)."));
  }
}

// =====================================================================
//  Serial: comandos
// =====================================================================
void printValues() {
  Serial.print(F("# Kp=")); Serial.print(Kp, 1);
  Serial.print(F(" Ki=")); Serial.print(Ki, 1);
  Serial.print(F(" Kd=")); Serial.print(Kd, 1);
  Serial.print(F(" Kw=")); Serial.print(Kw, 3);
  Serial.print(F(" accMax=")); Serial.print(accMax, 0);
  Serial.print(F(" base=")); Serial.print(wheelBias, 0);
  Serial.print(F(" R=")); Serial.print(kalman.R_measure, 2);
  Serial.print(F(" trim=")); Serial.print(trimDeg, 2);
  Serial.print(F(" auto=")); Serial.print(autoTrim ? 1 : 0);
  Serial.print(F(" alvo=")); Serial.print(velAlvo, 0);
  Serial.print(F(" freio=")); Serial.print(brakeCtl ? 1 : 0);
  Serial.print(F(" r=")); Serial.print(brakeRate, 0);
  Serial.print(F(" motorSign=")); Serial.print(motorSign);
  Serial.print(F(" gyroSign=")); Serial.println(gyroSignUser);
}

void printHelp() {
  Serial.println(F("# Comandos (Monitor Serial, 9600, com ou sem fim de linha):"));
  Serial.println(F("#  p3000 / p+ / p-  Kp proporcional (+-10%)"));
  Serial.println(F("#  i200  / i+ / i-  Ki integral (comeca em 0)"));
  Serial.println(F("#  d500  / d+ / d-  Kd derivativo, pelo giroscopio (+-10%)"));
  Serial.println(F("#  w1    / w+ / w-  Kw velocidade da roda (necessario)"));
  Serial.println(F("#  a10000 / a+ / a-  limite de aceleracao da roda (Hz/s)"));
  Serial.println(F("#  k1 / k+ / k-  filtro: maior = confia mais no giroscopio"));
  Serial.println(F("#  b7000  velocidade de base da roda | b0 = gira para os dois lados"));
  Serial.println(F("#  z  zero = angulo atual (segure no ponto de equilibrio)"));
  Serial.println(F("#  y  liga/desliga o zero automatico   q3000  velocidade-alvo da roda"));
  Serial.println(F("#  [ ]  ajusta o zero em -0,1 / +0,1 grau"));
  Serial.println(F("#  x  inverte o sentido da correcao   g  inverte o giroscopio"));
  Serial.println(F("#  f  para a roda (devagar) e freia   s  volta ao modo automatico"));
  Serial.println(F("#  e  liga/desliga o freio no controle   r20000 / r+ / r-  forca do freio (Hz/s)"));
  Serial.println(F("#  t  teste do motor    v  mostra os valores   ?  ajuda"));
}

float scaleGain(float g, char c, float minUp) {
  if (c == '+') return (g < minUp) ? minUp : g * 1.1;
  if (c == '-') return g * 0.9;
  return g;
}

void execCommand(char *buf) {
  char c = buf[0];
  char *arg = buf + 1;
  bool hasNum = (arg[0] != 0 && arg[0] != '+' && arg[0] != '-') ||
                (arg[0] == '-' && arg[1] >= '0' && arg[1] <= '9');

  switch (c) {
    case 'p': Kp = hasNum ? atof(arg) : scaleGain(Kp, arg[0], 100);  printValues(); break;
    case 'i': Ki = hasNum ? atof(arg) : scaleGain(Ki, arg[0], 50);   integ = 0; printValues(); break;
    case 'd': Kd = hasNum ? atof(arg) : scaleGain(Kd, arg[0], 10);   printValues(); break;
    case 'w': Kw = hasNum ? atof(arg) : scaleGain(Kw, arg[0], 0.1);  printValues(); break;
    case 'a': accMax = hasNum ? atof(arg) : scaleGain(accMax, arg[0], 1000); printValues(); break;
    case 'k': kalman.R_measure = hasNum ? atof(arg) : scaleGain(kalman.R_measure, arg[0], 0.01); printValues(); break;
    case 'z': trimDeg = angle; trimBase = trimDeg; printValues(); break;
    case 'y': autoTrim = !autoTrim;
      Serial.println(autoTrim ? F("# Zero automatico LIGADO") : F("# Zero automatico DESLIGADO"));
      printValues(); break;
    case 'q': if (hasNum) velAlvo = constrain(atof(arg), -FREQ_MAX + 1000.0, FREQ_MAX - 1000.0); printValues(); break;
    case '[': trimDeg -= 0.1; trimBase = trimDeg; printValues(); break;
    case ']': trimDeg += 0.1; trimBase = trimDeg; printValues(); break;
    case 'b':
      if (hasNum) {
        float nb = atof(arg);
        wheelBias = (nb < 500) ? 0 : constrain(nb, 1000.0, FREQ_MAX - 1000.0);
        if (armed) setMode(PRONTA);
      }
      Serial.println(wheelBias > 0 ? F("# Modo: roda com velocidade de base (um sentido)")
                                   : F("# Modo: roda em torno de zero (dois sentidos)"));
      printValues(); break;
    case 'x':
      if (mode != PARADA) { Serial.println(F("# Envie f e espere a roda parar antes do x")); break; }
      motorSign = -motorSign; printValues(); break;
    case 'g': if (armed) setMode(PRONTA); gyroSignUser = -gyroSignUser; printValues(); break;
    case 'f': enabled = false; Serial.println(F("# PAUSADO (s para voltar)")); break;
    case 's': enabled = true;  Serial.println(F("# AUTOMATICO: arma perto do equilibrio")); break;
    case 't': motorTest(); break;
    case 'e': brakeCtl = !brakeCtl;
      Serial.println(brakeCtl ? F("# Freio no controle LIGADO") : F("# Freio no controle DESLIGADO"));
      printValues(); break;
    case 'r': brakeRate = hasNum ? constrain(atof(arg), 2000.0, 200000.0) : scaleGain(brakeRate, arg[0], 2000);
      printValues(); break;
    case 'v': printValues(); break;
    case '?': printHelp(); printValues(); break;
    default: break;
  }
}

void handleSerial() {
  static char buf[16];
  static uint8_t len = 0;
  static unsigned long tLast = 0;

  while (Serial.available()) {
    char ch = Serial.read();
    tLast = millis();
    if (ch == '\n' || ch == '\r') {
      if (len) { buf[len] = 0; execCommand(buf); len = 0; }
    } else if (ch != ' ' && len < sizeof(buf) - 1) {
      buf[len++] = ch;
    }
  }
  // sem fim de linha: executa apos 80 ms sem receber nada
  if (len && millis() - tLast > 80) { buf[len] = 0; execCommand(buf); len = 0; }
}

// Destrava o barramento I2C: se a placa reiniciou no meio de uma leitura,
// o MPU pode ficar segurando a linha SDA em LOW. 9 pulsos no SCL liberam.
void i2cBusRecover() {
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);
  delayMicroseconds(10);
  for (uint8_t i = 0; i < 9 && digitalRead(SDA) == LOW; i++) {
    pinMode(SCL, OUTPUT); digitalWrite(SCL, LOW);
    delayMicroseconds(10);
    pinMode(SCL, INPUT_PULLUP);
    delayMicroseconds(10);
  }
}

bool mpuInit() {
  i2cBusRecover();
  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);   // nao trava se o I2C falhar
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) return false;
  mpuWrite(0x6B, 0x00);   // acorda o MPU
  mpuWrite(0x1A, 0x03);   // filtro passa-baixa interno ~44 Hz (reduz vibracao do motor)
  mpuWrite(0x1B, 0x08);   // giroscopio +-500 graus/s
  mpuWrite(0x1C, 0x00);   // acelerometro +-2 g
  delay(100);
  return true;
}

// =====================================================================
//  Calibracao no boot (sensor PARADO)
// =====================================================================
void calibrate() {
  Serial.println(F("# Calibrando: NAO mexa na haste (~2 s)..."));
  const int N = 500;
  long sx = 0, sy = 0, sz = 0;
  int16_t gzMin = 32767, gzMax = -32768;
  int ok = 0;
  int16_t ax, ay, gz;
  for (int i = 0; i < N; i++) {
    if (readMPU(ax, ay, gz)) {
      sx += ax; sy += ay; sz += gz; ok++;
      if (gz < gzMin) gzMin = gz;
      if (gz > gzMax) gzMax = gz;
    }
    delay(4);
  }
  if (ok < N / 2) {
    Serial.println(F("# ERRO: MPU6050 nao responde. Confira SDA=A4, SCL=A5, VCC e GND."));
    while (true) { delay(1000); }
  }
  float mx = (float)sx / ok, my = (float)sy / ok;
  gzOffset = (float)sz / ok;

  // eixo ao longo da haste = o que mais sente a gravidade
  if (fabs(mx) >= fabs(my)) { upAxis = 0; upSign = (mx >= 0) ? 1 : -1; }
  else                      { upAxis = 1; upSign = (my >= 0) ? 1 : -1; }
  // sinal do giroscopio Z coerente com o angulo (sensor destro)
  gyroSignAuto = (upAxis == 0) ? -upSign : upSign;

  float g = sqrt(mx * mx + my * my);
  Serial.print(F("# Eixo da haste: ")); Serial.print(upSign > 0 ? '+' : '-');
  Serial.println(upAxis == 0 ? 'X' : 'Y');
  Serial.print(F("# Offset do giroscopio Z: ")); Serial.println(gzOffset, 1);
  if (g < 12000) {
    Serial.println(F("# AVISO: pouca gravidade em X/Y. O MPU deve ficar na face da haste,"));
    Serial.println(F("#        com a placa em pe (paralela a roda)."));
  }
  if (gzMax - gzMin > 400) {
    Serial.println(F("# AVISO: a haste mexeu durante a calibracao. Reinicie a placa."));
  }

  kalman.setAngle(accAngle((int16_t)mx, (int16_t)my));
  angle = kalman.getAngle();
}

// =====================================================================
//  setup / loop
// =====================================================================
void setup() {
  motorInit();                       // freio ligado e PFM parado desde o inicio
  fgInit();
  Serial.begin(9600);
  Serial.println();
  Serial.print(F("# Pendulo roda de reacao | F_CPU = ")); Serial.println(F_CPU);

  bool ok = false;
  for (uint8_t tent = 1; tent <= 5 && !ok; tent++) {
    ok = mpuInit();
    if (!ok) { Serial.print(F("# MPU nao respondeu, tentativa ")); Serial.println(tent); delay(300); }
  }
  if (!ok) {
    Serial.println(F("# ERRO: MPU6050 nao responde. Desligue USB e 12 V por 5 s;"));
    Serial.println(F("#       se continuar, confira SDA=A4, SCL=A5, VCC e GND."));
    while (true) { delay(1000); }
  }

  delay(500);
  calibrate();
  brakeSince = millis();
  mode = PARADA;
  printHelp();
  printValues();
  Serial.println(F("# Pronto. Ao levantar a haste, a roda acelera ate a base; depois o"));
  Serial.println(F("#   controle arma sozinho quando ela passa pelo zero."));
  tLoop = micros();
}

void loop() {
  handleSerial();

  unsigned long now = micros();
  if (now - tLoop < LOOP_US) return;
  float dt = (now - tLoop) * 1e-6;
  tLoop = now;
  if (dt > 0.05) dt = 0.05;

  int16_t ax, ay, gz;
  if (!readMPU(ax, ay, gz)) {
    if (++i2cFails >= 5) {
      pfmOff(); outFreq = 0; wheel = 0;      // roda livre (sem tranco de freio)
      if (mode != PARADA) setMode(DESACELERANDO);
      Serial.println(F("# ERRO no I2C do MPU6050"));
      i2cFails = 0;
    }
    return;
  }
  i2cFails = 0;

  float rate = gyroRate(gz);
  angle = kalman.update(accAngle(ax, ay), rate, dt);
  // Termo D sem o desvio do giroscopio: o giro marcava -7 graus/s com a haste parada,
  // o que virava um comando fantasma de Kd*7. O Kalman estima esse desvio continuamente.
  float rateC = rate - kalman.getBias();
  rateF = 0.4 * rateC + 0.6 * rateF;         // mesmo filtro do projeto original
  float err = angle - trimDeg;

  // ---- maquina de estados ----
  unsigned long ms = millis();
  if (fabs(err) > LIE_DEG) { if (!lieSince) lieSince = ms; } else lieSince = 0;
  bool lying = lieSince && (ms - lieSince > 2000);

  switch (mode) {
    case PARADA:
      if (enabled && fabs(err) < SPIN_DEG && ms - brakeSince >= BRAKE_MIN_MS) {
        if (!nearSince) nearSince = ms;
        if (ms - nearSince > 500) {
          wheel = 0;
          brakeSet(false);
          setMode(ACELERANDO);
        }
      } else nearSince = 0;
      break;

    case ACELERANDO:
      rampTo(wheelBias, dt);
      if (!enabled || lying) setMode(DESACELERANDO);
      else if (wheel >= wheelBias) setMode(PRONTA);
      break;

    case PRONTA:
      rampTo(wheelBias, dt);                 // roda na velocidade de base
      if (!enabled || lying) setMode(DESACELERANDO);
      else if (fabs(err) < ARM_DEG && fabs(rateF) < ARM_RATE &&
               fabs(wheel - wheelBias) < 200 && ms - modeSince > 300) {
        integ = 0; decelMode = false; brakeAcc = 0;
        setMode(ARMADA);
      }
      break;

    case ARMADA: {
      if (!enabled || fabs(err) > FALL_DEG) {
        // caiu: corta o PFM, deixa a roda solta e depois freia (ver DESACELERANDO)
        setMode(DESACELERANDO);
        break;
      }
      // ---- lei de controle (PID em torno da velocidade de base) ----
      float acc = -(Kp * err + Ki * integ + Kd * rateF - Kw * (wheel - wheelBias));   // [Hz/s]
      if (acc > accMax || acc < -accMax) {
        acc = constrain(acc, -accMax, accMax);   // saturou: nao acumula a integral (anti-windup)
      } else {
        integ = constrain(integ + err * dt, -I_MAX, I_MAX);
      }
      // aceleracao "a favor" do giro (>0 = acelera a roda, <0 = desacelera)
      float along = (wheel >= 0) ? acc : -acc;
      if (!brakeCtl || fabs(wheel) < FREQ_MIN) decelMode = false;
      else if (!decelMode && along < -DECEL_ON)  decelMode = true;
      else if (decelMode  && along >  DECEL_OFF) decelMode = false;

      if (decelMode) {
        // desacelera com o freio: PFM desligado, pulsos de freio proporcionais
        if (along > 0) along = 0;                       // na zona morta: so roda solta
        float duty = constrain(-along / brakeRate, 0.0, 1.0);
        brakeAcc += duty;
        if (brakeAcc >= 1.0) { brakeAcc -= 1.0; brakeSet(true); }
        else                 brakeSet(false);
        pfmOff(); outFreq = 0;
        float dec = duty * brakeRate * dt;              // modelo da velocidade
        if (wheel > 0) wheel = max(0.0f, wheel - dec);
        else           wheel = min(0.0f, wheel + dec);
      } else {
        brakeSet(false); brakeAcc = 0;
        wheel += acc * dt;                                  // integra -> velocidade
        if (wheelBias > 0) wheel = constrain(wheel, FREQ_MIN + 100.0, FREQ_MAX); // nunca inverte
        else               wheel = constrain(wheel, -FREQ_MAX, FREQ_MAX);        // dois sentidos
        setWheel(wheel);
      }

      // ---- zero automatico ----
      // Em regime: vel = (Kp*(angulo - trim) + Kd*giro)/Kw. Aumentar o trim reduz a vel.
      // Entao: roda acima do alvo -> trim sobe; abaixo -> trim desce (taxa ~1/AUTO_TAU).
      if (autoTrim && fabs(err) < 3.0) {
        float alvo = (wheelBias > 0) ? wheelBias : velAlvo;
        trimDeg += (Kw / Kp) * (wheel - alvo) * dt / AUTO_TAU;
        trimDeg = constrain(trimDeg, trimBase - AUTO_MAXDEV, trimBase + AUTO_MAXDEV);
      }
      break;
    }

    case DESACELERANDO:
      // PFM ja desligado em setMode: roda solta por COAST_MS, depois o freio termina de parar
      if (ms - modeSince > COAST_MS) { brakeNow(); setMode(PARADA); }
      break;
  }

  // ---- impressao (Monitor Serial e Serial Plotter) ----
  if (millis() - tPrint >= PRINT_MS) {
    tPrint = millis();
    fgUpdate();
    Serial.print(F("Ang:"));   Serial.print(angle, 2);
    Serial.print(F(",Ref:"));  Serial.print(trimDeg, 2);        // setpoint (muda com o zero automatico)
    Serial.print(F(",Giro:")); Serial.print(rateF, 0);
    Serial.print(F(",Vel:"));  Serial.print(wheel, 0);
    Serial.print(F(",Arm:"));  Serial.println(armed ? (decelMode ? 2 : 1) : 0);
  }
}
