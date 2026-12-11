// =====================================================================
//  PID SIMPLES para o pendulo de roda de reacao
//  LGT8F328P (Internal 32 MHz), MPU6050, motor Nidec 24H055M020
//
//  Ideia: so o basico de um PID, sem maquina de estados complicada.
//
//    erro  = setpoint - angulo           (quanto falta para ficar em pe)
//    P     = Kp * erro
//    I     = Ki * soma(erro * dt)
//    D     = Kd * (derivada do erro) = Kd * (-giro)
//            (o setpoint e fixo, entao a derivada do erro e menos a
//             velocidade da haste, que o giroscopio ja mede direto,
//             sem o ruido de derivar o angulo na mao)
//    saida = P + I + D
//
//  O que a saida comanda: a roda so empurra a haste quando MUDA de
//  velocidade (acelera ou desacelera). Por isso a saida do PID e quanto
//  a velocidade da roda deve mudar por segundo [Hz/s], e a velocidade
//  mandada ao motor e a soma disso ao longo do tempo:
//    velRoda = velRoda + saida * dt
//
//  Ligacoes: PFM D9 (tone), freio D7 (LOW liga, HIGH solta), DIR D10,
//            MPU6050 SDA A4, SCL A5. Serial 9600.
//
//  Comandos (Monitor Serial ou pagina de graficos):
//    p7000  i0  d180   ganhos (valor exato)
//    p+  p-  d+  d-    ganho +10% / -10% (botoes da pagina de graficos)
//    r-1.71            setpoint em graus (o padrao e medido ao ligar)
//    z                 setpoint = angulo atual (segure a haste em pe)
//    [  ]              setpoint -0,1 / +0,1 grau
//    a15000            limite da saida (Hz/s)
//    x                 inverte o sentido do motor
//    v                 mostra os valores
//
//  Como usar (funciona sem o cabo USB):
//    1. Ligue a placa e SEGURE A HASTE EM PE, no ponto de equilibrio.
//    2. LED piscando rapido (2 s): ajeite a haste no ponto de equilibrio.
//    3. LED aceso (3 s): fique parado. A placa mede o setpoint e o giroscopio.
//       Se a haste mexer demais, o LED volta a piscar e a medida recomeca.
//    4. LED apagado: pronto. O controle liga (erro < 2 graus): solte a haste
//       devagar. Se passar de 25 graus, desliga e freia. Para tentar de
//       novo, levante a haste ate o setpoint.
// =====================================================================
#include <Arduino.h>
#include <Wire.h>

// ---------------- Pinos ----------------
#define PIN_FREIO 7
#define PIN_PFM   9
#define PIN_DIR   10
#define FREIO_LIGADO LOW
#define FREIO_SOLTO  HIGH
#define PIN_LED   LED_BUILTIN   // LED da placa (D13): mostra a calibracao

// ---------------- Ganhos e ajustes ----------------
float Kp = 7000.0;        // [Hz/s por grau]
float Ki = 0.0;           // [Hz/s por grau*s]
float Kd = 180.0;         // [Hz/s por grau/s]
float setpoint = 0;       // [graus] angulo em que a haste fica em pe (medido ao ligar)
float saidaMax = 15000.0; // [Hz/s] limite da saida do PID
int8_t sentido = -1;      // -1 confirmado nos testes (comando x inverte)

const float FREQ_MIN = 250.0;    // abaixo disso o motor fica sem sinal (roda solta)
const float FREQ_MAX = 14000.0;  // acima de ~15 kHz este motor desliga
const float LIGA_GRAUS = 2.0;    // liga o controle quando |erro| < isso
const float CAI_GRAUS  = 25.0;   // desliga quando |erro| > isso
const float I_MAX      = 3000.0; // limite do termo I [Hz/s] (anti-windup)
const unsigned long LOOP_US = 4000;  // 250 Hz

// ---------------- MPU6050 ----------------
const uint8_t MPU = 0x68;
const float GYRO_LSB = 65.5;     // +-500 graus/s
float gzOffset = 0;
uint8_t eixo = 0;                // 0 = X, 1 = Y: eixo ao longo da haste
int8_t  eixoSinal = 1;
int8_t  giroSinal = 1;

// ---------------- Estado ----------------
float angulo = 0, giro = 0;
float somaI = 0;                 // termo I acumulado [Hz/s]
float velRoda = 0;               // velocidade mandada a roda [Hz], com sinal
float P = 0, I = 0, D = 0, saida = 0;
bool  ligado = false;
unsigned long tLoop = 0, tPrint = 0, tCaiu = 0;
int   freqAtual = 0;
bool  dirAtual = true;

// =====================================================================
//  Motor
// =====================================================================
void motor(float vel) {
  float f = vel * sentido;
  bool dir = (f > 0);
  if (dir != dirAtual) { digitalWrite(PIN_DIR, dir ? HIGH : LOW); dirAtual = dir; }
  int freq = (int)(fabs(f) / 50) * 50;              // degraus de 50 Hz
  if (freq < FREQ_MIN) freq = 0;
  if (freq > FREQ_MAX) freq = FREQ_MAX;
  if (freq == freqAtual) return;                    // so reprograma se mudou
  if (freq == 0) { noTone(PIN_PFM); digitalWrite(PIN_PFM, LOW); }
  else tone(PIN_PFM, freq);
  freqAtual = freq;
}

// =====================================================================
//  MPU6050
// =====================================================================
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}

// Destrava o I2C: se a placa reiniciou no meio de uma leitura (ex.: ao gravar
// o codigo), o MPU pode ficar segurando a linha SDA. 9 pulsos no SCL liberam.
void destravarI2C() {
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

bool iniciarMPU() {
  destravarI2C();
  Wire.begin();
  Wire.setClock(400000);
  Wire.setWireTimeout(3000, true);   // nao trava se o I2C falhar
  Wire.beginTransmission(MPU);
  if (Wire.endTransmission() != 0) return false;   // ninguem respondeu no 0x68
  mpuWrite(0x6B, 0x00);   // acorda o MPU
  mpuWrite(0x1A, 0x03);   // filtro interno ~44 Hz
  mpuWrite(0x1B, 0x08);   // giroscopio +-500 graus/s
  mpuWrite(0x1C, 0x00);   // acelerometro +-2 g
  delay(100);
  return true;
}

bool lerMPU(int16_t &ax, int16_t &ay, int16_t &gz) {
  Wire.beginTransmission(MPU);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, (uint8_t)14) != 14) return false;
  uint8_t b[14];
  for (uint8_t i = 0; i < 14; i++) b[i] = Wire.read();
  ax = (int16_t)((b[0] << 8) | b[1]);
  ay = (int16_t)((b[2] << 8) | b[3]);
  gz = (int16_t)((b[12] << 8) | b[13]);
  return true;
}

float anguloAcel(int16_t ax, int16_t ay) {   // angulo pela gravidade [graus]
  float aoLongo = (eixo == 0) ? ax : ay;
  float lado    = (eixo == 0) ? ay : ax;
  return atan2(lado, aoLongo * eixoSinal) * RAD_TO_DEG;
}

// Calibracao com a haste SEGURA EM PE no ponto de equilibrio:
// mede o offset do giroscopio, o eixo do MPU e o SETPOINT de uma vez.
void calibrar() {
  Serial.println(F("# Segure a haste EM PE, no ponto de equilibrio."));
  // 2 s com o LED piscando rapido para ajeitar a haste
  for (int i = 0; i < 20; i++) { digitalWrite(PIN_LED, i & 1); delay(100); }

  while (true) {
    Serial.println(F("# Medindo: fique parado (3 s)..."));
    digitalWrite(PIN_LED, HIGH);
    long sx = 0, sy = 0, sz = 0; int n = 0;
    int16_t gzMin = 32767, gzMax = -32768;
    int16_t ax, ay, gz;
    for (int i = 0; i < 750; i++) {                     // 750 x 4 ms = 3 s
      if (lerMPU(ax, ay, gz)) {
        sx += ax; sy += ay; sz += gz; n++;
        if (gz < gzMin) gzMin = gz;
        if (gz > gzMax) gzMax = gz;
      }
      delay(4);
    }
    if (n < 375) {
      Serial.println(F("# ERRO: MPU6050 nao responde. Confira SDA=A4, SCL=A5, VCC e GND."));
      while (true) { digitalWrite(PIN_LED, !digitalRead(PIN_LED)); delay(500); }  // pisca devagar
    }
    if (gzMax - gzMin > 1300) {        // mais de ~20 graus/s de variacao: mexeu demais
      Serial.println(F("# A haste mexeu demais. Medindo de novo..."));
      for (int i = 0; i < 10; i++) { digitalWrite(PIN_LED, i & 1); delay(100); }
      continue;
    }
    float mx = (float)sx / n, my = (float)sy / n;
    gzOffset = (float)sz / n;
    // em pe, o eixo ao longo da haste e o que sente a gravidade
    if (fabs(mx) >= fabs(my)) { eixo = 0; eixoSinal = (mx >= 0) ? 1 : -1; }
    else                      { eixo = 1; eixoSinal = (my >= 0) ? 1 : -1; }
    giroSinal = (eixo == 0) ? -eixoSinal : eixoSinal;
    angulo   = anguloAcel((int16_t)mx, (int16_t)my);
    setpoint = angulo;                                   // o ponto segurado vira o zero
    break;
  }
  digitalWrite(PIN_LED, LOW);
  Serial.print(F("# Pronto. Setpoint medido: ")); Serial.print(setpoint, 2);
  Serial.println(F(" graus. Solte a haste devagar."));
}

// =====================================================================
//  Serial
// =====================================================================
void mostrarValores() {
  Serial.print(F("# Kp=")); Serial.print(Kp, 1);
  Serial.print(F(" Ki=")); Serial.print(Ki, 1);
  Serial.print(F(" Kd=")); Serial.print(Kd, 1);
  Serial.print(F(" setpoint=")); Serial.print(setpoint, 2);
  Serial.print(F(" saidaMax=")); Serial.print(saidaMax, 0);
  Serial.print(F(" sentido=")); Serial.println(sentido);
}

// Muda um valor: "p7000" = valor exato, "p+" = +10%, "p-" = -10%
// (os botoes p+, p-, d+... da pagina de graficos mandam "+" e "-")
float ajustar(float atual, const char *arg, float passoMin) {
  if (arg[0] == '+' && arg[1] == 0) return (atual < passoMin) ? passoMin : atual * 1.1;
  if (arg[0] == '-' && arg[1] == 0) return atual * 0.9;
  return atof(arg);
}

void executar(char *s) {
  char c = s[0];
  const char *arg = s + 1;
  bool temValor = (arg[0] != 0);
  switch (c) {
    case 'p': if (temValor) Kp = ajustar(Kp, arg, 100); break;
    case 'i': if (temValor) { Ki = ajustar(Ki, arg, 50); somaI = 0; } break;
    case 'd': if (temValor) Kd = ajustar(Kd, arg, 10); break;
    case 'a': if (temValor) saidaMax = ajustar(saidaMax, arg, 1000); break;
    case 'r': if (temValor) setpoint = atof(arg); break;
    case 'z': setpoint = angulo; break;
    case '[': setpoint -= 0.1; break;
    case ']': setpoint += 0.1; break;
    case 'x':
      if (!ligado) sentido = -sentido;
      else Serial.println(F("# Espere a haste cair para usar x"));
      break;
    case 'v': break;
    default: return;   // outros comandos (w, s, f, t, g...) nao existem neste codigo
  }
  mostrarValores();
}

void lerSerial() {
  static char buf[16]; static uint8_t len = 0; static unsigned long tUltimo = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    tUltimo = millis();
    if (ch == '\n' || ch == '\r') { if (len) { buf[len] = 0; executar(buf); len = 0; } }
    else if (ch != ' ' && len < sizeof(buf) - 1) buf[len++] = ch;
  }
  if (len && millis() - tUltimo > 80) { buf[len] = 0; executar(buf); len = 0; }
}

// =====================================================================
//  Setup e loop
// =====================================================================
void setup() {
  digitalWrite(PIN_FREIO, FREIO_LIGADO);
  digitalWrite(PIN_PFM, LOW);
  digitalWrite(PIN_DIR, HIGH);
  pinMode(PIN_FREIO, OUTPUT);
  pinMode(PIN_PFM, OUTPUT);
  pinMode(PIN_DIR, OUTPUT);
  pinMode(PIN_LED, OUTPUT);

  Serial.begin(9600);
  Serial.println();
  Serial.println(F("# PID SIMPLES v4"));

  // Liga o MPU6050 (ate 5 tentativas)
  bool ok = false;
  for (uint8_t t = 1; t <= 5 && !ok; t++) {
    ok = iniciarMPU();
    if (!ok) { Serial.print(F("# MPU nao respondeu, tentativa ")); Serial.println(t); delay(300); }
  }
  if (!ok) {
    Serial.println(F("# ERRO: MPU6050 nao responde. Desligue USB e 12 V por 5 s;"));
    Serial.println(F("#       se continuar, confira SDA=A4, SCL=A5, VCC e GND."));
    while (true) { digitalWrite(PIN_LED, !digitalRead(PIN_LED)); delay(500); }  // pisca devagar
  }

  calibrar();
  mostrarValores();
  tLoop = micros();
}

void loop() {
  lerSerial();

  unsigned long agora = micros();
  if (agora - tLoop < LOOP_US) return;
  float dt = (agora - tLoop) * 1e-6;
  tLoop = agora;

  // ---- 1. Le o sensor ----
  int16_t ax, ay, gz;
  if (!lerMPU(ax, ay, gz)) return;
  giro = giroSinal * (gz - gzOffset) / GYRO_LSB;                // [graus/s]
  // filtro complementar: confia no giroscopio a curto prazo e na gravidade a longo prazo
  angulo = 0.98 * (angulo + giro * dt) + 0.02 * anguloAcel(ax, ay);

  // ---- 2. Calcula o erro ----
  float erro = setpoint - angulo;

  // ---- 3. Liga / desliga ----
  if (!ligado) {
    if (fabs(erro) < LIGA_GRAUS && millis() - tCaiu > 1500) {
      ligado = true;
      somaI = 0; velRoda = 0;
      digitalWrite(PIN_FREIO, FREIO_SOLTO);
    } else if (tCaiu && millis() - tCaiu > 1000) {
      digitalWrite(PIN_FREIO, FREIO_LIGADO);   // depois de 1 s com a roda solta, freia
    }
  } else if (fabs(erro) > CAI_GRAUS) {
    ligado = false;
    velRoda = 0; motor(0);               // roda solta...
    tCaiu = millis();                    // ...e o freio entra 1 s depois
  }

  // ---- 4. PID ----
  if (ligado) {
    P = Kp * erro;
    somaI = constrain(somaI + Ki * erro * dt, -I_MAX, I_MAX);
    I = somaI;
    D = Kd * (-giro);                    // derivada do erro = -giro
    saida = constrain(P + I + D, -saidaMax, saidaMax);

    // ---- 5. Aplica no motor ----
    velRoda = constrain(velRoda + saida * dt, -FREQ_MAX, FREQ_MAX);
    motor(velRoda);
  } else {
    P = I = D = saida = 0;
  }

  // ---- 6. Mostra (Serial Plotter e pagina de graficos) ----
  if (millis() - tPrint >= 60) {
    tPrint = millis();
    Serial.print(F("Ang:"));   Serial.print(angulo, 2);
    Serial.print(F(",Ref:"));  Serial.print(setpoint, 2);
    Serial.print(F(",Giro:")); Serial.print(giro, 0);
    Serial.print(F(",Vel:"));  Serial.print(velRoda, 0);
    Serial.print(F(",Arm:"));  Serial.println(ligado ? 1 : 0);
  }
}