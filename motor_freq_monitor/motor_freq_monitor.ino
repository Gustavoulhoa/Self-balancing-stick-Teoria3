// =====================================================================
//  Teste do Nidec 24H055M020 pelo Monitor Serial (LGT8F328P, 32 MHz)
//  Mesma ideia do codigo antigo do potenciometro, mas a frequencia
//  e enviada por voce no Monitor Serial (9600 baud).
//
//  Pinos: freio D7 (LOW = ligado, HIGH = solto), PFM D9 (tone),
//         direcao D10 (HIGH = CCW, LOW = CW).
//
//  Comandos:
//    numero (ex.: 1500) = frequencia alvo em Hz (250 a 14000)
//                         a roda vai ate ela em rampa de 100 Hz a cada 10 ms
//    0  = desliga o PFM (roda solta, freio continua solto)
//    s  = solta o freio (partida suave a partir de 250 Hz)
//    f  = liga o freio (para o PFM antes)
//    a  = direcao CCW      h = direcao CW   (freia, espera e troca)
//    ?  = ajuda
// =====================================================================

const int breakPin = 7;
const int pfmPin   = 9;
const int dirPin   = 10;

const int FREQ_MIN  = 250;
const int FREQ_MAX  = 14000;      // acima de ~15 kHz este motor desliga
const int RAMP_STEP = 100;        // Hz por passo
const unsigned long RAMP_INTERVAL = 10;   // ms entre passos
const unsigned long BRAKE_WAIT    = 4000;  // ms de espera ao trocar a direcao

bool brakeOn = true;
bool dirCCW  = true;
int  currentFreq = 0;
int  targetFreq  = 0;             // comeca parado: envie um numero
int  lastToneFreq = 0;
unsigned long lastRamp = 0;
unsigned long lastPrint = 0;

void pfmStop() {
  noTone(pfmPin);
  digitalWrite(pfmPin, LOW);
  currentFreq = 0;
  lastToneFreq = 0;
}

void applyBrake() {
  pfmStop();                      // para o PFM primeiro
  digitalWrite(breakPin, LOW);    // freio ligado
  brakeOn = true;
}

void releaseBrake() {
  if (!brakeOn) return;
  pfmStop();                      // a rampa comeca do zero
  digitalWrite(breakPin, HIGH);   // freio solto
  brakeOn = false;
}

void setDirection(bool ccw) {
  bool eraFreioSolto = !brakeOn;
  applyBrake();                   // nunca inverte com o motor girando
  delay(BRAKE_WAIT);
  digitalWrite(dirPin, ccw ? HIGH : LOW);
  dirCCW = ccw;
  if (eraFreioSolto) releaseBrake();
  Serial.println(ccw ? F("Direcao: CCW") : F("Direcao: CW"));
  if (!eraFreioSolto) Serial.println(F("Freio LIGADO, envie s para soltar."));
}

void printHelp() {
  Serial.println(F("Comandos:"));
  Serial.println(F("  1500 = vai para 1500 Hz (250 a 14000)   0 = PFM desligado (roda solta)"));
  Serial.println(F("  s = solta o freio   f = liga o freio"));
  Serial.println(F("  a = direcao CCW     h = direcao CW      ? = ajuda"));
}

void setTarget(long v) {
  if (v <= 0) {
    targetFreq = 0;
    pfmStop();
    Serial.println(F(">> PFM desligado (roda solta)"));
    return;
  }
  targetFreq = constrain(v, FREQ_MIN, FREQ_MAX);
  Serial.print(F(">> Alvo: ")); Serial.print(targetFreq); Serial.println(F(" Hz"));
  if (brakeOn) Serial.println(F("   (freio LIGADO: envie s para soltar)"));
}

// Le numeros e letras do Monitor Serial (com ou sem fim de linha)
char numBuf[8];
uint8_t numLen = 0;
unsigned long lastChar = 0;

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    lastChar = millis();
    if (c >= '0' && c <= '9') {
      if (numLen < sizeof(numBuf) - 1) numBuf[numLen++] = c;
      continue;
    }
    if (numLen) { numBuf[numLen] = 0; setTarget(atol(numBuf)); numLen = 0; }
    switch (c) {
      case 'a': case 'A': setDirection(true);  break;
      case 'h': case 'H': setDirection(false); break;
      case 'f': case 'F': applyBrake();   Serial.println(F("Freio LIGADO")); break;
      case 's': case 'S': releaseBrake(); Serial.println(F("Freio SOLTO")); break;
      case '?': printHelp(); break;
      default: break;             // ignora \n, \r, espaco etc.
    }
  }
  // numero sem fim de linha: aceita depois de 100 ms sem chegar nada
  if (numLen && millis() - lastChar > 100) {
    numBuf[numLen] = 0; setTarget(atol(numBuf)); numLen = 0;
  }
}

void setup() {
  Serial.begin(9600);

  // Define o nivel ANTES de virar saida, para nao haver pulso indesejado
  digitalWrite(breakPin, LOW);    // inicia com freio LIGADO
  digitalWrite(dirPin, HIGH);     // CCW
  digitalWrite(pfmPin, LOW);
  pinMode(breakPin, OUTPUT);
  pinMode(dirPin, OUTPUT);
  pinMode(pfmPin, OUTPUT);

  Serial.println(F("Pronto. Motor com freio LIGADO e parado."));
  printHelp();
}

void loop() {
  handleSerial();

  // Rampa de velocidade (so com o freio solto e com alvo)
  if (!brakeOn && targetFreq > 0 && millis() - lastRamp >= RAMP_INTERVAL) {
    lastRamp = millis();
    if (currentFreq == 0) currentFreq = FREQ_MIN;
    else if (currentFreq < targetFreq) currentFreq = min(currentFreq + RAMP_STEP, targetFreq);
    else if (currentFreq > targetFreq) currentFreq = max(currentFreq - RAMP_STEP, targetFreq);

    if (currentFreq != lastToneFreq) {
      tone(pfmPin, currentFreq);
      lastToneFreq = currentFreq;
    }
  }

  // Impressao a cada 300 ms
  if (millis() - lastPrint >= 300) {
    lastPrint = millis();
    Serial.print(F("Freq: "));
    Serial.print(brakeOn ? 0 : currentFreq);
    Serial.print(F(" Hz | Alvo: "));
    Serial.print(targetFreq);
    Serial.print(F(" | Dir: "));
    Serial.print(dirCCW ? F("CCW") : F("CW"));
    Serial.print(F(" | Freio: "));
    Serial.println(brakeOn ? F("LIGADO") : F("SOLTO"));
  }
}
