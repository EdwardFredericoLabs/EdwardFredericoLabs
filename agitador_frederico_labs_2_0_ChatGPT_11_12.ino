// ============================================================
// AGITADOR DE PCB - FREDERICO LABS 2.0
// Arduino Nano ATmega328P + L298N + motor DC
//
// PINOUT PRESERVADO:
// D7  -> L298N IN1
// D8  -> L298N IN2
// D9  -> L298N ENA (remover jumper ENA do modulo)
// D2  -> fim de curso esquerdo
// D3  -> fim de curso direito
// A0  -> cursor do potenciometro de 100k
//
// PWM: 20 kHz no D9 (Timer1 / OC1A)
// Sensor: modulo ativo em LOW, conforme firmware original.
// As entradas continuam em INPUT: exige saida de modulo ou
// polarizacao externa adequada. Nao deixar entradas flutuando.
//
// Serial 115200:
//   + aumenta 5%
//   - diminui 5%
//   p pausa/retoma
//   r tenta recuperar apos erro
//   ? mostra estado
//
// Frederico Labs - versao otimizada
// ============================================================

#include <Arduino.h>

// ---------------- PINOS ----------------
const uint8_t PIN_IN1     = 7;
const uint8_t PIN_IN2     = 8;
const uint8_t PIN_ENA     = 9;
const uint8_t PIN_FIM_ESQ = 2;
const uint8_t PIN_FIM_DIR = 3;
const uint8_t PIN_POT     = A0;

// false: sensor informa deteccao em LOW (mantido do original)
const bool SENSOR_ATIVO_ALTO = false;

// true: inverter o sentido de giro do potenciometro
const bool POT_INVERTIDO = false;

// ---------------- PWM ----------------
const int PWM_MAX = 255;
const uint16_t PWM_TOPO = 799;  // 16 MHz / (799 + 1) = 20 kHz
const int PWM_MIN_MOVE = 75;

// ---------------- AJUSTES DE DESEMPENHO ----------------
// Rampa original: 20 a cada 10 ms (~130 ms).
// Nova rampa: 30 a cada 5 ms (~45 ms ate 100%).
const int PASSO_RAMPA = 30;
const unsigned long TICK_RAMPA_MS = 5;

// Frenagem ativa nas pontas. Reduzida de 200 para 80 ms.
// Ajustar na bancada conforme massa, inercia e corrente do motor.
const unsigned long FREIO_MS = 80;

// Timeout: so e contado quando ha comando de velocidade suficiente.
const unsigned long TIMEOUT_MS = 15000;

// Debounce nao bloqueante dos fins de curso.
const unsigned long DEBOUNCE_MS = 5;

// Potenciometro: leitura mais frequente e filtro mais responsivo.
const unsigned long TICK_POT_MS = 20;
const int POT_HISTERESE_PCT = 2;
const int POT_ZONA_MORTA = 10;

// ---------------- POTENCIOMETRO ----------------
unsigned long tPot = 0;
int potFiltrado = 0;
int ultimoPotPct = 0;
int velocidadePct = 100;

// ---------------- SENSORES ----------------
struct Sensor {
  bool ultimaLeitura;
  bool estadoEstavel;
  unsigned long mudouEm;
};

Sensor sensorEsq;
Sensor sensorDir;

bool leituraSensorAtivo(uint8_t pino) {
  bool nivel = digitalRead(pino);
  return SENSOR_ATIVO_ALTO ? nivel : !nivel;
}

void iniciaSensor(Sensor &s, uint8_t pino, unsigned long agora) {
  bool ativo = leituraSensorAtivo(pino);
  s.ultimaLeitura = ativo;
  s.estadoEstavel = ativo;
  s.mudouEm = agora;
}

void atualizaSensor(Sensor &s, uint8_t pino, unsigned long agora) {
  bool leitura = leituraSensorAtivo(pino);

  if (leitura != s.ultimaLeitura) {
    s.ultimaLeitura = leitura;
    s.mudouEm = agora;
  }

  if ((agora - s.mudouEm >= DEBOUNCE_MS) &&
      (s.estadoEstavel != s.ultimaLeitura)) {
    s.estadoEstavel = s.ultimaLeitura;
  }
}

bool fimEsqAtivo() { return sensorEsq.estadoEstavel; }
bool fimDirAtivo() { return sensorDir.estadoEstavel; }

// ---------------- ESTADOS ----------------
enum Estado {
  RODANDO,
  FREANDO_PONTA,
  PAUSADO,
  ERRO
};

Estado estado = RODANDO;
Estado estadoAntesPausa = RODANDO;

int direcao = 1;  // +1 = direita; -1 = esquerda
int duty = 0;

unsigned long tRampa = 0;
unsigned long tInicioTrecho = 0;
unsigned long tPonta = 0;

// ---------------- PWM 20 kHz NO D9 ----------------
void setupPwm20k() {
  digitalWrite(PIN_ENA, LOW);

  // Fast PWM modo 14: TOP = ICR1, prescaler = 1.
  TCCR1A = _BV(WGM11);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS10);

  ICR1 = PWM_TOPO;
  OCR1A = 0;
}

void setPwm(int valor) {
  valor = constrain(valor, 0, PWM_MAX);

  if (valor == 0) {
    // Desconecta OC1A e garante ENA em LOW.
    TCCR1A &= ~_BV(COM1A1);
    digitalWrite(PIN_ENA, LOW);
  } else {
    OCR1A = ((uint32_t)valor * PWM_TOPO) / PWM_MAX;
    TCCR1A |= _BV(COM1A1);
  }
}

// ---------------- MOTOR ----------------
void aplicaMotor() {
  if (direcao > 0) {
    digitalWrite(PIN_IN1, HIGH);
    digitalWrite(PIN_IN2, LOW);
  } else {
    digitalWrite(PIN_IN1, LOW);
    digitalWrite(PIN_IN2, HIGH);
  }

  setPwm(duty);
}

void soltaMotor() {
  // Roda livre: ENA desligado e entradas em LOW.
  setPwm(0);
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  duty = 0;
}

void freiaMotor() {
  // Frenagem ativa na L298N: IN1 = IN2 = HIGH.
  digitalWrite(PIN_IN1, HIGH);
  digitalWrite(PIN_IN2, HIGH);
  setPwm(PWM_MAX);
  duty = 0;
}

void iniciaTrecho() {
  duty = 0;
  tInicioTrecho = millis();
  tRampa = tInicioTrecho;
  estado = RODANDO;
  aplicaMotor();
}

void entraErro(const __FlashStringHelper *mensagem) {
  soltaMotor();
  estado = ERRO;
  Serial.println(mensagem);
}

// ---------------- POTENCIOMETRO ----------------
int lePot() {
  // Descarta a primeira conversao devido a impedancia do potenciometro.
  analogRead(PIN_POT);

  long soma = 0;
  for (uint8_t i = 0; i < 4; i++) {
    soma += analogRead(PIN_POT);
  }

  return (int)(soma / 4);
}

int potParaPct(int leitura) {
  if (POT_INVERTIDO) leitura = 1023 - leitura;

  leitura = constrain(leitura,
                      POT_ZONA_MORTA,
                      1023 - POT_ZONA_MORTA);

  return map(leitura,
             POT_ZONA_MORTA,
             1023 - POT_ZONA_MORTA,
             0,
             100);
}

void inicializaPot() {
  potFiltrado = lePot();
  ultimoPotPct = potParaPct(potFiltrado);
  velocidadePct = ultimoPotPct;
}

void trataPot(unsigned long agora) {
  if (agora - tPot < TICK_POT_MS) return;
  tPot = agora;

  int leitura = lePot();

  // Filtro 1/2: responde mais rapido que o filtro 3/4 anterior.
  potFiltrado = (potFiltrado + leitura) / 2;

  int pct = potParaPct(potFiltrado);

  bool mexeu = abs(pct - ultimoPotPct) >= POT_HISTERESE_PCT;
  bool chegouNaPonta =
      (pct != ultimoPotPct) && (pct == 0 || pct == 100);

  if (mexeu || chegouNaPonta) {
    ultimoPotPct = pct;
    velocidadePct = pct;
  }
}

int alvoDuty() {
  return map(velocidadePct, 0, 100, 0, PWM_MAX);
}

// ---------------- SERIAL ----------------
const __FlashStringHelper *nomeEstado() {
  switch (estado) {
    case RODANDO:       return F("RODANDO");
    case FREANDO_PONTA: return F("FREANDO_PONTA");
    case PAUSADO:       return F("PAUSADO");
    case ERRO:          return F("ERRO");
    default:            return F("DESCONHECIDO");
  }
}

void imprimeVelocidade() {
  Serial.print(F("Velocidade: "));
  Serial.print(velocidadePct);
  Serial.println(F("%"));
}

void statusSerial() {
  Serial.print(F("Estado="));
  Serial.print(nomeEstado());

  Serial.print(F(" direcao="));
  Serial.print(direcao);

  Serial.print(F(" velocidade="));
  Serial.print(velocidadePct);
  Serial.print(F("%"));

  Serial.print(F(" pot="));
  Serial.print(potFiltrado);

  Serial.print(F(" duty="));
  Serial.print(duty);

  Serial.print(F(" fim_esq="));
  Serial.print(fimEsqAtivo());

  Serial.print(F(" fim_dir="));
  Serial.println(fimDirAtivo());
}

void recuperaErro() {
  if (estado != ERRO) return;

  if (fimEsqAtivo() && fimDirAtivo()) {
    Serial.println(F("RECUPERACAO NEGADA: os dois fins de curso estao ativos."));
    return;
  }

  // Se estiver sobre um fim de curso, primeiro se afasta dele.
  if (fimDirAtivo()) {
    direcao = -1;
  } else if (fimEsqAtivo()) {
    direcao = 1;
  }

  Serial.println(F("Reiniciando movimento..."));
  iniciaTrecho();
}

void trataSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '+') {
      velocidadePct = min(100, velocidadePct + 5);
      imprimeVelocidade();

    } else if (c == '-') {
      velocidadePct = max(0, velocidadePct - 5);
      imprimeVelocidade();

    } else if (c == 'p' || c == 'P') {
      if (estado == PAUSADO) {
        if (estadoAntesPausa == FREANDO_PONTA) {
          estado = FREANDO_PONTA;
          tPonta = millis();
          freiaMotor();
        } else {
          iniciaTrecho();
        }
        Serial.println(F("Retomado."));

      } else if (estado != ERRO) {
        estadoAntesPausa = estado;
        soltaMotor();
        estado = PAUSADO;
        Serial.println(F("Pausado."));
      }

    } else if (c == 'r' || c == 'R') {
      recuperaErro();

    } else if (c == '?') {
      statusSerial();
    }
  }
}

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(115200);

  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_ENA, OUTPUT);

  setupPwm20k();

  // Mantido INPUT conforme o firmware original.
  // As saidas dos sensores precisam ter nivel eletrico definido.
  pinMode(PIN_FIM_ESQ, INPUT);
  pinMode(PIN_FIM_DIR, INPUT);

  soltaMotor();

  unsigned long agora = millis();
  iniciaSensor(sensorEsq, PIN_FIM_ESQ, agora);
  iniciaSensor(sensorDir, PIN_FIM_DIR, agora);

  inicializaPot();

  Serial.println();
  Serial.println(F("Agitador PCB - Frederico Labs 2.0"));
  Serial.println(F("PWM 20 kHz | Nano ATmega328P | L298N"));
  Serial.println(F("Comandos: + - p r ?"));
  imprimeVelocidade();

  if (fimEsqAtivo() && fimDirAtivo()) {
    entraErro(F("ERRO: os dois fins de curso estao ativos na inicializacao."));
    return;
  }

  // Se iniciar em uma extremidade, afasta-se dela.
  if (fimDirAtivo()) {
    direcao = -1;
  } else if (fimEsqAtivo()) {
    direcao = 1;
  } else {
    direcao = 1;
  }

  iniciaTrecho();
}

// ---------------- LOOP PRINCIPAL ----------------
void loop() {
  trataSerial();

  unsigned long agora = millis();

  trataPot(agora);

  atualizaSensor(sensorEsq, PIN_FIM_ESQ, agora);
  atualizaSensor(sensorDir, PIN_FIM_DIR, agora);

  // Condicao contraditoria: os dois limites acionados ao mesmo tempo.
  if (estado != ERRO && fimEsqAtivo() && fimDirAtivo()) {
    entraErro(F("ERRO: os dois fins de curso estao ativos simultaneamente."));
    return;
  }

  switch (estado) {

    case RODANDO: {
      // Rampa de aceleracao/desaceleracao nao bloqueante.
      if (agora - tRampa >= TICK_RAMPA_MS) {
        tRampa = agora;

        int alvo = alvoDuty();

        if (duty < alvo) {
          duty = min(alvo, duty + PASSO_RAMPA);
        } else if (duty > alvo) {
          duty = max(alvo, duty - PASSO_RAMPA);
        }

        aplicaMotor();
      }

      // Verifica somente o fim de curso correspondente ao destino.
      bool chegouAoDestino =
          (direcao > 0) ? fimDirAtivo() : fimEsqAtivo();

      if (chegouAoDestino) {
        freiaMotor();
        tPonta = agora;
        estado = FREANDO_PONTA;
        break;
      }

      // Timeout ativo somente quando a velocidade solicitada permite
      // esperar movimento. Em velocidade muito baixa, nao gera falso erro.
      int alvoAtual = alvoDuty();

      if (alvoAtual < PWM_MIN_MOVE || duty < PWM_MIN_MOVE) {
        tInicioTrecho = agora;
      } else if (agora - tInicioTrecho >= TIMEOUT_MS) {
        entraErro(F("ERRO: fim de curso nao encontrado. Verifique motor, correia e sensores."));
      }

      break;
    }

    case FREANDO_PONTA:
      // Aguarda a frenagem ativa pelo tempo definido.
      // Depois libera a ponte e inverte o sentido.
      if (agora - tPonta >= FREIO_MS) {
        soltaMotor();
        direcao = -direcao;
        iniciaTrecho();
      }
      break;

    case PAUSADO:
    case ERRO:
      // Motor permanece desabilitado.
      break;
  }
}
