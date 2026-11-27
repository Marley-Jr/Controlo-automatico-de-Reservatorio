/*
  CONTROLO AUTOMATICO DE RESERVATORIO - VERSAO REAL (BOMBA A BOMBEAR AGUA)
  ESP32 + HC-SR04 + rele + bomba

  Funcionamento:
    - Nivel <= LIM_LIGA (30 %)    => liga a bomba (tanque -> reservatorio)
    - Nivel >= LIM_DESLIGA (90 %) => desliga a bomba
    - Entre os dois limites mantem o estado (histerese)

  Hardware real:
    - ESP32 DevKit
    - HC-SR04 (TRIG=GPIO26, ECHO=GPIO27 com divisor 1k/2k para 3.3V)
    - Modulo de rele (IN=GPIO25) a comandar a bomba
      (bomba com fonte propria, GND comum, rele em serie no positivo;
       se for bomba DC, diodo flyback em antiparalelo nos terminais)
    - SEM interruptor de origem (ORIGEM_POR_PINO = 0): assume-se que o
      tanque tem agua. Em substituicao ha a protecao de TEMPO MAXIMO de
      bombagem (evita trabalhar a seco se o tanque esvaziar).

  Teclado (consola Serial 115200):
    m = alterna automatico/manual   1 / 0 = liga / desliga a bomba (manual)
    e = emergencia   r = rearme (tambem limpa falha de bombagem)
    s = imprime o resumo
    o = operacao lenta (nao bloqueante)

  Notas de seguranca:
    - Nivel maximo, emergencia, leitura invalida ou falha de bombagem
      => bomba DESLIGADA e arranque BLOQUEADO (tambem em manual).
    - Se a bomba estiver ligada mais de TEMPO_MAX_BOMBA_MS seguidos, e
      desligada e fica bloqueada ate ao rearme (tecla r).
    - O atraso "nivel maximo -> paragem" e medido entre a leitura que detetou
      nivel >= LIM_DESLIGA e a paragem efetiva; a esse valor soma-se, no pior
      caso, 1 periodo de aquisicao (200 ms).
*/

#include <Arduino.h>

// ===================== CONFIGURACAO =====================
#define SENSOR_SIMULADO 0           // REAL: HC-SR04
#define RELE_ATIVO_ALTO 1           // 1 = rele liga com HIGH | 0 = liga com LOW
#define USAR_EVENTOS_PROGRAMADOS 0  // ensaios manuais
#define ORIGEM_POR_PINO 0           // REAL: sem interruptor de origem

#define PIN_TRIG   26
#define PIN_ECHO   27
#define PIN_RELE   25
#define PIN_ORIGEM 32               // so usado se ORIGEM_POR_PINO = 1
#define ORIGEM_COM_AGUA LOW

const unsigned long T_AQUISICAO_US    = 200000UL;   // 200 ms
const unsigned long T_APRESENTACAO_US = 1000000UL;  // 1000 ms
const unsigned long T_COMUNICACAO_US  = 2000000UL;  // 2000 ms
const unsigned long DURACAO_OP_LENTA_MS = 2000;
const unsigned long FIM_ENSAIO_MS       = 15000;

// ---- CALIBRACAO (medir com regua no reservatorio real!) ----
const float D_VAZIO_CM = 20.0;    // 0 %   (distancia sensor-agua com reservatorio vazio)
const float D_CHEIO_CM = 4.0;     // 100 % (distancia sensor-agua com reservatorio cheio)
const float LIM_LIGA    = 30.0;   // liga com nivel <= 30 %
const float LIM_DESLIGA = 90.0;   // desliga com nivel >= 90 %

// ---- PROTECAO DE BOMBAGEM (substitui o sensor de origem) ----
// Ajustar: medir quanto demora a encher de 30 % a 90 % e usar ~1,5x esse tempo
const unsigned long TEMPO_MAX_BOMBA_MS = 120000UL;  // 2 min

// Filtragem do HC-SR04
const int   N_AMOSTRAS_MEDIANA = 3;
const float DIST_MIN_VALIDA_CM = 2.0;    // abaixo disto => leitura invalida
const float DIST_MAX_VALIDA_CM = 400.0;  // acima disto => leitura invalida
const int   N_LEITURAS_INVALIDAS_MAX = 5; // apos isto => assume leitura invalida

// Debounce do interruptor de origem (ms) - so se ORIGEM_POR_PINO = 1
const unsigned long DEBOUNCE_ORIGEM_MS = 30;

// ===================== EVENTOS PROGRAMADOS =====================
#define EV_EMERGENCIA 0
#define EV_REARME     1
#define EV_OP_LENTA   2

const int N_EVENTOS = 5;
const unsigned long EV_MS[N_EVENTOS]   = {3050, 4000, 6000, 6500, 9000};
const uint8_t       EV_TIPO[N_EVENTOS] = {EV_EMERGENCIA, EV_REARME, EV_OP_LENTA,
                                          EV_EMERGENCIA, EV_REARME};
bool          evTratado[N_EVENTOS];
unsigned long evResp_us[N_EVENTOS];

const char* nomeEvento(uint8_t t) {
  if (t == EV_EMERGENCIA) return "emergencia";
  if (t == EV_REARME)     return "rearme";
  return "operacao lenta";
}

// ===================== ESTADO DO SISTEMA =====================
float distancia = 0;
float nivel = 0;
bool  leituraValida = true;
bool  bombaLigada = false;
bool  modoAuto = true;
bool  emergencia = false;
bool  aguaOrigem = true;      // sem sensor: sempre true

// Protecao de tempo maximo de bombagem
unsigned long t_inicio_bomba_ms = 0;
bool falhaBomba = false;

unsigned long t0_us = 0;

// Medicao do atraso "nivel maximo -> paragem"
unsigned long t_leitura_us = 0;
unsigned long ult_atraso_max_us = 0;
bool cruzouMax = false;
unsigned long t_cruz_max_us = 0;

// Medicao do atraso "falta de agua na origem -> paragem" (so com ORIGEM_POR_PINO)
volatile bool origemMudou = false;
volatile unsigned long t_origem_us = 0;
bool faltaOrigemPendente = false;
unsigned long t_falta_origem_us = 0;
unsigned long ult_atraso_origem_us = 0;

// Debounce do interruptor
bool origemEstavel = true;
bool origemLida = true;
unsigned long t_origem_mudanca_ms = 0;

// ===================== ESTATISTICA DOS TEMPOS =====================
unsigned long st_n[4], st_ult[4], st_soma[4], st_min[4], st_max[4], st_exec[4];
const char* NOME_T[4] = {"Aquisicao", "Decisao/atuacao", "Apresentacao", "Comunicacao"};
const char* PER_T[4]  = {"200 ms", "evento", "1000 ms", "2000 ms"};

void regista(int k, unsigned long ini_us, unsigned long fim_us) {
  if (st_n[k] > 0) {
    unsigned long iv = ini_us - st_ult[k];
    st_soma[k] += iv;
    if (iv < st_min[k]) st_min[k] = iv;
    if (iv > st_max[k]) st_max[k] = iv;
  }
  st_ult[k] = ini_us;
  st_n[k]++;
  unsigned long ex = fim_us - ini_us;
  if (ex > st_exec[k]) st_exec[k] = ex;
}

unsigned long agoraMs() { return (micros() - t0_us) / 1000UL; }

// ===================== ATUADOR =====================
void atuarRele(bool ligar, const char* motivo) {
  digitalWrite(PIN_RELE, (ligar == RELE_ATIVO_ALTO) ? HIGH : LOW);
  if (ligar != bombaLigada) {
    Serial.printf("[%6lu ms] >>> BOMBA %s (%s) nivel=%.1f %%\n",
                  agoraMs(), ligar ? "LIGADA" : "DESLIGADA", motivo, nivel);
  }
  if (ligar && !bombaLigada) t_inicio_bomba_ms = agoraMs();
  bombaLigada = ligar;
}

// ===================== AQUISICAO (HC-SR04 REAL) =====================
// Le uma distancia em cm; devolve NAN se invalida.
float lerDistanciaHC() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);
  unsigned long dur = pulseIn(PIN_ECHO, HIGH, 30000UL);
  if (dur == 0) return NAN;
  return dur * 0.0343f / 2.0f;
}

// Mediana de 3 leituras validas (rejeita outliers)
bool lerDistanciaFiltrada(float &out_cm) {
  float amostras[N_AMOSTRAS_MEDIANA];
  int n = 0;
  for (int i = 0; i < N_AMOSTRAS_MEDIANA; i++) {
    float d = lerDistanciaHC();
    if (!isnan(d) && d >= DIST_MIN_VALIDA_CM && d <= DIST_MAX_VALIDA_CM) {
      amostras[n++] = d;
    }
    delay(5);
  }
  if (n == 0) return false;
  for (int i = 0; i < n - 1; i++)
    for (int j = i + 1; j < n; j++)
      if (amostras[j] < amostras[i]) {
        float tmp = amostras[i]; amostras[i] = amostras[j]; amostras[j] = tmp;
      }
  out_cm = amostras[n / 2];
  return true;
}

int leiturasInvalidasSeguidas = 0;

void adquirir() {
  float d;
  if (lerDistanciaFiltrada(d)) {
    leiturasInvalidasSeguidas = 0;
    distancia = d;
    nivel = (D_VAZIO_CM - distancia) / (D_VAZIO_CM - D_CHEIO_CM) * 100.0f;
    if (nivel < 0)   nivel = 0;
    if (nivel > 100) nivel = 100;
    leituraValida = true;
  } else {
    if (leiturasInvalidasSeguidas < N_LEITURAS_INVALIDAS_MAX)
      leiturasInvalidasSeguidas++;
    // So declara invalida apos varias falhas seguidas (evita paragens
    // espurias por um eco perdido)
    leituraValida = (leiturasInvalidasSeguidas < N_LEITURAS_INVALIDAS_MAX);
  }
}

// ===================== DECISAO E ATUACAO =====================
void decidirEAtuar() {
  unsigned long ini = micros();
  if (emergencia) {
    if (bombaLigada) atuarRele(false, "emergencia");
  } else if (falhaBomba ||
             (bombaLigada && (agoraMs() - t_inicio_bomba_ms) >= TEMPO_MAX_BOMBA_MS)) {
    if (!falhaBomba) {
      falhaBomba = true;
      Serial.println("FALHA: tempo maximo de bombagem excedido (tanque vazio?). Use r para rearmar.");
    }
    if (bombaLigada) atuarRele(false, "tempo maximo de bombagem");
  } else if (!leituraValida) {
    if (bombaLigada) atuarRele(false, "leitura invalida");
  } else if (!aguaOrigem) {
    if (bombaLigada) {
      atuarRele(false, "FALTA DE AGUA NA ORIGEM");
      if (faltaOrigemPendente) {
        ult_atraso_origem_us = micros() - t_falta_origem_us;
        faltaOrigemPendente = false;
        Serial.printf("          ATRASO falta de agua -> paragem: %.3f ms\n",
                      ult_atraso_origem_us / 1000.0);
      }
    }
  } else if (nivel >= LIM_DESLIGA) {
    if (bombaLigada) {
      atuarRele(false, "nivel maximo");
      if (cruzouMax) {
        ult_atraso_max_us = micros() - t_cruz_max_us;
        cruzouMax = false;
        Serial.printf("          ATRASO nivel maximo -> paragem: %.3f ms "
                      "(medido desde a leitura que detetou nivel >= %.0f %%; "
                      "a este valor soma-se, no pior caso, 1 periodo de aquisicao)\n",
                      ult_atraso_max_us / 1000.0, LIM_DESLIGA);
      }
    }
  } else if (modoAuto) {
    if (!bombaLigada && nivel <= LIM_LIGA) {
      cruzouMax = false;
      atuarRele(true, "nivel baixo");
    }
  }
  regista(1, ini, micros());
}

// ===================== TAREFAS PERIODICAS =====================
void tarefaAquisicao() {
  unsigned long ini = micros();
  adquirir();
  t_leitura_us = micros();
  // Marca o instante em que o nivel cruzou o maximo (para medicao do atraso)
  if (leituraValida && nivel >= LIM_DESLIGA && !cruzouMax) {
    cruzouMax = true;
    t_cruz_max_us = t_leitura_us;
  }
  regista(0, ini, micros());
  decidirEAtuar();
}

void tarefaApresentacao() {
  unsigned long ini = micros();
  Serial.printf("[%6lu ms] nivel=%5.1f %% dist=%5.2f cm bomba=%s modo=%s falha=%s emerg=%s\n",
                agoraMs(), nivel, distancia,
                bombaLigada ? "ON " : "OFF", modoAuto ? "AUTO  " : "MANUAL",
                falhaBomba ? "SIM" : "NAO", emergencia ? "SIM" : "NAO");
  regista(2, ini, micros());
}

void tarefaComunicacao() {
  unsigned long ini = micros();
  Serial.printf("[%6lu ms] TX> {\"nivel\":%.1f,\"bomba\":%d,\"modo\":\"%s\",\"falha\":%d,\"emergencia\":%d}\n",
                agoraMs(), nivel, bombaLigada ? 1 : 0, modoAuto ? "auto" : "manual",
                falhaBomba ? 1 : 0, emergencia ? 1 : 0);
  regista(3, ini, micros());
}

// ===================== OPERACAO LENTA (NAO BLOQUEANTE) =====================
bool opAtiva = false;
unsigned long opFim_us = 0;
unsigned long prox_aq_us = 0, prox_apr_us = 0, prox_com_us = 0;

void operacaoLenta() {
  if (opAtiva) return;
  opAtiva = true;
  opFim_us = micros() + DURACAO_OP_LENTA_MS * 1000UL;
  Serial.printf("[%6lu ms] OPERACAO LENTA: inicio (nao bloqueia)\n", agoraMs());
}

void verificarOpLenta() {
  if (opAtiva && (long)(micros() - opFim_us) >= 0) {
    opAtiva = false;
    Serial.printf("[%6lu ms] OPERACAO LENTA: fim\n", agoraMs());
  }
}

// ===================== AGUA NA ORIGEM (so com ORIGEM_POR_PINO = 1) =====================
void mudarOrigem(bool com, unsigned long t_evento_us) {
  if (com == aguaOrigem) return;
  aguaOrigem = com;
  Serial.printf("[%6lu ms] ORIGEM: %s\n", agoraMs(), com ? "com agua" : "SEM AGUA");
  if (!com) { t_falta_origem_us = t_evento_us; faltaOrigemPendente = true; }
  decidirEAtuar();
}

void IRAM_ATTR isrOrigem() {
  t_origem_us = micros();
  origemMudou = true;
}

void verificarOrigem() {
  if (!origemMudou) return;
  origemMudou = false;
  bool lida = (digitalRead(PIN_ORIGEM) == ORIGEM_COM_AGUA);
  unsigned long agora_ms = agoraMs();
  if (lida != origemLida) {
    origemLida = lida;
    t_origem_mudanca_ms = agora_ms;
  } else if (lida != origemEstavel &&
             (agora_ms - t_origem_mudanca_ms) >= DEBOUNCE_ORIGEM_MS) {
    origemEstavel = lida;
    mudarOrigem(lida, t_origem_us);
  }
}

// ===================== EVENTOS =====================
void aplicarEvento(uint8_t tipo) {
  if (tipo == EV_EMERGENCIA) {
    emergencia = true;
    decidirEAtuar();
  } else if (tipo == EV_REARME) {
    emergencia = false;
    falhaBomba = false;
    decidirEAtuar();
  }
}

void verificarEventos() {
#if USAR_EVENTOS_PROGRAMADOS
  for (int i = 0; i < N_EVENTOS; i++) {
    if (evTratado[i]) continue;
    unsigned long agora = micros();
    unsigned long previsto = t0_us + EV_MS[i] * 1000UL;
    if ((long)(agora - previsto) < 0) continue;
    evTratado[i] = true;
    if (EV_TIPO[i] == EV_OP_LENTA) {
      evResp_us[i] = agora - previsto;
      operacaoLenta();
    } else {
      aplicarEvento(EV_TIPO[i]);
      evResp_us[i] = micros() - previsto;
    }
    Serial.printf("[%6lu ms] EVENTO %s | previsto %lu ms | resposta %.3f ms\n",
                  agoraMs(), nomeEvento(EV_TIPO[i]), EV_MS[i], evResp_us[i] / 1000.0);
  }
#endif
}

// ===================== TECLADO =====================
void pedirArranqueManual() {
  if (modoAuto)              Serial.println("MANUAL: mude primeiro para modo manual (tecla m).");
  else if (emergencia)       Serial.println("ARRANQUE BLOQUEADO: emergencia ativa.");
  else if (falhaBomba)       Serial.println("ARRANQUE BLOQUEADO: falha de bombagem (use r).");
  else if (!leituraValida)   Serial.println("ARRANQUE BLOQUEADO: leitura invalida.");
  else if (!aguaOrigem)      Serial.println("ARRANQUE BLOQUEADO: sem agua na origem.");
  else if (nivel >= LIM_DESLIGA) Serial.println("ARRANQUE BLOQUEADO: nivel maximo.");
  else atuarRele(true, "comando manual");
}

void imprimirResumo();

void tratarTeclado() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'e') { Serial.println("TECLADO: emergencia"); aplicarEvento(EV_EMERGENCIA); }
    else if (c == 'r') { Serial.println("TECLADO: rearme"); aplicarEvento(EV_REARME); }
    else if (c == 'o') { Serial.println("TECLADO: operacao lenta"); operacaoLenta(); }
    else if (c == 's') imprimirResumo();
    else if (c == 'm') {
      modoAuto = !modoAuto;
      Serial.printf("TECLADO: modo %s\n", modoAuto ? "AUTOMATICO" : "MANUAL");
    }
    else if (c == '1') pedirArranqueManual();
    else if (c == '0') {
      if (!modoAuto) atuarRele(false, "comando manual");
      else Serial.println("MANUAL: mude primeiro para modo manual (tecla m).");
    }
  }
}

// ===================== RESUMO =====================
bool resumoFeito = false;

void imprimirResumo() {
  Serial.println();
  Serial.println("================ RESUMO ================");
  Serial.println("Tarefa           n     periodo   interv.medio  interv.min  interv.max  exec.max   (ms)");
  for (int k = 0; k < 4; k++) {
    unsigned long n = st_n[k];
    float med = (n > 1) ? st_soma[k] / 1000.0f / (n - 1) : 0;
    float mn  = (n > 1) ? st_min[k] / 1000.0f : 0;
    float mx  = (n > 1) ? st_max[k] / 1000.0f : 0;
    Serial.printf("%-16s %-5lu %-9s %12.2f %11.2f %11.2f %10.3f\n",
                  NOME_T[k], n, PER_T[k], med, mn, mx, st_exec[k] / 1000.0f);
  }
  Serial.printf("Ultimo atraso nivel maximo -> paragem : %.3f ms\n", ult_atraso_max_us / 1000.0);
#if ORIGEM_POR_PINO
  Serial.printf("Ultimo atraso falta de agua -> paragem: %.3f ms\n", ult_atraso_origem_us / 1000.0);
#endif
#if USAR_EVENTOS_PROGRAMADOS
  Serial.println("Evento           previsto(ms)  tratado  resposta(ms)");
  for (int i = 0; i < N_EVENTOS; i++) {
    Serial.printf("%-16s %-13lu %-8s %.3f\n", nomeEvento(EV_TIPO[i]), EV_MS[i],
                  evTratado[i] ? "sim" : "nao", evResp_us[i] / 1000.0);
  }
#endif
  Serial.println("========================================");
}

void verificarFimEnsaio() {
#if USAR_EVENTOS_PROGRAMADOS
  if (!resumoFeito && agoraMs() >= FIM_ENSAIO_MS) {
    resumoFeito = true;
    imprimirResumo();
  }
#endif
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  pinMode(PIN_RELE, OUTPUT);

  // Garante bomba desligada no arranque
  digitalWrite(PIN_RELE, (false == RELE_ATIVO_ALTO) ? HIGH : LOW);
  bombaLigada = false;

  for (int k = 0; k < 4; k++) {
    st_n[k] = 0; st_ult[k] = 0; st_soma[k] = 0; st_max[k] = 0; st_exec[k] = 0;
    st_min[k] = 0xFFFFFFFFUL;
  }
  for (int i = 0; i < N_EVENTOS; i++) { evTratado[i] = false; evResp_us[i] = 0; }

#if ORIGEM_POR_PINO
  pinMode(PIN_ORIGEM, INPUT_PULLUP);
  aguaOrigem = (digitalRead(PIN_ORIGEM) == ORIGEM_COM_AGUA);
  origemEstavel = aguaOrigem;
  origemLida = aguaOrigem;
  t_origem_mudanca_ms = 0;
  attachInterrupt(digitalPinToInterrupt(PIN_ORIGEM), isrOrigem, CHANGE);
#else
  aguaOrigem = true;   // sem sensor de origem: assume sempre que ha agua
#endif

  delay(300);
  t0_us = micros();
  prox_aq_us  = t0_us + T_AQUISICAO_US;
  prox_apr_us = t0_us + T_APRESENTACAO_US;
  prox_com_us = t0_us + T_COMUNICACAO_US;

  Serial.println();
  Serial.println("CONTROLO DE RESERVATORIO - VERSAO REAL (ESP32 + HC-SR04 + rele + bomba)");
  Serial.printf("Liga com nivel <= %.0f %% | desliga com nivel >= %.0f %% | tempo max bomba: %lu s\n",
                LIM_LIGA, LIM_DESLIGA, TEMPO_MAX_BOMBA_MS / 1000UL);
  Serial.println("Teclado: m=modo 1/0=bomba e/r=emerg/rearme o=op.lenta s=resumo");
}

// ===================== CICLO PRINCIPAL (NAO BLOQUEANTE) =====================
void loop() {
  verificarEventos();
  verificarOrigem();
  tratarTeclado();
  verificarOpLenta();

  if ((long)(micros() - prox_aq_us) >= 0) {
    prox_aq_us += T_AQUISICAO_US;
    tarefaAquisicao();
  }
  if ((long)(micros() - prox_apr_us) >= 0) {
    prox_apr_us += T_APRESENTACAO_US;
    tarefaApresentacao();
  }
  if ((long)(micros() - prox_com_us) >= 0) {
    prox_com_us += T_COMUNICACAO_US;
    tarefaComunicacao();
  }
  verificarFimEnsaio();
}
