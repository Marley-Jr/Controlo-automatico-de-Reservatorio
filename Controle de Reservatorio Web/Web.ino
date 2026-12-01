/*
  CONTROLO AUTOMATICO DE RESERVATORIO - VERSAO REAL + INTERFACE WEB (ACCESS POINT)
  ESP32 + HC-SR04 + rele + bomba

  Interface web:
    1. O ESP32 cria a sua propria rede Wi-Fi (AP_SSID / AP_PASS).
    2. Ligue o telemovel/PC a essa rede.
    3. Abra no browser o endereco mostrado no Serial Monitor (normalmente
       http://192.168.4.1).

  Bibliotecas: nenhuma extra! WiFi.h e WebServer.h ja vem com o pacote ESP32.

  Funcionamento do controlo:
    - Nivel <= LIM_LIGA (30 %)    => liga a bomba (tanque -> reservatorio)
    - Nivel >= LIM_DESLIGA (90 %) => desliga a bomba
    - Entre os dois limites mantem o estado (histerese)
    - Protecao: bomba ligada mais de TEMPO_MAX_BOMBA_MS => desliga e bloqueia
      ate ao rearme (nao ha sensor na origem).

  Teclado (Serial 115200) - continua a funcionar:
    m = automatico/manual   1 / 0 = liga / desliga (manual)
    e = emergencia   r = rearme   s = resumo   o = operacao lenta
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

// ===================== CONFIGURACAO =====================
#define SENSOR_SIMULADO 0
#define RELE_ATIVO_ALTO 1           // 1 = rele liga com HIGH | 0 = liga com LOW
#define USAR_EVENTOS_PROGRAMADOS 0
#define ORIGEM_POR_PINO 0           // REAL: sem interruptor de origem

#define PIN_TRIG   26
#define PIN_ECHO   27
#define PIN_RELE   25
#define PIN_ORIGEM 32
#define ORIGEM_COM_AGUA LOW

// ---- Wi-Fi (modo Access Point) ----
const char* AP_SSID = "Reservatorio-ESP32";
const char* AP_PASS = "reservatorio123";   // minimo 8 caracteres - ALTERAR

const unsigned long T_AQUISICAO_US    = 200000UL;
const unsigned long T_APRESENTACAO_US = 1000000UL;
const unsigned long T_COMUNICACAO_US  = 2000000UL;
const unsigned long DURACAO_OP_LENTA_MS = 2000;
const unsigned long FIM_ENSAIO_MS       = 15000;

// ---- CALIBRACAO (medir com regua no reservatorio real!) ----
const float D_VAZIO_CM = 20.0;    // 0 %
const float D_CHEIO_CM = 4.0;     // 100 %
const float LIM_LIGA    = 30.0;
const float LIM_DESLIGA = 90.0;

// ---- PROTECAO DE BOMBAGEM ----
const unsigned long TEMPO_MAX_BOMBA_MS = 120000UL;  // 2 min (ajustar)

// Filtragem do HC-SR04
const int   N_AMOSTRAS_MEDIANA = 3;
const float DIST_MIN_VALIDA_CM = 2.0;
const float DIST_MAX_VALIDA_CM = 400.0;
const int   N_LEITURAS_INVALIDAS_MAX = 5;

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
bool  aguaOrigem = true;

unsigned long t_inicio_bomba_ms = 0;
bool falhaBomba = false;

// Comando vindo da web (executado no loop principal, nao na task do servidor)
volatile char cmdWeb = 0;

unsigned long t0_us = 0;

unsigned long t_leitura_us = 0;
unsigned long ult_atraso_max_us = 0;
bool cruzouMax = false;
unsigned long t_cruz_max_us = 0;

volatile bool origemMudou = false;
volatile unsigned long t_origem_us = 0;
bool faltaOrigemPendente = false;
unsigned long t_falta_origem_us = 0;
unsigned long ult_atraso_origem_us = 0;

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

// ===================== REGISTO DE EVENTOS E HISTORICO (para a web) =====================
const int LOG_N = 20;
char evLog[LOG_N][90];
int  evLogHead = 0, evLogCount = 0;

void logEvento(const char* msg) {
  snprintf(evLog[evLogHead], sizeof(evLog[0]), "[%lu s] %s", agoraMs() / 1000UL, msg);
  evLogHead = (evLogHead + 1) % LOG_N;
  if (evLogCount < LOG_N) evLogCount++;
}

// Aviso: escreve na Serial e no registo da web
void aviso(const char* msg) {
  Serial.println(msg);
  logEvento(msg);
}

const int HIST_N = 300;            // 300 amostras x 2 s = 10 min
float hist[HIST_N];
int   histHead = 0, histCount = 0;

void guardarHistorico(float v) {
  hist[histHead] = v;
  histHead = (histHead + 1) % HIST_N;
  if (histCount < HIST_N) histCount++;
}

// ===================== ATUADOR =====================
void atuarRele(bool ligar, const char* motivo) {
  digitalWrite(PIN_RELE, (ligar == RELE_ATIVO_ALTO) ? HIGH : LOW);
  if (ligar != bombaLigada) {
    Serial.printf("[%6lu ms] >>> BOMBA %s (%s) nivel=%.1f %%\n",
                  agoraMs(), ligar ? "LIGADA" : "DESLIGADA", motivo, nivel);
    char m[90];
    snprintf(m, sizeof(m), "Bomba %s (%s) nivel=%.0f%%",
             ligar ? "LIGADA" : "DESLIGADA", motivo, nivel);
    logEvento(m);
  }
  if (ligar && !bombaLigada) t_inicio_bomba_ms = agoraMs();
  bombaLigada = ligar;
}

// ===================== AQUISICAO (HC-SR04 REAL) =====================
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
      aviso("FALHA: tempo maximo de bombagem excedido (tanque vazio?). Use rearme.");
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
  guardarHistorico(nivel);   // amostra para o grafico da web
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
    logEvento("EMERGENCIA acionada");
    decidirEAtuar();
  } else if (tipo == EV_REARME) {
    emergencia = false;
    falhaBomba = false;
    logEvento("Rearme (emergencia e falha limpas)");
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

// ===================== COMANDOS (TECLADO E WEB) =====================
void pedirArranqueManual() {
  if (modoAuto)              aviso("MANUAL: mude primeiro para modo manual.");
  else if (emergencia)       aviso("ARRANQUE BLOQUEADO: emergencia ativa.");
  else if (falhaBomba)       aviso("ARRANQUE BLOQUEADO: falha de bombagem (faca rearme).");
  else if (!leituraValida)   aviso("ARRANQUE BLOQUEADO: leitura invalida.");
  else if (!aguaOrigem)      aviso("ARRANQUE BLOQUEADO: sem agua na origem.");
  else if (nivel >= LIM_DESLIGA) aviso("ARRANQUE BLOQUEADO: nivel maximo.");
  else atuarRele(true, "comando manual");
}

void imprimirResumo();

// Executa um comando de uma letra (usado pelo teclado Serial e pela web)
void executarComando(char c) {
  if (c == 'e') { Serial.println("COMANDO: emergencia"); aplicarEvento(EV_EMERGENCIA); }
  else if (c == 'r') { Serial.println("COMANDO: rearme"); aplicarEvento(EV_REARME); }
  else if (c == 'o') { Serial.println("COMANDO: operacao lenta"); operacaoLenta(); }
  else if (c == 's') imprimirResumo();
  else if (c == 'm') {
    modoAuto = !modoAuto;
    Serial.printf("COMANDO: modo %s\n", modoAuto ? "AUTOMATICO" : "MANUAL");
    logEvento(modoAuto ? "Modo AUTOMATICO" : "Modo MANUAL");
  }
  else if (c == '1') pedirArranqueManual();
  else if (c == '0') {
    if (!modoAuto) atuarRele(false, "comando manual");
    else aviso("MANUAL: mude primeiro para modo manual.");
  }
}

void tratarTeclado() {
  while (Serial.available()) executarComando(Serial.read());
}

void tratarComandoWeb() {
  char c = cmdWeb;
  if (c) {
    cmdWeb = 0;
    executarComando(c);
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

// ===================== PAGINA WEB =====================
// Sem CDN: o Access Point nao tem internet, por isso tudo esta dentro da pagina.
const char PAGINA[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="pt">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Reservatório</title>
<style>
:root{--bg:#f4f6f8;--card:#fff;--tx:#1b2430;--mut:#6b7684;--az:#2f80ed;--ok:#27ae60;--er:#eb5757;--wa:#f2994a;--bd:#dde3ea}
@media(prefers-color-scheme:dark){:root{--bg:#10151b;--card:#1a222b;--tx:#e8edf2;--mut:#93a0ae;--bd:#2a3541}}
*{box-sizing:border-box}
body{margin:0;font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;background:var(--bg);color:var(--tx)}
header{padding:14px 18px;display:flex;justify-content:space-between;align-items:center}
h1{font-size:18px;margin:0}
#ligacao{font-size:12px;padding:3px 10px;border-radius:12px;background:var(--ok);color:#fff}
#ligacao.off{background:var(--er)}
.alerta{margin:0 18px 14px;padding:12px 14px;border-radius:10px;background:var(--er);color:#fff;font-weight:600}
main{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:14px;padding:0 18px 18px}
.card{background:var(--card);border:1px solid var(--bd);border-radius:12px;padding:16px}
.card h2{font-size:12px;color:var(--mut);margin:0 0 12px;font-weight:600;text-transform:uppercase;letter-spacing:.05em}
.full{grid-column:1/-1}
.nivelbox{display:flex;gap:22px;align-items:flex-end}
.tank{position:relative;width:110px;height:220px;border:3px solid var(--mut);border-top:none;border-radius:0 0 14px 14px;margin-right:90px;flex:none}
.agua{position:absolute;left:0;right:0;bottom:0;height:0;background:var(--az);opacity:.85;border-radius:0 0 10px 10px;transition:height .8s}
.marca{position:absolute;left:-6px;right:-6px;border-top:2px dashed var(--mut)}
.marca span{position:absolute;left:calc(100% + 6px);top:-9px;font-size:11px;white-space:nowrap;color:var(--mut)}
.big{font-size:40px;font-weight:700;line-height:1}
.mut{color:var(--mut);font-size:13px}
.linha{display:flex;justify-content:space-between;align-items:center;padding:8px 0;border-bottom:1px solid var(--bd)}
.linha:last-child{border-bottom:none}
.pill{font-size:13px;font-weight:600;padding:3px 12px;border-radius:12px;background:var(--bd);color:var(--tx)}
.pill.ok{background:var(--ok);color:#fff}
.pill.er{background:var(--er);color:#fff}
.pill.wa{background:var(--wa);color:#fff}
.pill.az{background:var(--az);color:#fff}
.btns{display:grid;grid-template-columns:1fr 1fr;gap:10px}
button{font:inherit;font-weight:600;padding:12px;border-radius:10px;border:1px solid var(--bd);background:var(--card);color:var(--tx);cursor:pointer}
button:active{transform:scale(.97)}
button.perigo{background:var(--er);border-color:var(--er);color:#fff}
button.prim{background:var(--az);border-color:var(--az);color:#fff}
canvas{width:100%;height:200px;display:block}
ul{list-style:none;margin:0;padding:0;max-height:220px;overflow:auto;font-size:13px}
li{padding:6px 0;border-bottom:1px solid var(--bd)}
li:last-child{border-bottom:none}
</style>
</head>
<body>
<header><h1>💧 Controlo de Reservatório</h1><span id="ligacao" class="off">A ligar…</span></header>
<div id="alerta" class="alerta" style="display:none"></div>
<main>
  <section class="card">
    <h2>Nível do reservatório</h2>
    <div class="nivelbox">
      <div class="tank">
        <div class="agua" id="agua"></div>
        <div class="marca" style="bottom:30%"><span>30 % liga</span></div>
        <div class="marca" style="bottom:90%"><span>90 % desliga</span></div>
      </div>
      <div>
        <div class="big" id="pct">--</div>
        <div class="mut">distância ao sensor</div>
        <div id="dist">--</div>
      </div>
    </div>
  </section>

  <section class="card">
    <h2>Estado</h2>
    <div class="linha"><span>Bomba</span><span class="pill" id="pBomba">--</span></div>
    <div class="linha"><span>Modo</span><span class="pill" id="pModo">--</span></div>
    <div class="linha"><span>Sensor</span><span class="pill" id="pSensor">--</span></div>
    <div class="linha"><span>Falha de bombagem</span><span class="pill" id="pFalha">--</span></div>
    <div class="linha"><span>Emergência</span><span class="pill" id="pEmerg">--</span></div>
    <div class="linha"><span>Tempo de bombagem</span><span id="tBomba">--</span></div>
  </section>

  <section class="card">
    <h2>Comandos</h2>
    <div class="btns">
      <button class="prim" onclick="cmd('modo')">Alternar modo<br><small id="modoSeg"></small></button>
      <button onclick="cmd('rearme')">Rearme</button>
      <button onclick="cmd('ligar')">Ligar bomba (manual)</button>
      <button onclick="cmd('desligar')">Desligar bomba (manual)</button>
      <button class="perigo" style="grid-column:1/-1" onclick="emerg()">⚠ EMERGÊNCIA</button>
    </div>
    <p class="mut">Ligar/desligar só funcionam em modo manual.</p>
  </section>

  <section class="card full">
    <h2>Nível ao longo do tempo (últimos 10 min)</h2>
    <canvas id="graf"></canvas>
  </section>

  <section class="card full">
    <h2>Registo de eventos</h2>
    <ul id="eventos"><li class="mut">Sem eventos.</li></ul>
  </section>
</main>

<script>
const $=id=>document.getElementById(id);
function pill(id,txt,cls){const e=$(id);e.textContent=txt;e.className='pill '+(cls||'');}
function fmt(s){s=Math.round(s);return Math.floor(s/60)+' min '+(s%60)+' s';}

async function dados(){
  try{
    const r=await fetch('/dados',{cache:'no-store'});
    const d=await r.json();
    $('ligacao').textContent='Ligado';$('ligacao').className='';
    $('pct').textContent=d.nivel.toFixed(1)+' %';
    $('agua').style.height=d.nivel+'%';
    $('dist').textContent=d.dist.toFixed(1)+' cm';
    pill('pBomba',d.bomba?'LIGADA':'DESLIGADA',d.bomba?'az':'');
    pill('pModo',d.auto?'AUTOMÁTICO':'MANUAL',d.auto?'ok':'wa');
    pill('pSensor',d.valida?'OK':'SEM LEITURA',d.valida?'ok':'er');
    pill('pFalha',d.falha?'FALHA':'Normal',d.falha?'er':'ok');
    pill('pEmerg',d.emerg?'ATIVA':'Normal',d.emerg?'er':'ok');
    $('tBomba').textContent=d.bomba?fmt(d.tbomba)+' (máx. '+fmt(d.tmax)+')':'—';
    $('modoSeg').textContent=d.auto?'(passar a manual)':'(passar a automático)';
    let a='';
    if(d.emerg)a='EMERGÊNCIA ATIVA — bomba bloqueada.';
    else if(d.falha)a='FALHA DE BOMBAGEM — tempo máximo excedido (tanque vazio?). Faça rearme.';
    else if(!d.valida)a='Sensor sem leitura válida — bomba parada por segurança.';
    $('alerta').style.display=a?'block':'none';$('alerta').textContent=a;
  }catch(e){
    $('ligacao').textContent='Sem ligação';$('ligacao').className='off';
  }
}

async function historico(){
  try{
    const r=await fetch('/historico',{cache:'no-store'});
    grafico(await r.json());
  }catch(e){}
}

function grafico(v){
  const c=$('graf'),dpr=window.devicePixelRatio||1,w=c.clientWidth,h=c.clientHeight;
  c.width=w*dpr;c.height=h*dpr;
  const x=c.getContext('2d');x.scale(dpr,dpr);
  const cs=getComputedStyle(document.body);
  const mut=cs.getPropertyValue('--mut').trim(),az=cs.getPropertyValue('--az').trim(),bd=cs.getPropertyValue('--bd').trim();
  const L=34,B=18,T=6,R=6,pw=w-L-R,ph=h-B-T;
  const Y=p=>T+ph*(1-p/100);
  x.font='11px system-ui';x.fillStyle=mut;x.textAlign='right';
  [0,30,90,100].forEach(p=>{
    x.strokeStyle=(p==30||p==90)?mut:bd;
    x.setLineDash((p==30||p==90)?[5,4]:[]);
    x.beginPath();x.moveTo(L,Y(p));x.lineTo(w-R,Y(p));x.stroke();
    x.fillText(p+'%',L-4,Y(p)+4);
  });
  x.setLineDash([]);
  if(v.length<2){x.textAlign='center';x.fillText('A recolher dados…',w/2,h/2);return;}
  const N=300;
  x.strokeStyle=az;x.lineWidth=2;x.beginPath();
  v.forEach((p,i)=>{
    const px=L+pw*(N-v.length+i)/(N-1);
    i?x.lineTo(px,Y(p)):x.moveTo(px,Y(p));
  });
  x.stroke();
  x.textAlign='left';x.fillStyle=mut;x.fillText('há 10 min',L,h-4);
  x.textAlign='right';x.fillText('agora',w-R,h-4);
}

async function eventos(){
  try{
    const r=await fetch('/eventos',{cache:'no-store'});
    const l=await r.json();
    $('eventos').innerHTML=l.length?l.map(t=>'<li>'+t+'</li>').join(''):'<li class="mut">Sem eventos.</li>';
  }catch(e){}
}

function cmd(a){fetch('/cmd?a='+a).then(()=>setTimeout(()=>{dados();eventos();},300));}
function emerg(){if(confirm('Acionar EMERGÊNCIA e parar a bomba?'))cmd('emergencia');}

dados();historico();eventos();
setInterval(dados,1000);
setInterval(()=>{historico();eventos();},2000);
</script>
</body>
</html>
)rawliteral";

// ===================== SERVIDOR WEB (ACCESS POINT) =====================
// WebServer.h (incluido no core): sincrono, atendido no loop() via handleClient().
WebServer server(80);

void setupWeb() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  delay(200);

  // Pagina
  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", PAGINA);
  });

  // Estado atual
  server.on("/dados", HTTP_GET, []() {
    char buf[300];
    unsigned long tb = bombaLigada ? (agoraMs() - t_inicio_bomba_ms) / 1000UL : 0;
    snprintf(buf, sizeof(buf),
      "{\"nivel\":%.1f,\"dist\":%.1f,\"bomba\":%d,\"auto\":%d,\"valida\":%d,"
      "\"falha\":%d,\"emerg\":%d,\"tbomba\":%lu,\"tmax\":%lu}",
      nivel, distancia, bombaLigada ? 1 : 0, modoAuto ? 1 : 0, leituraValida ? 1 : 0,
      falhaBomba ? 1 : 0, emergencia ? 1 : 0, tb, TEMPO_MAX_BOMBA_MS / 1000UL);
    server.send(200, "application/json", buf);
  });

  // Historico do nivel (mais antigo -> mais recente)
  server.on("/historico", HTTP_GET, []() {
    String s = "[";
    int start = (histCount < HIST_N) ? 0 : histHead;
    for (int i = 0; i < histCount; i++) {
      if (i) s += ",";
      s += String(hist[(start + i) % HIST_N], 1);
    }
    s += "]";
    server.send(200, "application/json", s);
  });

  // Registo de eventos (mais recente primeiro)
  server.on("/eventos", HTTP_GET, []() {
    String s = "[";
    for (int i = 0; i < evLogCount; i++) {
      int idx = (evLogHead - 1 - i + LOG_N) % LOG_N;
      if (i) s += ",";
      s += "\"";
      s += evLog[idx];
      s += "\"";
    }
    s += "]";
    server.send(200, "application/json", s);
  });

  // Comandos: o handler so guarda o pedido; o loop principal executa
  server.on("/cmd", HTTP_GET, []() {
    if (!server.hasArg("a")) { server.send(400, "text/plain", "falta parametro a"); return; }
    String a = server.arg("a");
    char c = 0;
    if      (a == "modo")       c = 'm';
    else if (a == "ligar")      c = '1';
    else if (a == "desligar")   c = '0';
    else if (a == "emergencia") c = 'e';
    else if (a == "rearme")     c = 'r';
    if (!c) { server.send(400, "text/plain", "comando invalido"); return; }
    cmdWeb = c;
    server.send(200, "text/plain", "ok");
  });

  server.onNotFound([]() { server.send(404, "text/plain", "nao encontrado"); });

  server.begin();

  Serial.println();
  Serial.printf("Wi-Fi (Access Point): %s | palavra-passe: %s\n", AP_SSID, AP_PASS);
  Serial.print("Abra no browser: http://");
  Serial.println(WiFi.softAPIP());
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
  aguaOrigem = true;
#endif

  setupWeb();   // arranca o Access Point e o servidor (antes de iniciar os temporizadores)

  delay(300);
  t0_us = micros();
  prox_aq_us  = t0_us + T_AQUISICAO_US;
  prox_apr_us = t0_us + T_APRESENTACAO_US;
  prox_com_us = t0_us + T_COMUNICACAO_US;

  logEvento("Sistema iniciado");

  Serial.println();
  Serial.println("CONTROLO DE RESERVATORIO - REAL + WEB (ESP32 + HC-SR04 + rele + bomba)");
  Serial.printf("Liga com nivel <= %.0f %% | desliga com nivel >= %.0f %% | tempo max bomba: %lu s\n",
                LIM_LIGA, LIM_DESLIGA, TEMPO_MAX_BOMBA_MS / 1000UL);
  Serial.println("Teclado: m=modo 1/0=bomba e/r=emerg/rearme o=op.lenta s=resumo");
}

// ===================== CICLO PRINCIPAL (NAO BLOQUEANTE) =====================
void loop() {
  server.handleClient();   // atende a pagina web
  verificarEventos();
  verificarOrigem();
  tratarTeclado();
  tratarComandoWeb();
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
