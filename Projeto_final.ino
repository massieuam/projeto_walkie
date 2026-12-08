#include <Wire.h>
#include "SSD1306Wire.h"
#include <WiFi.h>
#include <esp_now.h>
#include "esp_mac.h"  // required - exposes esp_mac_type_t values

SSD1306Wire display(0x3c, 5, 4);

// =====================================================
// LEITURA DA BATERIA (validada com multímetro)
// Divisor resistivo 1:1 (fator 2.0 sobre 3.3V -> 6.6V)
// =====================================================
#define POT_PIN 34
#define MULT (6.6 / 4095.0)

#define N_AMOSTRAS 20
long leituras[N_AMOSTRAS];
int indiceLeitura = 0;
long somaLeituras = 0;
bool bufferCheio = false;

// =====================================================
// MÉDIA MÓVEL DO RSSI (20 amostras)
// =====================================================
#define N_AMOSTRAS_RSSI 20
int leiturasRSSI[N_AMOSTRAS_RSSI];
int indiceRSSI = 0;
long somaRSSI = 0;
bool bufferRSSICheio = false;

int sinalMedio = -100; // valor suavizado, usado no display (barras + texto)

// =====================================================
// BOTÃO PTT (PUSH-TO-TALK) VIA INTERRUPÇÃO (ISR) - GPIO 21
// =====================================================
#define BOTAO_PIN 21
const unsigned long DEBOUNCE_DELAY = 50;

volatile bool pttPressionado = false;
volatile bool pttAlterado = false;
volatile unsigned long ultimoDebounceISR = 0;

// Rotina de Serviço de Interrupção (ISR) alocada na RAM (IRAM_ATTR)
void IRAM_ATTR isrBotaoPTT() {
  unsigned long tempoAtual = millis();
  if (tempoAtual - ultimoDebounceISR > DEBOUNCE_DELAY) {
    pttPressionado = (digitalRead(BOTAO_PIN) == LOW); // LOW = pressionado (INPUT_PULLUP)
    pttAlterado = true;
    ultimoDebounceISR = tempoAtual;
  }
}

// =====================================================
// STATUS DE CONEXÃO (100% AUTOMÁTICO VIA ESP-NOW)
// =====================================================
bool conectado = false;
unsigned long ultimoPacoteRecebido = 0;
const unsigned long TIMEOUT_CONEXAO = 10000; // 10s sem receber pacote = desconectado

float anguloSpinner = 0;
unsigned long ultimaAtualizacaoSpinner = 0;
const unsigned long INTERVALO_SPINNER = 60;

#define CENTRO_X_CONEXAO 18
#define CENTRO_Y_CONEXAO 14
#define RAIO_CONEXAO 12

// =====================================================
// VARIÁVEIS GERAIS
// =====================================================
float tensaoBateria = 0;
int sinal = -100;
bool microfone = false;

unsigned long ultimaAtualizacao = 0;
const unsigned long INTERVALO_ATUALIZACAO = 5000;

bool precisaRedesenhar = true;

// Controle de Ping-Pong Bidirecional e RTT Real
unsigned long tempoUltimoEnvio = 0;
int contadorPacotes = 0;
volatile bool pendenteEnviarPong = false;
int idPongPendente = 0;
unsigned long timestampPongPendente = 0;

// =====================================================
// VU-METER (SIMULADO - trocar por leitura real do I2S)
// =====================================================
int nivelVU = 0; // 0 a 100
unsigned long ultimaAtualizacaoVU = 0;
const unsigned long INTERVALO_VU = 80;

// =====================================================
// ESP-NOW (Struct com diferenciação PING / PONG / TELEMETRIA)
// =====================================================
uint8_t broadcastAddress[] = {0x7C, 0x9E, 0xBD, 0xF7, 0x17, 0xE0}; // MAC do colega

enum TipoPacote : uint8_t {
  TIPO_TELEMETRIA = 0,
  TIPO_PING       = 1,
  TIPO_PONG       = 2
};

typedef struct struct_message {
  uint8_t tipo;                  // TIPO_TELEMETRIA, TIPO_PING ou TIPO_PONG
  float bateria;
  bool microfone;
  bool estaFalando;              // true = Falando (TX), false = Ouvindo (RX)
  int idPacote;                  // ID sequencial do pacote
  unsigned long timestampOrigem; // Timestamp para cálculo do RTT real (ida e volta)
} struct_message;

struct_message dadosEnviar;
struct_message dadosRecebidos;

// Estado atual de transmissão do outro dispositivo (para anti-colisão e display)
bool outroEstaFalando = false;

// =====================================================
// ÍCONES BITMAP 16x16 PIXELS (EM FLASH VIA PROGMEM)
// =====================================================
const uint8_t bateria_16x16[] PROGMEM = {
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0xFE, 0x1F, 0xFE, 0x1F, 0xFE, 0x7F, 0xFE, 0x7F,
  0xFE, 0x7F, 0xFE, 0x7F, 0xFE, 0x1F, 0xFE, 0x1F,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00
};

const uint8_t microfone_16x16[] PROGMEM = {
  0xE0, 0x01, 0xF0, 0x03, 0xF0, 0x03, 0xF0, 0x03, 0xF0, 0x03, 0xF0, 0x03,
  0xF0, 0x03, 0xE0, 0x01, 0xE0, 0x01, 0xC0, 0x00, 0xC0, 0x00, 0xE0, 0x01,
  0xF0, 0x03, 0xF0, 0x03, 0xF8, 0x07, 0x00, 0x00
};

const uint8_t microfone_outline_16x16[] PROGMEM = {
  0xE0, 0x01, 0x10, 0x02, 0x10, 0x02, 0x10, 0x02, 0x10, 0x02, 0x10, 0x02,
  0x10, 0x02, 0x20, 0x01, 0x20, 0x01, 0xC0, 0x00, 0xC0, 0x00, 0x20, 0x01,
  0x10, 0x02, 0x10, 0x02, 0xF8, 0x07, 0x00, 0x00
};

// =====================================================
// FUNÇÃO: Lê ADC com média móvel circular O(1)
// =====================================================
float lerTensaoBateria() {
  int leituraADC = analogRead(POT_PIN);

  somaLeituras -= leituras[indiceLeitura];
  leituras[indiceLeitura] = leituraADC;
  somaLeituras += leituraADC;
  indiceLeitura = (indiceLeitura + 1) % N_AMOSTRAS;
  if (indiceLeitura == 0) bufferCheio = true;

  int amostrasValidas = bufferCheio ? N_AMOSTRAS : max(indiceLeitura, 1);
  float mediaADC = (float)somaLeituras / amostrasValidas;

  return mediaADC * MULT;
}

// =====================================================
// FUNÇÃO: Atualiza a média móvel circular do RSSI (20 amostras)
// =====================================================
void atualizarMediaRSSI(int novoValor) {
  somaRSSI -= leiturasRSSI[indiceRSSI];
  leiturasRSSI[indiceRSSI] = novoValor;
  somaRSSI += novoValor;
  indiceRSSI = (indiceRSSI + 1) % N_AMOSTRAS_RSSI;
  if (indiceRSSI == 0) bufferRSSICheio = true;

  int amostrasValidas = bufferRSSICheio ? N_AMOSTRAS_RSSI : max(indiceRSSI, 1);
  sinalMedio = somaRSSI / amostrasValidas;
}

// =====================================================
// ESP-NOW: Envia telemetria, PING ou resposta PONG
// =====================================================
void enviarPacote(TipoPacote tipo, int idCustom = -1, unsigned long tsCustom = 0) {
  if (tipo != TIPO_PONG) {
    contadorPacotes++;
  }

  dadosEnviar.tipo            = tipo;
  dadosEnviar.bateria         = tensaoBateria;
  dadosEnviar.microfone       = microfone;
  dadosEnviar.estaFalando     = microfone;
  dadosEnviar.idPacote        = (idCustom >= 0) ? idCustom : contadorPacotes;
  dadosEnviar.timestampOrigem = (tsCustom > 0) ? tsCustom : millis();

  tempoUltimoEnvio = millis();
  esp_now_send(broadcastAddress, (uint8_t *) &dadosEnviar, sizeof(dadosEnviar));
}

void enviarTelemetria() {
  enviarPacote(TIPO_TELEMETRIA);
}

void enviarPing() {
  enviarPacote(TIPO_PING);
  Serial.printf("[PING-PONG] PING #%d enviado...\n", dadosEnviar.idPacote);
}

// =====================================================
// ESP-NOW: Callback de ENVIO (Confirmação MAC ACK)
// =====================================================
void OnDataSent(const wifi_tx_info_t *tx_info, esp_now_send_status_t status) {
  if (status == ESP_NOW_SEND_SUCCESS) {
    unsigned long latenciaMAC = millis() - tempoUltimoEnvio;
    Serial.printf("[MAC-ACK] Pacote #%d confirmado pela camada MAC (%lu ms)\n", dadosEnviar.idPacote, latenciaMAC);
  } else {
    Serial.println("[MAC-ACK] Falha na entrega do pacote!");
  }
}

// =====================================================
// ESP-NOW: Callback de RECEBIMENTO (Telemetria + PING/PONG)
// =====================================================
void OnDataRecv(const esp_now_recv_info_t *recvInfo, const uint8_t *incomingData, int len) {
  if (len != sizeof(dadosRecebidos)) return;
  memcpy(&dadosRecebidos, incomingData, sizeof(dadosRecebidos));

  sinal = recvInfo->rx_ctrl->rssi;
  atualizarMediaRSSI(sinal);

  // Atualiza estado remoto (usado para bloqueio anti-colisão e display)
  outroEstaFalando = dadosRecebidos.estaFalando;

  // Conexão automática
  ultimoPacoteRecebido = millis();
  if (!conectado) {
    conectado = true;
    Serial.println("Status: CONECTADO (pacote recebido do colega)");
  }

  // Tratamento do Ping-Pong Bidirecional Real (RTT de aplicação)
  if (dadosRecebidos.tipo == TIPO_PING) {
    // Agenda resposta PONG no loop principal com o mesmo ID e timestamp original
    idPongPendente = dadosRecebidos.idPacote;
    timestampPongPendente = dadosRecebidos.timestampOrigem;
    pendenteEnviarPong = true;
  } else if (dadosRecebidos.tipo == TIPO_PONG) {
    unsigned long rttReal = millis() - dadosRecebidos.timestampOrigem;
    Serial.printf("[PING-PONG] PONG #%d recebido! RTT real (ida e volta): %lu ms\n",
                  dadosRecebidos.idPacote, rttReal);
  }

  Serial.printf("[ESPNOW] De: %02X:%02X:%02X:%02X:%02X:%02X | Tipo: %d | RSSI médio: %d dBm | Bat: %.2fV | Outro Falando: %s\n",
    recvInfo->src_addr[0], recvInfo->src_addr[1], recvInfo->src_addr[2],
    recvInfo->src_addr[3], recvInfo->src_addr[4], recvInfo->src_addr[5],
    dadosRecebidos.tipo, sinalMedio, dadosRecebidos.bateria,
    outroEstaFalando ? "SIM (FALANDO)" : "NÃO (OUVINDO)");

  precisaRedesenhar = true;
}

// =====================================================
// FUNÇÃO: Processa flag da ISR do PTT com bloqueio ANTI-COLISÃO TX/RX
// =====================================================
void gerenciarBotaoPTT() {
  if (!pttAlterado) return;

  // Leitura segura (atômica) das variáveis voláteis modificadas pela ISR
  noInterrupts();
  bool estadoAtualPTT = pttPressionado;
  pttAlterado = false;
  interrupts();

  if (estadoAtualPTT) {
    // Regra Half-Duplex (Anti-Colisão): só transmite se o canal estiver livre
    if (!outroEstaFalando) {
      if (!microfone) {
        microfone = true;
        precisaRedesenhar = true;
        Serial.println("Estado: FALANDO (TX)");
        enviarTelemetria();
      }
    } else {
      // Canal ocupado pelo outro dispositivo -> bloqueia transmissão local
      microfone = false;
      precisaRedesenhar = true;
      Serial.println("[ANTI-COLISAO] Canal ocupado pelo parceiro! TX bloqueada.");
    }
  } else {
    // Botão solto -> encerra transmissão e libera o canal
    if (microfone) {
      microfone = false;
      precisaRedesenhar = true;
      Serial.println("Estado: OUVINDO / STANDBY (RX)");
      enviarTelemetria();
    }
  }
}

// =====================================================
// FUNÇÃO: Timeout de conexão
// =====================================================
void verificarTimeoutConexao() {
  if (conectado && (millis() - ultimoPacoteRecebido > TIMEOUT_CONEXAO)) {
    conectado = false;
    outroEstaFalando = false; // Libera trava anti-colisão se o colega desconectar
    precisaRedesenhar = true;
    Serial.println("Status: CONEXAO PERDIDA (timeout)");
  }
}

// =====================================================
// FUNÇÃO: Spinner animado de busca
// =====================================================
void atualizarSpinner() {
  if (conectado) return;

  if (millis() - ultimaAtualizacaoSpinner < INTERVALO_SPINNER) return;
  ultimaAtualizacaoSpinner = millis();

  anguloSpinner += 25;
  if (anguloSpinner >= 360) anguloSpinner -= 360;

  precisaRedesenhar = true;
}

// =====================================================
// VU-METER SIMULADO
// =====================================================
void atualizarVUMeterSimulado() {
  if (millis() - ultimaAtualizacaoVU < INTERVALO_VU) return;
  ultimaAtualizacaoVU = millis();

  if (microfone) {
    int variacao = random(-25, 26);
    nivelVU += variacao;
    nivelVU = constrain(nivelVU, 10, 100);
  } else {
    nivelVU -= 8;
    if (nivelVU < 0) nivelVU = 0;
  }

  precisaRedesenhar = true;
}

// =====================================================
// ESP-NOW: Configuração inicial
// =====================================================
void configurarEspNow() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  if (esp_now_init() != ESP_OK) {
    Serial.println("Erro ao iniciar ESP-NOW");
    return;
  }

  esp_now_register_send_cb(OnDataSent);
  esp_now_register_recv_cb(OnDataRecv);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, broadcastAddress, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Falha ao adicionar peer");
  }
}

// =====================================================
// FUNÇÕES GRÁFICAS (DISPLAY OLED SSD1306)
// =====================================================
void desenharBarrasSinal(int x, int y) {
  int nivelBarras = 0;

  if (sinalMedio >= -50)      nivelBarras = 4;
  else if (sinalMedio >= -65) nivelBarras = 3;
  else if (sinalMedio >= -75) nivelBarras = 2;
  else if (sinalMedio >= -85) nivelBarras = 1;
  else                        nivelBarras = 0;

  const int larguraBarra = 3;
  const int espacoBarra  = 1;
  const int alturaMaxima = 16;

  for (int i = 0; i < 4; i++) {
    int alturaBarra = (i + 1) * 4;
    int xBarra = x + i * (larguraBarra + espacoBarra);
    int yBarra = y + (alturaMaxima - alturaBarra);

    if (i < nivelBarras) {
      display.fillRect(xBarra, yBarra, larguraBarra, alturaBarra);
    } else {
      display.drawRect(xBarra, yBarra, larguraBarra, alturaBarra);
    }
  }
}

void desenharIconeMicrofone(int x, int y) {
  if (microfone) {
    display.drawXbm(x, y, 16, 16, microfone_16x16);
  } else {
    display.drawXbm(x, y, 16, 16, microfone_outline_16x16);
  }
}

void desenharVUMeterSimulado(int x, int y, int largura, int altura) {
  display.drawRect(x, y, largura, altura);

  int larguraPreenchida = map(nivelVU, 0, 100, 0, largura - 2);
  if (larguraPreenchida > 0) {
    display.fillRect(x + 1, y + 1, larguraPreenchida, altura - 2);
  }
}

void desenharStatusConexao() {
  display.drawCircle(CENTRO_X_CONEXAO, CENTRO_Y_CONEXAO, RAIO_CONEXAO);

  if (conectado) {
    display.fillCircle(CENTRO_X_CONEXAO, CENTRO_Y_CONEXAO, 3);
    display.drawString(0, CENTRO_Y_CONEXAO + RAIO_CONEXAO + 2, "Conectado");
  } else {
    float rad = anguloSpinner * PI / 180.0;
    int xPonta = CENTRO_X_CONEXAO + (int)(RAIO_CONEXAO * cos(rad));
    int yPonta = CENTRO_Y_CONEXAO + (int)(RAIO_CONEXAO * sin(rad));

    display.drawLine(CENTRO_X_CONEXAO, CENTRO_Y_CONEXAO, xPonta, yPonta);
    display.drawString(0, CENTRO_Y_CONEXAO + RAIO_CONEXAO + 2, "Conectando");
  }
}

void atualizarDisplay() {
  display.clear();
  display.setFont(ArialMT_Plain_10);

  desenharStatusConexao();

  display.drawXbm(112, 0, 16, 16, bateria_16x16);
  display.drawString(80, 3, String(tensaoBateria, 2) + "V");

  desenharBarrasSinal(112, 20);
  display.drawString(74, 26, String(sinalMedio) + "dBm");

  desenharIconeMicrofone(112, 40);

  if (microfone) {
    display.drawString(70, 43, "FALANDO");
  } else if (outroEstaFalando) {
    display.drawString(70, 43, "OUVINDO");
  } else {
    display.drawString(82, 43, "OFF");
  }

  desenharVUMeterSimulado(2, 57, 104, 7);

  display.display();
}

// =====================================================
// MAC via eFuse
// =====================================================
String getDefaultMacAddress() {
  String mac = "";
  unsigned char mac_base[6] = {0};

  if (esp_efuse_mac_get_default(mac_base) == ESP_OK) {
    char buffer[18];
    sprintf(buffer, "%02X:%02X:%02X:%02X:%02X:%02X",
            mac_base[0], mac_base[1], mac_base[2], mac_base[3], mac_base[4], mac_base[5]);
    mac = buffer;
  }

  return mac;
}

void printMAC() {
  Serial.print("MAC (eFuse, default): ");
  Serial.println(getDefaultMacAddress());
}

// =====================================================
// SETUP
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(1000);

  printMAC();

  pinMode(POT_PIN, INPUT);
  pinMode(BOTAO_PIN, INPUT_PULLUP);

  // Configura interrupção de hardware na GPIO 21 para o botão PTT
  attachInterrupt(digitalPinToInterrupt(BOTAO_PIN), isrBotaoPTT, CHANGE);

  randomSeed(analogRead(POT_PIN));

  for (int i = 0; i < N_AMOSTRAS; i++) {
    leituras[i] = analogRead(POT_PIN);
    somaLeituras += leituras[i];
    delay(5);
  }
  bufferCheio = true;

  for (int i = 0; i < N_AMOSTRAS_RSSI; i++) {
    leiturasRSSI[i] = -100;
    somaRSSI += -100;
  }

  configurarEspNow();

  display.init();
  display.clear();
  display.setFont(ArialMT_Plain_10);
  display.drawString(10, 8,  "Bem vindo");
  display.drawString(10, 26, "MAC Wi-Fi:");
  display.drawString(10, 42, getDefaultMacAddress());
  display.display();
  delay(3000);

  tensaoBateria = lerTensaoBateria();
  atualizarDisplay();
}

// =====================================================
// LOOP
// =====================================================
void loop() {
  while (Serial.available()) {
    Serial.read();
    printMAC();
  }

  // Responde PONG imediatamente caso tenha recebido um PING
  if (pendenteEnviarPong) {
    pendenteEnviarPong = false;
    enviarPacote(TIPO_PONG, idPongPendente, timestampPongPendente);
  }

  gerenciarBotaoPTT();
  verificarTimeoutConexao();
  atualizarSpinner();
  atualizarVUMeterSimulado();

  // Envio periódico de PING + telemetria (a cada 5 segundos)
  if (millis() - ultimaAtualizacao >= INTERVALO_ATUALIZACAO) {
    ultimaAtualizacao = millis();
    tensaoBateria = lerTensaoBateria();
    precisaRedesenhar = true;

    enviarPing();

    Serial.printf("ON: %lu ms | ADC bruto: %d bits | BAT: %4.2f V | RSSI bruto: %d dBm | RSSI médio: %d dBm\n",
                  millis(), analogRead(POT_PIN), tensaoBateria, sinal, sinalMedio);
  }

  if (precisaRedesenhar) {
    atualizarDisplay();
    precisaRedesenhar = false;
  }
}
