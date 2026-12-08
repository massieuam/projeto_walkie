#include <Wire.h>
#include "SSD1306Wire.h"
#include <WiFi.h>
#include <esp_now.h>
#include "esp_mac.h"  // necessário para ESP_MAC_WIFI_STA

// Display OLED SSD1306 (128x64) no I2C: endereço 0x3C, SDA = GPIO 5, SCL = GPIO 4.
// Clock do I2C declarado explicitamente em 400 kHz (Fast Mode).
SSD1306Wire display(0x3c, 5, 4, GEOMETRY_128_64, I2C_ONE, 400000);

// =====================================================
// LEITURA DA BATERIA
// Divisor resistivo montado no protoboard:
//   R1 = 33k (entre o + da bateria e o pino) e R2 = 10k (entre o pino e o GND)
//   Vpino = Vbat * R2 / (R1 + R2)  ->  Vbat = Vpino * (R1 + R2) / R2 = Vpino * 4.3
// Conversão: Vpino = leituraADC * 3.3 / 4095
// Obs.: a versão anterior usava fator 2.0 (6.6/4095), que não correspondia a este circuito.
// Recalibração (se necessário): MULT_novo = MULT_atual * (V_multimetro / V_display)
// =====================================================
#define POT_PIN 34
#define R1_DIVISOR 33000.0
#define R2_DIVISOR 10000.0
#define FATOR_DIVISOR ((R1_DIVISOR + R2_DIVISOR) / R2_DIVISOR)  // 4.3
#define MULT (3.3 * FATOR_DIVISOR / 4095.0)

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

int sinalMedio = -100; // valor suavizado, usado no display

// =====================================================
// BOTÃO PTT: ISR só sinaliza; debounce é feito no loop()
// =====================================================
#define BOTAO_PIN 21
const unsigned long DEBOUNCE_DELAY = 50;

volatile bool pttAlterado = false;          // marcado pela ISR a cada borda
volatile unsigned long ultimaBordaISR = 0;  // instante da última borda (ms)

bool estadoPTT = false;          // estado confirmado: true = pressionado
bool emDebounce = false;         // true enquanto o botão não estabilizou
unsigned long ultimaBordaLoop = 0;

// ISR alocada na RAM (IRAM_ATTR). Só marca a borda, sem lógica pesada.
void IRAM_ATTR isrBotaoPTT() {
  ultimaBordaISR = millis();
  pttAlterado = true;
}

// =====================================================
// STATUS DE CONEXÃO (AUTOMÁTICO VIA ESP-NOW)
// =====================================================
volatile bool conectado = false;
volatile unsigned long ultimoPacoteRecebido = 0;
const unsigned long TIMEOUT_CONEXAO = 10000; // 10s sem pacote = desconectado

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
volatile int sinal = -100;
volatile bool microfone = false;   // true = este dispositivo está falando (TX)

unsigned long ultimaAtualizacao = 0;
const unsigned long INTERVALO_ATUALIZACAO = 5000;

volatile bool precisaRedesenhar = true;

// PING-PONG e RTT de aplicação
unsigned long tempoUltimoEnvio = 0;
int contadorPacotes = 0;
volatile bool pendenteEnviarPong = false;
volatile int idPongPendente = 0;
volatile unsigned long timestampPongPendente = 0;

// Flags sinalizadas pelo callback e tratadas no loop()
volatile bool pendenteVerificarColisao = false;

// MAC local (eFuse Wi-Fi STA) usado no desempate
uint8_t meuMAC[6];

// =====================================================
// VU-METER (SIMULADO - trocar por leitura real do I2S)
// =====================================================
int nivelVU = 0; // 0 a 100
unsigned long ultimaAtualizacaoVU = 0;
const unsigned long INTERVALO_VU = 80;

// =====================================================
// ESP-NOW (struct com PING / PONG / TELEMETRIA)
// IMPORTANTE: cada placa deve ter, em macColega, o MAC da OUTRA placa,
// e as duas devem usar exatamente a mesma struct_message.
// =====================================================
uint8_t macColega[] = {0x7C, 0x9E, 0xBD, 0xF7, 0x17, 0xE0}; // MAC do colega (unicast)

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
  unsigned long timestampOrigem; // Timestamp para cálculo do RTT
} struct_message;

struct_message dadosEnviar;
struct_message dadosRecebidos;

// Estado de transmissão do outro dispositivo (anti-colisão e display)
volatile bool outroEstaFalando = false;

// =====================================================
// ÍCONES BITMAP 16x16 (PROGMEM)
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
// FUNÇÃO: Lê ADC com média móvel circular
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
// FUNÇÃO: Média móvel circular do RSSI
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
// ESP-NOW: Envia telemetria, PING ou PONG
// Chamada apenas a partir do loop()
// =====================================================
// Obs.: parâmetro 'tipo' é uint8_t (e sem valores padrão) de propósito: a Arduino IDE gera
// protótipos automáticos no topo do arquivo, antes da definição do enum, e isso quebraria a compilação.
void enviarPacote(uint8_t tipo, int idCustom, unsigned long tsCustom) {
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
  esp_err_t resultado = esp_now_send(macColega, (uint8_t *) &dadosEnviar, sizeof(dadosEnviar));
  if (resultado != ESP_OK) {
    Serial.printf("[ERRO] esp_now_send falhou: %s\n", esp_err_to_name(resultado));
  }
}

void enviarTelemetria() {
  enviarPacote(TIPO_TELEMETRIA, -1, 0);
}

void enviarPing() {
  enviarPacote(TIPO_PING, -1, 0);
  Serial.printf("[PING-PONG] PING #%d enviado...\n", dadosEnviar.idPacote);
}

// =====================================================
// ESP-NOW: Callback de ENVIO (confirmação MAC)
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
// ESP-NOW: Callback de RECEBIMENTO
// Executa na task do Wi-Fi (não é uma interrupção de hardware).
// Não envia pacotes nem altera o estado do PTT: só marca flags.
// =====================================================
void OnDataRecv(const esp_now_recv_info_t *recvInfo, const uint8_t *incomingData, int len) {
  if (len != sizeof(dadosRecebidos)) {
    Serial.printf("[ERRO] Tamanho invalido: recebi %d bytes, esperava %d (struct diferente da outra placa?)\n",
                  len, (int)sizeof(dadosRecebidos));
    return;
  }
  memcpy(&dadosRecebidos, incomingData, sizeof(dadosRecebidos));

  sinal = recvInfo->rx_ctrl->rssi;
  atualizarMediaRSSI(sinal);

  outroEstaFalando = dadosRecebidos.estaFalando;
  ultimoPacoteRecebido = millis();
  conectado = true;

  // Pede ao loop() para verificar colisão (desempate)
  pendenteVerificarColisao = true;

  // PING-PONG: agenda resposta PONG com mesmo ID e timestamp original
  if (dadosRecebidos.tipo == TIPO_PING) {
    idPongPendente = dadosRecebidos.idPacote;
    timestampPongPendente = dadosRecebidos.timestampOrigem;
    pendenteEnviarPong = true;
  } else if (dadosRecebidos.tipo == TIPO_PONG) {
    unsigned long rttReal = millis() - dadosRecebidos.timestampOrigem;
    Serial.printf("[PING-PONG] PONG #%d recebido! RTT de aplicacao (ida e volta): %lu ms\n",
                  dadosRecebidos.idPacote, rttReal);
  }

  Serial.printf("[ESPNOW] De: %02X:%02X:%02X:%02X:%02X:%02X | Tipo: %d | RSSI medio: %d dBm | Bat: %.2fV | Outro falando: %s\n",
    recvInfo->src_addr[0], recvInfo->src_addr[1], recvInfo->src_addr[2],
    recvInfo->src_addr[3], recvInfo->src_addr[4], recvInfo->src_addr[5],
    dadosRecebidos.tipo, sinalMedio, dadosRecebidos.bateria,
    outroEstaFalando ? "SIM (FALANDO)" : "NAO (OUVINDO)");

  precisaRedesenhar = true;
}

// =====================================================
// PTT: debounce no loop() com millis(); ISR apenas marca a borda
// =====================================================
void gerenciarBotaoPTT() {
  // Captura as bordas registradas pela ISR
  if (pttAlterado) {
    noInterrupts();
    pttAlterado = false;
    unsigned long marca = ultimaBordaISR;
    interrupts();

    ultimaBordaLoop = marca;   // reinicia a janela de debounce a cada borda
    emDebounce = true;
  }

  if (!emDebounce) return;
  if (millis() - ultimaBordaLoop < DEBOUNCE_DELAY) return; // ainda oscilando

  // Botão estável por 50 ms: lê o nível atual
  emDebounce = false;
  bool pressionadoAgora = (digitalRead(BOTAO_PIN) == LOW); // INPUT_PULLUP: LOW = pressionado

  if (pressionadoAgora == estadoPTT) return; // nada mudou de fato
  estadoPTT = pressionadoAgora;

  if (estadoPTT) {
    // Botão pressionado: só transmite se o canal estiver livre
    if (!outroEstaFalando) {
      if (!microfone) {
        microfone = true;
        precisaRedesenhar = true;
        Serial.println("Estado: FALANDO (TX)");
        enviarTelemetria();
      }
    } else {
      Serial.println("[ANTI-COLISAO] Canal ocupado pelo parceiro! TX bloqueada.");
    }
  } else {
    // Botão solto: encerra transmissão e libera o canal
    if (microfone) {
      microfone = false;
      precisaRedesenhar = true;
      Serial.println("Estado: OUVINDO / STANDBY (RX)");
      enviarTelemetria();
    }
  }
}

// =====================================================
// Desempate de colisão (executado no loop(), não no callback)
// Se os dois estão falando, o dispositivo com MAC maior cede.
// =====================================================
void tratarColisao() {
  if (!pendenteVerificarColisao) return;
  pendenteVerificarColisao = false;

  if (outroEstaFalando && microfone) {
    bool euCedo = memcmp(meuMAC, macColega, 6) > 0;
    if (euCedo) {
      microfone = false;
      precisaRedesenhar = true;
      Serial.println("[ANTI-COLISAO] Colisao detectada: cedi o canal.");
      enviarTelemetria(); // avisa o colega que o canal foi liberado
    }
  }
}

// =====================================================
// Timeout de conexão
// =====================================================
void verificarTimeoutConexao() {
  if (conectado && (millis() - ultimoPacoteRecebido > TIMEOUT_CONEXAO)) {
    conectado = false;
    outroEstaFalando = false; // libera a trava se o colega sumir
    precisaRedesenhar = true;
    Serial.println("Status: CONEXAO PERDIDA (timeout)");
  }
}

// =====================================================
// Spinner animado de busca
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
// Só pede redesenho quando o nível realmente muda (reduz flicker)
// =====================================================
void atualizarVUMeterSimulado() {
  if (millis() - ultimaAtualizacaoVU < INTERVALO_VU) return;
  ultimaAtualizacaoVU = millis();

  int nivelAnterior = nivelVU;

  if (microfone) {
    int variacao = random(-25, 26);
    nivelVU += variacao;
    nivelVU = constrain(nivelVU, 10, 100);
  } else {
    nivelVU -= 8;
    if (nivelVU < 0) nivelVU = 0;
  }

  if (nivelVU != nivelAnterior) precisaRedesenhar = true;
}

// =====================================================
// ESP-NOW: Configuração inicial
// =====================================================
void configurarEspNow() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  esp_read_mac(meuMAC, ESP_MAC_WIFI_STA);

  if (esp_now_init() != ESP_OK) {
    Serial.println("Erro ao iniciar ESP-NOW");
    return;
  }

  esp_now_register_send_cb(OnDataSent);
  esp_now_register_recv_cb(OnDataRecv);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, macColega, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  if (esp_now_add_peer(&peerInfo) != ESP_OK) {
    Serial.println("Falha ao adicionar peer");
  }
}

// =====================================================
// FUNÇÕES GRÁFICAS (OLED SSD1306)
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

  // Responde PONG se recebeu PING (envio feito aqui, fora do callback)
  if (pendenteEnviarPong) {
    pendenteEnviarPong = false;
    enviarPacote(TIPO_PONG, idPongPendente, timestampPongPendente);
  }

  tratarColisao();
  gerenciarBotaoPTT();
  verificarTimeoutConexao();
  atualizarSpinner();
  atualizarVUMeterSimulado();

  // PING + telemetria a cada 5 segundos
  if (millis() - ultimaAtualizacao >= INTERVALO_ATUALIZACAO) {
    ultimaAtualizacao = millis();
    tensaoBateria = lerTensaoBateria();
    precisaRedesenhar = true;

    enviarPing();

    Serial.printf("ON: %lu ms | ADC bruto: %d bits | BAT: %4.2f V | RSSI bruto: %d dBm | RSSI medio: %d dBm\n",
                  millis(), analogRead(POT_PIN), tensaoBateria, sinal, sinalMedio);
  }

  if (precisaRedesenhar) {
    atualizarDisplay();
    precisaRedesenhar = false;
  }
}
