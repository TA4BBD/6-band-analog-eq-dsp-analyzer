const int PIN_RAW = 1;                    // GPIO 1 (Ham Sinyal - U1B)
const int PIN_EQ  = 2;                    // GPIO 2 (EQ Sinyal  - U3C)

const uint32_t FS = 10000;                // Kanal başı 10.000 Hz
const uint32_t PERIOD_US = 1000000 / FS;  // Tam 100 mikrosaniye
const int CHUNK_SAMPLES = 512;            // 51.2 ms

// Çift tampon: Biri Core 1'de dolarken diğeri Core 0'dan gönderilir
uint16_t bufA[1 + CHUNK_SAMPLES * 2];
uint16_t bufB[1 + CHUNK_SAMPLES * 2];

volatile bool streaming = false;
volatile uint16_t* volatile txReadyBuf = nullptr;
SemaphoreHandle_t txSem;

// Çekirdek 0: Sadece seri port gönderimi yapar (örneklemeyi asla durdurmaz)
void txTask(void* param) {
  while (true) {
    if (xSemaphoreTake(txSem, portMAX_DELAY) == pdTRUE) {
      uint16_t* sendPtr = (uint16_t*)txReadyBuf;
      if (sendPtr != nullptr && streaming) {
        Serial.write((uint8_t*)sendPtr, sizeof(bufA));
      }
    }
  }
}

void setup() {
  Serial.begin(921600);
  analogReadResolution(12);               // 0 - 4095
  analogSetAttenuation(ADC_11db);         // 0 - 3.3V aralığı

  bufA[0] = 0xFFFF;                       // Paket başlangıç işaretleri
  bufB[0] = 0xFFFF;

  txSem = xSemaphoreCreateBinary();
  xTaskCreatePinnedToCore(txTask, "SerialTX", 4096, NULL, 2, NULL, 0);
}

uint32_t nextTime = 0;
bool wasStreaming = false;
bool useBufA = true;

void loop() {
  while (Serial.available() > 0) {
    char cmd = Serial.read();
    if (cmd == 'S') streaming = true;
    else if (cmd == 'X') streaming = false;
  }

  if (!streaming) {
    wasStreaming = false;
    delay(5);
    return;
  }

  if (!wasStreaming) {
    nextTime = micros();
    wasStreaming = true;
  }

  uint16_t* activeBuf = useBufA ? bufA : bufB;
  int idx = 1;

  for (int i = 0; i < CHUNK_SAMPLES; i++) {
    while ((int32_t)(micros() - nextTime) < 0) {}
    nextTime += PERIOD_US;

    activeBuf[idx++] = analogRead(PIN_RAW);
    activeBuf[idx++] = analogRead(PIN_EQ);
  }

  // Zamanlayıcı beklenmedik şekilde geri kaldıysa toparla
  if ((int32_t)(micros() - nextTime) > 1000) {
    nextTime = micros();
  }

  // Dolu tamponu Core 0'a devret, vakit kaybetmeden diğer tampona geç
  txReadyBuf = activeBuf;
  xSemaphoreGive(txSem);
  useBufA = !useBufA;
}