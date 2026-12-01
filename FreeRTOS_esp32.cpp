#include <Arduino.h>
#include <LiquidCrystal.h>
#include <Keypad.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

// =========================================================================
// 1. CONFIGURACIÓN DE HARDWARE (TUS PINES EXACTOS)
// =========================================================================
// LCD: (RS, E, D4, D5, D6, D7)
LiquidCrystal lcd(19, 18, 5, 17, 16, 4);

// Teclado 4x4
const byte FILAS = 4;
const byte COLUMNAS = 4;
char teclas[FILAS][COLUMNAS] = {
  {'1', '2', '3', 'A'},
  {'4', '5', '6', 'B'},
  {'7', '8', '9', 'C'},
  {'*', '0', '#', 'D'}
};

byte pinesFilas[FILAS]       = {13, 12, 14, 27};
byte pinesColumnas[COLUMNAS] = {26, 25, 33, 32};
Keypad teclado = Keypad(makeKeymap(teclas), pinesFilas, pinesColumnas, FILAS, COLUMNAS);

// Potenciómetro 10 kΩ (Usar GPIO 34, 35, 36 o 39; GPIO 23 NO tiene ADC)
constexpr int   PIN_POT  = 34;
constexpr float FREQ_MIN = 0.20f;  // Hz (solo para visualización en LCD)
constexpr float FREQ_MAX = 3.00f;  // Hz

// Cola FreeRTOS de 1 elemento para compartir siempre la lectura más reciente
QueueHandle_t colaADC = nullptr;

// =========================================================================
// TAREA 1: LECTURA ADC (Prioridad ALTA, periodo exacto de 20 ms)
// =========================================================================
void tareaLecturaADC(void* pvParameters) {
  TickType_t ultimoDespertar = xTaskGetTickCount();
  const TickType_t periodo = pdMS_TO_TICKS(20);

  for (;;) {
    uint16_t lecturaCruda = static_cast<uint16_t>(analogRead(PIN_POT));
    xQueueOverwrite(colaADC, &lecturaCruda);
    vTaskDelayUntil(&ultimoDespertar, periodo);
  }
}

// =========================================================================
// TAREA 2: ENVÍO SERIAL A JETSON (Prioridad MEDIA, cada 50 ms)
// =========================================================================
void tareaEnvioSerial(void* pvParameters) {
  TickType_t ultimoDespertar = xTaskGetTickCount();
  const TickType_t periodo = pdMS_TO_TICKS(50);
  uint16_t valorActual = 0;

  for (;;) {
    if (xQueuePeek(colaADC, &valorActual, 0) == pdTRUE) {
      Serial.println(valorActual);  // Formato ligero: "2048\n"
    }
    vTaskDelayUntil(&ultimoDespertar, periodo);
  }
}

// =========================================================================
// TAREA 3: PANTALLA LCD (Prioridad BAJA, cada 180 ms, sin parpadeo)
// =========================================================================
void tareaPantallaLCD(void* pvParameters) {
  const TickType_t periodo = pdMS_TO_TICKS(180);
  uint16_t valorActual = 0;
  int freqCentesimasPrev = -1;

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Frecuencia Osc:");

  for (;;) {
    if (xQueuePeek(colaADC, &valorActual, 0) == pdTRUE) {
      float freqHz = FREQ_MIN + (static_cast<float>(valorActual) / 4095.0f) * (FREQ_MAX - FREQ_MIN);
      int freqCentesimas = static_cast<int>(freqHz * 100.0f + 0.5f);

      if (freqCentesimas != freqCentesimasPrev) {
        freqCentesimasPrev = freqCentesimas;

        char linea[17];
        snprintf(linea, sizeof(linea), "%4.2f Hz         ", freqHz);
        lcd.setCursor(0, 1);
        lcd.print(linea);
      }
    }
    vTaskDelay(periodo);
  }
}

void setup() {
  Serial.begin(115200);
  lcd.begin(16, 2);

  // Configurar ADC a 12 bits (0 - 4095) y rango completo ~0 - 3.3V
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_POT, ADC_11db);

  // Crear cola de 1 elemento e inicializar con una lectura válida
  colaADC = xQueueCreate(1, sizeof(uint16_t));
  if (colaADC == nullptr) {
    Serial.println("ERROR: No se pudo crear la cola FreeRTOS");
    while (true) { delay(1000); }
  }

  uint16_t valorInicial = static_cast<uint16_t>(analogRead(PIN_POT));
  xQueueOverwrite(colaADC, &valorInicial);

  // Lanzar las 3 tareas en FreeRTOS SMP
  xTaskCreatePinnedToCore(tareaLecturaADC,  "ADC_Task",    2048, nullptr, 3, nullptr, 1);
  xTaskCreatePinnedToCore(tareaEnvioSerial, "Serial_Task", 2048, nullptr, 2, nullptr, 1);
  xTaskCreatePinnedToCore(tareaPantallaLCD, "LCD_Task",    3072, nullptr, 1, nullptr, 0);
}

void loop() {
  // FreeRTOS gestiona las tareas; el objeto 'teclado' queda listo si luego quieres
  // agregar una tarea para pausar/reanudar o cambiar parámetros desde el Keypad.
  vTaskDelete(nullptr);
}
