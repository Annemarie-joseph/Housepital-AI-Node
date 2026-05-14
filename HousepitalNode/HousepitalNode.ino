// ==========================================================================
//  Housepital AI Node — Patient Vital Signs Monitor
//  Board: ESP32 | RTOS: FreeRTOS | Display: ILI9341 | Sensor: MAX30102 + LM35
//
//  ✅ RTOS Objects المستخدمة (المطلوبة في المشروع):
//     - xDisplayMutex  → Mutex   : بيحمي الـ TFT من تعارض المهام
//     - xSOSSemaphore  → Binary Semaphore : من ISR لـ Task_Input (event signaling)
//     - xBeepSemaphore → Binary Semaphore : من Task_Vitals لـ Task_Output عند كل نبضة
//     - xVitalsQueue   → Queue (10 عنصر) : من Task_Vitals لـ Task_Processing
//
//  ✅ Tasks (6 مهام متوازية):
//     1. Task_Input      (P=3) → ISR-driven, SOS + double-click
//     2. Task_Vitals     (P=2) → قراءة LM35 + MAX30102, بتبعت في Queue
//     3. Task_Processing (P=3) → بتاخد من Queue, validation, تحديث Global State
//     4. Task_Display    (P=1) → TFT update كل 250ms (محمية بـ Mutex)
//     5. Task_Output     (P=2) → Buzzer + LED للـ Beep والـ SOS
//     6. Task_Logging    (P=1) → Serial logs كل ثانية للـ Timing Analysis
//
//  ✅ ISR_SOSButton → RISING edge على Pin 35, بيدي xSOSSemaphore
// ==========================================================================

#include <Wire.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include "MAX30105.h"
#include <heartRate.h>

// ==================== PIN DEFINITIONS ====================
#define LM35_PIN       34   // حساس الحرارة - Analog input-only pin
#define SOS_BUTTON_PIN 35   // زرار الطوارئ - input-only pin (مش بينفع pullup!)
#define I2C_SDA        32
#define I2C_SCL        33
#define BUZZER_PIN     25
#define LED_SOS_PIN    15
#define TFT_CS         26
#define TFT_DC         27
#define TFT_SCK        14
#define TFT_RST        12
#define TFT_MOSI       13

// ==================== UI COLORS ====================
#define NAVY       0x000F
#define NEON_GREEN 0x07E0
#define NEON_BLUE  0x07FF
#define NEON_RED   0xF800
#define DARK_GREY  0x2104

// ==================== SENSOR VALID RANGES ====================
// دي القيم اللي بتُستخدم في الـ Validation (مطلوب في الريبورت)
#define TEMP_MIN   20.0f   // أقل درجة حرارة مقبولة
#define TEMP_MAX   45.0f   // أعلى درجة حرارة مقبولة
#define BPM_MIN    40      // أقل نبضة مقبولة
#define BPM_MAX    150     // أعلى نبضة مقبولة
#define SPO2_MIN   80      // أقل نسبة أكسجين مقبولة
#define SPO2_MAX   100     // أعلى نسبة أكسجين

// ==================== STRUCT للـ Queue ====================
// الـ struct ده بيتبعت كـ message من Task_Vitals لـ Task_Processing
struct SensorData {
  float temp;
  long  bpm;
  int   spo2;
  bool  fingerDetected;
  bool  sensorFault;
  bool  isCalc;           // لسه بيحسب الـ BPM Average؟
};

// ==================== OBJECTS ====================
Adafruit_ILI9341 tft = Adafruit_ILI9341(TFT_CS, TFT_DC, TFT_RST);
MAX30105 particleSensor;

// ==================== RTOS HANDLES ====================
SemaphoreHandle_t xDisplayMutex;   // ✅ Mutex  — يحمي TFT (Shared Resource)
SemaphoreHandle_t xSOSSemaphore;   // ✅ Binary Semaphore — ISR → Task_Input
SemaphoreHandle_t xBeepSemaphore;  // ✅ Binary Semaphore — Task_Vitals → Task_Output
QueueHandle_t     xVitalsQueue;    // ✅ Queue (size=10) — Task_Vitals → Task_Processing

// ==================== GLOBAL STATE ====================
// بيتكتب فيها Task_Processing وبيقراها Task_Display وTask_Output
// volatile عشان الـ compiler ميعملش optimization غلط
volatile float currentTemp      = 0.0f;
volatile long  currentBPM       = 0;
volatile int   currentSpO2      = 0;
volatile bool  sensorFault      = false;
volatile bool  fingerDetected   = false;
volatile bool  isCalculatingBPM = true;
volatile bool  oxyMode          = false;  // false=BPM mode | true=SpO2 mode
volatile bool  sosActive        = false;

// ==================== ISR ====================
// ✅ ISR_SOSButton: بتتفعل فوراً لما الزرار يتضغط (RISING edge)
// بتدي الـ Semaphore لـ Task_Input وبتحرك الـ Scheduler لو في task أولوية أعلى
void IRAM_ATTR ISR_SOSButton() {
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  xSemaphoreGiveFromISR(xSOSSemaphore, &xHigherPriorityTaskWoken);
  portYIELD_FROM_ISR(xHigherPriorityTaskWoken); // لو في task أولوية أعلى صحّيها فوراً
}

// ==========================================================================
// TASK 1: Task_Input — Priority 3 (الأعلى)
// بتستنى الـ ISR Semaphore، وبتعمل:
//   - Single click → SOS active
//   - Double click (< 500ms) → toggle oxyMode
// timeout: لو مفيش ضغطة 500ms → SOS بتخلص
// ==========================================================================
void Task_Input(void *pvParameters) {
  unsigned long lastClickTime = 0;

  for (;;) {
    // ✅ Semaphore Take مع Timeout — لو اتضغط: handle. لو مفيش: خلّي sosActive = false
    if (xSemaphoreTake(xSOSSemaphore, pdMS_TO_TICKS(500)) == pdTRUE) {
      unsigned long now = millis();

      if (lastClickTime != 0 && (now - lastClickTime) < 500) {
        // Double Click → toggle الـ mode، وإلغاء الـ SOS
        oxyMode       = !oxyMode;
        sosActive     = false;
        lastClickTime = 0;
      } else {
        // Single Click → SOS
        lastClickTime = now;
        sosActive     = true;
      }
    } else {
      // Timeout: مفيش ضغطة جديدة → SOS خلصت
      sosActive = false;
    }
  }
}

// ==========================================================================
// TASK 2: Task_Vitals — Priority 2
// بتقرأ LM35 (Analog) + MAX30102 (I2C)
// بتبعت SensorData في xVitalsQueue كل 20ms
// عند كل نبضة → بتدي xBeepSemaphore لـ Task_Output
// بتعمل Fault Detection عن طريق فحص I2C connection
// ==========================================================================
void Task_Vitals(void *pvParameters) {
  const byte RATE_SIZE = 8;  // Sliding Window: متوسط آخر 8 نبضات
  byte rates[RATE_SIZE]  = {0};
  byte rateSpot          = 0;
  long lastBeat          = 0;
  int  validBeats        = 0;

  for (;;) {
    SensorData data = {0};

    // --- [ANALOG] قراءة الحرارة: متوسط 50 قراءة لتقليل الـ Noise ---
    long sumTemp = 0;
    for (int i = 0; i < 50; i++) sumTemp += analogRead(LM35_PIN);
    float avgAnalog = sumTemp / 50.0f;

    // ✅ المعادلة الصح لـ ESP32 (12-bit ADC) مع ADC_0db (Vref=1.1V):
    //    voltage(mV) = (reading / 4095) * 1100
    //    temp(°C)    = voltage / 10   (LM35 = 10mV per °C)
    data.temp = (avgAnalog / 4095.0f) * 1100.0f / 10.0f;

    // --- [FAULT INJECTION] فحص I2C لاكتشاف انقطاع حساس MAX30102 ---
    Wire.beginTransmission(0x57);
    data.sensorFault = (Wire.endTransmission() != 0); // لو مش zero → Sensor Error

    // --- [I2C] قراءة MAX30102 ---
    if (!data.sensorFault) {
      long irValue  = particleSensor.getIR();
      long redValue = particleSensor.getRed();

      if (irValue < 50000) {
        // مفيش إصبع → reset الكل
        data.fingerDetected = false;
        data.bpm            = 0;
        data.spo2           = 0;
        data.isCalc         = true;
        validBeats          = 0;
        rateSpot            = 0;
      } else {
        data.fingerDetected = true;

        // [SpO2] نسبة Red/IR مع Constraint بين 80-100%
        float ratio = (float)redValue / (float)irValue;
        data.spo2   = constrain((int)(100 - (18.0f * ratio)), SPO2_MIN, SPO2_MAX);

        // [BPM] Sliding Window Algorithm
        if (checkForBeat(irValue)) {
          long delta = millis() - lastBeat;
          lastBeat   = millis();
          float bpm  = 60000.0f / (float)delta;

          if (bpm > BPM_MIN && bpm < BPM_MAX) {
            rates[rateSpot++] = (byte)bpm;
            rateSpot %= RATE_SIZE;
            if (validBeats < RATE_SIZE) validBeats++;
          }

          if (validBeats >= RATE_SIZE) {
            long beatAvg = 0;
            for (byte x = 0; x < RATE_SIZE; x++) beatAvg += rates[x];
            data.bpm    = beatAvg / RATE_SIZE;
            data.isCalc = false;
          } else {
            data.bpm    = 0;
            data.isCalc = true; // لسه بيجمع النبضات
          }

          // ✅ إشارة لـ Task_Output إنه يعمل Beep عند كل نبضة
          xSemaphoreGive(xBeepSemaphore);
        }
      }
    } else {
      // Sensor مش موصل
      data.fingerDetected = false;
      data.bpm            = 0;
      data.spo2           = 0;
      data.isCalc         = true;
    }

    // ✅ بعت البيانات في الـ Queue (timeout=0 → لو Queue ممتلية بيتسقط ومش بيبلوك)
    // ده بيسمح بعمل "Dropped Messages Count" في الـ Stress Test
    if (xQueueSend(xVitalsQueue, &data, 0) == errQUEUE_FULL) {
      // يمكن إضافة counter هنا لعد الـ Dropped Messages في الـ Stress Test
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ==========================================================================
// TASK 3: Task_Processing — Priority 3
// ✅ بتاخد SensorData من xVitalsQueue (Queue Receive مع Timeout)
// بتعمل Validation على البيانات قبل ما تحدث الـ Global State
// ده بيمثل الـ "Processing / Decision Task" المطلوب في الريبورت
// ==========================================================================
void Task_Processing(void *pvParameters) {
  SensorData data;

  for (;;) {
    // ✅ Queue Receive مع Timeout 500ms — لو مفيش بيانات بيستنى
    if (xQueueReceive(xVitalsQueue, &data, pdMS_TO_TICKS(500)) == pdTRUE) {

      // [Validation] درجة الحرارة في النطاق المقبول؟
      // لو قراءة غلط → خلّي القيمة القديمة
      float validTemp = (data.temp >= TEMP_MIN && data.temp <= TEMP_MAX)
                        ? data.temp
                        : currentTemp;

      // تحديث الـ Global State (atomically safe for 32-bit values on ESP32)
      currentTemp      = validTemp;
      currentBPM       = data.bpm;
      currentSpO2      = data.spo2;
      sensorFault      = data.sensorFault;
      fingerDetected   = data.fingerDetected;
      isCalculatingBPM = data.isCalc;
    }
    // مفيش vTaskDelay هنا — الـ Queue Receive هو اللي بيعمل blocking بنفسه
  }
}

// ==========================================================================
// TASK 4: Task_Display — Priority 1
// ✅ محمية بـ xDisplayMutex عشان TFT Shared Resource
// بتحدث كل 250ms
// ==========================================================================
void Task_Display(void *pvParameters) {
  for (;;) {
    // ✅ Mutex Take — بتستنى 100ms بحد أقصى (مش portMAX_DELAY عشان تتجنب Deadlock)
    if (xSemaphoreTake(xDisplayMutex, pdMS_TO_TICKS(100)) == pdTRUE) {

      // [TEMP] تحديث كارت الحرارة - أحمر لو > 38 درجة
      tft.fillRect(20, 95, 120, 40, ILI9341_BLACK);
      tft.setCursor(25, 95);
      tft.setTextColor((currentTemp > 38.0f) ? NEON_RED : NEON_GREEN);
      tft.setTextSize(4);
      tft.print(currentTemp, 1);

      // [BPM / SpO2] تحديث كارت اليمين حسب الـ Mode
      tft.fillRect(175, 60, 130, 80, ILI9341_BLACK);
      tft.setTextSize(2);
      if (oxyMode) {
        tft.setTextColor(NEON_BLUE);
        tft.setCursor(180, 65);
        tft.print("OXYGEN %");
        tft.setCursor(185, 95);
        tft.setTextSize(4);
        tft.print(fingerDetected ? String(currentSpO2) : "--");
      } else {
        tft.setTextColor(ILI9341_MAGENTA);
        tft.setCursor(180, 65);
        tft.print("HEART RATE");
        tft.setCursor(185, 95);
        tft.setTextSize(4);
        if      (!fingerDetected)   { tft.print("--"); }
        else if (isCalculatingBPM)  { tft.setTextSize(2); tft.print("CALC.."); }
        else                        { tft.setTextColor(NEON_GREEN); tft.print(currentBPM); }
      }

      // [STATUS BAR] شريط الحالة الذكي
      tft.fillRect(15, 175, 290, 45, ILI9341_BLACK);
      tft.setCursor(25, 185);
      if      (sosActive)       { tft.setTextColor(NEON_RED);         tft.setTextSize(3); tft.print("!!! SOS !!!"); }
      else if (sensorFault)     { tft.setTextColor(ILI9341_ORANGE);   tft.setTextSize(2); tft.print("SENSOR ERROR"); }
      else if (!fingerDetected) { tft.setTextColor(ILI9341_YELLOW);   tft.setTextSize(2); tft.print("READY: PLACE FINGER"); }
      else                      { tft.setTextColor(NEON_GREEN);       tft.setTextSize(2); tft.print("SYSTEM STABLE"); }

      xSemaphoreGive(xDisplayMutex); // ✅ لازم تتديها تاني بعد ما خلصت
    }
    vTaskDelay(pdMS_TO_TICKS(250));
  }
}

// ==========================================================================
// TASK 5: Task_Output — Priority 2
// Heartbeat Beep: بتستنى xBeepSemaphore من Task_Vitals
// SOS Flash: لو sosActive بتعمل Flash سريع للـ LED + Buzzer
// ==========================================================================
void Task_Output(void *pvParameters) {
  for (;;) {
    if (sosActive) {
      // SOS Mode: Flash سريع
      digitalWrite(LED_SOS_PIN, HIGH);
      digitalWrite(BUZZER_PIN,  HIGH);
      vTaskDelay(pdMS_TO_TICKS(100));
      digitalWrite(LED_SOS_PIN, LOW);
      digitalWrite(BUZZER_PIN,  LOW);
      vTaskDelay(pdMS_TO_TICKS(100));
    } else {
      // ✅ Heartbeat Beep: بتستنى الـ Semaphore من Task_Vitals (timeout 1 ثانية)
      if (xSemaphoreTake(xBeepSemaphore, pdMS_TO_TICKS(1000)) == pdTRUE) {
        if (fingerDetected && !sensorFault) {
          digitalWrite(BUZZER_PIN, HIGH);
          vTaskDelay(pdMS_TO_TICKS(20));
          digitalWrite(BUZZER_PIN, LOW);
        }
      }
      // لو timeout ومفيش نبضة → الـ task هتصحى لوحدها بدون beep (طبيعي)
    }
  }
}

// ==========================================================================
// TASK 6: Task_Logging — Priority 1
// ✅ بتطبع System State على Serial كل ثانية
// دي المهمة المطلوبة للـ Timing Analysis والـ Diagnostic في الريبورت
// بتطبع برضو Queue occupancy للـ Stress Test
// ==========================================================================
void Task_Logging(void *pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();

  for (;;) {
    UBaseType_t queueMsgs  = uxQueueMessagesWaiting(xVitalsQueue);
    UBaseType_t queueFree  = uxQueueSpacesAvailable(xVitalsQueue);

    Serial.print("[LOG] T=");       Serial.print(xTaskGetTickCount());
    Serial.print(" Temp:");         Serial.print(currentTemp, 1);
    Serial.print(" BPM:");          Serial.print(currentBPM);
    Serial.print(" SpO2:");         Serial.print(currentSpO2);
    Serial.print(" Fault:");        Serial.print(sensorFault    ? "Y" : "N");
    Serial.print(" Finger:");       Serial.print(fingerDetected ? "Y" : "N");
    Serial.print(" SOS:");          Serial.print(sosActive      ? "Y" : "N");
    Serial.print(" Q_Wait:");       Serial.print(queueMsgs);
    Serial.print(" Q_Free:");       Serial.println(queueFree);

    // ✅ vTaskDelayUntil بدل vTaskDelay عشان الـ Period يبقى accurate (مش بيتأثر بوقت الطباعة)
    vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(1000));
  }
}

// ==================== DRAW UI FRAME ====================
void drawUIFrame() {
  tft.fillScreen(ILI9341_BLACK);

  // Header
  tft.fillRoundRect(5, 5, 310, 35, 8, NAVY);
  tft.drawRoundRect(5, 5, 310, 35, 8, NEON_BLUE);
  tft.setTextColor(ILI9341_WHITE);
  tft.setTextSize(2);
  tft.setCursor(50, 15);
  tft.print("ADVANCED MONITOR");

  // Temp Card
  tft.drawRoundRect(10, 50, 145, 100, 10, ILI9341_WHITE);
  tft.setTextColor(ILI9341_YELLOW);
  tft.setCursor(20, 60);
  tft.print("TEMP");

  // BPM/SpO2 Card
  tft.drawRoundRect(165, 50, 145, 100, 10, ILI9341_WHITE);

  // Status Bar
  tft.drawRoundRect(10, 165, 300, 65, 10, DARK_GREY);
}

// ==================== SETUP ====================
void setup() {
  Serial.begin(115200);

  // ✅ ADC_0db → Vref=1.1V لزيادة دقة قراءة LM35 الضعيفة
  analogSetPinAttenuation(LM35_PIN, ADC_0db);

  Wire.begin(I2C_SDA, I2C_SCL);
  SPI.begin(TFT_SCK, 19, TFT_MOSI, TFT_CS); // Pin 19 = MISO وهمي لاستقرار المكتبة

  pinMode(BUZZER_PIN,  OUTPUT);
  pinMode(LED_SOS_PIN, OUTPUT);
  // ⚠️ Pin 35 = input-only على ESP32، مش بينفع INPUT_PULLUP
  pinMode(SOS_BUTTON_PIN, INPUT);

  tft.begin();
  tft.setRotation(1);
  drawUIFrame();

  if (particleSensor.begin(Wire, I2C_SPEED_FAST)) {
    particleSensor.setup();
    particleSensor.setPulseAmplitudeRed(0x0A);
  } else {
    Serial.println("[ERROR] MAX30102 not found!");
  }

  // ✅ إنشاء الـ RTOS Objects
  xDisplayMutex  = xSemaphoreCreateMutex();
  xSOSSemaphore  = xSemaphoreCreateBinary();
  xBeepSemaphore = xSemaphoreCreateBinary();
  xVitalsQueue   = xQueueCreate(10, sizeof(SensorData)); // Queue بـ 10 message

  // ✅ ربط الـ ISR بزرار الـ SOS (RISING edge = لما الزرار يتضغط)
  attachInterrupt(digitalPinToInterrupt(SOS_BUTTON_PIN), ISR_SOSButton, RISING);

  // ✅ إنشاء الـ 6 Tasks على Core 1
  xTaskCreatePinnedToCore(Task_Input,      "Input",      2048, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(Task_Vitals,     "Vitals",     4096, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(Task_Processing, "Processing", 3072, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(Task_Display,    "Display",    4096, NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(Task_Output,     "Output",     2048, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(Task_Logging,    "Logging",    3072, NULL, 1, NULL, 1);

  Serial.println("[BOOT] Housepital AI Node Started. Tasks Running.");
}

void loop() {
  // ✅ loop() فاضل عن قصد — كل الشغل بيتعمل في الـ RTOS Tasks
}
