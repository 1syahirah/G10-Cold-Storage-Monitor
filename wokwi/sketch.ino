#include <Arduino.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

// ===================== 1. SHARED CONFIGURATION =====================
constexpr int ALARM_PIN = 4;
constexpr float TEMP_THRESHOLD_C = 8.0f;
constexpr int64_t URGENT_DEADLINE_US = 20000;   // 20 ms
constexpr uint32_t LINK_DELAY_MS = 10;          // 10 ms simulated link
constexpr uint32_t TEMP_PERIOD_MS = 20;         // TemperatureTask period
constexpr uint32_t STATUS_PERIOD_MS = 50;       // StatusTask period

// FreeRTOS Priorities (higher number = higher priority)
constexpr UBaseType_t PRIO_RECEIVER = 4;
constexpr UBaseType_t PRIO_TEMP     = 3;
constexpr UBaseType_t PRIO_LINK     = 2;
constexpr UBaseType_t PRIO_STATUS   = 1;

// ===================== 2. SHARED DATA TYPES =====================
enum MsgClass : uint8_t {
  MSG_ROUTINE = 0,
  MSG_URGENT  = 1
};

enum LinkPolicy : uint8_t {
  POLICY_FIFO = 0,
  POLICY_URGENT_FIRST = 1
};

struct Message {
  uint32_t id;
  MsgClass msgClass;
  int64_t eventTimeUs;
  float tempC;
};

// ===================== 3. SHARED GLOBALS & HANDLES =====================
volatile LinkPolicy activePolicy = POLICY_URGENT_FIRST; // Chen toggles for Part 3

QueueHandle_t fifoQueue     = nullptr; // Used when activePolicy == POLICY_FIFO
QueueHandle_t urgentQueue   = nullptr; // Used when activePolicy == POLICY_URGENT_FIRST
QueueHandle_t routineQueue  = nullptr; // Used when activePolicy == POLICY_URGENT_FIRST
QueueHandle_t deliveryQueue = nullptr; // LinkTask -> ReceiverTask
SemaphoreHandle_t linkItemSem = nullptr;

portMUX_TYPE idMux = portMUX_INITIALIZER_UNLOCKED;
uint32_t globalMsgId = 1;

// ===================== 4. SHARED HELPERS =====================
static inline int64_t nowUs() {
  return esp_timer_get_time();
}

uint32_t nextMessageId() {
  taskENTER_CRITICAL(&idMux);
  uint32_t id = globalMsgId++;
  taskEXIT_CRITICAL(&idMux);
  return id;
}

// Burns real CPU cycles (safe under preemption; do NOT replace with vTaskDelay)
void burnCpuIterations(uint32_t iterations) {
  for (volatile uint32_t i = 0; i < iterations; ++i) {
    // Calibrate iterations on Wokwi for 1 ms, 5 ms, etc.
  }
}

// Unified helper called by senders (Dina / Chen replay mode)
bool enqueueForLink(const Message &msg) {
  BaseType_t sent = pdFALSE;
  if (activePolicy == POLICY_FIFO) {
    sent = xQueueSend(fifoQueue, &msg, 0);
  } else {
    QueueHandle_t target = (msg.msgClass == MSG_URGENT) ? urgentQueue : routineQueue;
    sent = xQueueSend(target, &msg, 0);
  }
  if (sent == pdTRUE) {
    xSemaphoreGive(linkItemSem);
    return true;
  }
  return false;
}

// ===================== 5. TASK STUBS =====================

// [DINA] Periodic (20 ms), Priority 3: Read scripted temp, alert on > 8 C crossing
void TemperatureTask(void *pvParameters) {
  TickType_t lastWake = xTaskGetTickCount();
  const float scriptedTemps[] = {6.0f, 8.0f, 9.0f, 10.0f, 7.0f};
  size_t idx = 0;
  bool alertArmed = true;

  for (;;) {
    // TODO (Dina): Add calibrated CPU work + job release/start/finish logging
    float reading = scriptedTemps[idx];
    idx = (idx + 1) % (sizeof(scriptedTemps) / sizeof(scriptedTemps[0]));

    if (reading > TEMP_THRESHOLD_C && alertArmed) {
      alertArmed = false;
      Message m = { nextMessageId(), MSG_URGENT, nowUs(), reading };
      enqueueForLink(m);
    } else if (reading <= TEMP_THRESHOLD_C) {
      alertArmed = true;
    }

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(TEMP_PERIOD_MS));
  }
}

// [DINA] Periodic (50 ms), Priority 1: Compute and queue routine status update
void StatusTask(void *pvParameters) {
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    // TODO (Dina): Add calibrated 5 ms CPU work + job release/start/finish logging
    Message m = { nextMessageId(), MSG_ROUTINE, nowUs(), 0.0f };
    enqueueForLink(m);

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(STATUS_PERIOD_MS));
  }
}

// [CHEN HAOMAI] Event-driven, Priority 2: Select next message, wait 10 ms, forward
void LinkTask(void *pvParameters) {
  Message msg;

  for (;;) {
    // Block until at least one message is waiting
    if (xSemaphoreTake(linkItemSem, portMAX_DELAY) == pdTRUE) {
      BaseType_t got = pdFALSE;
      if (activePolicy == POLICY_FIFO) {
        got = xQueueReceive(fifoQueue, &msg, 0);
      } else {
        // Urgent-first: drain urgentQueue before routineQueue (FIFO within each class)
        got = xQueueReceive(urgentQueue, &msg, 0);
        if (got != pdTRUE) {
          got = xQueueReceive(routineQueue, &msg, 0);
        }
      }

      if (got == pdTRUE) {
        // TODO (Chen): Log link start/finish timestamps + add Part 3 replay mode
        vTaskDelay(pdMS_TO_TICKS(LINK_DELAY_MS)); // Blocks during simulated transfer
        xQueueSend(deliveryQueue, &msg, portMAX_DELAY);
      }
    }
  }
}

// [INSYEE] Event-driven, Priority 4: Switch on alarm LED & record completion time
void ReceiverTask(void *pvParameters) {
  Message msg;

  for (;;) {
    if (xQueueReceive(deliveryQueue, &msg, portMAX_DELAY) == pdTRUE) {
      if (msg.msgClass == MSG_URGENT) {
        digitalWrite(ALARM_PIN, HIGH);
      }
      int64_t finishUs = nowUs();
      int64_t responseUs = finishUs - msg.eventTimeUs;

      // TODO (Insyee): Finalize agreed CSV/trace log format
      Serial.printf("ID=%lu,CLASS=%s,EVENT_US=%lld,FINISH_US=%lld,RESP_US=%lld\n",
                    static_cast<unsigned long>(msg.id),
                    msg.msgClass == MSG_URGENT ? "URGENT" : "ROUTINE",
                    static_cast<long long>(msg.eventTimeUs),
                    static_cast<long long>(finishUs),
                    static_cast<long long>(responseUs));
    }
  }
}

// ===================== 6. SETUP & LOOP =====================
void setup() {
  Serial.begin(115200);
  pinMode(ALARM_PIN, OUTPUT);
  digitalWrite(ALARM_PIN, LOW);

  fifoQueue     = xQueueCreate(32, sizeof(Message));
  urgentQueue   = xQueueCreate(16, sizeof(Message));
  routineQueue  = xQueueCreate(16, sizeof(Message));
  deliveryQueue = xQueueCreate(32, sizeof(Message));
  linkItemSem   = xSemaphoreCreateCounting(32, 0);

  if (!fifoQueue || !urgentQueue || !routineQueue || !deliveryQueue || !linkItemSem) {
    Serial.println("ERROR: Failed to create RTOS queues/semaphore");
    while (true) { delay(1000); }
  }

  Serial.printf("Cold Storage Monitor Baseline Started | Tick Rate = %d Hz\n", configTICK_RATE_HZ);

  xTaskCreate(ReceiverTask,    "Receiver",    4096, nullptr, PRIO_RECEIVER, nullptr);
  xTaskCreate(TemperatureTask, "Temperature", 4096, nullptr, PRIO_TEMP,     nullptr);
  xTaskCreate(LinkTask,        "Link",        4096, nullptr, PRIO_LINK,     nullptr);
  xTaskCreate(StatusTask,      "Status",      4096, nullptr, PRIO_STATUS,   nullptr);
}

void loop() {
  // Keep Arduino's default loopTask blocked so it does not compete with application tasks
  vTaskDelay(portMAX_DELAY);
}