#include <Arduino.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

// [CHEN] true = Part 3 replay. false = original Part 2 normal/stress.
constexpr bool PART3_REPLAY = true;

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

// ===================== 1b. [SOFIA] PART 2 TEST SETTINGS =====================
// Change ONLY ACTIVE_WORKLOAD between the normal and stress runs.
// Everything else below stays fixed so both runs are comparable and repeatable.
enum Workload : uint8_t {
  WORKLOAD_NORMAL   = 0,
  WORKLOAD_STRESS   = 1,
  WORKLOAD_BASELINE = 2
};
constexpr Workload ACTIVE_WORKLOAD = WORKLOAD_NORMAL;

constexpr uint32_t TEMP_WORK_US_NORMAL = 1000;  // 1 ms per temperature job
constexpr uint32_t TEMP_WORK_US_STRESS = 16500; // 16.5 ms per temperature job (the one change)
constexpr uint32_t STATUS_WORK_US      = 5000;  // 5 ms per status job (both runs)

constexpr uint32_t RUN_DURATION_MS  = 1000;     // release jobs for 1,000 ms
constexpr uint32_t SETTLE_MS        = 100;      // keep observing after the last release
constexpr uint32_t START_DELAY_MS   = 200;      // time for all tasks to start before t = 0
constexpr uint32_t STATUS_OFFSET_MS = 0;        // S1 released at 0 ms (prediction)
constexpr uint32_t TEMP_OFFSET_MS   = 2;        // T1 released at 2 ms (prediction)

// CPU-work calibration. Leave at 0 for the first run: setup() measures it and prints
// ITERS_PER_MS. Then paste that number here so every later run burns identical work.
constexpr uint32_t ITERS_PER_MS_OVERRIDE = 2578;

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
// [CHEN] Only change REPLAY_POLICY between the two Part 3 trials.
constexpr LinkPolicy REPLAY_POLICY = POLICY_FIFO;
volatile LinkPolicy activePolicy = PART3_REPLAY ? REPLAY_POLICY : POLICY_URGENT_FIRST;

QueueHandle_t fifoQueue     = nullptr; // Used when activePolicy == POLICY_FIFO
QueueHandle_t urgentQueue   = nullptr; // Used when activePolicy == POLICY_URGENT_FIRST
QueueHandle_t routineQueue  = nullptr; // Used when activePolicy == POLICY_URGENT_FIRST
QueueHandle_t deliveryQueue = nullptr; // LinkTask -> ReceiverTask
SemaphoreHandle_t linkItemSem = nullptr;

portMUX_TYPE idMux = portMUX_INITIALIZER_UNLOCKED;
uint32_t globalMsgId = 1;

// [SOFIA] Shared release frame, set once in setup() before any task is created
TickType_t g_baseTick   = 0;  // t = 0 ms for the run
TickType_t g_runEndTick = 0;  // first tick that is NOT released (base + 1,000 ms)
uint32_t   g_itersPerMs = 0;  // CPU-work calibration
int64_t    g_tickEpochUs = 0; // esp_timer value at tick 0 (the two clocks start at different times)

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

// [INSYEE] Reset red alarm LED state cleanly between trials / runs
void resetAlarmLed() {
  digitalWrite(ALARM_PIN, LOW);
}

// Burns real CPU cycles (safe under preemption; do NOT replace with vTaskDelay)
void burnCpuIterations(uint32_t iterations) {
  for (volatile uint32_t i = 0; i < iterations; ++i) {
    // Calibrate iterations on Wokwi for 1 ms, 5 ms, etc.
  }
}

// ---------- [SOFIA] Part 2 helpers ----------

// Converts a FreeRTOS tick to microseconds (1000 Hz -> 1 tick = 1 ms = 1000 us)
static inline int64_t ticksToUs(TickType_t t) {
  return static_cast<int64_t>(t) * 1000000LL / configTICK_RATE_HZ;
}

// Measures how many burn iterations take 1 ms. Fixed ITERATION counts (not a
// clock-based spin) keep a preempted job's work the same, so preemption shows up
// as a later finish time.
void calibrateBurn() {
  if (ITERS_PER_MS_OVERRIDE > 0) {
    g_itersPerMs = ITERS_PER_MS_OVERRIDE;
    return;
  }
  const uint32_t trialIters = 200000;
  const int64_t t0 = nowUs();
  burnCpuIterations(trialIters);
  const int64_t dt = nowUs() - t0;
  g_itersPerMs = (dt > 0) ? static_cast<uint32_t>(static_cast<uint64_t>(trialIters) * 1000ULL / dt) : 1;
}

// Iterations for a given amount of CPU work in microseconds
static inline uint32_t workIters(uint32_t workUs) {
  return static_cast<uint32_t>(static_cast<uint64_t>(g_itersPerMs) * workUs / 1000ULL);
}

// CPU work for one temperature job under the selected workload
static inline uint32_t tempWorkUs() {
  if (ACTIVE_WORKLOAD == WORKLOAD_BASELINE) return 0;
  return (ACTIVE_WORKLOAD == WORKLOAD_STRESS) ? TEMP_WORK_US_STRESS : TEMP_WORK_US_NORMAL;
}

static inline uint32_t statusWorkUs() {
  return (ACTIVE_WORKLOAD == WORKLOAD_BASELINE) ? 0 : STATUS_WORK_US;
}

// Blocks until this task's first release (base + offset) and returns that tick,
// to be used as lastWake for vTaskDelayUntil.
TickType_t waitForFirstRelease(uint32_t offsetMs) {
  const TickType_t first = g_baseTick + pdMS_TO_TICKS(offsetMs);
  const TickType_t now = xTaskGetTickCount();
  if (static_cast<int32_t>(first - now) > 0) {
    vTaskDelay(first - now);
  } else {
    Serial.printf("WARN,task=%s,late_start_ticks=%ld\n",
                  pcTaskGetName(nullptr), static_cast<long>(now - first));
  }
  return first;
}

// Converts a tick to the esp_timer timeline used by every other timestamp
static inline int64_t tickToBoardUs(TickType_t t) {
  return ticksToUs(t) + g_tickEpochUs;
}

// Measures the offset between the tick count and esp_timer at a tick edge
void measureTickEpoch() {
  const TickType_t t0 = xTaskGetTickCount();
  while (xTaskGetTickCount() == t0) { }   // wait for the next tick edge (< 1 ms)
  const int64_t edgeUs = nowUs();
  g_tickEpochUs = edgeUs - ticksToUs(t0 + 1);
}

// True while a release still falls inside the 1,000 ms run
static inline bool releaseInRun(TickType_t releaseTick) {
  return static_cast<int32_t>(releaseTick - g_runEndTick) < 0;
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
  // [SOFIA] Shared release frame: first job at t = TEMP_OFFSET_MS
  TickType_t lastWake = waitForFirstRelease(TEMP_OFFSET_MS);
  uint32_t jobNo = 1;  // [SOFIA] T1, T2, ... for matching release/start/finish

  const float scriptedTemps[] = {6.0f, 8.0f, 9.0f, 10.0f, 7.0f};
  size_t idx = 0;
  bool alertArmed = true;

  for (;;) {
    // [SOFIA] Stop releasing after 1,000 ms so job counts are fixed (50 jobs)
    if (!releaseInRun(lastWake)) {
      vTaskSuspend(nullptr);
    }

    // [SOFIA] Scheduled release of this job, on the board clock, for the job log
    const int64_t releaseUs = tickToBoardUs(lastWake);
    const int64_t startUs   = nowUs();

    // Calibrated CPU work (1 ms normal / 16.5 ms stress)
    burnCpuIterations(workIters(tempWorkUs()));

    float reading = scriptedTemps[idx];
    idx = (idx + 1) % (sizeof(scriptedTemps) / sizeof(scriptedTemps[0]));

    if (reading > TEMP_THRESHOLD_C && alertArmed) {
      alertArmed = false;
      Message m = { nextMessageId(), MSG_URGENT, nowUs(), reading };
      enqueueForLink(m);
    } else if (reading <= TEMP_THRESHOLD_C) {
      alertArmed = true;
    }

    const int64_t finishUs = nowUs();
    Serial.printf("JOB,task=TEMP,job=%lu,release_us=%lld,start_us=%lld,finish_us=%lld\n",
                  static_cast<unsigned long>(jobNo),
                  static_cast<long long>(releaseUs),
                  static_cast<long long>(startUs),
                  static_cast<long long>(finishUs));

    jobNo++;
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(TEMP_PERIOD_MS));
  }
}

// [DINA] Periodic (50 ms), Priority 1: Compute and queue routine status update
void StatusTask(void *pvParameters) {
  // [SOFIA] Shared release frame: first job at t = STATUS_OFFSET_MS
  TickType_t lastWake = waitForFirstRelease(STATUS_OFFSET_MS);
  uint32_t jobNo = 1;  // [SOFIA] S1, S2, ...

  for (;;) {
    // [SOFIA] Stop releasing after 1,000 ms so job counts are fixed (20 jobs)
    if (!releaseInRun(lastWake)) {
      vTaskSuspend(nullptr);
    }

    // [SOFIA] Scheduled release of this job, on the board clock, for the job log
    const int64_t releaseUs = tickToBoardUs(lastWake);
    const int64_t startUs   = nowUs();

    // Calibrated CPU work (5 ms in both normal and stress runs)
    burnCpuIterations(workIters(statusWorkUs()));

    Message m = { nextMessageId(), MSG_ROUTINE, nowUs(), 0.0f };
    enqueueForLink(m);

    const int64_t finishUs = nowUs();
    Serial.printf("JOB,task=STATUS,job=%lu,release_us=%lld,start_us=%lld,finish_us=%lld\n",
                  static_cast<unsigned long>(jobNo),
                  static_cast<long long>(releaseUs),
                  static_cast<long long>(startUs),
                  static_cast<long long>(finishUs));

    jobNo++;
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(STATUS_PERIOD_MS));
  }
}

// [CHEN] Log in RAM so serial printing cannot delay the next transfer.
// Index by ID (1..3). Each fresh boot starts with nextMessageId() == 1.
struct ReplayRecord {
  Message msg;
  int64_t linkStartUs, linkFinishUs, receiverUs;
  uint32_t order;
  bool queued;
};
ReplayRecord records[4] = {};
const char *const labels[] = {"-", "R1", "R2", "U1"};
uint32_t delivered = 0;

void ReplayTask(void *) {
  // A single scripted sender replaces both periodic producers for Part 3.
  // Use absolute release ticks. Timestamp actual generation, not the target.
  TickType_t wake = waitForFirstRelease(0);
  for (unsigned i = 0; i < 3; ++i) {
    if (i > 0) vTaskDelayUntil(&wake, pdMS_TO_TICKS(2));
    const bool urgent = (i == 2);
    Message m = {nextMessageId(), urgent ? MSG_URGENT : MSG_ROUTINE,
                 nowUs(), urgent ? 9.0f : 0.0f};
    records[m.id].msg = m;
    records[m.id].queued = enqueueForLink(m);
  }
  vTaskSuspend(nullptr);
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
        // [CHEN] Finish this transfer before selecting the next message.
        if (PART3_REPLAY) records[msg.id].linkStartUs = nowUs();
        vTaskDelay(pdMS_TO_TICKS(LINK_DELAY_MS)); // Blocks during simulated transfer
        if (PART3_REPLAY) records[msg.id].linkFinishUs = nowUs();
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
        digitalWrite(ALARM_PIN, HIGH); // Completion condition: assert red alarm LED
      }

      const int64_t finishUs   = nowUs();
      // [CHEN] Keep the same LED action and completion point. Defer replay output.
      if (PART3_REPLAY) {
        records[msg.id].receiverUs = finishUs;
        records[msg.id].order = ++delivered;
        continue;
      }
      const int64_t responseUs = finishUs - msg.eventTimeUs;

      if (msg.msgClass == MSG_URGENT) {
        const bool deadlineMet = (responseUs <= URGENT_DEADLINE_US);
        Serial.printf("MSG,id=%lu,class=URGENT,temp_c=%.1f,event_us=%lld,finish_us=%lld,resp_us=%lld,deadline_us=%lld,met=%d\n",
                      static_cast<unsigned long>(msg.id),
                      msg.tempC,
                      static_cast<long long>(msg.eventTimeUs),
                      static_cast<long long>(finishUs),
                      static_cast<long long>(responseUs),
                      static_cast<long long>(URGENT_DEADLINE_US),
                      deadlineMet ? 1 : 0);
      } else {
        Serial.printf("MSG,id=%lu,class=ROUTINE,temp_c=%.1f,event_us=%lld,finish_us=%lld,resp_us=%lld,deadline_us=NA,met=NA\n",
                      static_cast<unsigned long>(msg.id),
                      msg.tempC,
                      static_cast<long long>(msg.eventTimeUs),
                      static_cast<long long>(finishUs),
                      static_cast<long long>(responseUs));
      }
    }
  }
}

// [CHEN] After a 100 ms observation window, print absolute board times in us.
// A missing finish is -1. Incomplete urgent actions count as misses after 20 ms.
void printReplay() {
  const int64_t base = tickToBoardUs(g_baseTick);
  const int64_t endUs = nowUs();
  const char *policy = activePolicy == POLICY_FIFO ? "FIFO" : "URGENT_FIRST";
  Serial.printf("P3_BEGIN,policy=%s,base_us=%lld,tick_hz=%u,link_ms=%u,deadline_us=%lld\n",
                policy, (long long)base, (unsigned)configTICK_RATE_HZ,
                (unsigned)LINK_DELAY_MS, (long long)URGENT_DEADLINE_US);
  for (unsigned id = 1; id <= 3; ++id) {
    const ReplayRecord &r = records[id];
    const int64_t event = r.msg.eventTimeUs;
    const int64_t resp = r.receiverUs ? r.receiverUs - event : -1;
    Serial.printf("TRACE,name=%s,id=%u,target_ms=%u,queued=%u,event_us=%lld,"
                  "link_start_us=%lld,link_finish_us=%lld,finish_us=%lld,"
                  "resp_us=%lld,order=%u,met=%s\n",
                  labels[id], id, 2 * (id - 1), (unsigned)r.queued,
                  (long long)(event ? event : -1),
                  (long long)(r.linkStartUs ? r.linkStartUs : -1),
                  (long long)(r.linkFinishUs ? r.linkFinishUs : -1),
                  (long long)(r.receiverUs ? r.receiverUs : -1),
                  (long long)resp, (unsigned)r.order,
                  id != 3 ? "NA" : (resp >= 0 && resp <= URGENT_DEADLINE_US ? "1" : "0"));
  }
  Serial.print("ORDER");
  for (unsigned n = 1; n <= delivered; ++n) {
    for (unsigned id = 1; id <= 3; ++id) {
      if (records[id].order == n) Serial.printf(",%s", labels[id]);
    }
  }
  Serial.println();
  const ReplayRecord &u = records[3];
  const bool valid = u.msg.id == 3 && endUs >= u.msg.eventTimeUs + URGENT_DEADLINE_US;
  const bool missed = !u.receiverUs || u.receiverUs - u.msg.eventTimeUs > URGENT_DEADLINE_US;
  Serial.printf("P3_DONE,delivered=%u,urgent_misses=%d,end_us=%lld\n",
                (unsigned)delivered, valid ? (int)missed : -1, (long long)endUs);
}

// ===================== 6. SETUP & LOOP =====================
void setup() {
  Serial.begin(115200);
  pinMode(ALARM_PIN, OUTPUT);
  resetAlarmLed(); // [INSYEE] Ensure LED starts OFF before trial begins

  fifoQueue     = xQueueCreate(32, sizeof(Message));
  urgentQueue   = xQueueCreate(16, sizeof(Message));
  routineQueue  = xQueueCreate(16, sizeof(Message));
  deliveryQueue = xQueueCreate(32, sizeof(Message));
  linkItemSem   = xSemaphoreCreateCounting(32, 0);

  if (!fifoQueue || !urgentQueue || !routineQueue || !deliveryQueue || !linkItemSem) {
    Serial.println("ERROR: Failed to create RTOS queues/semaphore");
    while (true) { delay(1000); }
  }

  if (PART3_REPLAY) {
    if (configTICK_RATE_HZ != 1000) {
      Serial.println("ERROR: Part 3 needs a 1000 Hz tick.");
      for (;;) delay(1000);
    }
    measureTickEpoch();
    g_baseTick = xTaskGetTickCount() + pdMS_TO_TICKS(START_DELAY_MS);
    g_runEndTick = g_baseTick + pdMS_TO_TICKS(100);
    if (xTaskCreate(ReceiverTask, "Receiver", 4096, nullptr, PRIO_RECEIVER, nullptr) != pdPASS ||
        xTaskCreate(LinkTask, "Link", 4096, nullptr, PRIO_LINK, nullptr) != pdPASS ||
        xTaskCreate(ReplayTask, "Replay", 4096, nullptr, PRIO_TEMP, nullptr) != pdPASS) {
      Serial.println("ERROR: Part 3 task creation failed.");
      for (;;) delay(1000);
    }
    return;
  }

  Serial.printf("Cold Storage Monitor Baseline Started | Tick Rate = %d Hz\n", configTICK_RATE_HZ);

  // [SOFIA] Calibrate CPU work before any application task exists
  calibrateBurn();

  // [SOFIA] One release origin for every periodic task
  g_baseTick   = xTaskGetTickCount() + pdMS_TO_TICKS(START_DELAY_MS);
  g_runEndTick = g_baseTick + pdMS_TO_TICKS(RUN_DURATION_MS);

  // [SOFIA] Line up the tick clock with esp_timer, then record the run settings
  measureTickEpoch();
  Serial.printf("CLOCK_CHECK,tick_epoch_us=%lld\n", static_cast<long long>(g_tickEpochUs));
  const char *workloadName = (ACTIVE_WORKLOAD == WORKLOAD_STRESS) ? "STRESS"
                           : (ACTIVE_WORKLOAD == WORKLOAD_BASELINE) ? "BASELINE" : "NORMAL";
  Serial.printf("RUN_CONFIG,workload=%s,temp_work_us=%lu,status_work_us=%lu,"
                "run_ms=%lu,settle_ms=%lu,status_offset_ms=%lu,temp_offset_ms=%lu,"
                "tick_hz=%d,iters_per_ms=%lu,base_tick=%lu,base_us=%lld,policy=%s\n",
                workloadName,
                static_cast<unsigned long>(tempWorkUs()),
                static_cast<unsigned long>(statusWorkUs()),
                static_cast<unsigned long>(RUN_DURATION_MS),
                static_cast<unsigned long>(SETTLE_MS),
                static_cast<unsigned long>(STATUS_OFFSET_MS),
                static_cast<unsigned long>(TEMP_OFFSET_MS),
                configTICK_RATE_HZ,
                static_cast<unsigned long>(g_itersPerMs),
                static_cast<unsigned long>(g_baseTick),
                static_cast<long long>(tickToBoardUs(g_baseTick)),
                activePolicy == POLICY_FIFO ? "FIFO" : "URGENT_FIRST");

  xTaskCreate(ReceiverTask,    "Receiver",    4096, nullptr, PRIO_RECEIVER, nullptr);
  xTaskCreate(TemperatureTask, "Temperature", 4096, nullptr, PRIO_TEMP,     nullptr);
  xTaskCreate(LinkTask,        "Link",        4096, nullptr, PRIO_LINK,     nullptr);
  xTaskCreate(StatusTask,      "Status",      4096, nullptr, PRIO_STATUS,   nullptr);
}

void loop() {
  if (PART3_REPLAY) {
    const TickType_t now = xTaskGetTickCount();
    if (static_cast<int32_t>(g_runEndTick - now) > 0) vTaskDelay(g_runEndTick - now);
    printReplay();
  
    for (;;) vTaskDelay(portMAX_DELAY);
  }
  // [SOFIA] Mark the end of the observation window once every job's outcome is known
  static bool runDoneLogged = false;
  if (!runDoneLogged) {
    const TickType_t doneTick = g_runEndTick + pdMS_TO_TICKS(SETTLE_MS);
    const TickType_t now = xTaskGetTickCount();
    if (static_cast<int32_t>(doneTick - now) > 0) {
      vTaskDelay(doneTick - now);
    }

    Serial.printf("RUN_DONE,end_tick=%lu,end_us=%lld\n",
                  static_cast<unsigned long>(xTaskGetTickCount()),
                  static_cast<long long>(nowUs()));
    runDoneLogged = true;
  }
  // Keep Arduino's default loopTask blocked so it does not compete with application tasks
  vTaskDelay(portMAX_DELAY);
}
