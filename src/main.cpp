#include <Arduino.h>
#include <MAVLink.h>
#include <ESP32Servo.h>
//-----CONFIGURATION-----
const float maxRotations = 1.0;
//-----PINS DEFINITIONS-----
#define MAVLINK_TXD 17
#define MAVLINK_RXD 16
#define DRIVER_OUT_PUL_PIN 18//blue
#define DRIVER_OUT_DIR_PIN 19//green
#define DRIVER_IN_ALM_PIN 14
#define DRIVER_IN_PEND_PIN 12
#define DRIVER_OUT_ENA_PIN 27
//-----STEERING DRIVER DEFINITIONS-----
#define DRIVER_FREQ_HZ 5000

volatile long targetPositionSteps = 0;  //represents the target position in steps
volatile long absolutePositionSteps = 0;//represents current position in steps
volatile long currentSteps = 0;         // counts steps sent
volatile long targetSteps = 0;          // steps to move
volatile bool motorRunning = false;
const int stepsPerRevolution = 2000;
volatile const long maxAbsoluteSteps = stepsPerRevolution * maxRotations; //maximum steps to deviate from neutral position
volatile int8_t currentSteeringDirection = 0; //0 for nuetral, 1 for cw, -1 for ccw
//-----FC READ DEFINITIONS-----
#define FC_MIN_PULSE 1100
#define FC_MAX_PULSE 1900
#define STEERING_INPUT_CH 0
//------MAVLINK READ DEFINITIONS-----
uint32_t lastRcUpdateMs = 0;//not used; TODO use for failsafe
uint16_t rcChannels[18] = {0};
bool isAlarmRaised = false;

HardwareSerial fcSerial(2);
SemaphoreHandle_t rcMutex;
SemaphoreHandle_t alarmMutex;
hw_timer_t *stepTimer = NULL;

void IRAM_ATTR onStepTimer() {
    if (!motorRunning) return;

    if(currentSteps >= targetSteps
      || (absolutePositionSteps >= maxAbsoluteSteps && currentSteeringDirection == 1)
      || (absolutePositionSteps <= -maxAbsoluteSteps && currentSteeringDirection == -1)) {
        motorRunning = false;
        timerAlarmDisable(stepTimer);
        return;
    }

    // Fast pulse toggle
    GPIO.out_w1ts = (1 << DRIVER_OUT_PUL_PIN);
    delayMicroseconds(3);
    GPIO.out_w1tc = (1 << DRIVER_OUT_PUL_PIN);

    currentSteps++;
    if(currentSteeringDirection == 1) {
      absolutePositionSteps++;
    } else if (currentSteeringDirection == -1) {
      absolutePositionSteps--;
    }
}

void startSteeringDriverMove(long steps, uint32_t frequency);
void readMavlinkFromFc(void *pvParameters);
void readAlarmState(void *pvParameters);
void processSteeringControlSignal(uint16_t steeringValue);
void processAlarmState();

void enableDriver() {
  digitalWrite(DRIVER_OUT_ENA_PIN, HIGH);
}

void disableDriver() {
  digitalWrite(DRIVER_OUT_ENA_PIN, LOW);
}

void setup() {
  pinMode(DRIVER_OUT_PUL_PIN, OUTPUT);
  pinMode(DRIVER_OUT_DIR_PIN, OUTPUT);
  digitalWrite(DRIVER_OUT_DIR_PIN, HIGH); // set direction
  pinMode(DRIVER_IN_ALM_PIN, INPUT);
  pinMode(DRIVER_IN_PEND_PIN, INPUT);
  pinMode(DRIVER_OUT_ENA_PIN, OUTPUT);
  enableDriver();


  rcMutex = xSemaphoreCreateMutex();
  fcSerial.begin(460800, SERIAL_8N1, MAVLINK_RXD, MAVLINK_TXD);
  //todo use task queue
  xTaskCreatePinnedToCore(readMavlinkFromFc, "MAVLink RX", 4096, NULL, 2, NULL, 0);
  //todo use task queue
  alarmMutex = xSemaphoreCreateMutex();
  xTaskCreatePinnedToCore(readAlarmState, "Read Alarm", 2048, NULL, 1, NULL, 0);

  stepTimer = timerBegin(0, 80, true);
  timerAttachInterrupt(stepTimer, &onStepTimer, true);



  Serial.begin(115200);
}

void loop() {
  processAlarmState();

  uint16_t local[18];
  if(xSemaphoreTake(rcMutex, 2)) {
    memcpy(local, rcChannels, sizeof(local));
    xSemaphoreGive(rcMutex);
  } else {
    return;
  }

  processSteeringControlSignal(local[STEERING_INPUT_CH]);
}

void readMavlinkFromFc(void *pvParameters) {
  mavlink_message_t msg;
  mavlink_status_t status;

  while(true) {
    while(fcSerial.available()) {
      uint8_t c = fcSerial.read();
      if (mavlink_parse_char(MAVLINK_COMM_0, c, &msg, &status)) {
        if(msg.msgid == MAVLINK_MSG_ID_RC_CHANNELS) {
            mavlink_rc_channels_t rc;
            mavlink_msg_rc_channels_decode(&msg, &rc);
            if (xSemaphoreTake(rcMutex, 0) == pdTRUE) {
              rcChannels[0]  = rc.chan1_raw;
              rcChannels[1]  = rc.chan2_raw;
              rcChannels[2]  = rc.chan3_raw;
              rcChannels[3]  = rc.chan4_raw;
              rcChannels[4]  = rc.chan5_raw;
              rcChannels[5]  = rc.chan6_raw;
              rcChannels[6]  = rc.chan7_raw;
              rcChannels[7]  = rc.chan8_raw;
              xSemaphoreGive(rcMutex);
            }

            lastRcUpdateMs = millis();
        }
      }
    }
    vTaskDelay(1);
  }
}

void readAlarmState(void *pvParameters) {
  while (true) {
    int sum = 0;
    for(int i = 0; i < 10; i++) {
      sum += analogRead(DRIVER_IN_ALM_PIN);
      delay(5);
    }
    int res = sum / 10;

    if(xSemaphoreTake(alarmMutex, 0) == pdTRUE) {
      if(res == 4095) {
        isAlarmRaised = true;
        Serial.println(res);
      } else {
        isAlarmRaised = false;
      }
      xSemaphoreGive(alarmMutex);
    }
    vTaskDelay(5);
  }
}

void startSteeringDriverMove(long steps, uint32_t frequency) {
  targetSteps = steps;
  currentSteps = 0;

  uint32_t timerInterval = 1000000 / frequency;

  timerAlarmWrite(stepTimer, timerInterval, true);
  timerAlarmEnable(stepTimer);

  motorRunning = true;
}

void processSteeringControlSignal(uint16_t steeringValue) {
  targetPositionSteps = map(steeringValue, FC_MIN_PULSE, FC_MAX_PULSE, -maxAbsoluteSteps, maxAbsoluteSteps);
  long stepsToMove = abs(targetPositionSteps - absolutePositionSteps);
  // Serial.println(steeringValue);
  
  if(targetPositionSteps > absolutePositionSteps) {
    currentSteeringDirection = 1;
    digitalWrite(DRIVER_OUT_DIR_PIN, HIGH);
  } else if(targetPositionSteps < absolutePositionSteps) {
    currentSteeringDirection = -1;
    digitalWrite(DRIVER_OUT_DIR_PIN, LOW);
  } else {
    stepsToMove = 0;
  }

  startSteeringDriverMove(stepsToMove, DRIVER_FREQ_HZ);
}

void processAlarmState() {
   if(xSemaphoreTake(alarmMutex, 2)) {
    if(isAlarmRaised) {
      motorRunning = false;
      disableDriver();
      delay(200);
      motorRunning = true;
      enableDriver();
      isAlarmRaised = false;      
    }

    xSemaphoreGive(alarmMutex);
  } else {
    return;
  }
}