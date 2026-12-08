#include <Arduino.h>
#include <stm32g4xx_hal.h>
#include <SimpleFOC.h>
#include <encoders/calibrated/CalibratedSensor.h>
#include <ACANFD_STM32.h>

#include "config.h"
#include "pins.h"
#include "can_protocol.h"
#include "fixed_sensor.h"

#include <ACANFD_STM32.h>
#include <ACANFD_STM32_CANMessage.h>

#define FOC_LOOP_HZ            5000u
#define TX_RATE_HZ               50u
#define CAN_BITRATE          (500u * 1000u)
#define CAN_COMMAND_TIMEOUT_MS  250u
#define ENABLE_COMMAND_TIMEOUT    0    // 1 pour stop quand timeout
#define CAN_FRAME_TYPE CANFDMessage::CANFD_NO_BIT_RATE_SWITCH  // or CAN_DATA for vcan

StepperMotor motor = StepperMotor(50);
StepperDriver4PWM driver = StepperDriver4PWM(A_IN1_PIN, A_IN2_PIN, B_IN1_PIN, B_IN2_PIN, A_SLEEP_PIN, B_SLEEP_PIN);
MagneticSensorSPI sensor = MagneticSensorSPI(AS5047_SPI, SPI_CS_PIN);
foc_node_cfg node_cfg;
FixedCalibratedSensor* sensor_calibrated = nullptr;
SPIClass SPI_3(SPI_MOSI_PIN, SPI_MISO_PIN, SPI_CLK_PIN);
TIM_HandleTypeDef htim4_;

Commander command = Commander(Serial);
void doMotor(char* cmd) { command.motor(&motor, cmd); }

static volatile uint8_t g_mode = FOC_MODE_IDLE;
static volatile float   g_target = 0.0f;
static volatile bool    g_enabled = false;

static float g_zero_offset = 0.0f;

static volatile uint32_t g_loop_us_max = 0;
static uint32_t g_last_command_ms = 0;

// INA241A4 (100 V/V, 10 mOhm) -> 1.0 V/A
#define OC_TRIP_A  1.8f
static float g_ia = 0.0f;
static float g_ib = 0.0f;
static bool  g_oc_fault = false;

HardwareTimer* focTimer = nullptr;

static void focLoopISR() {
  const uint32_t t0 = micros();
  motor.target = g_enabled ? g_target : 0.0f;
  motor.loopFOC();
  motor.move();

  // Stand-still: at a zero velocity target, once the filtered velocity is
  // small, stop integrating and apply zero voltage.
  if (g_enabled && g_mode == FOC_MODE_VELOCITY && fabsf(g_target) < 0.02f) {
    motor.LPF_velocity.Tf = 0.05f;
    if (fabsf(motor.shaft_velocity) < 0.12f) {
      motor.PID_velocity.reset();
      motor.current_sp = 0.0f;
    }
  } else {
    motor.LPF_velocity.Tf = 0.01f;
  }

  const uint32_t dt = micros() - t0;
  if (dt > g_loop_us_max) g_loop_us_max = dt;
}

static bool sendFrame(uint8_t cmd, const void* payload, uint8_t len) {
  CANFDMessage msg;
  msg.ext  = false;
  msg.type = CAN_FRAME_TYPE;
  msg.id   = foc_can_id(node_cfg.motor_id, cmd);
  msg.len  = len;
  memcpy(msg.data, payload, len);
  return fdcan2.tryToSendReturnStatusFD(msg) == 0;
}

static void applySetTarget(const foc_set_target_t& t) {
  if (t.flags & FOC_FLAG_SET_ZERO) g_zero_offset = motor.shaft_angle;

  if (t.flags & FOC_FLAG_CLEAR_FAULTS) {
    if (g_enabled) { motor.disable(); g_enabled = false; }
    g_mode = FOC_MODE_IDLE;
    g_oc_fault = false;
  }

  if (t.mode == FOC_MODE_VELOCITY || t.mode == FOC_MODE_POSITION) {
    if (t.mode != g_mode) {
      motor.controller = (t.mode == FOC_MODE_POSITION) ? MotionControlType::angle
                                                       : MotionControlType::velocity;
      g_mode = t.mode;
    }
    if (t.limit > 0) {
      const float lim = t.limit * 0.01f;
      if (t.mode == FOC_MODE_POSITION) {
        motor.updateVelocityLimit(_constrain(lim, 1.0f, 60.0f));
      } else if (lim <= 3.0f) {
        motor.updateCurrentLimit(_constrain(lim, 0.1f, 2.0f));
      }
    }
    g_target = (t.mode == FOC_MODE_POSITION) ? (t.target + g_zero_offset) : t.target;

    // Enable/disable only on an edge: motor.enable() resets the PIDs and
    // forces PWM to zero, so calling it on every set-point frame kicks the
    // motor at the command rate.
    const bool want = (t.flags & FOC_FLAG_ENABLE) != 0;
    if (want && !g_enabled) {
      motor.LPF_velocity  = motor.LPF_velocity.Tf;
      motor.LPF_current_q = motor.LPF_current_q.Tf;
      motor.enable();
      g_enabled = true;
    } else if (!want && g_enabled) {
      motor.disable();
      g_enabled = false;
    }
  } else {
    g_mode = FOC_MODE_IDLE;
    g_target = 0.0f;
    if (g_enabled) { motor.disable(); g_enabled = false; }
  }
  g_last_command_ms = millis();
}

static void handleCan() {
  CANFDMessage msg;

  while (fdcan2.receiveFD0(msg)) {
    if (msg.ext) continue;
    if (!foc_id_is_ours(msg.id)) continue;
    if (foc_id_node(msg.id) != node_cfg.motor_id) continue;
    if (foc_id_cmd(msg.id) == FOC_CMD_SET_TARGET &&
        msg.len >= sizeof(foc_set_target_t)) {
      foc_set_target_t t;
      memcpy(&t, msg.data, sizeof(t));
      applySetTarget(t);
    }
  }

#if ENABLE_COMMAND_TIMEOUT
  if (g_enabled && (millis() - g_last_command_ms) > CAN_COMMAND_TIMEOUT_MS) {
    g_enabled = false;
    g_mode = FOC_MODE_IDLE;
    motor.disable();
  }
#endif
}

static void sendFeedback() {
  static uint32_t next_ms = 0;
  const uint32_t now = millis();
  if ((int32_t)(now - next_ms) < 0) return;
  next_ms = now + (1000u / TX_RATE_HZ);

  foc_state_t st;
  st.pos = motor.shaft_angle - g_zero_offset;
  st.vel = motor.shaft_velocity;

  foc_status_t status;
  status.mode = g_mode;
  status.flags = (g_enabled ? FOC_STATUS_ENABLED : 0)
               | (digitalRead(A_FAULT_PIN) ? 0 : FOC_STATUS_FAULT_A)
               | (digitalRead(B_FAULT_PIN) ? 0 : FOC_STATUS_FAULT_B)
               | (g_oc_fault ? FOC_STATUS_OC : 0);
  status.loop_us = min<uint32_t>((uint32_t)g_loop_us_max, 65535u);
  status.voltage_q = motor.voltage.q;
  g_loop_us_max = 0;

  sendFrame(FOC_CMD_STATE, &st, sizeof(st));
  sendFrame(FOC_CMD_STATUS, &status, sizeof(status));
}

// INA241A4 (100 V/V, 10 mOhm) -> 1.0 V/A.  Change 1.0f to 2.0f for the A3.
static void readCurrentSense() {
  static uint32_t next = 0;
  if ((int32_t)(millis() - next) < 0) return;
  next += 10;  // 100 Hz
  g_ia = ((float)analogRead(A_SNS_PIN) * 3.3f / 4095.0f - 1.65f) * 1.0f;
  g_ib = ((float)analogRead(B_SNS_PIN) * 3.3f / 4095.0f - 1.65f) * 1.0f;
  if (fabsf(g_ia) > OC_TRIP_A || fabsf(g_ib) > OC_TRIP_A) g_oc_fault = true;
}

// AS5047P ABI -> TIM4 CH1/CH2 (PA11/PA12, AF10), hardware x4 quadrature.
static void initABZ() {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_TIM4_CLK_ENABLE();
  GPIO_InitTypeDef gpio = {0};
  gpio.Pin = GPIO_PIN_11 | GPIO_PIN_12;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  gpio.Alternate = GPIO_AF10_TIM4;
  HAL_GPIO_Init(GPIOA, &gpio);
  TIM_Encoder_InitTypeDef enc = {0};
  enc.EncoderMode = TIM_ENCODERMODE_TI12;
  enc.IC1Polarity = TIM_ICPOLARITY_RISING; enc.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  enc.IC1Prescaler = TIM_ICPSC_DIV1; enc.IC1Filter = 0;
  enc.IC2Polarity = TIM_ICPOLARITY_RISING; enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  enc.IC2Prescaler = TIM_ICPSC_DIV1; enc.IC2Filter = 0;
  htim4_.Instance = TIM4;
  htim4_.Init.Prescaler = 0; htim4_.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4_.Init.Period = 0xFFFF; htim4_.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4_.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Encoder_Init(&htim4_, &enc) == HAL_OK) HAL_TIM_Encoder_Start(&htim4_, TIM_CHANNEL_ALL);
}

void setup() {
  Serial.begin(115200);
  SimpleFOCDebug::enable();
  motor.useMonitoring(Serial);

  get_config(&node_cfg);
  Serial.print("node id: ");
  Serial.println(node_cfg.motor_id);

  sensor.min_elapsed_time = 0.0003;
  sensor.init(&SPI_3);
  initABZ();

  motor.linkSensor(&sensor);

  driver.voltage_power_supply = 24;
  driver.voltage_limit = 10;
  driver.init();
  motor.linkDriver(&driver);
  motor.controller = MotionControlType::velocity;
  motor.torque_controller = TorqueControlType::estimated_current;
  motor.target = 0;

  // 17HE19-2004S datasheet: 1.30 ohm, 2.40 mH, 2.0 A/phase
  motor.phase_resistance = 1.3;
  motor.axis_inductance.d = 2.4 / 1000;
  motor.axis_inductance.q = 2.4 / 1000;
  motor.KV_rating = 38;

  motor.LPF_velocity = 0.01;
  motor.PID_velocity.P = 0.1;
  motor.PID_velocity.I = 2.0;
  motor.PID_velocity.D = 0.;
  motor.PID_velocity.output_ramp = 20.0;

  motor.voltage_sensor_align = 2.0;

  motor.updateVelocityLimit(30);
  motor.updateCurrentLimit(1.5);

  motor.sensor_direction   = node_cfg.sensor_direction;
  motor.zero_electric_angle = node_cfg.zero_electric_angle;

  motor.init();

  sensor_calibrated = new FixedCalibratedSensor(sensor, CAL_LUT_LEN, node_cfg.calibrationLut);
  sensor_calibrated->voltage_calibration = 2.0;
  if (!node_cfg.calibrationLut) {
    sensor_calibrated->calibrate(motor, 60);
  }
  motor.linkSensor(sensor_calibrated);

  motor.initFOC();

  // Stay disabled until the host sends FOC_FLAG_ENABLE.
  motor.disable();

  pinMode(A_FAULT_PIN, INPUT_PULLUP);
  pinMode(B_FAULT_PIN, INPUT_PULLUP);
  pinMode(A_SNS_PIN, INPUT);
  pinMode(BTN_1_PIN, INPUT_PULLUP);
  pinMode(B_SNS_PIN, INPUT);
  analogReadResolution(12);

  ACANFD_STM32_Settings settings(CAN_BITRATE, DataBitRateFactor::x1);
  settings.mNonMatchingStandardFrameReception = ACANFD_STM32_FilterAction::REJECT;
  ACANFD_STM32_StandardFilters filters;
  filters.addClassic(foc_can_id(node_cfg.motor_id, FOC_CMD_SET_TARGET),
                     0x7FF, ACANFD_STM32_FilterAction::FIFO0);
  const uint32_t err = fdcan2.beginFD(settings, filters);
  if (err != 0) { Serial.print("FDCAN init failed: 0x"); Serial.println(err, HEX); }

  focTimer = new HardwareTimer(TIM5);
  focTimer->setOverflow(FOC_LOOP_HZ, HERTZ_FORMAT);
  focTimer->attachInterrupt(focLoopISR);
  focTimer->resume();

  command.add('M', doMotor, "Motor");
  motor.monitor_start_char = 'M';
  motor.monitor_end_char = 'M';
  command.verbose = VerboseMode::machine_readable;
  motor.monitor_downsample = 1500;

  Serial.print("Motor ready. Node id ");
  Serial.println(node_cfg.motor_id);
}

static uint32_t next_dbg = 0;
void loop() {
  command.run();
  // motor.monitor();
  handleCan();
  readCurrentSense();

  // BTN1 (PB0, active low): 5 s +2*PI rad/s, then 5 s -2*PI rad/s, then stop.
  static bool     btn_prev   = false;
  static bool     seq_active = false;
  static uint32_t seq_t0     = 0;
  const bool btn = (digitalRead(BTN_1_PIN) == LOW);
  if (btn && !btn_prev) {
    seq_t0 = millis();
    seq_active = true;
  }
  btn_prev = btn;

  if (seq_active) {
    if (g_mode != FOC_MODE_VELOCITY) {
      motor.controller = MotionControlType::velocity;
      g_mode = FOC_MODE_VELOCITY;
    }
    if (!g_enabled) {
      motor.LPF_velocity  = motor.LPF_velocity.Tf;
      motor.LPF_current_q = motor.LPF_current_q.Tf;
      motor.enable();
      g_enabled = true;
    }
    const uint32_t elapsed = millis() - seq_t0;
    if (elapsed < 5000) {
      g_target = (float)(2.0 * PI);
    } else if (elapsed < 10000) {
      g_target = -(float)(2.0 * PI);
    } else {
      g_target = 0.0f;
      motor.disable();
      g_enabled = false;
      seq_active = false;
    }
  }

  sendFeedback();

  if ((int32_t)(millis() - next_dbg) >= 0) {
    next_dbg += 500;
    // Serial.print(motor.shaft_angle, 4); Serial.print('\t');
    // Serial.println(motor.shaft_velocity, 4);
  }
}
