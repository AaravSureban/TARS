#include "main.h"

/* Pin assignments*/
#define ACT_PWM_Pin              GPIO_PIN_6
#define ACT_PWM_GPIO_Port        GPIOA
#define ACT_DIR_Pin              GPIO_PIN_3
#define ACT_DIR_GPIO_Port        GPIOC
#define ACT_SLEEP_N_Pin          GPIO_PIN_5
#define ACT_SLEEP_N_GPIO_Port    GPIOC
#define ACT_FAULT_N_Pin          GPIO_PIN_4
#define ACT_FAULT_N_GPIO_Port    GPIOC
#define SERVO_LEFT_OE_N_Pin      GPIO_PIN_0
#define SERVO_RIGHT_OE_N_Pin     GPIO_PIN_1

/* Stages of the walk sequence*/
typedef enum
{
  WALK_STARTUP,
  WALK_HOME,
  WALK_SERVOS_BACKWARD,
  WALK_EXTEND,
  WALK_SERVOS_FORWARD,
  WALK_RETRACT,
  WALK_COMPLETE,
  WALK_STOPPED
} WalkStage;

/* Possible results of a run */
typedef enum
{
  WALK_PENDING = 0,
  WALK_OK = 1,
  WALK_SERVO_LINK_ERROR = 2,
  WALK_SERVO_SEND_ERROR = 3,
  WALK_DRIVER_FAULT = 4,
  WALK_SERVO_MOVE_TIMEOUT = 8,
  WALK_TOF_ERROR = 9
} WalkResult;

/* Reasons the robot stopped*/
typedef enum
{
  STOP_NONE,
  STOP_OBSTACLE,
  STOP_TOF_UNAVAILABLE,
  STOP_MOTION_ERROR
} StopReason;

/* One servo with its UART and transmit enable pin */
typedef struct
{
  USART_TypeDef *uart;
  uint16_t tx_enable_pin;
  uint8_t id;
} Servo;

/* Gait settings*/
#define SERVO_ANGLE_DEG          15U
#define SERVO_SPEED_STEPS_S      1500U
#define SERVO_MOVE_COUNTS        ((SERVO_ANGLE_DEG * 4096U + 180U) / 360U)
#define LEFT_BACKWARD_REVERSE    1U
#define RIGHT_BACKWARD_REVERSE   0U
#define ACT_EXTEND_DIR           GPIO_PIN_SET
#define ACT_HOME_MS              10000U
#define ACT_EXTEND_MS            3500U
#define ACT_RETRACT_MS           3500U

/* Timing and hardware settings*/
#define STARTUP_SETTLE_MS        1000U
#define ACT_DRIVER_WAKE_MS       5U
#define ACT_PWM_PERIOD_TICKS     1000U
#define ACT_PWM_START_TICKS      200U
#define ACT_PWM_RAMP_MS          250U
#define SERVO_BAUD_RATE          1000000U
#define SERVO_UART_TIMEOUT_MS    10U
#define SERVO_MOVE_TIMEOUT_MS    3000U

/* ToF sensor settings and register addresses*/
#define TOF_ADDRESS              (0x29U << 1)
#define TOF_I2C_TIMEOUT_MS       5U
#define TOF_READY_TIMEOUT_MS     500U
#define TOF_STOP_DISTANCE_MM     120U
#define TOF_POLL_MS              25U
#define TOF_STALE_MS             2000U
#define TOF_RANGE_VALID          9
#define TOF_REG_VHV_TIMEOUT      0x0008U
#define TOF_REG_VHV_INIT         0x000BU
#define TOF_REG_CONFIG_START     0x002DU
#define TOF_REG_DATA_READY       0x0031U
#define TOF_REG_INTERRUPT_CLEAR  0x0086U
#define TOF_REG_MODE_START       0x0087U
#define TOF_REG_RANGE_STATUS     0x0089U
#define TOF_REG_DISTANCE         0x0096U
#define TOF_REG_BOOT_STATUS      0x00E5U

I2C_HandleTypeDef hi2c1;

/* Values to watch in the debugger*/
volatile int distance_mm = -1;
volatile int tof_status = -1;
volatile int tof_range_status = -1;
volatile uint32_t tof_measurements = 0;
volatile uint32_t completed_cycles = 0;
volatile int startup_home_done = 0;
volatile uint8_t stop_requested = 0;
volatile StopReason stop_reason = STOP_NONE;
volatile WalkStage walk_stage = WALK_STARTUP;
volatile WalkResult walk_result = WALK_PENDING;
volatile int walk_result_code = 0;
volatile int stop_reason_code = 0;

/* State used to poll the ToF sensor*/
static uint8_t tof_running = 0;
static uint32_t tof_last_poll_ms;
static uint32_t tof_last_measurement_ms;

/* The left servo is ID 1 on USART1 and the right servo is ID 2 on USART2*/
static Servo left_servo = {.uart = USART1, .tx_enable_pin = SERVO_LEFT_OE_N_Pin, .id = 1U};
static Servo right_servo = {.uart = USART2, .tx_enable_pin = SERVO_RIGHT_OE_N_Pin, .id = 2U};

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);

/*
 * Register defaults adapted from ST's VL53L1X Ultra Lite Driver.
 * https://github.com/stm32duino/VL53L1X/blob/main/src/vl53l1x_class.cpp
 *
 * Copyright (c) 2018 STMicroelectronics
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 * 1. Redistributions of source code must retain the above copyright notice,
 *    this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 * 3. Neither the name of STMicroelectronics nor the names of its contributors
 *    may be used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */
static const uint8_t tof_configuration[] = {
  0x00, 0x01, 0x01, 0x01, 0x02, 0x00, 0x02, 0x08,
  0x00, 0x08, 0x10, 0x01, 0x01, 0x00, 0x00, 0x00,
  0x00, 0xff, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x20, 0x0b, 0x00, 0x00, 0x02, 0x0a, 0x21,
  0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xc8,
  0x00, 0x00, 0x38, 0xff, 0x01, 0x00, 0x08, 0x00,
  0x00, 0x01, 0xcc, 0x0f, 0x01, 0xf1, 0x0d, 0x01,
  0x68, 0x00, 0x80, 0x08, 0xb8, 0x00, 0x00, 0x00,
  0x00, 0x0f, 0x89, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x01, 0x0f, 0x0d, 0x0e, 0x0e, 0x00,
  0x00, 0x02, 0xc7, 0xff, 0x9b, 0x00, 0x00, 0x00,
  0x01, 0x00, 0x00
};

/* Write one byte to a ToF register*/
static HAL_StatusTypeDef ToF_WriteByte(uint16_t reg, uint8_t value)
{
  return HAL_I2C_Mem_Write(&hi2c1, TOF_ADDRESS, reg, I2C_MEMADD_SIZE_16BIT,
                           &value, 1, TOF_I2C_TIMEOUT_MS);
}

/* Read bytes from a ToF register*/
static HAL_StatusTypeDef ToF_Read(uint16_t reg, uint8_t *data, uint16_t size)
{
  return HAL_I2C_Mem_Read(&hi2c1, TOF_ADDRESS, reg, I2C_MEMADD_SIZE_16BIT,
                          data, size, TOF_I2C_TIMEOUT_MS);
}

/* Wait until bit 0 of a ToF register is set or time out*/
static HAL_StatusTypeDef ToF_WaitForBit(uint16_t reg)
{
  uint32_t start = HAL_GetTick();
  do
  {
    uint8_t value = 0;
    HAL_StatusTypeDef status = ToF_Read(reg, &value, 1);
    if (status != HAL_OK)
      return status;
    if (value & 1U)
      return HAL_OK;
    HAL_Delay(5);
  } while (HAL_GetTick() - start < TOF_READY_TIMEOUT_MS);
  return HAL_TIMEOUT;
}

/* Set up the ToF and start continuous ranging*/
static HAL_StatusTypeDef ToF_Start(void)
{
  HAL_StatusTypeDef status = ToF_WaitForBit(TOF_REG_BOOT_STATUS);

  /* Load the default settings with ranging stopped*/
  if (status == HAL_OK)
    status = ToF_WriteByte(TOF_REG_MODE_START, 0x00);
  for (uint16_t i = 0; status == HAL_OK && i < sizeof(tof_configuration); i++)
    status = ToF_WriteByte(TOF_REG_CONFIG_START + i, tof_configuration[i]);

  /* Take one reading so the sensor can calibrate itself*/
  if (status == HAL_OK)
    status = ToF_WriteByte(TOF_REG_MODE_START, 0x40);
  if (status == HAL_OK)
    status = ToF_WaitForBit(TOF_REG_DATA_READY);
  if (status == HAL_OK)
    status = ToF_WriteByte(TOF_REG_INTERRUPT_CLEAR, 0x01);
  if (status == HAL_OK)
    status = ToF_WriteByte(TOF_REG_MODE_START, 0x00);

  /* Apply the final settings and start ranging again*/
  if (status == HAL_OK)
    status = ToF_WriteByte(TOF_REG_VHV_TIMEOUT, 0x09);
  if (status == HAL_OK)
    status = ToF_WriteByte(TOF_REG_VHV_INIT, 0x00);
  if (status == HAL_OK)
    status = ToF_WriteByte(TOF_REG_MODE_START, 0x40);
  return status;
}

/* Request a stop that only a reset can clear*/
static void RequestStop(StopReason reason)
{
  if (!stop_requested)
  {
    stop_reason = reason;
    stop_requested = 1U;
  }
}

/* Save a ToF reading and request a stop if it is valid and 120 mm or closer*/
static void ToF_AcceptSample(uint8_t raw_status, uint16_t mm, uint32_t now)
{
  tof_range_status = raw_status & 0x1FU;
  ++tof_measurements;
  tof_last_measurement_ms = now;
  if (tof_range_status != TOF_RANGE_VALID)
  {
    distance_mm = -1;
    return;
  }
  distance_mm = mm;
  if (mm <= TOF_STOP_DISTANCE_MM)
    RequestStop(STOP_OBSTACLE);
}

/* Check the ToF every 25 ms and stop if no reading arrives for 2 seconds*/
static void ToF_Poll(void)
{
  if (!tof_running)
    return;
  uint32_t now = HAL_GetTick();
  if (now - tof_last_poll_ms < TOF_POLL_MS)
    return;
  tof_last_poll_ms = now;

  /* Read the new result if one is ready*/
  uint8_t ready = 0;
  HAL_StatusTypeDef status = ToF_Read(TOF_REG_DATA_READY, &ready, 1U);
  if (status == HAL_OK && (ready & 1U))
  {
    uint8_t frame[TOF_REG_DISTANCE - TOF_REG_RANGE_STATUS + 2U];
    const unsigned offset = TOF_REG_DISTANCE - TOF_REG_RANGE_STATUS;
    status = ToF_Read(TOF_REG_RANGE_STATUS, frame, sizeof(frame));
    if (status == HAL_OK)
      status = ToF_WriteByte(TOF_REG_INTERRUPT_CLEAR, 1U);
    if (status == HAL_OK)
      ToF_AcceptSample(frame[0], ((uint16_t)frame[offset] << 8) | frame[offset + 1U],
                       HAL_GetTick());
  }

  /* Record errors and stop if the readings are too old*/
  tof_status = status;
  if (status != HAL_OK)
    distance_mm = -1;
  if (HAL_GetTick() - tof_last_measurement_ms >= TOF_STALE_MS)
    RequestStop(STOP_TOF_UNAVAILABLE);
}

/* Wait while still checking the ToF*/
static void MonitoredDelay(uint32_t ms)
{
  uint32_t start = HAL_GetTick();
  do
  {
    ToF_Poll();
    HAL_Delay(1U);
  } while (HAL_GetTick() - start < ms);
}

/* Wait up to 2 seconds for a new ToF reading and stop if none comes*/
static uint8_t ToF_WaitFresh(void)
{
  const uint32_t before = tof_measurements;
  const uint32_t started = HAL_GetTick();
  while (!stop_requested && tof_measurements == before &&
         HAL_GetTick() - started < TOF_STALE_MS)
    MonitoredDelay(5U);
  if (tof_measurements == before)
    RequestStop(STOP_TOF_UNAVAILABLE);
  return tof_measurements != before;
}

/* Set up a servo UART with the transmit signal inverted to match the board*/
static uint8_t Servo_UART_Configure(USART_TypeDef *uart, uint32_t baud)
{
  uart->CR1 = 0U;
  uart->CR2 = USART_CR2_TXINV;
  uart->CR3 = USART_CR3_OVRDIS;
  uart->PRESC = 0U;
  uart->BRR = (HAL_RCC_GetPCLK1Freq() + baud / 2U) / baud;
  uart->RQR = USART_RQR_RXFRQ;
  uart->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF |
              USART_ICR_ORECF | USART_ICR_TCCF;
  uart->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;

  /* Wait for the UART to turn on*/
  uint32_t start = HAL_GetTick();
  while ((uart->ISR & (USART_ISR_TEACK | USART_ISR_REACK)) !=
         (USART_ISR_TEACK | USART_ISR_REACK))
    if (HAL_GetTick() - start >= SERVO_UART_TIMEOUT_MS)
      return 0;
  return 1;
}

/* Wait for a UART flag or time out*/
static uint8_t Servo_WaitFlag(USART_TypeDef *uart, uint32_t flag, uint32_t start)
{
  while ((uart->ISR & flag) == 0U)
    if (HAL_GetTick() - start >= SERVO_UART_TIMEOUT_MS)
      return 0;
  return 1;
}

/* Send a packet to a servo and then release the line*/
static uint8_t Servo_Transmit(const Servo *servo, const uint8_t *packet, uint16_t size)
{
  USART_TypeDef *uart = servo->uart;
  uint32_t start = HAL_GetTick();
  uint8_t sent = 1U;

  uart->RQR = USART_RQR_RXFRQ;
  uart->ICR = USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF |
              USART_ICR_ORECF | USART_ICR_TCCF;
  HAL_GPIO_WritePin(GPIOA, servo->tx_enable_pin, GPIO_PIN_RESET);
  for (uint16_t i = 0; i < size && sent; ++i)
  {
    sent = Servo_WaitFlag(uart, USART_ISR_TXE_TXFNF, start);
    if (sent)
      uart->TDR = packet[i];
  }
  if (sent)
    sent = Servo_WaitFlag(uart, USART_ISR_TC, start);
  uart->RQR = USART_RQR_RXFRQ;
  uart->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
  HAL_GPIO_WritePin(GPIOA, servo->tx_enable_pin, GPIO_PIN_SET);
  return sent;
}

/* Send a request to a servo and check that the reply is valid*/
static uint8_t Servo_Request(Servo *servo, const uint8_t *request, uint8_t request_size,
                             uint8_t *data, uint8_t count)
{
  uint8_t reply[10] = {0};
  uint8_t length = 0;
  const uint8_t expected = count + 6U;
  const uint8_t broadcast = request[2] == 0xFEU;

  if (!Servo_Transmit(servo, request, request_size))
    return 0;

  /* Collect the reply bytes*/
  uint32_t started = HAL_GetTick();
  while (length < expected && HAL_GetTick() - started < SERVO_UART_TIMEOUT_MS)
    if (servo->uart->ISR & USART_ISR_RXNE_RXFNE)
      reply[length++] = (uint8_t)servo->uart->RDR;
  if (length != expected)
    return 0;

  /* Check every field of the reply*/
  uint8_t sum = 0;
  for (uint8_t i = 2; i < count + 5U; ++i)
    sum = (uint8_t)(sum + reply[i]);
  if (reply[0] != 0xFF || reply[1] != 0xFF ||
      (broadcast ? reply[2] >= 0xFEU : reply[2] != request[2]) ||
      reply[3] != count + 2U || reply[count + 5U] != (uint8_t)~sum ||
      reply[4] != 0)
    return 0;

  /* Save the servo ID if this was a broadcast ping*/
  if (broadcast)
    servo->id = reply[2];
  for (uint8_t i = 0; i < count; ++i)
    data[i] = reply[i + 5U];
  return 1;
}

/* Read bytes from a servo register*/
static uint8_t Servo_Read(Servo *servo, uint8_t address, uint8_t *data, uint8_t count)
{
  uint8_t request[8] = {0xFF, 0xFF, servo->id, 0x04, 0x02, address, count, 0};
  request[7] = (uint8_t)~(servo->id + 0x04U + 0x02U + address + count);
  return Servo_Request(servo, request, sizeof(request), data, count);
}

/* Write bytes to a servo register*/
static uint8_t Servo_Write(const Servo *servo, uint8_t address, const uint8_t *data, uint8_t count)
{
  uint8_t packet[14] = {0xFF, 0xFF, servo->id, count + 3U, 0x03, address};
  uint8_t sum = 0;
  for (uint8_t i = 0; i < count; ++i)
    packet[6U + i] = data[i];
  for (uint8_t i = 2; i < count + 6U; ++i)
    sum = (uint8_t)(sum + packet[i]);
  packet[count + 6U] = (uint8_t)~sum;
  return Servo_Transmit(servo, packet, count + 7U);
}

/* Check if the servo is in step mode and return 0 if it does not answer*/
static uint8_t Servo_ReadStepMode(Servo *servo, uint8_t *is_step_mode)
{
  uint8_t limits[4], resolution, mode;
  if (!Servo_Read(servo, 9U, limits, 4U) ||
      !Servo_Read(servo, 30U, &resolution, 1U) ||
      !Servo_Read(servo, 33U, &mode, 1U))
    return 0;
  *is_step_mode = limits[0] == 0U && limits[1] == 0U && limits[2] == 0U &&
                  limits[3] == 0U && resolution == 1U && mode == 3U;
  return 1;
}

/* Put the servo in step mode if it is not already*/
static uint8_t Servo_EnsureStepMode(Servo *servo)
{
  const uint8_t unlock = 0U, lock = 1U, resolution = 1U, step_mode = 3U;
  const uint8_t zero_limits[4] = {0, 0, 0, 0};
  uint8_t is_step_mode = 0U;

  if (!Servo_ReadStepMode(servo, &is_step_mode))
    return 0;
  if (is_step_mode)
    return 1;

  /* Unlock the EEPROM and save the step mode settings*/
  uint8_t ok = Servo_Write(servo, 55U, &unlock, 1U);
  HAL_Delay(10);
  ok = ok && Servo_Write(servo, 9U, zero_limits, 4U);
  HAL_Delay(10);
  ok = ok && Servo_Write(servo, 30U, &resolution, 1U);
  HAL_Delay(10);
  ok = ok && Servo_Write(servo, 33U, &step_mode, 1U);
  HAL_Delay(10);
  ok = Servo_Write(servo, 55U, &lock, 1U) && ok;
  HAL_Delay(10);

  /* Read the settings back to confirm them*/
  return ok && Servo_ReadStepMode(servo, &is_step_mode) && is_step_mode;
}

/* Turn the servo 15 degrees in either direction*/
static uint8_t Servo_MoveRelative(const Servo *servo, uint8_t reverse)
{
  uint16_t goal = SERVO_MOVE_COUNTS | (reverse ? 0x8000U : 0U);
  uint8_t data[7] = {
    10U,
    (uint8_t)(goal & 0xFFU), (uint8_t)(goal >> 8),
    0U, 0U,
    (uint8_t)(SERVO_SPEED_STEPS_S & 0xFFU), (uint8_t)(SERVO_SPEED_STEPS_S >> 8)
  };
  return Servo_Write(servo, 41U, data, sizeof(data));
}

/* Find the ID of the servo on this port*/
static uint8_t Servo_FindId(Servo *servo, uint8_t preferred_id)
{
  for (uint8_t attempt = 0; attempt < 2U; ++attempt)
  {
    uint8_t reported_id;
    servo->id = attempt == 0U ? preferred_id : 3U - preferred_id;
    if (Servo_Read(servo, 5U, &reported_id, 1U) && reported_id == servo->id)
      return 1;
  }
  const uint8_t ping[] = {0xFF, 0xFF, 0xFE, 0x02, 0x01, 0xFE};
  return Servo_Request(servo, ping, sizeof(ping), NULL, 0U);
}

/* Try each baud rate until the servo answers and then set step mode*/
static uint8_t Servo_Prepare(Servo *servo)
{
  static const uint32_t baud_rates[] = {
    SERVO_BAUD_RATE, 115200U, 500000U, 250000U, 128000U, 76800U, 57600U, 38400U
  };
  const uint8_t preferred_id = servo->id;

  for (uint8_t i = 0; i < sizeof(baud_rates) / sizeof(baud_rates[0]); ++i)
  {
    if (!Servo_UART_Configure(servo->uart, baud_rates[i]))
      return 0;
    if (Servo_FindId(servo, preferred_id))
      return Servo_EnsureStepMode(servo);
  }
  return 0;
}

/* Turn both arms 15 degrees backward or forward*/
static uint8_t Servos_Move(uint8_t backward)
{
  uint8_t left_reverse = backward ? LEFT_BACKWARD_REVERSE : !LEFT_BACKWARD_REVERSE;
  uint8_t right_reverse = backward ? RIGHT_BACKWARD_REVERSE : !RIGHT_BACKWARD_REVERSE;
  return Servo_MoveRelative(&left_servo, left_reverse) &&
         Servo_MoveRelative(&right_servo, right_reverse);
}

/* Wait for both servos to stop moving or time out after 3 seconds*/
static WalkResult Servos_WaitStopped(void)
{
  uint32_t started = HAL_GetTick();
  uint8_t idle_samples = 0U;
  while (HAL_GetTick() - started < SERVO_MOVE_TIMEOUT_MS)
  {
    uint8_t left_moving, right_moving;
    if (!Servo_Read(&left_servo, 66U, &left_moving, 1U) ||
        !Servo_Read(&right_servo, 66U, &right_moving, 1U))
      return WALK_SERVO_LINK_ERROR;
    idle_samples = (left_moving == 0U && right_moving == 0U) ? idle_samples + 1U : 0U;
    if (idle_samples >= 2U)
      return WALK_OK;
    MonitoredDelay(5U);
  }
  return WALK_SERVO_MOVE_TIMEOUT;
}

/* Start 1 kHz PWM on PA6 using TIM3*/
static void Actuator_PWM_Init(void)
{
  GPIO_InitTypeDef pin = {0};
  __HAL_RCC_TIM3_CLK_ENABLE();
  TIM3->PSC = 15U;
  TIM3->ARR = ACT_PWM_PERIOD_TICKS - 1U;
  TIM3->CCR1 = 0U;
  TIM3->CCMR1 = TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1PE;
  TIM3->CCER = TIM_CCER_CC1E;
  TIM3->EGR = TIM_EGR_UG;
  TIM3->CR1 = TIM_CR1_CEN;

  /* Connect PA6 to the timer*/
  pin.Pin = ACT_PWM_Pin;
  pin.Mode = GPIO_MODE_AF_PP;
  pin.Alternate = GPIO_AF1_TIM3;
  HAL_GPIO_Init(ACT_PWM_GPIO_Port, &pin);
}

/* Set the PWM to zero which brakes the motor*/
static void Actuator_Stop(void)
{
  TIM3->CCR1 = 0U;
  TIM3->EGR = TIM_EGR_UG;
}

/* Drive the actuator in one direction for a set time*/
static WalkResult Actuator_Move(uint8_t extend, uint32_t duration_ms)
{
  GPIO_PinState retract_dir = (ACT_EXTEND_DIR == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;
  WalkResult result = WALK_OK;

  /* Do not start if the driver reports a fault*/
  Actuator_Stop();
  if (HAL_GPIO_ReadPin(ACT_FAULT_N_GPIO_Port, ACT_FAULT_N_Pin) == GPIO_PIN_RESET)
    return WALK_DRIVER_FAULT;
  HAL_GPIO_WritePin(ACT_DIR_GPIO_Port, ACT_DIR_Pin, extend ? ACT_EXTEND_DIR : retract_dir);

  /* Ramp up the PWM and run until the time is up or a fault occurs*/
  uint32_t started = HAL_GetTick();
  for (;;)
  {
    ToF_Poll();
    uint32_t elapsed = HAL_GetTick() - started;
    if (HAL_GPIO_ReadPin(ACT_FAULT_N_GPIO_Port, ACT_FAULT_N_Pin) == GPIO_PIN_RESET)
    {
      result = WALK_DRIVER_FAULT;
      break;
    }
    if (elapsed >= duration_ms)
      break;
    uint32_t ramp = (elapsed < ACT_PWM_RAMP_MS) ? elapsed : ACT_PWM_RAMP_MS;
    TIM3->CCR1 = ACT_PWM_START_TICKS +
                 (ACT_PWM_PERIOD_TICKS - ACT_PWM_START_TICKS) * ramp / ACT_PWM_RAMP_MS;
    HAL_Delay(1);
  }

  Actuator_Stop();
  return result;
}

/* Do one full step of the walk*/
static WalkResult RunWalk(void)
{
  WalkResult result;

  walk_stage = WALK_SERVOS_BACKWARD;
  if (!Servos_Move(1U))
    return WALK_SERVO_SEND_ERROR;

  walk_stage = WALK_EXTEND;
  if ((result = Actuator_Move(1U, ACT_EXTEND_MS)) != WALK_OK)
    return result;

  walk_stage = WALK_SERVOS_FORWARD;
  if (!Servos_Move(0U))
    return WALK_SERVO_SEND_ERROR;

  walk_stage = WALK_RETRACT;
  if ((result = Actuator_Move(0U, ACT_RETRACT_MS)) != WALK_OK)
    return result;

  if ((result = Servos_WaitStopped()) != WALK_OK)
    return result;
  walk_stage = WALK_COMPLETE;
  return WALK_OK;
}

/* Set up both servos and keep walking until a stop is requested*/
static WalkResult RunUntilObstacle(void)
{
  if (!Servo_Prepare(&left_servo) | !Servo_Prepare(&right_servo))
    return WALK_SERVO_LINK_ERROR;

  while (ToF_WaitFresh() && !stop_requested)
  {
    WalkResult result = RunWalk();
    if (result != WALK_OK)
      return result;
    ++completed_cycles;
  }
  return stop_reason == STOP_OBSTACLE ? WALK_OK : WALK_TOF_ERROR;
}

/* Home the actuator and then start the sensors and walk*/
static WalkResult StartupHomeAndWalk(void)
{
  /* Wake the driver and retract for 10 seconds*/
  HAL_GPIO_WritePin(ACT_SLEEP_N_GPIO_Port, ACT_SLEEP_N_Pin, GPIO_PIN_SET);
  HAL_Delay(ACT_DRIVER_WAKE_MS);
  walk_stage = WALK_HOME;
  WalkResult result = Actuator_Move(0U, ACT_HOME_MS);
  if (result != WALK_OK)
    return result;
  startup_home_done = 1;

  /* Start the I2C bus and both servo UARTs*/
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();

  /* Start the ToF and do not walk without it*/
  tof_status = HAL_I2C_IsDeviceReady(&hi2c1, TOF_ADDRESS, 3U, 20U);
  if (tof_status == HAL_OK)
    tof_status = ToF_Start();
  if (tof_status != HAL_OK)
  {
    RequestStop(STOP_TOF_UNAVAILABLE);
    return WALK_TOF_ERROR;
  }
  tof_running = 1U;
  tof_last_measurement_ms = HAL_GetTick();
  tof_last_poll_ms = HAL_GetTick() - TOF_POLL_MS;

  return RunUntilObstacle();
}

int main(void)
{
  /* Set up the clock and pins and let the power settle*/
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  Actuator_PWM_Init();
  HAL_Delay(STARTUP_SETTLE_MS);

  /* Run the program once. */
  walk_result = StartupHomeAndWalk();
  Actuator_Stop();

  /* Save the stop reason for the debugger*/
  if (walk_result == WALK_OK || walk_result == WALK_TOF_ERROR)
    walk_stage = WALK_STOPPED;
  else
  {
    stop_reason = STOP_MOTION_ERROR;
    stop_requested = 1U;
  }
  walk_result_code = (int)walk_result;
  stop_reason_code = (int)stop_reason;

  /* Stay stopped until reset*/
  while (1)
    MonitoredDelay(10U);
}

/* Run from the internal clock*/
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /* Turn on the internal oscillator*/
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    Error_Handler();

  /* Run the CPU and buses from it*/
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
    Error_Handler();
}

/* Set up USART1 on PA9 and PA10 for the left servo*/
static void MX_USART1_UART_Init(void)
{
  GPIO_InitTypeDef pin = {0};

  /* Turn off the USB pull downs on these pins*/
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  SET_BIT(SYSCFG->CFGR1, SYSCFG_CFGR1_UCPD1_STROBE);

  /* Connect the pins to the UART and start it*/
  __HAL_RCC_USART1_CLK_ENABLE();
  MODIFY_REG(RCC->CCIPR, RCC_CCIPR_USART1SEL, 0U);
  pin.Pin = GPIO_PIN_9 | GPIO_PIN_10;
  pin.Mode = GPIO_MODE_AF_PP;
  pin.Speed = GPIO_SPEED_FREQ_HIGH;
  pin.Alternate = GPIO_AF1_USART1;
  HAL_GPIO_Init(GPIOA, &pin);
  if (!Servo_UART_Configure(USART1, SERVO_BAUD_RATE))
    Error_Handler();
}

/* Set up USART2 on PA2 and PA3 for the right servo*/
static void MX_USART2_UART_Init(void)
{
  GPIO_InitTypeDef pin = {0};
  __HAL_RCC_USART2_CLK_ENABLE();
  MODIFY_REG(RCC->CCIPR, RCC_CCIPR_USART2SEL, 0U);
  pin.Pin = GPIO_PIN_2 | GPIO_PIN_3;
  pin.Mode = GPIO_MODE_AF_PP;
  pin.Speed = GPIO_SPEED_FREQ_HIGH;
  pin.Alternate = GPIO_AF1_USART2;
  HAL_GPIO_Init(GPIOA, &pin);
  if (!Servo_UART_Configure(USART2, SERVO_BAUD_RATE))
    Error_Handler();
}

/* Set up I2C1 on PB6 and PB7 for the sensors*/
static void MX_I2C1_Init(void)
{
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00503D58;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK ||
      HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK ||
      HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
    Error_Handler();
}

/* Set up the actuator and servo pins*/
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /* Start the actuator pins low so the driver stays asleep*/
  HAL_GPIO_WritePin(ACT_PWM_GPIO_Port, ACT_PWM_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOC, ACT_DIR_Pin | ACT_SLEEP_N_Pin, GPIO_PIN_RESET);
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pin = ACT_PWM_Pin;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = ACT_DIR_Pin | ACT_SLEEP_N_Pin;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* Start with both servo transmitters turned off*/
  HAL_GPIO_WritePin(GPIOA, SERVO_LEFT_OE_N_Pin | SERVO_RIGHT_OE_N_Pin, GPIO_PIN_SET);
  GPIO_InitStruct.Pin = SERVO_LEFT_OE_N_Pin | SERVO_RIGHT_OE_N_Pin;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* Set the driver fault pin as an input with a pull up*/
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Pin = ACT_FAULT_N_Pin;
  HAL_GPIO_Init(ACT_FAULT_N_GPIO_Port, &GPIO_InitStruct);
}

/* Stop here if something fatal happens*/
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif
