/**
 * Testing example code for the Lowside current sensing class
*/
#include <SimpleFOC.h>
#include "current_sense/hardware_specific/stm32/stm32_mcu.h"
#include "hal_conf_extra.h"
#include <cmath>
#include <Arduino.h>
#include <SPI.h>
#include "fault_blink.h"

// #define EN1 PC10
// #define EN2 PC11
// #define EN3 PC12
#define EN_DRIVE PB9
#define INH_A PA8
#define INH_B PA9
#define INH_C PA10

#define INL_A PB13
#define INL_B PB14
#define INL_C PB15

#define ENC_A PA15
#define ENC_B PB3
#define ENC_Z PB5

#define CSOA PA0  //Current sense ADC input for phase A
#define CSOB PA1  //Current sense ADC input for phase B
#define CSOC PA2  //Current sense ADC input for phase C

#define FAULT_N PB10
#define ARM_SENSE PC15
#define _DEUBG_LED PC14

HardwareSerial dbgSerial(PB7, PB6);  // (RX, TX) -> USART1

//FDCAN_HandleTypeDef hfdcan1;

// Bit timing: FDCAN kernel clock = PCLK1 = 170 MHz
// bitrate = 170e6 / (prescaler * (1 + seg1 + seg2))
//   1 Mbps:   prescaler 10, seg1 13, seg2 3  (17 tq, 82.4% sample point)
//   500 kbps: prescaler 20, seg1 13, seg2 3  (use this to debug)
#define NOM_PRESCALER 20



/* ==================== STM32G4 Pin Assignments ==================== */
constexpr uint32_t EDL_PIN_MOSI = PA7;
constexpr uint32_t EDL_PIN_MISO = PA6;
constexpr uint32_t EDL_PIN_SCLK = PA5;
constexpr uint32_t ELD_PIN_NCS = PA4;
constexpr uint32_t EDL_PIN_EN_DRV = PB9;
constexpr uint32_t EDL_PIN_NFAULT = PB10;

/* Dedicated SPI instance for STM32duino: SPIClass(MOSI, MISO, SCLK) */
SPIClass edlSpi(EDL_PIN_MOSI, EDL_PIN_MISO, EDL_PIN_SCLK);

/* 6EDL7151 SPI: <= 10 MHz, MSB first, Mode 1 (CPOL = 0, CPHA = 1 / falling-edge sample) */
const SPISettings EDL_SPI_SETTINGS(4000000, MSBFIRST, SPI_MODE1);

/* ==================== 6EDL7151 Register Map ====================== */
constexpr uint8_t REG_FAULT_ST = 0x00;
constexpr uint8_t REG_SUPPLY_ST = 0x02;
constexpr uint8_t REG_CP_ST = 0x06;
constexpr uint8_t REG_DEVICE_ID = 0x07;
constexpr uint8_t REG_PWM_CFG = 0x13;
constexpr uint8_t REG_DT_CFG = 0x1B;     // Dead time configuration
constexpr uint8_t REG_CSAMP_CFG = 0x1D;  // Current sense amp configuration

constexpr uint16_t EXPECTED_DEV_ID = 0x0011;

/* Dead time = 120 ns + (N * 80 ns) -> 0x09 = 840 ns, 0x08 = 760 ns */
constexpr uint8_t DT_840NS = 0x09;
constexpr uint8_t DT_1240NS = 0x0E;
constexpr uint16_t CS_GAIN_MASK = 0x0007;
constexpr uint16_t CS_GAIN_16VV = 0x0003;  // b011 = 16 V/V

constexpr uint16_t CS_GAIN_ANA_MASK = 0x0008;  // bit 3: 0 = SPI gain, 1 = analog pin
constexpr uint16_t CS_EN_MASK = 0x0070;        // bits 6:4: CSA A/B/C enable
constexpr uint16_t CS_EN_ALL = 0x0070;         // b111 = enable all 3 CSAs

constexpr uint16_t PWM_MODE_MASK = 0x0007;
constexpr uint16_t PWM_MODE_3PWM = 0x0001;
constexpr uint16_t PWM_MODE_6PWM = 0x0000;
constexpr uint16_t BRAKE_CFG_MASK = 0x0030;
constexpr uint16_t BRAKE_HIGHZ = 0x0020;

/* ==================== SPI Frame Format ==========================
 * 24-bit frame, MSB first, per datasheet Figures 49 & 50:
 *   bit 23      : C  (1 = register write, 0 = register read)
 *   bits 22..16 : A6..A0 (7-bit register address)
 *   bits 15..0  : D15..D0 (16-bit data)
 * Byte 0 = [C, A6:A0]; Byte 1 = D[15:8]; Byte 2 = D[7:0].
 * On a read, SDO is high-Z during the header and drives D15..D0
 * during clocks 8..23 of the same frame.
 * ================================================================= */
static inline uint8_t edlHeaderWrite(uint8_t addr) {
  return (uint8_t)(0x80U | (addr & 0x7FU));
}

static inline uint8_t edlHeaderRead(uint8_t addr) {
  return (uint8_t)(addr & 0x7FU);
}

/* ==================== Low-Level 24-Bit SPI ======================= */
void edlTransfer24(const uint8_t tx[3], uint8_t rx[3]) {
  edlSpi.beginTransaction(EDL_SPI_SETTINGS);
  digitalWrite(ELD_PIN_NCS, LOW);

  rx[0] = edlSpi.transfer(tx[0]);
  rx[1] = edlSpi.transfer(tx[1]);
  rx[2] = edlSpi.transfer(tx[2]);

  digitalWrite(ELD_PIN_NCS, HIGH);
  edlSpi.endTransaction();
}

void edlWriteReg(uint8_t addr, uint16_t data) {
  uint8_t tx[3] = {
    edlHeaderWrite(addr),
    (uint8_t)((data >> 8) & 0xFFU),
    (uint8_t)(data & 0xFFU)
  };
  uint8_t rx[3];
  edlTransfer24(tx, rx);
}

uint16_t edlReadReg(uint8_t addr) {
  uint8_t tx[3] = { edlHeaderRead(addr), 0x00U, 0x00U };
  uint8_t rx[3];
  edlTransfer24(tx, rx);
  return (uint16_t)(((uint16_t)rx[1] << 8) | rx[2]);
}

/* ==================== State-Machine Polling ====================== */
/* Poll DEVICE_ID (0x07) until DVDD is up and IC enters STANDBY */
bool edlWaitForStandby(uint32_t timeoutMs) {
  uint32_t start = millis();
  while ((millis() - start) < timeoutMs) {
    uint16_t id = edlReadReg(REG_DEVICE_ID);

    if (id == EXPECTED_DEV_ID) {
      return true;
    }
    _delay(200);
  }
  return false;
}

/* Poll charge pumps, supply status, and nFAULT until IC settles in DEV_ACTIVE */
bool edlWaitForActive(uint32_t timeoutMs) {
  uint32_t start = millis();
  while ((millis() - start) < timeoutMs) {
    bool nfaultHigh = (digitalRead(EDL_PIN_NFAULT) == HIGH);
    uint16_t cpSt = edlReadReg(REG_CP_ST);
    uint16_t supplySt = edlReadReg(REG_SUPPLY_ST);
    uint16_t faultSt = edlReadReg(REG_FAULT_ST);

    /* Confirm charge pumps ramped (cpSt != 0) with no latched faults.
     * For stricter gating, mask VCCLS_UVST / VCCHS_UVST in supplySt
     * and your target PVCC voltage bits in cpSt per Section 3.16. */
    (void)supplySt;
    if (nfaultHigh && (cpSt != 0U) && (faultSt == 0U)) {
      return true;
    }
    _delay(200);
  }
  return false;
}

/* ==================== Initialization Sequence ==================== */
/* Note: CE is assumed to be tied high in hardware (not controlled here). */
bool edlInit() {
  /* 1. Idle nSCS HIGH and hold EN_DRV LOW (Standby) */
  pinMode(ELD_PIN_NCS, OUTPUT);
  digitalWrite(ELD_PIN_NCS, HIGH);

  pinMode(EDL_PIN_EN_DRV, OUTPUT);
  digitalWrite(EDL_PIN_EN_DRV, LOW);

  digitalWrite(PC14, HIGH);

  pinMode(EDL_PIN_NFAULT, INPUT_PULLUP);  // Safe even if external pull-up is omitted

  /* 2. Start STM32duino SPI peripheral */
  edlSpi.begin();

  /* 3. Poll DEVICE_ID instead of a fixed 10 ms wait */
  // if (!edlWaitForStandby(50)) {
  //   dbgSerial.println("ERR: Timed out waiting for STANDBY (check power, wiring, SPI mode)");
  //   return false;
  // }

  _delay(10);
  if (!edlWaitForStandby(50)) {
    // dbgSerial.println("ERR: Timed out waiting for STANDBY (check power, wiring, SPI mode)");
    return false;
  }



  /* 4. Set dead time to 1240 ns (DT_RISE & DT_FALL in DT_CFG = 0x1B) */
  uint16_t dtTarget = ((uint16_t)DT_1240NS << 8) | DT_1240NS;
  edlWriteReg(REG_DT_CFG, dtTarget);
  if (edlReadReg(REG_DT_CFG) != dtTarget) {
    // dbgSerial.println("ERR: DT_CFG readback mismatch");
    return false;
  }

  //WRITE PWM CFG REGISTER
  /* 4b. PWM_CFG (0x13): 3PWM mode, High-Z braking */
  uint16_t pwmCfg = edlReadReg(REG_PWM_CFG);
  uint16_t pwmTarget = (pwmCfg & ~(PWM_MODE_MASK | BRAKE_CFG_MASK))
                       | PWM_MODE_3PWM
                       | BRAKE_HIGHZ;
  edlWriteReg(REG_PWM_CFG, pwmTarget);
  uint16_t pwmRead = edlReadReg(REG_PWM_CFG);
  if ((pwmRead & (PWM_MODE_MASK | BRAKE_CFG_MASK)) != (PWM_MODE_3PWM | BRAKE_HIGHZ)) {
    return false;  // PWM_CFG readback mismatch
  }
  /* 5. Read-modify-write CSAMP_CFG (0x1D): enable all 3 CSAs, use SPI gain = 16 V/V */
  uint16_t csamp = edlReadReg(REG_CSAMP_CFG);
  // dbgSerial.print("CSAMP_CFG initial = 0x");
  // dbgSerial.println(csamp, HEX);

  uint16_t csampTarget = (csamp & ~(CS_GAIN_MASK | CS_GAIN_ANA_MASK | CS_EN_MASK))
                         | CS_GAIN_16VV
                         | CS_EN_ALL;
  edlWriteReg(REG_CSAMP_CFG, csampTarget);

  uint16_t csampRead = edlReadReg(REG_CSAMP_CFG);
  // dbgSerial.print("CSAMP_CFG updated = 0x");
  // dbgSerial.println(csampRead, HEX);
  if ((csampRead & (CS_GAIN_MASK | CS_GAIN_ANA_MASK | CS_EN_MASK)) != (CS_GAIN_16VV | CS_EN_ALL)) {
    // dbgSerial.println("ERR: CSAMP_CFG readback mismatch");
    return false;
  }

  /* 6. Assert EN_DRV HIGH to start charge pumps and enter DEV_ACTIVE */
  digitalWrite(EDL_PIN_EN_DRV, HIGH);

  /* 7. Poll charge pumps and fault status instead of a fixed 5 ms wait */
  // if (!edlWaitForActive(20)) {
  //   digitalWrite(EDL_PIN_EN_DRV, LOW);
    // dbgSerial.print("ERR: Failed to enter DEV_ACTIVE. FAULT_ST=0x");
    // dbgSerial.print(edlReadReg(REG_FAULT_ST), HEX);
    // dbgSerial.print(" SUPPLY_ST=0x");
    // dbgSerial.println(edlReadReg(REG_SUPPLY_ST), HEX);
  //   return false;
  // }
  faultBlinkShow(edlReadReg(REG_FAULT_ST));
  
  _delay(5);
  if (!edlWaitForActive(20)) {
    digitalWrite(EDL_PIN_EN_DRV, LOW);
    digitalWrite(PC14, LOW);
    // dbgSerial.print("ERR: Failed to enter DEV_ACTIVE. FAULT_ST=0x");
    // dbgSerial.print(edlReadReg(REG_FAULT_ST), HEX);
    // dbgSerial.print(" SUPPLY_ST=0x");
    // dbgSerial.println(edlReadReg(REG_SUPPLY_ST), HEX);
    return false;
  }


  // dbgSerial.println("6EDL7151 in DEV_ACTIVE (840 ns dead time, 16 V/V gain).");
  return true;
}



// BLDC motor & driver instance
BLDCMotor motor = BLDCMotor(5);
//  BLDCDriver3PWM( pin_pwmA, pin_pwmB, pin_pwmC, enable (optional))
// not including enable pin here because its driven by the gate driver
BLDCDriver3PWM driver = BLDCDriver3PWM(INH_A, INH_B, INH_C);

// encoder instance
//  Encoder(int encA, int encB , int cpr, int index)
//  - encA, encB    - encoder A and B pins
//  - ppr           - impulses per rotation  (cpr=ppr*4)
//  - index pin     - (optional input)

Encoder encoder = Encoder(ENC_A, ENC_B, 2000, ENC_Z);

void doA() {
  encoder.handleA();
}
void doB() {
  encoder.handleB();
}
void doIndex() {
  encoder.handleIndex();
}

// LowsideCurrentSense constructor
//  - shunt_resistor  - shunt resistor value
//  - gain  - current-sense op-amp gain
//  - phA   - A phase adc pin
//  - phB   - B phase adc pin
//  - phC   - C phase adc pin (optional)

//LowsideCurrentSense current_sense = LowsideCurrentSense(0.01f, -10.0f, PA0, PC1, PC0);
// LowsideCurrentSense current_sense = LowsideCurrentSense(0.002f, 16.0f, PA0, PA1, PA2);
// instantiate the commander
// Commander command = Commander(dbgSerial);
// instantiate the commander
// void doTarget(char* cmd) {
//   command.scalar(&motor.target, cmd);
// }
// void doLimit(char* cmd) {
//   command.scalar(&motor.voltage_limit, cmd);
// }


bool armed = false;

void setup() {
  // dbgSerial.begin(115200);
  // SimpleFOCDebug::enable(&dbgSerial); // enable more verbose output for debugging
  //ARM_SENSE PIN
  pinMode(ARM_SENSE, INPUT);
  pinMode(FAULT_N, INPUT);
  pinMode(INL_A, OUTPUT);
  pinMode(INL_B, OUTPUT);
  pinMode(INL_C, OUTPUT);
  pinMode (PC14, OUTPUT);
  digitalWrite(PC14, LOW);


  // digitalWrite(INL_A, 0);
  // digitalWrite(INL_B, 0);
  // digitalWrite(INL_C, 0);

  HAL_Delay(100);
    if (digitalRead(PC15) != HIGH) {
    // dbgSerial.println("Not armed (ARM_SENSE low).");
    return;
  }
  armed = true;
  // dbgSerial.println("ARM_SENSE GOOD TO GO");

  if (!edlInit()) {
    // dbgSerial.println("6EDL7151 init failed; halting before PWM enable.");
    //digitalWrite(PC14, HIGH);
    while (true) {
      _delay(100);
    }
  }

  // ENCODER CONFIG/INITIALIZATION
  //turning this off for now will change later tho
  // encoder.quadrature = Quadrature::ON;
  // //use internal stm pullups
  // encoder.pullup = Pullup::USE_INTERN;

  // encoder.init();
  // encoder.enableInterrupts(doA,doB,doIndex); //hw interrupts enabled for encoder
  // dbgSerial.println("Encoder ready");


  // DRIVER CONFIG/INITIALIZATION
  // power supply voltage [V]
  driver.voltage_power_supply = 24;
  // Max DC voltage allowed - default voltage_power_supply
  driver.voltage_limit = 24;
  driver.pwm_frequency = 25000;

  if (!driver.init()) {
    // dbgSerial.println("Driver init failed!");
  return;
  }
  //driver.setPwm(driver.voltage_power_supply / 2.0f, 0, 0);  // A = 50%

  motor.linkDriver(&driver);  // link motor and driver

  // limiting motor movements
  // start very low for high resistance motors
  // current = voltage / resistance, so try to be well under 1Amp
  motor.voltage_limit = 3;  //set your voltage limit in volts; // [V]

  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;  // Recommended for efficiency
  motor.modulation_centered = true;

  // open loop control config
  motor.controller = MotionControlType::velocity_openloop;

  // init motor hardware
  if (!motor.init()) {
    // dbgSerial.println("Motor init failed!");
    return;
  }

  // set the target velocity [rad/s]
  motor.target = 6.28;  // one rotation per second

  // add target command T
  // command.add('T', doTarget, "target velocity");
  // command.add('L', doLimit, "voltage limit");

  // dbgSerial.println("Motor ready!");
  // dbgSerial.println("Set target velocity [rad/s]");
  _delay(1000);
}


void loop() {
  //if (!armed) return;
  //if(digitalRead(FAULT_N) == 0){digitalWrite(PC14, LOW);}
  // motor.loopFOC();
  digitalWrite(PC14, HIGH);
  delay(100);
  digitalWrite(PC14, LOW);
  // open loop velocity movement
  // motor.move();

  // user communication
  //command.run();
}
