// Pin map of circuits/UGV_Controller_Glyph (PCBcupid Glyph ESP32-S3), taken from the board's netlist.
#pragma once
#include <stdint.h>

namespace pins {

// BTS7960 (IBT-2) drivers on J1..J4. Connector order: VCC(+5V) EN GND LPWM IS RPWM.
// M1 top-left, M2 top-right, M3 bottom-left, M4 bottom-right (as seen on the board).
constexpr uint8_t MOTOR_LPWM[4] = {10, 4, 13, 43};
constexpr uint8_t MOTOR_RPWM[4] = {9, 2, 15, 44};
// IS goes through 10k (series) / 15k (to GND) + 100 nF, so the ADC sees 0.6 x V(IS). All on ADC1.
constexpr uint8_t MOTOR_IS[4] = {7, 1, 6, 5};
constexpr float IS_DIVIDER = 15.0f / (10.0f + 15.0f);

// One enable line for all four drivers. R2 pulls it low, so the drivers stay off while the ESP32 boots.
constexpr uint8_t MOTOR_EN = 8;

// Shared I2C bus: BNO055 (on board), INA226 (J7 cable) and the expansion port J6.
constexpr uint8_t I2C_SDA = 14;
constexpr uint8_t I2C_SCL = 16;

// Expansion port J6: 5V 3V3 GND SDA SCL CAN_TX CAN_RX GPIO35.
// The two "CAN" pins are a general port: CAN (TWAI, needs a transceiver), UART1 or a second I2C (slave).
constexpr uint8_t PORT_A = 17;  // J6 pin 6: CAN TX / UART TX / I2C-slave SDA
constexpr uint8_t PORT_B = 18;  // J6 pin 7: CAN RX / UART RX / I2C-slave SCL
constexpr uint8_t EXP_IO = 35;  // J6 pin 8: spare GPIO

// NeoPixel port J8: 5V GND DATA1 DATA2.
constexpr uint8_t NEO_1 = 36;
constexpr uint8_t NEO_2 = 37;

// BOOT button on the Glyph.
constexpr uint8_t BOOT_BTN = 0;

}  // namespace pins
