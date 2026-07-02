#ifndef ZERO_MOTORCYCLE_14_4_BATTERY_H
#define ZERO_MOTORCYCLE_14_4_BATTERY_H

#include "../datalayer/datalayer.h"
#include "CanBattery.h"

class ZeroMotorcycle144Battery : public CanBattery {
 public:
  ZeroMotorcycle144Battery();

  static constexpr const char* Name = "Zero Motorcycle 14.4 battery";

  void setup() override;
  void handle_incoming_can_frame(CAN_frame rx_frame) override;
  void update_values() override;
  void transmit_can(unsigned long currentMillis) override;

 private:
  DATALAYER_BATTERY_TYPE* datalayer_battery;
  bool* allows_contactor_closing;

  unsigned long previousMillis10 = 0;
  unsigned long previousMillis100 = 0;
  bool battery_can_alive = false;

  uint16_t battery_SOC = 0;
  uint16_t batterySOH = 99;
  uint16_t cellVoltMax_mV = 11600;
  uint16_t cellVoltMin_mV = 9500;
  uint16_t allowedDischargePower = 0;
  uint16_t allowedChargePower = 0;
  uint16_t batteryVoltage = 0;
  int8_t temperatureMax = 0;
  int8_t temperatureMin = 0;
  int16_t batteryAmps = 0;
  uint8_t statusBattery = 0;
  uint16_t chargeCycles = 0;
  uint8_t cellBalance = 0;
  uint8_t chargerVoltage = 0;
  bool chargerOn = false;
  uint16_t motorPower = 0;
  uint16_t packTime = 0;
  uint16_t cellvoltages_mv[96] = {0};

  void receive_can_battery(CAN_frame rx_frame);
};

#endif
