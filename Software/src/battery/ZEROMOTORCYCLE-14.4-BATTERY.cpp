#include "ZEROMOTORCYCLE-14.4-BATTERY.h"

#include <Arduino.h>

#include "../datalayer/datalayer.h"
#include "../devboard/utils/events.h"


ZeroMotorcycle144Battery::ZeroMotorcycle144Battery() {
  datalayer_battery = &datalayer.battery;
  allows_contactor_closing = &datalayer.system.status.battery_allows_contactor_closing;
}

void ZeroMotorcycle144Battery::setup() {
  strncpy(datalayer.system.info.battery_protocol, Name, 63);
  datalayer.system.info.battery_protocol[63] = '\0';

  datalayer_battery->info.total_capacity_Wh = 10600;
  datalayer_battery->info.number_of_cells = 96;
  datalayer_battery->info.max_design_voltage_dV = 1160;
  datalayer_battery->info.min_design_voltage_dV = 950;

  if (allows_contactor_closing) {
    *allows_contactor_closing = true;
  }
}

void ZeroMotorcycle144Battery::update_values() {
  datalayer_battery->status.real_soc = (battery_SOC * 100);
  datalayer_battery->status.soh_pptt = (batterySOH * 100);
  datalayer_battery->status.voltage_dV = (batteryVoltage * 10);
  datalayer_battery->status.current_dA = batteryAmps;

  datalayer_battery->status.remaining_capacity_Wh = static_cast<uint32_t>(
      (static_cast<double>(datalayer_battery->status.real_soc) / 10000.0) * datalayer_battery->info.total_capacity_Wh);

  datalayer_battery->status.max_discharge_power_W = allowedDischargePower * 10;
  datalayer_battery->status.max_charge_power_W = allowedChargePower * 10;
  datalayer_battery->status.active_power_W =
      ((datalayer_battery->status.voltage_dV * datalayer_battery->status.current_dA) / 100);

  datalayer_battery->status.cell_max_voltage_mV = cellVoltMax_mV;
  datalayer_battery->status.cell_min_voltage_mV = cellVoltMin_mV;
  datalayer_battery->status.temperature_min_dC = temperatureMin * 10;
  datalayer_battery->status.temperature_max_dC = temperatureMax * 10;

  for (int i = 0; i < 96; ++i) {
    datalayer_battery->status.cell_voltages_mV[i] = cellvoltages_mv[i];
  }

  if (battery_can_alive) {
    datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
  }
}

void ZeroMotorcycle144Battery::handle_incoming_can_frame(CAN_frame rx_frame) {
  receive_can_battery(rx_frame);
}

void ZeroMotorcycle144Battery::receive_can_battery(CAN_frame rx_frame) {
  auto read_le24 = [&](uint8_t start_index) -> uint32_t {
    return static_cast<uint32_t>(rx_frame.data.u8[start_index]) |
           (static_cast<uint32_t>(rx_frame.data.u8[start_index + 1]) << 8) |
           (static_cast<uint32_t>(rx_frame.data.u8[start_index + 2]) << 16);
  };

  switch (rx_frame.ID) {
    case 0x0080:  // Start-of-block heartbeat, no payload
      battery_can_alive = true;
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      break;

    case 0x0188:  // BMS_PACK_STATUS
      chargeCycles = static_cast<uint16_t>(rx_frame.data.u8[3] << 8) | rx_frame.data.u8[4];
      cellBalance = rx_frame.data.u8[5];
      break;

    case 0x0240:  // SOC
      battery_SOC = static_cast<uint16_t>(rx_frame.data.u8[6]);
      break;

    case 0x0340:  // Error / status byte
#ifdef DEBUG_VIA_USB
      Serial.print("ERROR_CODE=  ");
      Serial.println(rx_frame.data.u8[6]);
#endif
      statusBattery = rx_frame.data.u8[6];
      // TODO: Decode individual status/error meanings from this byte and map them
      // into datalayer_battery->status.bms_status and/or set_event() calls.
      break;

    case 0x0388: {  // Pack voltage
      // DBC: Vbatt : 24|24@1+ (little-endian), so bytes 3/4/5 hold the pack voltage.
      // The captured data behaves like millivolts * 1000, so convert to whole volts here.
      const uint32_t vBatt_raw = read_le24(3);
      batteryVoltage = static_cast<uint16_t>(vBatt_raw / 1000U);
      break;
    }

    case 0x0408:  // Pack current and temperatures
      // DBC: batteryAmps : 39|16@0+ (Motorola), which maps to bytes 4/5 in big-endian order.
      batteryAmps = static_cast<int16_t>((static_cast<uint16_t>(rx_frame.data.u8[4]) << 8) | rx_frame.data.u8[5]);
      temperatureMax = static_cast<int8_t>(rx_frame.data.u8[1]);
      temperatureMin = static_cast<int8_t>(rx_frame.data.u8[2]);
      chargerOn = (rx_frame.data.u8[3] & 0x80) != 0;
      chargerVoltage = rx_frame.data.u8[3] & 0x7F;
#ifdef DEBUG_VIA_USB
      Serial.print("batteryAmps=  ");
      Serial.println(batteryAmps);
      Serial.print("temperatureMax=  ");
      Serial.println(temperatureMax);
      Serial.print("temperatureMin=  ");
      Serial.println(temperatureMin);
      Serial.print("chargerVoltage=  ");
      Serial.println(chargerVoltage);
      Serial.print("chargerOn=  ");
      Serial.println(chargerOn);
#endif
      break;

    case 0x0288:  // TODO: Legacy notes suggest pack-size / current-related data lives here
      // Placeholder for future decode:
      // - possible pack size / capacity-related values
      // - possible current-related values that may supersede 0x0408 decoding
      // - possible source for allowedDischargePower / allowedChargePower
      break;

    case 0x0288 + 0x0200:  // 0x0488 BMS_PACK_TEMP_DATA
      // Placeholder for future decode:
      // - alternate or more reliable temperature source than 0x0408
      // - possible min/max temperature values during startup
      break;

    case 0x0189:  // TODO: Candidate BMS1 pack status frame from legacy Zero notes
      // Placeholder for future decode:
      // - pack status flags
      // - charge/discharge permission bits
      // - contactor state / readiness indicators
      break;

    case 0x0289:  // TODO: Candidate BMS1 pack config frame from legacy Zero notes
      // Placeholder for future decode:
      // - configuration / pack size values
      // - static battery metadata
      break;

    case 0x0308:  // TODO: Candidate BMS pack stats frame from legacy Zero notes
      // DBC has the message ID but no signal map yet.
      // Placeholder for future decode:
      // - additional SOC / SOH / energy counters
      // - min/max cell voltage information
      // - values needed to replace default cellVoltMax_mV / cellVoltMin_mV
      break;

    case 0x0309:  // TODO: Candidate BMS1 pack stats frame from legacy Zero notes
      // Placeholder for future decode:
      // - additional SOC / SOH / energy counters
      // - min/max cell voltage information
      // - values needed to replace default cellVoltMax_mV / cellVoltMin_mV
      break;

    case 0x0648:  // CONTROLLER_RPM_THROTTLE_MOT_TEMP
      motorPower = (static_cast<uint16_t>(rx_frame.data.u8[1]) << 8) | rx_frame.data.u8[0];
      break;

    case 0x0508:  // TODO: Candidate BMS pack time frame from legacy Zero notes
      packTime = (static_cast<uint16_t>(rx_frame.data.u8[4]) << 8) | rx_frame.data.u8[5];
      break;

    case 0x0509:  // TODO: Candidate BMS1 pack time frame from legacy Zero notes
      // Placeholder for future decode:
      // - runtime / pack time / cycle timing data
      break;

    default:
      // Unhandled Zero Motorcycle CAN frame. Ignore until a reliable decode is known.
      break;
  }
}

void ZeroMotorcycle144Battery::transmit_can(unsigned long currentMillis) {
  if (!battery_can_alive) {
    return;
  }

  if (currentMillis - previousMillis10 >= INTERVAL_10_MS) {
    if ((currentMillis - previousMillis10 >= INTERVAL_10_MS_DELAYED) && (currentMillis > BOOTUP_TIME)) {
      set_event(EVENT_CAN_OVERRUN, (currentMillis - previousMillis10));
    } else {
      clear_event(EVENT_CAN_OVERRUN);
    }
    previousMillis10 = currentMillis;
  }

  if (currentMillis - previousMillis100 >= INTERVAL_100_MS) {
    previousMillis100 = currentMillis;
  }
}
