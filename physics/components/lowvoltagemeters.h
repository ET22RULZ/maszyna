/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <string>
#include <string_view>

namespace physics
{

// One accepted sample, shared by cab instruments, scripts and recorders.
struct LowVoltageMeters
{
	double batteryVoltage{};
	double batteryCurrent{}; // positive out of the battery
	double soc{}; // percent
	double soh{}; // capacity, percent
	double capacityAh{};
	double temperatureC{};
	double controlVoltage{};
	double loadCurrent{};
	double converterVoltage{};
	double converterCurrent{};
	double rpm{};
	double fieldPercent{};
	double fieldCurrent{};
	double inputCurrent{};
	bool fieldCalibrated{};
	bool charging{};
	bool connected{};
	bool relayTripped{};
	bool relayFailed{};
	bool contactorClosed{};
	bool fuseBlown{};
	bool fault{};
	bool valid{};
	int protection{}; // 0 normal, 1 battery limit, 2 battery or cable fuse

	// The same names and types for the screen dictionary and external subscribers.
	static void Channels(auto emit)
	{
		using M = LowVoltageMeters;
		emit("aux_battery_voltage", &M::batteryVoltage);
		emit("aux_battery_current", &M::batteryCurrent);
		emit("aux_battery_soc", &M::soc);
		emit("aux_battery_soh", &M::soh);
		emit("aux_battery_capacity", &M::capacityAh);
		emit("aux_battery_temperature", &M::temperatureC);
		emit("aux_bus_voltage", &M::controlVoltage);
		emit("aux_load_current", &M::loadCurrent);
		emit("converter_voltage", &M::converterVoltage);
		emit("converter_current", &M::converterCurrent);
		emit("converter_rpm", &M::rpm);
		emit("converter_field_percent", &M::fieldPercent);
		emit("converter_field_current", &M::fieldCurrent);
		emit("converter_field_calibrated", &M::fieldCalibrated);
		emit("converter_input_current", &M::inputCurrent);
		emit("aux_battery_charging", &M::charging);
		emit("aux_battery_connected", &M::connected);
		emit("aux_battery_protection", &M::protection);
		emit("reverse_current_relay", &M::relayTripped);
		emit("reverse_current_relay_failed", &M::relayFailed);
		emit("battery_contactor", &M::contactorClosed);
		emit("aux_fuse_blown", &M::fuseBlown);
		emit("aux_fault", &M::fault);
		emit("aux_valid", &M::valid);
	}

	static constexpr std::string_view csvHeader{
	    "Time,BatteryVoltage,BatteryCurrent,BatterySOC,BatterySOH,BatteryTemperature,ControlBusVoltage,"
	    "ConverterRPM,ConverterVoltage,ConverterCurrent,ConverterFieldCurrent,ConverterInputCurrent,"
	    "TotalLoadCurrent,ReverseCurrentRelay,BatteryContactor,BatteryCapacity,BatteryCharging,BatteryConnected,"
	    "BatteryProtection,RelayFailed,FuseBlown,Fault,Valid,ConverterFieldPercent\n"};
	[[nodiscard]] std::string CsvLine(double seconds) const;
};
} // namespace physics
