/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/vehicle.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <numbers>
#include <span>
#include <string_view>

#include "utilities/Logs.h"
#include "utilities/utilities.h"

namespace
{
// Axles from the front coupler carry ST1, ST2, ST4 and ST3 respectively.
constexpr std::array<std::size_t, 4> motorAtAxle{0, 1, 3, 2};

bool readNumber(std::string_view const text, double &value)
{
	auto const end{text.data() + text.size()};
	auto const result{std::from_chars(text.data(), end, value)};
	return result.ec == std::errc{} && result.ptr == end && std::isfinite(value);
}

bool readNotches(physics::em10::TractionCircuit::Config &config, std::string_view list)
{
	double previous{};
	for (std::size_t index = 0; index < config.notchCurrents.size(); ++index)
	{
		auto &current{config.notchCurrents[index]};
		auto const separator{list.find(':')};
		if (!readNumber(list.substr(0, separator), current) || current <= previous || current > config.maxCurrent)
		{
			return false;
		}
		previous = current;
		if (separator == std::string_view::npos)
		{
			return index + 1 == config.notchCurrents.size();
		}
		list.remove_prefix(separator + 1);
	}
	return false;
}
} // namespace

bool physics::Vehicle::loadEM10Circuit(std::string const &engine)
{
	if (extract_value("DCControl", engine) != "Thyristor")
	{
		return true;
	}
	if (EngineType != TEngineType::ElectricSeriesMotor || MainCtrlPosNo != em10::TractionCircuit::notchCount ||
	    scndCtrlPosNo != 0 || EIMCtrlType != 0 || nAxles != 4 || nPoweredAxles != 4 ||
	    !std::isfinite(wheelDiameter) || !(wheelDiameter > 0.0 && Transmision.Ratio > 0.0 && Transmision.Efficiency > 0.0 && Transmision.Efficiency <= 1.0))
	{
		ErrorLog("DCControl=Thyristor requires ElectricSeriesMotor, four driven axles, valid wheels and gearing, MCPN=14, SCPN=0 and EIMCtrlType=0");
		return false;
	}
	em10::TractionCircuit::Config config;
	if (engine.find(" ChopperInductance=") != std::string::npos &&
	    (!readNumber(extract_value("ChopperInductance", engine), config.inductance) || config.inductance < 0.0))
	{
		ErrorLog("ChopperInductance must be a non-negative number of henries");
		return false;
	}
	if (engine.find(" NJHCurrents=") != std::string::npos)
	{
		if (!readNotches(config, extract_value("NJHCurrents", engine)))
		{
			ErrorLog("NJHCurrents requires 14 increasing currents separated by colons, above zero and up to 310 A");
			return false;
		}
	}
	else
	{
		WriteLog("DCControl=Thyristor without NJHCurrents: using a provisional linear 14-notch schedule");
		for (int i = 0; i < em10::TractionCircuit::notchCount; ++i)
		{
			config.notchCurrents[i] = config.maxCurrent * (i + 1) / em10::TractionCircuit::notchCount;
		}
	}
	auto &filter{em10Switchgear.config};
	if (engine.find(" FilterResistance=") != std::string::npos &&
	    (!readNumber(extract_value("FilterResistance", engine), filter.resistance) || filter.resistance <= 0.0))
	{
		ErrorLog("FilterResistance must be positive in ohms");
		return false;
	}
	if (engine.find(" FilterCapacitance=") != std::string::npos &&
	    (!readNumber(extract_value("FilterCapacitance", engine), filter.capacitance) || filter.capacitance <= 0.0))
	{
		ErrorLog("FilterCapacitance must be positive in farads");
		return false;
	}
	em10Circuit.emplace().config = config;
	return true;
}

bool physics::Vehicle::SetEM10GroupContactors(bool const close)
{
	if (!em10Circuit)
	{
		return false;
	}
	// WG closes at NK and NJH zero, before a direction has been set.
	auto const permitted{CabActive != 0 && DirActive == 0 && MainCtrlPos() == 0 && lineBreaker.IsClosed() &&
	                     !FuseFlag && !equipmentFaults.HasAll(EquipmentFault::control) && !lineContactors.IsForcedOpen() && LineContactorsInterlockReleased()};
	if (!em10Switchgear.SetGroups(close, permitted))
	{
		return false;
	}
	if (close)
	{
		lineContactors.Close();
	}
	else
	{
		lineContactors.Open();
	}
	return true;
}

void physics::Vehicle::EM10TractionForce(double const dt)
{
	auto &circuit{*em10Circuit};
	auto const voltage{lineBreaker.IsClosed() ? std::abs(EngineVoltage) : 0.0};
	auto const &gear{em10Switchgear.Status()};
	auto const ready{gear.bypass};
	auto const charging{em10Switchgear.UpdateFilter(dt, voltage)};
	if (!gear.armed || !lineContactors.IsClosed() || FuseFlag || lineContactors.IsForcedOpen() || !LineContactorsInterlockReleased() || CabActive == 0)
	{
		SetEM10GroupContactors(false);
	}
	auto const notch{std::clamp(MainCtrlPowerPos(), 0, em10::TractionCircuit::notchCount)};
	// Until UPZ supplies the automatic order, PA and TA allow coasting only.
	auto const active{MotorConnectorsCheck() && DirAbsolute != 0 && gear.selector * DirActive > 0 &&
	                  ready && gear.bypass && gear.armed && notch > 0 && !brakes.electrodynamic.on && !em10Switchgear.Automatic()};
	MainCtrlActualPos = active ? notch : 0;
	ResistorsFlag = false;

	auto const slips{wheelsetAdhesion.config.enabled ? wheelsetAdhesion.SlipVelocities() : std::span<double const>{}};
	auto const ratio{2.0 * Transmision.Ratio / wheelDiameter};
	em10::TractionCircuit::Inputs inputs{dt, gear.voltage, active ? circuit.config.notchCurrents[notch - 1] : 0.0,
	                                      active ? em10Switchgear.Groups(CabActive) : std::array<bool, 2>{}};
	for (std::size_t axle = 0; axle < motorAtAxle.size(); ++axle)
	{
		auto const rim{axle < slips.size() ? travelSpeed + slips[axle] : nrotValue * std::numbers::pi * wheelDiameter};
		inputs.omega[motorAtAxle[axle]] = rim * ratio;
	}
	circuit.Update(inputs);

	auto const &groups{circuit.Branches()};
	Im = std::max(groups[0].current, groups[1].current);
	Itot = charging + circuit.LineCurrent();
	EnginePower = voltage * Itot / 1000.0;

	auto const force{em10WheelForces()};
	ft = DirActive != 0 ? DirAbsolute * force : 0.0;
	Fw = ft / nPoweredAxles;
	Mw = Fw * wheelDiameter / 2.0;
	motorMoment = Mw / Transmision.Ratio;
}

double physics::Vehicle::em10WheelForces()
{
	auto const &groups{em10Circuit->Branches()};
	auto const ratio{2.0 * Transmision.Ratio / wheelDiameter};
	double force{};
	for (std::size_t axle = 0; axle < motorAtAxle.size(); ++axle)
	{
		auto const motor{motorAtAxle[axle]};
		auto const moment{groups[motor / 2].moment[motor % 2]};
		wheelsetForceShares[axle] = moment * ratio * Transmision.Efficiency;
		force += wheelsetForceShares[axle];
	}
	wheelsetForceShared = force > 0.0;
	wheelsetForceDivisor = wheelsetForceShared ? force : 1.0;
	return force;
}
