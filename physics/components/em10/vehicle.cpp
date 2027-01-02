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
	filter.motorBlowers = lineContactors.config.interlock == line_contactors_interlock::motor_blowers;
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
	// 405E III N 3.4 and 4.5. The two WS buttons are independent.
	// MC runs from 3 kV. PTC masks NC during starting, it does not
	// delay delivery of air. The pressure settings still come from Brake.
	lineBreaker.config.jointStart = false;
	air.compressor.config.supply = CompressorSupply::mainCircuit;
	air.compressor.config.startDelay = 0.0;
	converter.config.startDelay = 0.0;
	converter.config.overloadRelayStart = start_t::manual;
	converter.config.overloadRelayOffWithLineBreaker = false;
	pantographAir.config.separateGovernor = true;
	// NK and NV replace the optional cruise control used by other drives.
	speedCtrl = false;
	SpeedCtrlUnit.BrakeIntervention = false;
	SpeedCtrlValue = 0.0;
	SpeedCtrlUnit.IsActive = false;
	em10Regulator.Reset();
	// The negative side of jointctrl operates the NJH cam. Leave the separate air brake independent.
	brakes.electrodynamic.splitFromPneumatic = true;
	brakes.electrodynamic.controllerPositions = em10::RheostaticBrake::positions;
	em10Circuit.emplace().config = config;
	return true;
}

double physics::Vehicle::EM10ControlVoltage() const
{
	if (converter.IsRunning() && lineBreaker.IsClosed())
	{
		return em10::Auxiliaries::ratedVoltage;
	}
	return lowVoltage.IsBatteryOn() ? lowVoltage.BatteryVoltage() : 0.0;
}

bool physics::Vehicle::em10ControlPowered() const
{
	// A traction-only definition can omit the battery. With a battery,
	// use the same release threshold as LowVoltageSupply::DrainBattery.
	auto const rated{lowVoltage.config.nominalBatteryVoltage};
	return rated <= 0.0 || EM10ControlVoltage() >= rated / 1.57;
}

bool physics::Vehicle::SelectEM10Paw(em10::Switchgear::Paw const position)
{
	return em10Circuit && MainCtrlPos() == 0 && DynamicBrakeRatio() == 0.0 && em10Switchgear.SelectPaw(position);
}

bool physics::Vehicle::ToggleEM10Disconnector(VehicleEnd const end)
{
	if (!em10Circuit || lineBreaker.IsClosed() || MainCtrlPos() != 0 || DynamicBrakeRatio() != 0.0)
	{
		return false;
	}
	auto const &groups{em10Circuit->Branches()};
	return groups[0].current == 0.0 && groups[1].current == 0.0 && em10Brake.armature == 0.0 &&
	       em10Switchgear.ToggleDisconnector(NumberOf(end));
}

bool physics::Vehicle::ToggleEM10FanCutout(VehicleEnd const end)
{
	if (!em10Circuit || !em10Switchgear.ToggleFanCutout(NumberOf(end)))
	{
		return false;
	}
	syncEM10Blowers();
	return true;
}

void physics::Vehicle::syncEM10Blowers()
{
	if (!em10Switchgear.config.motorBlowers)
	{
		return;
	}
	auto const running{em10Switchgear.RunningFans()};
	for (auto const end : VehicleEnds)
	{
		MotorBlowers[end].is_active = running[NumberOf(end)];
	}
	if (!em10Switchgear.Status().armed)
	{
		lineContactors.Open();
	}
}

// 405E III N 3.8 and 3.11. The crossed jumpers put the cab facing the
// leader in control of locomotive II, regardless of which end is coupled.
physics::Vehicle const *physics::Vehicle::EM10Partner() const
{
	auto const desk{CabEnd(CabActive)};
	if (!em10Circuit || !desk || pulleeMode)
	{
		return nullptr;
	}
	auto const end{cabMaster ? Opposite(*desk) : *desk};
	auto const &wire{Couplers[end]};
	auto const *other{wire.Connected};
	if (!wire.CouplingFlag.HasAll(Coupling::control) || !other || !other->em10Circuit || other->pulleeMode || other->cabMaster == cabMaster)
	{
		return nullptr;
	}
	auto const otherDesk{CabEnd(other->CabActive)};
	if (!otherDesk || (cabMaster && !other->em10Remote))
	{
		return nullptr;
	}
	auto const otherEnd{cabMaster ? *otherDesk : Opposite(*otherDesk)};
	auto const &back{other->Couplers[otherEnd]};
	if (wire.ConnectedNr != NumberOf(otherEnd) || back.Connected != this || back.ConnectedNr != NumberOf(end) || !back.CouplingFlag.HasAll(Coupling::control))
	{
		return nullptr;
	}
	return other;
}

void physics::Vehicle::releaseEM10Controls()
{
	em10Remote = false;
	em10Switchgear.Neutral();
	DirActive = 0;
	DirAbsolute = 0;
	mainCtrlPos = 0;
	brakes.electrodynamic.controllerPosition = 0.0;
	SpeedCtrlValue = 0.0;
	SpeedCtrlUnit.IsActive = false;
	em10Regulator.Reset();
	em10UpzOrder = {};
	setEM10GroupsLocal(false);
}

bool physics::Vehicle::SetEM10GroupContactors(bool const close)
{
	// WG supplies both pickup circuits. A local trip is not a WG command.
	if (cabMaster && EM10Partner() && (!close || (DirActive == 0 && MainCtrlPos() == 0 && DynamicBrakeRatio() == 0.0)))
	{
		SendCtrlToNext(VehicleCommand::em10Groups, close ? 1.0 : 0.0, CabActive);
	}
	return setEM10GroupsLocal(close);
}

bool physics::Vehicle::setEM10GroupsLocal(bool const close)
{
	if (!em10Circuit)
	{
		return false;
	}
	// WG closes at NK and NJH zero, before a direction has been set.
	auto const permitted{em10ControlPowered() && CabActive != 0 && DirActive == 0 && MainCtrlPos() == 0 && DynamicBrakeRatio() == 0.0 && lineBreaker.IsClosed() &&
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

bool physics::Vehicle::tripEM10Protection(em10::TractionCircuit::Inputs const &inputs, double const charging)
{
	if (!lineBreaker.IsClosed() || inputs.dt <= 0.0)
	{
		return false;
	}
	auto const &circuit{*em10Circuit};
	constexpr std::array faults{EquipmentFault::tractionPulse1, EquipmentFault::tractionPulse2};
	std::array<double, 2> currents{};
	for (std::size_t i = 0; i < currents.size(); ++i)
	{
		auto const &branch{circuit.Branches()[i]};
		currents[i] = branch.current;
		if (inputs.enabled[i] && branch.duty > 0.0 && equipmentFaults.HasAll(faults[i]))
		{
			currents[i] = circuit.FaultCurrent(inputs, i, em10::Switchgear::groupPickup);
		}
	}
	if (!em10Switchgear.CheckOvercurrent(currents, charging + circuit.LineCurrent() + TotalCurrent))
	{
		return false;
	}
	MainSwitch(false, range_t::local);
	RaiseEventFlag();
	SetFlag(soundFlag, sound::relay | sound::loud);
	SpeedCtrlUnit.IsActive = false;
	em10Regulator.Reset();
	MainCtrlActualPos = 0;
	return true;
}

bool physics::Vehicle::resetEM10Protection(int const relays)
{
	auto const &groups{em10Circuit->Branches()};
	if (CabActive == 0 || MainCtrlPos() != 0 || DynamicBrakeRatio() > 0.0 ||
	    groups[0].current > 0.0 || groups[1].current > 0.0 || em10Brake.armature > 0.0)
	{
		return false;
	}
	auto const motors{TestFlag(relays, relay_t::tractionnmotoroverload)};
	auto const converterReset{TestFlag(relays, relay_t::tractionconverteroverload) && !lineBreaker.IsClosed()};
	return em10Switchgear.ResetOvercurrent(converterReset, {motors && !equipmentFaults.HasAll(EquipmentFault::tractionPulse1),
	                                                      motors && !equipmentFaults.HasAll(EquipmentFault::tractionPulse2)});
}

void physics::Vehicle::EM10TractionForce(double const dt)
{
	auto const *lead{em10Remote ? EM10Partner() : nullptr};
	if (em10Remote && !lead)
	{
		// A disconnected jumper must not leave the last order latched.
		releaseEM10Controls();
		CabActive = 0;
	}
	auto &circuit{*em10Circuit};
	auto const voltage{lineBreaker.IsClosed() ? std::abs(EngineVoltage) : 0.0};
	auto const &gear{em10Switchgear.Status()};
	auto const ready{gear.bypass};
	auto const charging{em10Switchgear.UpdateFilter(dt, voltage)};
	if (!(voltage > 0.0))
	{
		// WS can remain closed during a supply interruption.
		syncEM10Blowers();
	}
	if (!gear.armed || !lineContactors.IsClosed() || FuseFlag || lineContactors.IsForcedOpen() || !LineContactorsInterlockReleased() || CabActive == 0)
	{
		setEM10GroupsLocal(false);
	}
	auto const notch{std::clamp(lead ? lead->MainCtrlPowerPos() : MainCtrlPowerPos(), 0, em10::TractionCircuit::notchCount)};
	auto const local{em10::RheostaticBrake::LocalDemand(DynamicBrakeRatio())};
	// EStED exposes its pilot pressure independently of the ED share it releases.
	auto const maximum{brakes.config.maxCylinderPressure[3]};
	auto const blend{brakes.config.distributorType == TBrakeValve::EStED && brakes.distributor && maximum > 0.0};
	auto const pilot{blend ? brakes.distributor->GetEDBCP() : 0.0};
	auto const train{pilot > 0.05 ? std::min(pilot / maximum, 1.0) : 0.0};
	auto const selected{em10Switchgear.Groups(CabActive)};
	auto const aligned{!lead || gear.selector == lead->em10Switchgear.Status().selector};
	auto const supplied{aligned && DirAbsolute != 0 && gear.selector * DirActive > 0 && ready && gear.bypass && (selected[0] || selected[1])};
	// The leader sends amperes, not a reference to the other NJH table.
	auto const &source{lead ? *lead->em10Circuit : circuit};
	auto const limit{notch > 0 ? source.config.notchCurrents[notch - 1] : 0.0};
	auto const automatic{em10Switchgear.Automatic()};
	auto const &groups{circuit.Branches()};
	// PHS closes above 0.145 MPa. Residual cylinder pressure after release
	// can persist long after the driver's demand and pilot pressure have gone.
	constexpr double phs{1.45}; // bar
	auto const service{!lead && HasDriverCab() && brakes.driverValve && brakes.HandlePosition() >= brakes.driverValve->GetPos(bh_MB)};
	auto const manualBrake{service || train > 0.0 || DynamicBrakeRatio() > 0.0 || brakes.IndependentPosition() > 0.0 || brakes.cylinderPressure > phs};
	auto const permitted{MotorConnectorsCheck()};
	SpeedCtrlUnit.IsActive = !lead && automatic && supplied && permitted && !pulleeMode && !manualBrake && notch > 0 &&
	                         SpeedCtrlValue > 0.0 && em10::SpeedRegulator::ValidTarget(SpeedCtrlValue);
	// Only locomotive I powers RUPZ. Locomotive II receives its last CBL
	// order and applies local current, adhesion and brake interlocks.
	em10UpzOrder = em10Regulator.Update(dt, SpeedCtrlValue, Vel, SpeedCtrlUnit.IsActive ? limit : 0.0,
	                                   groups[0].slipping || groups[1].slipping);
	auto upz{em10UpzOrder};
	if (lead && automatic && limit > 0.0 && !manualBrake && lead->SpeedCtrlUnit.IsActive)
	{
		upz = lead->em10UpzOrder;
	}
	auto const current{automatic ? std::min(upz.current, limit) : limit};
	auto const demand{std::max({local, train, upz.brake})};
	// The pressure switch inhibits motoring. Driver ED remains available while air supplements it.
	auto const active{permitted && supplied && current > 0.0 && DynamicBrakeRatio() == 0.0 && demand == 0.0 &&
	                  !brakes.electrodynamic.on && !em10Brake.sh[0] && !em10Brake.sh[1]};
	MainCtrlActualPos = active ? notch : 0;

	auto const slips{wheelsetAdhesion.config.enabled ? wheelsetAdhesion.SlipVelocities() : std::span<double const>{}};
	auto const ratio{2.0 * Transmision.Ratio / wheelDiameter};
	em10::TractionCircuit::Inputs inputs{dt, gear.voltage, active ? current : 0.0,
	                                      active ? selected : std::array<bool, 2>{}};
	// Polach supplies four rim speeds. With the common wheel model both PTs
	// see the same slip, including when all axles spin together.
	auto const commonRim{nrotValue * std::numbers::pi * wheelDiameter};
	double slide{};
	for (std::size_t axle = 0; axle < motorAtAxle.size(); ++axle)
	{
		auto const motor{motorAtAxle[axle]};
		auto const delta{axle < slips.size() ? slips[axle] : commonRim - travelSpeed};
		auto const rim{axle < slips.size() ? travelSpeed + delta : commonRim};
		inputs.omega[motor] = rim * ratio;
		auto &spin{inputs.spin[motor / 2]};
		spin = std::max(spin, delta * DirAbsolute);
		slide = std::max(slide, std::abs(travelSpeed) - std::abs(rim));
	}
	// On a trip, solve this step once with blocked gates from the original
	// inductor currents. No fault peak is applied as a wheel torque.
	auto const previous{groups};
	circuit.Update(inputs);
	auto const tripped{tripEM10Protection(inputs, charging)};
	if (tripped)
	{
		circuit.Restore(previous);
		inputs.enabled = {};
		inputs.voltage = 0.0;
		circuit.Update(inputs);
	}

	// PCB is a common request to the directional sand valves. A slide under
	// braking can request sand too, independently of the motoring regulator.
	auto const brakingSlide{supplied && !tripped && (demand > 0.0 || brakes.cylinderPressure > 0.0) && slide > WheelsetAdhesion::slipVelocity};
	auto const pcb{groups[0].slipping || groups[1].slipping || brakingSlide};
	if (pcb || SandDoseAuto)
	{
		SandboxAuto(pcb && Sand > 0.0, range_t::local);
	}
	auto const motoring{std::max(groups[0].current, groups[1].current)};
	auto const canBrake{supplied && !tripped && motoring == 0.0 && !pulleeMode};
	em10Brake.Update(Vel, demand, canBrake ? selected : std::array<bool, 2>{});
	// The automatic order is ED only. Limit the interpolated operating point
	// to NJH current as well. Only driver demands can ask for make-up air.
	if (upz.brake > 0.0 && em10Brake.armature > limit)
	{
		auto const scale{limit / em10Brake.armature};
		em10Brake.armature = limit;
		em10Brake.field *= scale;
		em10Brake.force *= scale;
	}
	auto const delivered{em10Brake.force / em10::RheostaticBrake::maximumForce};
	em10Brake.supplement = std::max(0.0, local - delivered);
	if (blend)
	{
		brakes.distributor->SetED(train > 0.0 ? std::min(1.0, delivered / train) : 0.0);
	}
	brakes.electrodynamic.on = em10Brake.force > 0.0;
	ResistorsFlag = brakes.electrodynamic.on;
	brakes.electrodynamic.resistance = em10Brake.parallel ? 5.5 : 16.0;
	Im = brakes.electrodynamic.on ? -em10Brake.armature : motoring;
	Itot = tripped ? 0.0 : charging + circuit.LineCurrent();
	EnginePower = voltage * Itot / 1000.0;

	auto const force{em10WheelForces()};
	ft = DirActive != 0 ? DirAbsolute * force : 0.0;
	if (brakes.electrodynamic.on)
	{
		ft = -std::copysign(force, travelSpeed);
	}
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
		if (em10Brake.force > 0.0)
		{
			auto const axles{em10Brake.sh[0] && em10Brake.sh[1] ? 4 : 2};
			wheelsetForceShares[axle] = em10Brake.sh[motor / 2] ? em10Brake.force / axles : 0.0;
		}
		force += wheelsetForceShares[axle];
	}
	wheelsetForceShared = force > 0.0;
	wheelsetForceDivisor = wheelsetForceShared ? force : 1.0;
	return force;
}
