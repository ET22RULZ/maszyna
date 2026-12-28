/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

namespace physics
{

// One DC motor and a separately regulated DC generator on the same shaft.
// The circuit solves the generator terminal voltage and current before committing motion.
class RotaryConverter
{
  public:
	struct Config
	{
		double inertia{}; // kg m^2
		double drag{}; // viscous torque per rad/s
		double motorConstant{}; // V per rad/s, equivalently Nm/A
		double motorResistance{}; // ohm, including series resistance
		double generatorConstant{}; // V per rad/s at full excitation
		double generatorResistance{}; // ohm
		double regulatedVoltage{};
		double currentLimit{}; // positive output limit, A
		double fieldTime{}; // seconds for full excitation at full voltage error
		double fieldDecay{}; // seconds, unpowered field time constant
		bool allowReverse{}; // a separate contact must isolate a reversible generator
		double fullFieldAmps{}; // optional calibration at full excitation, zero if unknown
	};

	enum class ExcitationFault { none, regulatorLow, regulatorHigh, fieldLoss };
	[[nodiscard]] ExcitationFault Excitation() const { return excitation; }

	struct State
	{
		double speed{}; // rad/s
		double field{}; // fraction of full excitation
	};

	struct Energy
	{
		double inputJ{}; // WN terminals
		double outputJ{}; // signed LV terminal energy, also included in the circuit's sourceJ
		double motorCopperJ{};
		double generatorCopperJ{};
		double dragJ{};
		double limiterJ{};
		double kineticChangeJ{};
	};

	[[nodiscard]] bool Initialize(Config const &definition);
	[[nodiscard]] Config const &Definition() const { return config; }
	[[nodiscard]] State TakeSnapshot() const { return state; }
	[[nodiscard]] bool RestoreSnapshot(State const &saved);
	[[nodiscard]] double Speed() const { return state.speed; }
	[[nodiscard]] double Field() const { return state.field; }
	[[nodiscard]] double Emf() const { return config.generatorConstant * state.field * state.speed; }
	[[nodiscard]] double KineticEnergy() const { return 0.5 * config.inertia * state.speed * state.speed; }

  private:
	friend class LowVoltageCircuit;
	// Midpoint mechanical response with the motor either conducting or isolated.
	struct Port
	{
		double emf{};
		double resistance{};
		double freeSpeed{};
		double speedPerAmp{};
		double motorVoltage{};
		[[nodiscard]] double SpeedAt(double amps) const { return freeSpeed - speedPerAmp * amps; }
	};
	[[nodiscard]] double maxStep() const;
	[[nodiscard]] Port describe(double supply, double seconds) const;
	[[nodiscard]] bool advance(Port const &port, double volts, double amps, double seconds, Energy &energy);

	ExcitationFault excitation{ExcitationFault::none};
	Config config;
	State state;
};

} // namespace physics
