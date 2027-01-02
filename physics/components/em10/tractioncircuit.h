/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstddef>

namespace physics::em10
{

// 405E, motoring only. One PT and two series LKa-493 motors per bogie.
// The two groups share the filter voltage, not their output voltages.
class TractionCircuit
{
  public:
	static constexpr int notchCount = 14;
	struct Config
	{
		double maxCurrent{310.0}; // per group [A]
		double riseTime{6.0}; // zero to maxCurrent [s]
		double inductance{0.0}; // LS plus both motors [H], zero for the static balance
		std::array<double, notchCount> notchCurrents{}; // NJH positions 1..14 [A]
	};
	Config config;

	struct Inputs
	{
		double dt{}; // [s]
		double voltage{}; // at CF [V]
		double demand{}; // current ordered by NJH or UPZ [A]
		std::array<bool, 2> enabled{}; // permission for each PT
		std::array<double, 4> omega{}; // motor speeds in the direction of traction [rad/s], ST1..ST4
		std::array<double, 2> spin{}; // fastest rim excess per pair in the direction of traction [m/s]
	};

	enum class Mode
	{
		off,
		frequency,
		pulseWidth,
		highDuty,
		continuous,
	};

	struct Pulse
	{
		Mode mode{Mode::off};
		double frequency{}; // [Hz]
		double onTime{}; // [s], zero when not switching
	};

	struct Group
	{
		double reference{}; // ramped current order [A]
		double current{}; // armature current [A]
		double duty{}; // mean voltage ratio
		double fieldShare{}; // field current / armature current
		std::array<double, 2> moment{}; // shaft torque of each motor [N m]
		bool slipping{}; // CBL is reducing the current order for this PT

		double LineCurrent() const { return duty * current; }
		Pulse Switching() const;
	};

	using Groups = std::array<Group, 2>;
	Groups const &Branches() const { return groups; }
	double LineCurrent() const { return groups[0].LineCurrent() + groups[1].LineCurrent(); }
	// Peak reached in a failed pulse, limited to the last protection threshold.
	double FaultCurrent(Inputs const &in, std::size_t pair, double ceiling) const;
	void Update(Inputs const &in);
	bool Restore(Groups const &saved);

  private:
	Groups groups{};
};

} // namespace physics::em10
