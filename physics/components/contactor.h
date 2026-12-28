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

namespace physics
{

// One DC winding and its armature. Auxiliary poles share the same mechanical state.
class Contactor
{
  public:
	struct Config
	{
		double nominalVoltage{};
		double resistance{}; // winding, ohm
		double inductance{}; // H
		double pickupCurrent{}; // A
		double dropoutCurrent{};
		double closingDelay{}; // seconds after crossing the pickup threshold
		double openingDelay{};
		double economizerResistance{}; // series resistance inserted after pickup
		double contactResistance{}; // resistance of one closed pole
		std::string name{}; // optional schematic identifier
		bool startingContactor{}; // use the controller interval for programmed changes
	};

	struct State
	{
		double current{};
		double elapsed{}; // uninterrupted time beyond the active threshold
		bool closed{};
	};

	struct Trial
	{
		State next;
		double duration{}; // time to the first change of contact state, or the whole step
		double meanCurrent{}; // current supplied by the bus over duration
		bool changed{};
	};

	[[nodiscard]] bool Initialize(Config const &definition);
	[[nodiscard]] Config const &Definition() const { return config; }
	[[nodiscard]] double Current() const { return state.current; }
	[[nodiscard]] bool Closed() const { return state.closed; }
	[[nodiscard]] double Resistance() const;
	[[nodiscard]] double MeanCurrent(double volts, double seconds) const;
	[[nodiscard]] Trial Evaluate(bool powered, double volts, double seconds, double switchIn = 0, bool welded = false) const;
	[[nodiscard]] bool Update(bool powered, double volts, double seconds);
	[[nodiscard]] State TakeSnapshot() const { return state; }
	[[nodiscard]] bool RestoreSnapshot(State const &saved);

  private:
	Config config;
	State state;
};

} // namespace physics
