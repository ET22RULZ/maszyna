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

namespace physics::em10
{

// 405E, DTR III N, sections 2.2 and 3.5 to 3.8. The selector is relative to the active desk.
class Switchgear
{
  public:
	static constexpr double pickupVoltage{2300.0}; // PCF [V]
	struct Config
	{
		double resistance{100.0}; // RF1 + RF2 [ohm], provisional
		double capacitance{0.005}; // CF [F], provisional
	};
	Config config;

	struct State
	{
		int selector{}; // T1, T2, TA, T1.2, 0, P1.2, PA, P2, P1 (-4..4)
		double voltage{}; // CF [V]
		bool bypass{}; // SCF
		bool armed{}; // WG holding circuit
	};
	State const &Status() const { return state; }
	bool Restore(State const &saved);
	bool StepSelector(int step, double speed, bool currentFlowing);
	void Neutral() { state.selector = 0; }
	bool SetGroups(bool close, bool permitted);
	std::array<bool, 2> Groups(int cab) const;
	bool Automatic() const { return state.selector == 2 || state.selector == -2; }
	double UpdateFilter(double dt, double supply); // mean charging current [A]

  private:
	State state;
};

} // namespace physics::em10
