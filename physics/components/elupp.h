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
#include <span>

namespace physics
{

// PAFAWAG 3WE0159-2 II, 5.19. Four CUP pickups on a single motor car.
class Elupp
{
  public:
	struct Config
	{
		double resistance{}; // ELUPPResistance, part of R1 switched by SPR [ohm]
	};
	Config config;
	static constexpr double responseTime{0.125}; // midpoint of 100-150 ms
	static constexpr double fieldLimit{140.0}; // TUHEX excitation [A], p. 135
	struct Snapshot
	{
		std::array<double, 4> speeds{};
		std::array<double, 4> elapsed{};
		bool sampled{};
		bool minimumCurrent{};
	};

	bool Enabled() const { return config.resistance > 0.0; }
	bool ContactClosed() const; // parallel NO contacts to wire 124
	bool MinimumCurrent() const { return state.minimumCurrent; }
	void Update(double dt, double voltage, double speed, std::span<double const> slips, bool motoring);
	void ReleaseMinimum() { state.minimumCurrent = false; }
	Snapshot const &TakeSnapshot() const { return state; }
	void RestoreSnapshot(Snapshot const &saved) { state = saved; }

  private:
	Snapshot state;
};

} // namespace physics
