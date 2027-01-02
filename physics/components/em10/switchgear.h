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

// 405E, DTR III N, sections 2.2 and 3.5 to 3.8. The selector is relative to the active desk.
class Switchgear
{
  public:
	static constexpr double pickupVoltage{2300.0}; // PCF [V]
	struct Config
	{
		double resistance{100.0}; // RF1 + RF2 [ohm], provisional
		double capacitance{0.005}; // CF [F], provisional
		bool motorBlowers{}; // LineContactorsInterlock=MotorBlowers
	};
	Config config;

	enum class Paw { both, mw1, mw2 };
	enum class Fans { off, series, parallel, mw1, mw2 };
	static constexpr double seriesTime{1.0}; // provisional PSRW1 transfer time [s]
	struct State
	{
		int selector{}; // T1, T2, TA, T1.2, 0, P1.2, PA, P2, P1 (-4..4)
		double voltage{}; // CF [V]
		bool bypass{}; // SCF
		bool armed{}; // WG holding circuit
		std::array<bool, 2> pn{}; // SG cutout for each physical pair
		bool nul{}; // converter trip holding WS open
		std::array<bool, 2> sg{}; // WG holding paths, before NK selection
		std::array<bool, 2> osOpen{};
		std::array<bool, 2> fanCutout{};
		Paw paw{Paw::both};
		Fans fans{Fans::off};
		double seriesElapsed{};
	};
	State const &Status() const { return state; }
	bool Restore(State const &saved);
	bool StepSelector(int step, double speed, bool currentFlowing);
	void Neutral() { state.selector = 0; }
	bool SetGroups(bool close, bool permitted);
	bool SelectPaw(Paw position);
	bool ToggleDisconnector(std::size_t pair);
	bool ToggleFanCutout(std::size_t pair);
	void UpdateFans(double dt, bool supply, bool start, bool stop);
	std::array<bool, 2> RunningFans() const;
	bool VentilationReady() const;
	std::array<bool, 2> Groups(int cab) const;
	static constexpr double groupPickup{450.0}; // PN1 and PN2 [A]
	static constexpr double converterPickup{400.0}; // provisional, below PN [A]
	static constexpr double breakerPickup{800.0}; // WS nominal [A]
	bool CheckOvercurrent(std::array<double, 2> const &currents, double lineCurrent);
	bool ResetOvercurrent(bool converter, std::array<bool, 2> const &motors);
	bool Overload() const { return state.nul || state.pn[0] || state.pn[1]; }
	bool Automatic() const { return state.selector == 2 || state.selector == -2; }
	double UpdateFilter(double dt, double supply); // mean charging current [A]

  private:
	std::array<bool, 2> availableGroups() const;
	void dropUncooledGroups();
	State state;
};

} // namespace physics::em10
