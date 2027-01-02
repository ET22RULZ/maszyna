/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

namespace physics::em10
{

// 405E, III N 3.12. NV sets speed, NJH bounds the motoring current.
class SpeedRegulator
{
  public:
	static double Step(double target, int direction);
	static bool ValidTarget(double target);

	struct Order
	{
		double current{}; // A per PT
		double brake{}; // fraction of full ED demand
	};
	Order Update(double dt, double target, double speed, double currentLimit, bool slipping);
	void Reset() { integral = 0.0; }
	double Integral() const { return integral; }
	bool Restore(double saved);

  private:
	double integral{}; // signed fraction of maximum effort
};

} // namespace physics::em10
