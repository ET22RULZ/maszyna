/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>

namespace physics::em10
{

// 405E III N 5.2, 5.9 and 5.10. The control contacts overlap during
// run-up. The compressor starts pumping as soon as SC picks up.
class Auxiliaries
{
  public:
	static constexpr double regulatorTime{3.0}; // PTP, PRN [s]
	static constexpr double bypassTime{4.0}; // PCP, SRP [s]
	static constexpr double compressorTime{4.0}; // PTC [s]
	static constexpr double ratedVoltage{110.0};

	struct State
	{
		double converterTime{};
		double compressorTime{};
		bool nc{};
	};

	State const &Status() const { return state; }
	bool StartingConverter() const { return state.converterTime > 0.0 && state.converterTime < regulatorTime; }
	bool Regulated() const { return state.converterTime >= regulatorTime; }
	bool ResistorBypassed() const { return state.converterTime >= bypassTime; }
	bool StartingCompressor() const { return state.compressorTime > 0.0 && state.compressorTime < compressorTime; }

	void UpdateConverter(bool const enabled, double const dt)
	{
		state.converterTime = enabled ? std::min(bypassTime, state.converterTime + std::max(0.0, dt)) : 0.0;
	}

	bool UpdateCompressor(bool const running, bool const overload, double const dt)
	{
		state.compressorTime = running ? std::min(compressorTime, state.compressorTime + std::max(0.0, dt)) : 0.0;
		if (overload && state.compressorTime >= compressorTime)
		{
			state.nc = true;
			return true;
		}
		return false;
	}

	void Stop()
	{
		state.converterTime = 0.0;
		state.compressorTime = 0.0;
	}

	bool ResetCompressor()
	{
		auto const tripped{state.nc};
		state.nc = false;
		return tripped;
	}

	bool Restore(State const &saved)
	{
		if (!(saved.converterTime >= 0.0 && saved.converterTime <= bypassTime &&
		      saved.compressorTime >= 0.0 && saved.compressorTime <= compressorTime) ||
		    (saved.nc && saved.compressorTime != 0.0))
		{
			return false;
		}
		state = saved;
		return true;
	}

  private:
	State state;
};

} // namespace physics::em10
