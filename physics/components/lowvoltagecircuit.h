/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "physics/components/lowvoltagebus.h"

#include <array>
#include <optional>
#include <vector>

namespace physics
{

// Instantaneous DC network. Branch indices stay valid when more equipment is added.
class LowVoltageCircuit
{
  public:
	using Bus = LowVoltageBus;
	using BranchId = std::size_t;

	// Resistances in ohms (strictly positive). Zero fuse rating means no fuse.
	[[nodiscard]] std::optional<BranchId> AddSource(Bus bus, double emf, double resistance, double fuseAmps = 0);
	[[nodiscard]] std::optional<BranchId> AddLoad(Bus bus, double resistance, double fuseAmps = 0);
	[[nodiscard]] std::optional<BranchId> Connect(Bus from, Bus to, double resistance, double fuseAmps = 0);
	[[nodiscard]] bool SetSource(BranchId id, double emf, double resistance);
	[[nodiscard]] bool SetEnabled(BranchId id, bool enabled);
	[[nodiscard]] bool ReplaceFuse(BranchId id);

	// Opening the disconnect breaks links to the battery bus. Local terminal loads stay connected.
	void Update(bool batteryOn);
	[[nodiscard]] bool Empty() const { return branches.empty(); }
	[[nodiscard]] LowVoltageReading const &Reading(Bus bus) const { return readings.at(static_cast<std::size_t>(bus)); }
	[[nodiscard]] double Current(BranchId id) const { return branches.at(id).current; }
	[[nodiscard]] bool FuseBlown(BranchId id) const { return branches.at(id).blown; }

  private:
	enum class Kind { source, load, link };
	struct Branch
	{
		Kind kind;
		Bus from;
		Bus to;
		double emf;
		double resistance;
		double fuseAmps;
		bool enabled{true};
		bool blown{};
		double current{};

		[[nodiscard]] bool Conducts(bool batteryOn) const;
	};
	std::vector<Branch> branches;
	std::array<LowVoltageReading, static_cast<std::size_t>(Bus::count)> readings{};

	[[nodiscard]] std::optional<BranchId> add(Branch branch);
	void updateVoltages(bool batteryOn);
	[[nodiscard]] bool updateCurrents(bool batteryOn);
};

} // namespace physics
