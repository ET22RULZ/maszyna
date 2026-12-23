/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "physics/components/auxiliarybattery.h"
#include "physics/components/lowvoltagebus.h"

#include <array>
#include <optional>
#include <span>
#include <variant>
#include <vector>

namespace physics
{

// Local DC network. Branch indices stay valid when more equipment is added.
class LowVoltageCircuit
{
  public:
	using Bus = LowVoltageBus;
	using BranchId = std::size_t;
	using Battery = std::variant<AuxiliaryBattery, AuxiliaryBatteryFor<StorageTechnology::nickelIron>>;

	struct SwitchEvent
	{
		double time{}; // seconds from the start of this step
		BranchId branch{};
		bool enabled{};
	};

	struct Balance
	{
		double sourceJ{}; // external sources at their terminals
		double batteryJ{}; // positive on discharge
		double loadJ{};
		double wireJ{};
		double maxResidual{}; // largest accepted bus current imbalance in A
		std::size_t iterations{};
		std::size_t intervals{};
	};

	// Resistances in ohms (strictly positive). Zero fuse rating means no fuse.
	[[nodiscard]] std::optional<BranchId> AddSource(Bus bus, double emf, double resistance, double fuseAmps = 0);
	[[nodiscard]] std::optional<BranchId> AddLoad(Bus bus, double resistance, double fuseAmps = 0);
	[[nodiscard]] std::optional<BranchId> Connect(Bus from, Bus to, double resistance, double fuseAmps = 0);
	// The circuit owns the initialized pack. All its sections form one series string.
	[[nodiscard]] std::optional<BranchId> AddBattery(Battery battery, double fuseAmps = 0);
	[[nodiscard]] Battery const &BatteryAt(BranchId id) const;
	// Below the knee the load becomes resistive, with no current at zero voltage.
	[[nodiscard]] std::optional<BranchId> AddCurrentLoad(Bus bus, double amps, double kneeVoltage, double fuseAmps = 0);
	[[nodiscard]] std::optional<BranchId> AddPowerLoad(Bus bus, double watts, double kneeVoltage, double fuseAmps = 0);
	// A limited converter cannot absorb reverse current. Plain sources remain bidirectional.
	[[nodiscard]] bool LimitSource(BranchId id, double amps);
	[[nodiscard]] bool SetSource(BranchId id, double emf, double resistance);
	[[nodiscard]] bool SetEnabled(BranchId id, bool enabled);
	[[nodiscard]] bool ReplaceFuse(BranchId id);

	// Opening the disconnect breaks links to the battery bus. Local terminal loads stay connected.
	bool Update(bool batteryOn, double seconds = 0, std::span<SwitchEvent const> events = {}, unsigned iterationLimit = 64);
	[[nodiscard]] Balance const &LastBalance() const { return balance; }
	[[nodiscard]] bool Empty() const { return branches.empty(); }
	[[nodiscard]] LowVoltageReading const &Reading(Bus bus) const { return readings.at(static_cast<std::size_t>(bus)); }
	[[nodiscard]] double Current(BranchId id) const { return branches.at(id).current; }
	[[nodiscard]] bool FuseBlown(BranchId id) const { return branches.at(id).blown; }

  private:
	enum class Kind { source, load, link, currentLoad, powerLoad };
	enum class Region { linear, blocked, limited };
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
		double currentLimit{};
		double demand{};
		double knee{};
		Region region{Region::linear};
		std::optional<std::size_t> pack{};

		[[nodiscard]] double Conductance(double volts) const;
		[[nodiscard]] bool Conducts(bool batteryOn) const;
	};
	struct Pack
	{
		Battery model;
		BranchId branch;
		int series;
		StoragePort::Result trial;
	};
	std::vector<Pack> packs;
	std::vector<Branch> branches;
	Balance balance;
	std::array<LowVoltageReading, static_cast<std::size_t>(Bus::count)> readings{};

	[[nodiscard]] std::optional<BranchId> add(Branch branch);
	void updateVoltages(bool batteryOn);
	[[nodiscard]] double updateCurrents(bool batteryOn);
	[[nodiscard]] bool settle(bool batteryOn, unsigned iterationLimit);
	[[nodiscard]] bool selectRegions(bool batteryOn);
	[[nodiscard]] bool preparePacks();
	[[nodiscard]] bool checkPacks(double &duration, bool &opened);
	[[nodiscard]] bool commitPacks(double duration);
	[[nodiscard]] StoragePort::Input inputFor(Pack const &pack, double duration) const;
	[[nodiscard]] bool advance(bool batteryOn, double seconds, unsigned iterationLimit);
	[[nodiscard]] bool advanceInterval(bool batteryOn, double seconds, unsigned iterationLimit);
	[[nodiscard]] bool run(bool batteryOn, double seconds, std::span<SwitchEvent const> events, unsigned iterationLimit);
	void account(double seconds);
};

} // namespace physics
