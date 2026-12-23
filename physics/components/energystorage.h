/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "physics/components/leadacidbattery.h"
#include "physics/components/nickelironbattery.h"
#include "physics/components/storageport.h"

#include <concepts>

namespace physics
{

// A future model supplies its own Config, Snapshot and storage law. Neither Ah nor an OCV table
// is part of the electrical contract, so a capacitor can keep charge or voltage instead.
template <StorageTechnology Kind>
concept SupportedStorage = requires(StorageModel<Kind> &model, StorageModel<Kind> const &readOnly,
                                    StoragePort::Input const &input, StoragePort::Source &source, StoragePort::Result &result)
{
	StorageModel<Kind>{StoragePort::DischargeProtection::external};
	{ model.config } -> std::same_as<typename StorageModel<Kind>::Config &>;
	{ readOnly.LastPoint() } -> std::same_as<StoragePort::Point const &>;
	{ readOnly.Describe(input.connection, source) } -> std::same_as<bool>;
	{ readOnly.CurrentLimits(input.connection, input.dt) } -> std::same_as<StoragePort::Limits>;
	{ readOnly.Evaluate(input, result) } -> std::same_as<bool>;
	{ model.Update(input, result) } -> std::same_as<bool>;
	{ readOnly.TakeSnapshot() } -> std::same_as<typename StorageModel<Kind>::Snapshot>;
	{ model.RestoreSnapshot(readOnly.TakeSnapshot()) } -> std::same_as<bool>;
};

template <StorageRole Use, StorageTechnology Kind>
    requires SupportedStorage<Kind>
class EnergyStorage final : public StorageModel<Kind>
{
  public:
	static constexpr StorageRole role{Use};
	static constexpr StorageTechnology technology{Kind};

	EnergyStorage()
	    : StorageModel<Kind>{Use == StorageRole::auxiliary ? StoragePort::DischargeProtection::external
	                                                       : StoragePort::DischargeProtection::internal}
	{
	}

	// Identical section counts do not make a starter's saved state a traction battery's state.
	struct Snapshot : StorageModel<Kind>::Snapshot
	{
	};

	[[nodiscard]] Snapshot TakeSnapshot() const { return {StorageModel<Kind>::TakeSnapshot()}; }
	[[nodiscard]] bool RestoreSnapshot(Snapshot const &snapshot) { return StorageModel<Kind>::RestoreSnapshot(snapshot); }
};

template <StorageTechnology Kind>
using AuxiliaryBatteryFor = EnergyStorage<StorageRole::auxiliary, Kind>;

using TractionBattery = EnergyStorage<StorageRole::traction, StorageTechnology::leadAcid>;
using AuxiliaryBattery = AuxiliaryBatteryFor<StorageTechnology::leadAcid>;
using StarterBattery = EnergyStorage<StorageRole::starter, StorageTechnology::leadAcid>;

} // namespace physics
