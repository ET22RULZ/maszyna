/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

namespace physics { class Vehicle; }

// AI actions at the desk of a single 405E or a directly coupled pair.
namespace em10_driver
{
void PrepareAir(physics::Vehicle &lead);
bool Prepare(physics::Vehicle &lead, int direction);
bool GroupsReady(physics::Vehicle const &lead);
bool IncreasePower(physics::Vehicle &lead);
bool IncreaseBrake(physics::Vehicle &lead, int vehicles);
bool DecreaseBrake(physics::Vehicle &lead);
} // namespace em10_driver
