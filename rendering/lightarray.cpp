/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

/*
    MaSzyna EU07 locomotive simulator
    Copyright (C) 2001-2004  Marcin Wozniak and others

*/

#include "stdafx.h"
#include "rendering/lightarray.h"
#include "vehicle/DynObj.h"

void
light_array::insert( TDynamicObject const *Owner ) {

    // we're only storing lights for locos, which have two sets of lights, front and rear
    // for a more generic role this function would have to be tweaked to add vehicle type-specific light combinations
    data.emplace_back( Owner, NumberOf( VehicleEnd::front ) );
    data.emplace_back( Owner, NumberOf( VehicleEnd::rear ) );
}

void
light_array::remove( TDynamicObject const *Owner ) {

    std::erase_if( data, [Owner]( light_record const &light ){ return light.owner == Owner; } );
}

namespace {

// the light set at the end of its owner, facing out
void place_light( light_array::light_record &Light ) {

    if( EndOf( Light.index ) == VehicleEnd::front ) {
        // front light set
        Light.position = Light.owner->GetPosition() + ( Light.owner->VectorFront() * ( std::max( 0.0, Light.owner->GetLength() * 0.5 - 2.0 ) ) );
        Light.direction = glm::make_vec3( glm::value_ptr(Light.owner->VectorFront()) ); // TODO: It is needed to get value_ptr and then make_vec3?
    }
    else {
        // rear light set
        Light.position = Light.owner->GetPosition() - ( Light.owner->VectorFront() * ( std::max( 0.0, Light.owner->GetLength() * 0.5 - 2.0 ) ) );
        Light.direction = glm::make_vec3( glm::value_ptr(Light.owner->VectorFront()) ); // TODO: It is needed to get value_ptr and then make_vec3?
        Light.direction.x = -Light.direction.x;
        Light.direction.z = -Light.direction.z;
    }
}

// Keep each beam independent. The switch can already be off while a hot
// filament still lights the track. Both renderers use the same weights.
void updateLamps(light_array::light_record &record) {
    auto const end{EndOf(record.index)};
    auto const installed{record.owner->LightList(end)};
    auto const level = [&record, installed, end](int const lamp) {
        if ((installed & lamp) == 0)
            return 0.f;
        auto const output{record.owner->LampLevel(end, lamp)};
        return output > 0.0001f ? output : 0.f;
    };
    auto const left{level(light::headlight_left)};
    auto const right{level(light::headlight_right)};
    auto const upper{level(light::headlight_upper)};
    auto const highLeft{level(light::highbeamlight_left)};
    auto const highRight{level(light::highbeamlight_right)};
    record.count = (left > 0) + (right > 0) + (upper > 0) + (highLeft > 0) + (highRight > 0);
    record.intensity = 0;
    record.state = glm::vec3{0.f};
    if (record.count == 0 || (end == VehicleEnd::front ? record.owner->HeadlightsAoff : record.owner->HeadlightsBoff))
        return;
    auto const scale{static_cast<float>(record.owner->HeadlightsMultiplier())};
    auto const mean{(left + right + upper + highLeft + highRight) / record.count};
    record.intensity = std::log(static_cast<float>(record.count) + 1.f) * scale * mean;
    record.state = glm::vec3{std::max(left, highLeft), upper, std::max(right, highRight)} * scale;
    record.color = record.owner->HeadlightsColor();
}

} // namespace

void
light_array::update_positions() {

    for( auto &light : data ) {
        place_light( light );
    }
}

// updates records in the collection
void
light_array::update() {

    for( auto &light : data ) {
        // update light parameters to match current data of the owner
        place_light( light );
        updateLamps(light);
    }
}
