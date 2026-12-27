/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "physics/vehicle.h"
#include "vehicle/DynObj.h"

#include <cmath>

// where the AI driver looks ahead from: the vehicle at the head of the consist the way it goes, and the coupler of it that leads
// (TController::scan_obstacles(), and the level crossings of TController::adjust_desired_speed_for_obstacles())
namespace ai_lookahead {

struct From {
	TDynamicObject const *vehicle{nullptr};
	int coupler{0}; // the number of the end, as NumberOf(VehicleEnd)
};

// Ends: the end vehicles of the consist, in the order of the intended travel direction; Speed [m/s]: of the vehicle the driver
// sits in, Driven; Direction: the way the driver was told to go along the consist
inline From Of(ByEnd<TDynamicObject *> const &ends, double const speed, int const direction, TDynamicObject const &driven) {
	// HACK: vehicle order in the consist is based on intended travel direction
	// if our actual travel direction doesn't match that, we should be scanning from the other end of the consist
	// we cast to int to avoid getting confused by microstutters
	auto const *front{ends[static_cast<int>(speed) * direction >= 0 ? VehicleEnd::front : VehicleEnd::rear]};
	// for moving vehicle determine heading from velocity; for standing fall back on the set direction
	bool towardsfront;
	if (std::abs(front->physics->V()) > 0.5) {
		// ignore potential micro-stutters in oposite direction during "almost stop"
		towardsfront = front->physics->V() > 0.0;
	}
	else {
		towardsfront = driven.DirectionGet() == front->DirectionGet() ? direction >= 0 : direction <= 0;
	}
	// towards coupler 0, or towards coupler 1
	return From{front, NumberOf(towardsfront ? VehicleEnd::front : VehicleEnd::rear)};
}

} // namespace ai_lookahead
