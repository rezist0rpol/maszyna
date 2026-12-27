/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/crossingyield.h"

#include "vehicle/carfollowing.h"
#include "world/worldgeometry.h"

#include <algorithm>
#include <iterator>
#include <vector>

namespace crossing_yield {

bool Closed(std::span<Train const> const Trains) {
	return std::ranges::any_of(Trains, [](Train const &train) {
		if (train.distance <= 0.0) {
			// on the crossing
			return true;
		}
		return train.closing > standing && train.distance / train.closing < warningTime;
	});
}

bool Occupied(std::span<Train const> const Trains) {
	return std::ranges::any_of(Trains, [](Train const &train) { return train.distance <= 0.0; });
}

State StateOf(std::span<Train const> const Trains) {
	return State{Closed(Trains), Occupied(Trains)};
}

bool Stops(double const Own, double const Front) {
	if (Front < committed) {
		return false;
	}
	auto const speed{std::max(Own, 0.0) / 3.6};
	// the braking to stop before it is committed
	auto const room{Front - committed};
	return speed * speed / (2.0 * room) <= car_following::hardestBraking;
}

double StoppingGap(double const Front) {
	return Front - stopShort + car_following::standstillGap;
}

car_following::Advice Advise(double const Own, double const Front) {
	auto result{car_following::Follow(Own, 0.0, StoppingGap(Front))};
	if (Front - stopShort < creep) {
		result.velocity = 0.0;
	}
	return result;
}

Train TrainAt(glm::dvec3 const &Crossing, double const HalfRoad, glm::dvec3 const &Position, double const Length,
              glm::dvec3 const &Velocity) {
	// level at the rail vehicle: across the vertical there, which isn't the y of the world on a curved body
	auto const apart{world_geometry::level_vector(Position, Crossing - Position)};
	auto const distance{glm::length(apart)};
	Train result;
	result.distance = distance - 0.5 * Length - HalfRoad;
	result.closing = distance > 1e-3 ? glm::dot(Velocity, apart / distance) : 0.0;
	return result;
}

namespace {

// what a car makes of the crossings on its way
struct Way {
	double length{0.0}; // [m] of the car
	double out{freeWay}; // [m] ahead of its front a vehicle stands on its way
};

// the stop of a car before the crossings, which are one to it and in the order it comes to them: short of the first one while
// it is short of it, short of the rails a rail vehicle is on once it is among them
std::optional<Stop> stopAt(std::span<Crossing const> const Crossings, Way const &Car) {
	auto const closed{std::ranges::any_of(Crossings, [](Crossing const &crossing) { return crossing.rails.closed; })};
	auto const occupied{std::ranges::any_of(Crossings, [](Crossing const &crossing) { return crossing.rails.occupied; })};
	if (auto const &first{Crossings.front()}; first.entry >= 0.0) {
		// the room to leave them all behind the one standing ahead
		auto const last{std::ranges::max(Crossings, {}, &Crossing::exit).exit};
		auto const taken{Car.out < last + Car.length + car_following::standstillGap};
		if (false == closed && false == taken) {
			return std::nullopt;
		}
		return Stop{first.entry, occupied};
	}
	// among them already: on over the rest, but not into a rail vehicle
	auto const blocked{std::ranges::find_if(Crossings, [](Crossing const &crossing) { return crossing.rails.occupied && crossing.entry >= 0.0; })};
	if (blocked == Crossings.end()) {
		return std::nullopt;
	}
	return Stop{blocked->entry, true};
}

} // namespace

std::optional<Stop> StopBefore(std::span<Crossing const> const Crossings, double const Length, double const WayOut) {
	Way const car{std::max(Length, 0.0), WayOut};
	// those no part of it is past yet, in the order it comes to them
	std::vector<Crossing> ahead;
	std::ranges::copy_if(Crossings, std::back_inserter(ahead), [&car](Crossing const &crossing) { return crossing.exit >= -car.length; });
	std::ranges::sort(ahead, {}, &Crossing::entry);
	auto const room{car.length + waitingRoom};
	std::size_t from{0};
	while (from < ahead.size()) {
		// as far as each next one is too near to those before it
		auto to{from + 1};
		auto reach{ahead[from].exit};
		while (to < ahead.size() && ahead[to].entry - reach < room) {
			reach = std::max(reach, ahead[to].exit);
			++to;
		}
		if (auto const stop{stopAt(std::span{ahead}.subspan(from, to - from), car)}; stop.has_value()) {
			return stop;
		}
		from = to;
	}
	return std::nullopt;
}

double WayOut(double const Queue, double const Told, double const Length) {
	return std::min(Queue, Told >= freeWay ? freeWay : Told - std::max(Length, 0.0));
}

Edges EdgesOf(int const Direction, double const From, double const To) {
	auto const low{std::min(From, To)};
	auto const high{std::max(From, To)};
	return Direction > 0 ? Edges{low, high} : Edges{high, low};
}

double Ahead(glm::dvec3 const &End, glm::dvec3 const &Heading, glm::dvec3 const &Point) {
	if (world_geometry::current_body().curved()) {
		// the heading lies level at the end, so the height of the point doesn't go into it
		return glm::dot(Point - End, Heading);
	}
	return (Point.x - End.x) * Heading.x + (Point.z - End.z) * Heading.z;
}

} // namespace crossing_yield
