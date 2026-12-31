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
#include <cmath>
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

double Arrives(Train const &Vehicle) {
	if (Vehicle.distance <= 0.0) {
		return 0.0;
	}
	return Vehicle.closing > standing ? Vehicle.distance / Vehicle.closing : never;
}

State StateOf(std::span<Train const> const Trains) {
	State result{Closed(Trains), Occupied(Trains)};
	for (auto const &train : Trains) {
		if (auto const arrives{Arrives(train)}; arrives < result.arrives) {
			result.arrives = arrives;
			result.train = train.id;
		}
	}
	return result;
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

// the bits of the two numbers stirred into one (the finalizer of MurmurHash3, with the second number put through the golden
// ratio first): which of the drivers is careless before which train has to look like chance, and be none
std::uint32_t stirred(std::uint32_t const First, std::uint32_t const Second, std::uint32_t const Salt) {
	auto value{First ^ (Second * 0x9e3779b9u) ^ Salt};
	value ^= value >> 16;
	value *= 0x85ebca6bu;
	value ^= value >> 13;
	value *= 0xc2b2ae35u;
	value ^= value >> 16;
	return value;
}

// a number from 0 up to 1 of all its bits
double unitOf(std::uint32_t const Value) {
	return static_cast<double>(Value) / 4294967296.0;
}

} // namespace

Manner MannerOf(double const Share, std::uint32_t const Car, std::uint32_t const Train) {
	if (unitOf(stirred(Car, Train, 0x51ed270bu)) * 100.0 >= Share) {
		return Manner::careful;
	}
	auto const which{unitOf(stirred(Car, Train, 0x2545f491u))};
	if (which < noseInShare) {
		return Manner::noseIn;
	}
	return which < noseInShare + stallsShare ? Manner::stalls : Manner::crosses;
}

double Fraction(std::uint32_t const Car, std::uint32_t const Train) {
	return unitOf(stirred(Car, Train, 0x7f4a7c15u));
}

double Chance(std::uint32_t const Car, std::uint32_t const Train) {
	return unitOf(stirred(Car, Train, 0x3c6ef372u));
}

double PullOutTime(double const Distance) {
	// speeding up over a part of the way, braking over the rest of it
	return pullOutReaction + std::sqrt(2.0 * std::max(Distance, 0.0) * (1.0 / pullOutAcceleration + 1.0 / pullOutBraking));
}

double CrossTimeLeft(double const Distance, double const Speed) {
	// speeding up to its pace, and on at it; one faster than that as it goes
	auto const pace{crossPaceGone / 3.6};
	auto const way{std::max(Distance, 0.0)};
	auto const speed{std::max(Speed, 0.0) / 3.6};
	if (speed >= pace) {
		return way / speed;
	}
	auto const speedingUp{0.5 * (pace * pace - speed * speed) / crossAcceleration};
	if (way <= speedingUp) {
		return (std::sqrt(speed * speed + 2.0 * crossAcceleration * way) - speed) / crossAcceleration;
	}
	return (pace - speed) / crossAcceleration + (way - speedingUp) / pace;
}

double CrossTime(double const Distance) {
	return crossReaction + CrossTimeLeft(Distance, 0.0);
}

double CrossMargin(double const Chance) {
	if (Chance < crossEarlyShare) {
		return std::lerp(crossEarlyLeast, crossEarlyMost, Chance / crossEarlyShare);
	}
	return std::lerp(-crossLate, crossAhead, (Chance - crossEarlyShare) / (1.0 - crossEarlyShare));
}

namespace {

// a car at the crossings on its way
struct Car {
	double length{0.0}; // [m] of the car
	double out{freeWay}; // [m] ahead of its front a vehicle stands on its way
};

// the stop of a car before the crossings, which are one to it and in the order it comes to them: short of the first one while
// it is short of it, short of the rails a rail vehicle is on once it is among them
std::optional<Stop> stopAt(std::span<Crossing const> const Crossings, Car const &car) {
	auto const closed{std::ranges::any_of(Crossings, [](Crossing const &crossing) { return crossing.rails.closed; })};
	auto const occupied{std::ranges::any_of(Crossings, [](Crossing const &crossing) { return crossing.rails.occupied; })};
	if (auto const &first{Crossings.front()}; first.entry >= 0.0) {
		// the room to leave them all behind the one standing ahead
		auto const last{std::ranges::max(Crossings, {}, &Crossing::exit).exit};
		auto const taken{car.out < last + car.length + car_following::standstillGap};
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

// [m] ahead of the front of the car, where the axis of the rails of the crossing Of is: the middle of their room over all the
// pieces of that crossing among the Crossings
double axisOf(std::span<Crossing const> const Crossings, Crossing const &Of) {
	auto begins{Of.entry};
	auto ends{Of.exit};
	if (Of.line != 0) {
		for (auto const &piece : Crossings) {
			if (piece.line == Of.line) {
				begins = std::min(begins, piece.entry);
				ends = std::max(ends, piece.exit);
			}
		}
	}
	return 0.5 * (begins + ends);
}

// [km/h] a car going this much faster than crossPace never set off from its waiting place: it is one which didn't brake
constexpr double paceSlack{5.0};

// what a careless driver does before the crossings, which are one to the car and in the order it comes to them; none: as the
// careful do
std::optional<Way> carelessAt(std::span<Crossing const> const Crossings, Car const &car, Driver const &Who) {
	if (Who.share <= 0.0) {
		return std::nullopt;
	}
	// before a train which comes, not into one which is there
	auto const closed{[](Crossing const &crossing) { return crossing.rails.closed; }};
	if (std::ranges::none_of(Crossings, closed)) {
		return std::nullopt;
	}
	if (std::ranges::any_of(Crossings, [](Crossing const &crossing) { return crossing.rails.occupied; })) {
		// by the rules of the careful a car among the rails drives on, to clear them: so did one caught there on its way to
		// stop with its nose in the way of the train, and one which slid in as it braked for the train, into the side of the
		// train. where drivers are careless, a car going no faster than at a crawl whose front is in the room of rails a rail
		// vehicle is on stays where it is, however near; one past that room drives on
		auto const inRoom{std::ranges::find_if(Crossings, [](Crossing const &crossing) { return crossing.rails.occupied && crossing.entry < 0.0 && crossing.exit >= 0.0; })};
		if (inRoom != Crossings.end() && Who.speed <= crossPace + paceSlack) {
			Way stays;
			stays.stop = Stop{inRoom->entry, true};
			return stays;
		}
		return std::nullopt;
	}
	// the rails the first train comes on
	auto coming{Crossings.end()};
	for (auto crossing{Crossings.begin()}; crossing != Crossings.end(); ++crossing) {
		if (crossing->rails.closed && (coming == Crossings.end() || crossing->rails.arrives < coming->rails.arrives)) {
			coming = crossing;
		}
	}
	auto const manner{MannerOf(Who.share, Who.car, coming->rails.train)};
	if (manner == Manner::careful) {
		return std::nullopt;
	}
	// not up to a vehicle standing past them, which the car couldn't get around
	auto const &first{Crossings.front()};
	auto const last{std::ranges::max(Crossings, {}, &Crossing::exit).exit};
	if (car.out < last + car.length + car_following::standstillGap) {
		return std::nullopt;
	}
	Way result;
	result.heedless = true;
	result.manner = manner;
	result.arrives = coming->rails.arrives;
	result.signalsFrom = first.entry - signalReach;
	result.signalsTo = last + signalReach;
	auto const axis{axisOf(Crossings, *coming)};
	auto const fraction{Fraction(Who.car, coming->rails.train)};
	if (manner == Manner::noseIn) {
		// the front that near the axis of those rails, or where it is if it came to stand a little further on; a car past the
		// place drives on, one still far from it is as careful as the others for now
		auto const front{axis + std::lerp(-noseShort, nosePast, fraction)};
		if (front < -creep || front > noseReach) {
			return std::nullopt;
		}
		// one which stands short of the rails as the others do (it waited for another train, or behind a car) moves up to the
		// place only long before the train, to stand there as it comes: not at it
		if (first.entry >= 0.0 && Who.speed < standstill && coming->rails.arrives < noseLeast) {
			return std::nullopt;
		}
		result.stop = Stop{std::max(front, 0.0) + stopShort, true};
		return result;
	}
	auto const waiting{first.entry < waitingReach};
	// it stands at its waiting place
	auto const stands{first.entry >= 0.0 && waiting && Who.speed < standstill};
	auto const chance{Chance(Who.car, coming->rails.train)};
	if (manner == Manner::stalls) {
		// the middle of the car that far from the axis of those rails, short of it for one half of the cars and past it for the
		// other
		auto const aside{fraction < 0.5 ? -std::lerp(pullOutNear, pullOutFar, 2.0 * fraction) : std::lerp(pullOutNear, pullOutFar, 2.0 * fraction - 1.0)};
		auto const front{axis + 0.5 * car.length + aside};
		if (front < -creep) {
			return std::nullopt;
		}
		// from standing at its waiting place, long before the train, with the time left to be seen standing on the rails; on
		// its way since, and standing there
		auto setsOff{Who.pulledOut && waiting};
		if (false == setsOff && stands) {
			setsOff = coming->rails.arrives <= std::lerp(stallLeast, stallMost, chance) && coming->rails.arrives >= PullOutTime(front) + stallAhead;
		}
		if (false == setsOff) {
			return std::nullopt;
		}
		result.pullsOut = true;
		// it goes as it likes till it has to brake to stand there
		auto const room{std::max(front, 0.0)};
		auto const speed{std::max(Who.speed, 0.0) / 3.6};
		if (room <= speed * speed / (2.0 * pullOutBraking) + speed * pullOutReaction + creep) {
			result.stop = Stop{room + stopShort, true};
		}
		return result;
	}
	// over before the train without stopping. [m] what its front has to go for its middle to be over the axis of those rails
	auto const over{axis + 0.5 * car.length};
	// coming up to the crossing at speed, near enough to tell
	auto const runs{first.entry >= 0.0 && Who.speed >= runLeast && over <= runReach};
	// on its way since it set off, or since it didn't brake
	auto goes{Who.pulledOut && (waiting || runs)};
	if (goes && Who.speed <= crossPace + paceSlack && (axis > trainHalfWidth || Who.speed < standstill)) {
		// one which set off from its waiting place and is still short of the way of the train, or stands again, goes on while
		// that takes it over no later than crossLate after the train gets there. one which got going slower than that, or before
		// a train which sped up, stops however near it is, as before a train which is on the rails, and stays out of its side
		result.margin = coming->rails.arrives - CrossTimeLeft(over, Who.speed);
		if (result.margin < -crossLate) {
			Way stays;
			stays.stop = Stop{first.entry, true};
			stays.pullsOut = true;
			stays.manner = manner;
			stays.arrives = coming->rails.arrives;
			stays.margin = result.margin;
			return stays;
		}
	}
	if (false == goes && stands) {
		// from standing at its waiting place, to be over as the train gets there: a little before it or a little after. setting
		// off now it would be over that long before the train
		result.margin = coming->rails.arrives - CrossTime(over);
		// at its time, or later if it stood there only then; not so late as to go into the side of the train
		auto const meant{CrossMargin(chance)};
		goes = result.margin <= meant && result.margin >= std::max(meant - pullOutWindow, -crossLate);
	}
	if (false == goes && runs) {
		// as it goes it would be over that long before the train
		result.margin = coming->rails.arrives - over / (Who.speed / 3.6);
		goes = result.margin >= -runLate && result.margin <= runAhead;
	}
	if (false == goes) {
		return std::nullopt;
	}
	result.pullsOut = true;
	// one which set off from its waiting place goes over at a crawl; one which never stopped as fast as it likes
	result.pace = Who.speed <= crossPace + paceSlack ? crossPace : 0.0;
	return result;
}

// the crossings no part of the car is past yet, in the order it comes to them
std::vector<Crossing> aheadOf(std::span<Crossing const> const Crossings, double const Length) {
	std::vector<Crossing> ahead;
	std::ranges::copy_if(Crossings, std::back_inserter(ahead), [Length](Crossing const &crossing) { return crossing.exit >= -Length; });
	std::ranges::sort(ahead, {}, &Crossing::entry);
	return ahead;
}

// where those too near to the ones before them for the car to wait between end: the crossings from From up to it are one to it
std::size_t groupEnd(std::span<Crossing const> const Ahead, std::size_t const From, double const Length) {
	auto const room{Length + waitingRoom};
	auto to{From + 1};
	auto reach{Ahead[From].exit};
	while (to < Ahead.size() && Ahead[to].entry - reach < room) {
		reach = std::max(reach, Ahead[to].exit);
		++to;
	}
	return to;
}

} // namespace

std::optional<Stop> StopBefore(std::span<Crossing const> const Crossings, double const Length, double const WayOut) {
	Car const car{std::max(Length, 0.0), WayOut};
	auto const ahead{aheadOf(Crossings, car.length)};
	std::size_t from{0};
	while (from < ahead.size()) {
		auto const to{groupEnd(ahead, from, car.length)};
		if (auto const stop{stopAt(std::span{ahead}.subspan(from, to - from), car)}; stop.has_value()) {
			return stop;
		}
		from = to;
	}
	return std::nullopt;
}

Way WayOver(std::span<Crossing const> const Crossings, double const Length, Road const &Ahead, Driver const &Who) {
	auto const length{std::max(Length, 0.0)};
	// a careless driver minds the vehicle standing ahead, not what the road tells it
	Car const careless{length, Ahead.queue};
	Car const careful{length, WayOut(Ahead.queue, Ahead.told, length)};
	auto const ahead{aheadOf(Crossings, length)};
	std::size_t from{0};
	while (from < ahead.size()) {
		auto const to{groupEnd(ahead, from, length)};
		auto const group{std::span{ahead}.subspan(from, to - from)};
		if (auto const way{carelessAt(group, careless, Who)}; way.has_value()) {
			return *way;
		}
		if (auto const stop{stopAt(group, careful)}; stop.has_value()) {
			return Way{stop};
		}
		from = to;
	}
	return Way{};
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
