#include "stdafx.h"
#include "doctest.h"

#include "vehicle/carfollowing.h"
#include "vehicle/crossingyield.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include <glm/glm.hpp>

// the AI driver of a road vehicle at a level crossing a train comes to (vehicle/crossingyield.h)

namespace {

// a car going at Own [km/h] with its front Front [m] short of the room of the rails of a closed crossing, for Time [s]: it takes the
// advice of the stop once in Reaction [s] as speed.cpp does, brakes with what it asks for, and otherwise speeds up at 1.5 m/s² up to
// the speed it may go at, at most 70 km/h. the front where it ends, its speed, and whether it went on over the crossing
struct approach {
	double front{0.0};
	double speed{0.0};
	bool wentOn{false};
};

approach approach_for(double Own, double Front, double const Time, double const Reaction = 0.1) {
	constexpr double step{0.02};
	approach result;
	double velocity{Own / 3.6};
	double braking{0.0};
	double cap{70.0};
	double sinceAdvice{Reaction};
	bool decided{false};
	bool stopping{false};
	auto const steps{static_cast<int>(std::ceil(Time / step))};
	for (auto count{0}; count < steps; ++count) {
		sinceAdvice += step;
		if (sinceAdvice >= Reaction) {
			sinceAdvice = 0.0;
			if (false == decided || stopping) {
				stopping = crossing_yield::Stops(velocity * 3.6, Front);
				decided = true;
			}
			cap = 70.0;
			braking = 0.0;
			if (stopping) {
				auto const advice{crossing_yield::Advise(velocity * 3.6, Front)};
				cap = std::min(cap, std::floor(advice.velocity));
				braking = advice.acceleration;
			}
		}
		double acceleration{0.0};
		if (braking < 0.0) {
			acceleration = braking;
		} else if (velocity * 3.6 > cap + 1.0) {
			acceleration = -car_following::comfortableBraking;
		} else if (velocity * 3.6 < cap) {
			acceleration = 1.5;
		}
		velocity = std::max(0.0, velocity + acceleration * step);
		Front -= velocity * step;
	}
	result.front = Front;
	result.speed = velocity * 3.6;
	result.wentOn = Front < 0.0;
	return result;
}

} // namespace

TEST_CASE("crossing_yield: a train on the crossing closes it") {
	std::array const trains{crossing_yield::Train{-1.0, 0.0}};
	CHECK(crossing_yield::Closed(trains));
}

TEST_CASE("crossing_yield: no train, an open crossing") {
	std::vector<crossing_yield::Train> const none;
	CHECK_FALSE(crossing_yield::Closed(none));
}

TEST_CASE("crossing_yield: a train coming within the warning time closes it, one further off doesn't") {
	// 120 km/h, 600 m off: 18 s
	std::array const soon{crossing_yield::Train{600.0, 120.0 / 3.6}};
	CHECK(crossing_yield::Closed(soon));
	// 120 km/h, 1400 m off: 42 s
	std::array const later{crossing_yield::Train{1400.0, 120.0 / 3.6}};
	CHECK_FALSE(crossing_yield::Closed(later));
}

TEST_CASE("crossing_yield: a train standing near the crossing, or going away from it, leaves it open") {
	std::array const standing{crossing_yield::Train{20.0, 0.0}};
	CHECK_FALSE(crossing_yield::Closed(standing));
	std::array const leaving{crossing_yield::Train{5.0, -15.0}};
	CHECK_FALSE(crossing_yield::Closed(leaving));
}

TEST_CASE("crossing_yield: any one of the trains closes it") {
	std::array const trains{crossing_yield::Train{30.0, -20.0}, crossing_yield::Train{300.0, 25.0}};
	CHECK(crossing_yield::Closed(trains));
}

TEST_CASE("crossing_yield: a car stops where it still can, and goes on where it can't or is on the crossing") {
	// 50 km/h, 60 m short: about 1.6 m/s²
	CHECK(crossing_yield::Stops(50.0, 60.0));
	// standing short of it
	CHECK(crossing_yield::Stops(0.0, crossing_yield::stopShort));
	// 50 km/h, 5 m short: 21 m/s² would be needed
	CHECK_FALSE(crossing_yield::Stops(50.0, 5.0));
	// its front already in the room of the rails
	CHECK_FALSE(crossing_yield::Stops(0.0, -1.0));
	CHECK_FALSE(crossing_yield::Stops(10.0, 0.2));
}

TEST_CASE("crossing_yield: a car closing in stops short of the rails and stays") {
	for (double const own : {30.0, 50.0, 70.0}) {
		CAPTURE(own);
		auto const result{approach_for(own, 150.0, 60.0)};
		CHECK_FALSE(result.wentOn);
		CHECK(result.speed < 0.5);
		CHECK(result.front > crossing_yield::committed);
		CHECK(result.front < crossing_yield::stopShort + crossing_yield::creep + 0.5);
	}
}

TEST_CASE("crossing_yield: a slow car near the rails comes up to the stop") {
	auto const result{approach_for(10.0, 15.0, 30.0)};
	CHECK_FALSE(result.wentOn);
	CHECK(result.front > crossing_yield::stopShort - 0.5);
	CHECK(result.front < crossing_yield::stopShort + crossing_yield::creep + 0.5);
}

TEST_CASE("crossing_yield: a car standing near the stop doesn't creep up to it") {
	// clikox on Tomaszewo stood 3.3 m short of the room of the rails while a train went over, was let go at 5 km/h, looked again
	// only two seconds later and went into the side of the train at 13 km/h
	CHECK(crossing_yield::Advise(0.0, 3.3).velocity == doctest::Approx(0.0));
	auto const result{approach_for(0.0, 3.3, 30.0, 2.0)};
	CHECK_FALSE(result.wentOn);
	CHECK(result.front == doctest::Approx(3.3));
}

TEST_CASE("crossing_yield: further off a standing car moves up to the stop") {
	CHECK(crossing_yield::Advise(0.0, 20.0).velocity > 10.0);
	auto const result{approach_for(0.0, 20.0, 60.0, 2.0)};
	CHECK_FALSE(result.wentOn);
	CHECK(result.front < 10.0);
}

TEST_CASE("crossing_yield: a car too near to stop goes on over it") {
	auto const result{approach_for(60.0, 8.0, 5.0)};
	CHECK(result.wentOn);
}

TEST_CASE("crossing_yield: the gap of the stop puts the front stopShort of the rails") {
	auto const gap{crossing_yield::StoppingGap(20.0)};
	CHECK(gap - car_following::standstillGap == doctest::Approx(20.0 - crossing_yield::stopShort));
	// standing there, it is told to stand
	CHECK(car_following::Follow(0.0, 0.0, crossing_yield::StoppingGap(crossing_yield::stopShort)).velocity == doctest::Approx(0.0));
}

// a level crossing at the origin, the room of the road 3 m to each side of it along the rails, which run along z
namespace {
glm::dvec3 const crossingPoint{0.0, 0.0, 0.0};
constexpr double halfRoad{3.0};
constexpr double railVehicle{20.0};
} // namespace

TEST_CASE("crossing_yield: a train coming along the rails is seen as coming, one going away as going away") {
	// 100 m from the crossing with its middle, 120 km/h towards it: 100 - 10 - 3 m
	auto const coming{crossing_yield::TrainAt(crossingPoint, halfRoad, {0.0, 0.0, 100.0}, railVehicle, {0.0, 0.0, -120.0 / 3.6})};
	CHECK(coming.distance == doctest::Approx(87.0));
	CHECK(coming.closing == doctest::Approx(120.0 / 3.6));
	std::array const comingOnly{coming};
	CHECK(crossing_yield::Closed(comingOnly));
	// the same place, going the other way
	auto const going{crossing_yield::TrainAt(crossingPoint, halfRoad, {0.0, 0.0, 100.0}, railVehicle, {0.0, 0.0, 120.0 / 3.6})};
	CHECK(going.distance == doctest::Approx(87.0));
	CHECK(going.closing == doctest::Approx(-120.0 / 3.6));
	std::array const goingOnly{going};
	CHECK_FALSE(crossing_yield::Closed(goingOnly));
	// from the other side the signs turn round with it
	auto const fromBelow{crossing_yield::TrainAt(crossingPoint, halfRoad, {0.0, 0.0, -100.0}, railVehicle, {0.0, 0.0, 120.0 / 3.6})};
	CHECK(fromBelow.closing == doctest::Approx(120.0 / 3.6));
}

TEST_CASE("crossing_yield: a rail vehicle whose end reaches into the room of the road is on the crossing") {
	auto const on{crossing_yield::TrainAt(crossingPoint, halfRoad, {0.0, 0.0, 12.0}, railVehicle, {0.0, 0.0, 0.0})};
	CHECK(on.distance < 0.0);
	std::array const onOnly{on};
	CHECK(crossing_yield::Closed(onOnly));
	// its middle right at the crossing: no direction to it, standing as far as closing goes, and on it
	auto const across{crossing_yield::TrainAt(crossingPoint, halfRoad, crossingPoint, railVehicle, {0.0, 0.0, 10.0})};
	CHECK(across.closing == doctest::Approx(0.0));
	CHECK(across.distance == doctest::Approx(-13.0));
}

TEST_CASE("crossing_yield: the distance of a train is taken in the plan") {
	// on an embankment 8 m above the crossing point
	auto const above{crossing_yield::TrainAt(crossingPoint, halfRoad, {0.0, 8.0, 100.0}, railVehicle, {0.0, 0.0, -20.0})};
	CHECK(above.distance == doctest::Approx(87.0));
	CHECK(above.closing == doctest::Approx(20.0));
	// going across the line to the crossing, not towards it
	auto const across{crossing_yield::TrainAt(crossingPoint, halfRoad, {0.0, 0.0, 100.0}, railVehicle, {20.0, 0.0, 0.0})};
	CHECK(across.closing == doctest::Approx(0.0));
}

TEST_CASE("crossing_yield: a car meets the edge of the room of the rails nearer to it first, whichever way it goes") {
	// the room 10 to 16 m along the road track from its point 1
	auto const towardsTwo{crossing_yield::EdgesOf(1, 10.0, 16.0)};
	CHECK(towardsTwo.entry == doctest::Approx(10.0));
	CHECK(towardsTwo.exit == doctest::Approx(16.0));
	auto const towardsOne{crossing_yield::EdgesOf(-1, 10.0, 16.0)};
	CHECK(towardsOne.entry == doctest::Approx(16.0));
	CHECK(towardsOne.exit == doctest::Approx(10.0));
	// the ends of the room given the other way round
	auto const swapped{crossing_yield::EdgesOf(1, 16.0, 10.0)};
	CHECK(swapped.entry == doctest::Approx(10.0));
	CHECK(swapped.exit == doctest::Approx(16.0));
}

TEST_CASE("crossing_yield: how far ahead a point of the road is, along the heading in the plan") {
	glm::dvec3 const end{5.0, 1.0, 5.0};
	glm::dvec3 const heading{0.0, 0.0, 1.0};
	CHECK(crossing_yield::Ahead(end, heading, {9.0, 30.0, 25.0}) == doctest::Approx(20.0));
	// behind it
	CHECK(crossing_yield::Ahead(end, heading, {5.0, 1.0, 2.0}) == doctest::Approx(-3.0));
	// along a bend of 50 m radius, never further than along the road: a car brakes early rather than late
	constexpr double radius{50.0};
	for (auto const along : {5.0, 20.0, 40.0, 70.0}) {
		CAPTURE(along);
		auto const angle{along / radius};
		glm::dvec3 const point{end.x + radius * (1.0 - std::cos(angle)), end.y, end.z + radius * std::sin(angle)};
		auto const ahead{crossing_yield::Ahead(end, heading, point)};
		CHECK(ahead <= along);
		CHECK(ahead > 0.0);
	}
}

namespace {

// a line of two tracks 4.6 m apart seen from a car: the rooms of the rails 3.4 m wide, the first First [m] ahead of its front
std::array<crossing_yield::Crossing, 2> doubleTrack(double const First, crossing_yield::State const &Near, crossing_yield::State const &Far) {
	return {crossing_yield::Crossing{First, First + 3.4, Near}, crossing_yield::Crossing{First + 4.6, First + 8.0, Far}};
}

constexpr crossing_yield::State railsFree{false, false};
constexpr crossing_yield::State trainComing{true, false};
constexpr crossing_yield::State trainOnIt{true, true};
constexpr double carLength{4.5};

} // namespace

TEST_CASE("crossing_yield: what the rail vehicles make of a crossing") {
	std::array const onIt{crossing_yield::Train{-1.0, 10.0}};
	CHECK(crossing_yield::StateOf(onIt).closed);
	CHECK(crossing_yield::StateOf(onIt).occupied);
	std::array const soon{crossing_yield::Train{300.0, 25.0}};
	CHECK(crossing_yield::StateOf(soon).closed);
	CHECK_FALSE(crossing_yield::StateOf(soon).occupied);
	std::vector<crossing_yield::Train> const none;
	CHECK_FALSE(crossing_yield::StateOf(none).closed);
	CHECK_FALSE(crossing_yield::StateOf(none).occupied);
}

TEST_CASE("crossing_yield: a car waits before the first track of a line for a train on the second, not on the first track") {
	// the train comes on the far track: each crossing on its own would stop the car 2.5 m short of the far rails, on the near ones
	auto const line{doubleTrack(40.0, railsFree, trainComing)};
	auto const stop{crossing_yield::StopBefore(line, carLength)};
	REQUIRE(stop.has_value());
	CHECK(stop->front == doctest::Approx(40.0));
	CHECK_FALSE(stop->occupied);
	// the same whichever of them is given first
	std::array const turned{line[1], line[0]};
	REQUIRE(crossing_yield::StopBefore(turned, carLength).has_value());
	CHECK(crossing_yield::StopBefore(turned, carLength)->front == doctest::Approx(40.0));
	// with a train on the far rails now it stops however near it is
	auto const passing{crossing_yield::StopBefore(doubleTrack(0.3, railsFree, trainOnIt), carLength)};
	REQUIRE(passing.has_value());
	CHECK(passing->front == doctest::Approx(0.3));
	CHECK(passing->occupied);
	// no train: nothing to stop for
	CHECK_FALSE(crossing_yield::StopBefore(doubleTrack(40.0, railsFree, railsFree), carLength).has_value());
	std::vector<crossing_yield::Crossing> const none;
	CHECK_FALSE(crossing_yield::StopBefore(none, carLength).has_value());
}

TEST_CASE("crossing_yield: two lines far enough apart for the car to wait between them are two crossings") {
	// the second line 30 m past the first: the car goes over the open one and waits before the closed one
	std::array const lines{crossing_yield::Crossing{20.0, 23.4, railsFree}, crossing_yield::Crossing{53.4, 56.8, trainComing}};
	auto const stop{crossing_yield::StopBefore(lines, carLength)};
	REQUIRE(stop.has_value());
	CHECK(stop->front == doctest::Approx(53.4));
	// a lorry of 28 m with its trailer can't wait there: it stops before the first
	auto const lorry{crossing_yield::StopBefore(lines, 28.0)};
	REQUIRE(lorry.has_value());
	CHECK(lorry->front == doctest::Approx(20.0));
	// the room between them just short of the length and the waiting room, and just enough
	std::array const tight{crossing_yield::Crossing{20.0, 23.4, railsFree}, crossing_yield::Crossing{23.4 + carLength + crossing_yield::waitingRoom - 0.1, 40.0, trainComing}};
	CHECK(crossing_yield::StopBefore(tight, carLength)->front == doctest::Approx(20.0));
	std::array const enough{crossing_yield::Crossing{20.0, 23.4, railsFree}, crossing_yield::Crossing{23.4 + carLength + crossing_yield::waitingRoom + 0.1, 40.0, trainComing}};
	CHECK(crossing_yield::StopBefore(enough, carLength)->front > 23.4);
}

TEST_CASE("crossing_yield: a car among the tracks clears them all, and stops only short of rails a train is on") {
	// its front 1 m into the room of the near rails when a train is told on the far track: it goes on
	CHECK_FALSE(crossing_yield::StopBefore(doubleTrack(-1.0, railsFree, trainComing), carLength).has_value());
	CHECK_FALSE(crossing_yield::StopBefore(doubleTrack(-1.0, trainComing, trainComing), carLength).has_value());
	// not into a train on the far rails now
	auto const blocked{crossing_yield::StopBefore(doubleTrack(-1.0, railsFree, trainOnIt), carLength)};
	REQUIRE(blocked.has_value());
	CHECK(blocked->front == doctest::Approx(3.6));
	CHECK(blocked->occupied);
	// its front past the near rails, its rear still over them: among them still, it doesn't stop short of the far ones
	CHECK_FALSE(crossing_yield::StopBefore(doubleTrack(-4.0, railsFree, trainComing), carLength).has_value());
	// its front in the room of the far rails: on, a train on the near ones or not
	CHECK_FALSE(crossing_yield::StopBefore(doubleTrack(-5.0, trainOnIt, trainComing), carLength).has_value());
	// all of it past the near rails, by more than its length: only the far ones are left, and it can stop short of them
	std::array const past{crossing_yield::Crossing{-9.0, -5.6, railsFree}, crossing_yield::Crossing{1.0, 4.4, trainComing}};
	auto const stop{crossing_yield::StopBefore(past, carLength)};
	REQUIRE(stop.has_value());
	CHECK(stop->front == doctest::Approx(1.0));
	// and past them all nothing is left
	CHECK_FALSE(crossing_yield::StopBefore(doubleTrack(-20.0, trainComing, trainOnIt), carLength).has_value());
}

TEST_CASE("crossing_yield: a car doesn't drive onto a crossing it has no room to leave") {
	// the far rails end 18 m ahead; behind a vehicle standing there the car needs its length and the standstill gap past them
	auto const line{doubleTrack(10.0, railsFree, railsFree)};
	auto const needed{18.0 + carLength + car_following::standstillGap};
	auto const queue{crossing_yield::StopBefore(line, carLength, needed - 0.5)};
	REQUIRE(queue.has_value());
	CHECK(queue->front == doctest::Approx(10.0));
	CHECK_FALSE(queue->occupied);
	CHECK_FALSE(crossing_yield::StopBefore(line, carLength, needed + 0.5).has_value());
	CHECK_FALSE(crossing_yield::StopBefore(line, carLength, crossing_yield::freeWay).has_value());
	// once among the tracks it goes on up to the one standing ahead: the following of the vehicle ahead stops it
	CHECK_FALSE(crossing_yield::StopBefore(doubleTrack(-1.0, railsFree, railsFree), carLength, 8.0).has_value());
	// the stop is one the car comes to as to that of a closed crossing
	auto const end{approach_for(50.0, queue->front + 50.0, 30.0)};
	CHECK_FALSE(end.wentOn);
}

TEST_CASE("crossing_yield: a stop the road tells of on the rails, or just past them, makes the car wait before them") {
	// nothing ahead
	CHECK(crossing_yield::WayOut(crossing_yield::freeWay, crossing_yield::freeWay, carLength) == crossing_yield::freeWay);
	// a vehicle standing ahead: up to it
	CHECK(crossing_yield::WayOut(30.0, crossing_yield::freeWay, carLength) == doctest::Approx(30.0));
	// told to stop 20 m ahead: the front may come to stand a length short of that; the nearer of the two counts
	CHECK(crossing_yield::WayOut(crossing_yield::freeWay, 20.0, carLength) == doctest::Approx(20.0 - carLength));
	CHECK(crossing_yield::WayOut(12.0, 20.0, carLength) == doctest::Approx(12.0));
	CHECK(crossing_yield::WayOut(30.0, 20.0, carLength) == doctest::Approx(20.0 - carLength));
	// the signal of the crossing 0.4 m before the room of the near rails (Wielki Kac of quarkmce): the car waits before the rails,
	// 2.5 m short of their room, not at the signal with its nose over them
	auto const line{doubleTrack(40.0, railsFree, railsFree)};
	auto const atSignal{crossing_yield::StopBefore(line, carLength, crossing_yield::WayOut(crossing_yield::freeWay, 39.6 + 4.1, carLength))};
	REQUIRE(atSignal.has_value());
	CHECK(atSignal->front == doctest::Approx(40.0));
	// a stop line just past the rails, where its rear would still be over them
	CHECK(crossing_yield::StopBefore(line, carLength, crossing_yield::WayOut(crossing_yield::freeWay, 48.0 + 6.0, carLength)).has_value());
	// a signal 30 m past the crossing: on over it
	CHECK_FALSE(crossing_yield::StopBefore(line, carLength, crossing_yield::WayOut(crossing_yield::freeWay, 48.0 + 30.0, carLength)).has_value());
	// and with the signal clear the way is free again
	CHECK_FALSE(crossing_yield::StopBefore(line, carLength, crossing_yield::WayOut(crossing_yield::freeWay, crossing_yield::freeWay, carLength)).has_value());
}
