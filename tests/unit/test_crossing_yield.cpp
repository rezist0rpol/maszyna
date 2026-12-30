#include "stdafx.h"
#include "doctest.h"

#include "vehicle/carfollowing.h"
#include "vehicle/crossingyield.h"
#include "vehicle/dynamic/roadzones.h"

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

namespace {

// a train which gets to the rails in Arrives [s], and its number
crossing_yield::State comingIn(double const Arrives, std::uint32_t const Train = 7) {
	return crossing_yield::State{true, false, Arrives, Train};
}

// a car whose driver has the Manner before the train 7, with all the drivers careless: the first of the numbers which gives it
std::uint32_t carOf(crossing_yield::Manner const Manner) {
	for (std::uint32_t car{1}; car < 1000; ++car) {
		if (crossing_yield::MannerOf(100.0, car, 7) == Manner) {
			return car;
		}
	}
	return 0;
}

// [m] the front of a car standing at its waiting place is short of the room of the near rails
constexpr double waitingFront{3.0};
// [m] from there to where its middle is on the axis of the near rails, of rooms 3.4 m wide
constexpr double toNearAxis{waitingFront + 1.7 + 0.5 * carLength};

} // namespace

TEST_CASE("crossing_yield: when the first rail vehicle gets to a crossing, and which one it is") {
	CHECK(crossing_yield::Arrives(crossing_yield::Train{-1.0, 10.0}) == 0.0);
	CHECK(crossing_yield::Arrives(crossing_yield::Train{300.0, 25.0}) == doctest::Approx(12.0));
	// standing, going away
	CHECK(crossing_yield::Arrives(crossing_yield::Train{300.0, 0.0}) == crossing_yield::never);
	CHECK(crossing_yield::Arrives(crossing_yield::Train{300.0, -5.0}) == crossing_yield::never);
	std::array const two{crossing_yield::Train{900.0, 20.0, 3}, crossing_yield::Train{300.0, 25.0, 5}};
	CHECK(crossing_yield::StateOf(two).arrives == doctest::Approx(12.0));
	CHECK(crossing_yield::StateOf(two).train == 5);
	// one on it counts before one which comes
	std::array const onIt{crossing_yield::Train{300.0, 25.0, 5}, crossing_yield::Train{-2.0, 1.0, 9}};
	CHECK(crossing_yield::StateOf(onIt).arrives == 0.0);
	CHECK(crossing_yield::StateOf(onIt).train == 9);
	// none comes
	std::array const leaving{crossing_yield::Train{300.0, -25.0, 3}};
	CHECK(crossing_yield::StateOf(leaving).arrives == crossing_yield::never);
	CHECK(crossing_yield::StateOf(leaving).train == 0);
}

TEST_CASE("crossing_yield: the share of the careless drivers") {
	// none with a share of 0, all with 100, about the share between; about half of the careless of each manner
	auto none{0};
	auto quarter{0};
	auto all{0};
	auto nose{0};
	for (std::uint32_t car{1}; car <= 4000; ++car) {
		none += crossing_yield::MannerOf(0.0, car, 7) != crossing_yield::Manner::careful ? 1 : 0;
		quarter += crossing_yield::MannerOf(25.0, car, 7) != crossing_yield::Manner::careful ? 1 : 0;
		all += crossing_yield::MannerOf(100.0, car, 7) != crossing_yield::Manner::careful ? 1 : 0;
		nose += crossing_yield::MannerOf(100.0, car, 7) == crossing_yield::Manner::noseIn ? 1 : 0;
		// a driver careless with a smaller share is careless with a larger one
		if (crossing_yield::MannerOf(25.0, car, 7) != crossing_yield::Manner::careful) {
			CHECK(crossing_yield::MannerOf(50.0, car, 7) == crossing_yield::MannerOf(25.0, car, 7));
		}
		auto const fraction{crossing_yield::Fraction(car, 7)};
		CHECK(fraction >= 0.0);
		CHECK(fraction < 1.0);
	}
	CHECK(none == 0);
	CHECK(all == 4000);
	CHECK(quarter > 900);
	CHECK(quarter < 1100);
	CHECK(nose > 1800);
	CHECK(nose < 2200);
	// the same driver before the same train each time; before the trains of a day now careless, now not
	CHECK(crossing_yield::MannerOf(25.0, 12345, 7) == crossing_yield::MannerOf(25.0, 12345, 7));
	auto times{0};
	for (std::uint32_t train{1}; train <= 400; ++train) {
		times += crossing_yield::MannerOf(25.0, 12345, train) != crossing_yield::Manner::careful ? 1 : 0;
	}
	CHECK(times > 60);
	CHECK(times < 140);
}

TEST_CASE("crossing_yield: with no driver careless a car does what StopBefore() tells") {
	crossing_yield::Driver const nobody{0.0, 99, 30.0, false};
	for (auto const first : {40.0, 3.0, -1.0, -5.0, -20.0}) {
		for (auto const &nearRails : {railsFree, comingIn(12.0), trainOnIt}) {
			for (auto const &farRails : {railsFree, comingIn(5.0), trainOnIt}) {
				CAPTURE(first);
				auto const line{doubleTrack(first, nearRails, farRails)};
				for (auto const &road : {crossing_yield::Road{}, crossing_yield::Road{first + 12.0, crossing_yield::freeWay}, crossing_yield::Road{crossing_yield::freeWay, first + 4.0}}) {
					auto const way{crossing_yield::WayOver(line, carLength, road, nobody)};
					auto const stop{crossing_yield::StopBefore(line, carLength, crossing_yield::WayOut(road.queue, road.told, carLength))};
					CHECK_FALSE(way.heedless);
					CHECK_FALSE(way.pullsOut);
					REQUIRE(way.stop.has_value() == stop.has_value());
					if (stop.has_value()) {
						CHECK(way.stop->front == doctest::Approx(stop->front));
						CHECK(way.stop->occupied == stop->occupied);
					}
				}
			}
		}
	}
	// nor does a careful driver among the careless do anything else
	auto const careful{carOf(crossing_yield::Manner::careful)};
	CHECK(careful == 0);
	std::uint32_t found{0};
	for (std::uint32_t car{1}; car < 1000 && found == 0; ++car) {
		if (crossing_yield::MannerOf(25.0, car, 7) == crossing_yield::Manner::careful) {
			found = car;
		}
	}
	REQUIRE(found != 0);
	auto const way{crossing_yield::WayOver(doubleTrack(40.0, comingIn(12.0), railsFree), carLength, crossing_yield::Road{}, crossing_yield::Driver{25.0, found, 30.0, false})};
	REQUIRE(way.stop.has_value());
	CHECK(way.stop->front == doctest::Approx(40.0));
	CHECK_FALSE(way.heedless);
}

TEST_CASE("crossing_yield: a careless driver stops with the nose of the car in the way of the train") {
	auto const car{carOf(crossing_yield::Manner::noseIn)};
	REQUIRE(car != 0);
	crossing_yield::Driver const who{100.0, car, 40.0, false};
	// [m] how far past the axis of the rails Axis [m] ahead the front is to stand, short of it negative
	auto const noseOf = [](crossing_yield::Way const &way, double const axis) { return way.stop->front - crossing_yield::stopShort - axis; };
	// the train comes on the near track, whose axis is in the middle of the room of its rails
	auto const nearWay{crossing_yield::WayOver(doubleTrack(40.0, comingIn(20.0), railsFree), carLength, crossing_yield::Road{}, who)};
	REQUIRE(nearWay.stop.has_value());
	CHECK(nearWay.heedless);
	CHECK_FALSE(nearWay.pullsOut);
	// however near the car is
	CHECK(nearWay.stop->occupied);
	CHECK(noseOf(nearWay, 41.7) >= -crossing_yield::noseShort);
	CHECK(noseOf(nearWay, 41.7) <= crossing_yield::nosePast);
	// the nose reaches into the way of a train 1.4 m wide to each side of the axis, though the car stands half a metre short
	CHECK(-crossing_yield::noseShort - 0.5 > -1.4);
	// the signals of the road from before the crossing to past it are clear to this driver
	CHECK(nearWay.signalsFrom == doctest::Approx(40.0 - crossing_yield::signalReach));
	CHECK(nearWay.signalsTo == doctest::Approx(48.0 + crossing_yield::signalReach));
	// on the far track: over the near rails, the nose in the way of the train there
	auto const farWay{crossing_yield::WayOver(doubleTrack(40.0, railsFree, comingIn(20.0)), carLength, crossing_yield::Road{}, who)};
	REQUIRE(farWay.stop.has_value());
	CHECK(noseOf(farWay, 46.3) == doctest::Approx(noseOf(nearWay, 41.7)));
	// on both: before the one which gets there first
	auto const both{crossing_yield::WayOver(doubleTrack(40.0, comingIn(20.0), comingIn(8.0)), carLength, crossing_yield::Road{}, who)};
	REQUIRE(both.stop.has_value());
	CHECK(noseOf(both, 46.3) == doctest::Approx(noseOf(nearWay, 41.7)));
	// the signal of the crossing at stop 0.4 m before the rails tells this driver nothing
	auto const told{crossing_yield::WayOver(doubleTrack(40.0, comingIn(20.0), railsFree), carLength, crossing_yield::Road{crossing_yield::freeWay, 39.6}, who)};
	REQUIRE(told.stop.has_value());
	CHECK(told.stop->front == doctest::Approx(nearWay.stop->front));
	// the car comes to stand there, within a metre short of the place
	auto const end{approach_for(50.0, nearWay.stop->front, 30.0)};
	CHECK(end.speed == doctest::Approx(0.0));
	CHECK(end.front >= crossing_yield::stopShort - 0.01);
	CHECK(end.front <= crossing_yield::stopShort + crossing_yield::creep);
	// a little further on than that already, it stays where it is
	auto const nose{noseOf(nearWay, 41.7)};
	auto const deep{crossing_yield::WayOver(doubleTrack(-1.7 - nose - 0.5, comingIn(20.0), railsFree), carLength, crossing_yield::Road{}, who)};
	REQUIRE(deep.stop.has_value());
	CHECK(deep.stop->front == doctest::Approx(crossing_yield::stopShort));
	CHECK(crossing_yield::Advise(0.0, deep.stop->front).velocity == doctest::Approx(0.0));
	// well past it, on its way over the crossing as the train is told: it drives on, as the others among the rails do
	auto const crossing{crossing_yield::WayOver(doubleTrack(-1.7 - nose - crossing_yield::creep - 0.5, comingIn(20.0), railsFree), carLength, crossing_yield::Road{}, who)};
	CHECK_FALSE(crossing.stop.has_value());
	CHECK_FALSE(crossing.heedless);
	// a train on the rails: no car is driven into it, the car waits short of the first rails as the others do
	auto const there{crossing_yield::WayOver(doubleTrack(40.0, trainOnIt, railsFree), carLength, crossing_yield::Road{}, who)};
	REQUIRE(there.stop.has_value());
	CHECK(there.stop->front == doctest::Approx(40.0));
	CHECK_FALSE(there.heedless);
	auto const passing{crossing_yield::WayOver(doubleTrack(40.0, comingIn(20.0), trainOnIt), carLength, crossing_yield::Road{}, who)};
	REQUIRE(passing.stop.has_value());
	CHECK(passing.stop->front == doctest::Approx(40.0));
	CHECK_FALSE(passing.heedless);
	// nor behind a vehicle standing just past the crossing
	auto const queue{crossing_yield::WayOver(doubleTrack(40.0, comingIn(20.0), railsFree), carLength, crossing_yield::Road{48.0 + 3.0, crossing_yield::freeWay}, who)};
	REQUIRE(queue.stop.has_value());
	CHECK(queue.stop->front == doctest::Approx(40.0));
	CHECK_FALSE(queue.heedless);
	// still far from the place: one more car coming up to a closed crossing, the signals of the road count for it
	auto const distant{crossing_yield::WayOver(doubleTrack(crossing_yield::noseReach + 5.0, comingIn(20.0), railsFree), carLength, crossing_yield::Road{}, who)};
	REQUIRE(distant.stop.has_value());
	CHECK(distant.stop->front == doctest::Approx(crossing_yield::noseReach + 5.0));
	CHECK_FALSE(distant.stop->occupied);
	CHECK_FALSE(distant.heedless);
	// no train: on
	auto const clear{crossing_yield::WayOver(doubleTrack(40.0, railsFree, railsFree), carLength, crossing_yield::Road{}, who)};
	CHECK_FALSE(clear.stop.has_value());
	CHECK_FALSE(clear.heedless);
}

TEST_CASE("crossing_yield: the axis of the rails is in the middle of their room, over all the pieces of the crossing") {
	auto const car{carOf(crossing_yield::Manner::noseIn)};
	REQUIRE(car != 0);
	crossing_yield::Driver const who{100.0, car, 40.0, false};
	// the rooms of the rails of a line as the crossings of Wielki Kac of quarkmce have them: 10 m wide each, 4.6 m apart, so over
	// each other, and each in two pieces where a track of the road ends in it. a train on the near track, number 1
	auto const coming{comingIn(20.0)};
	std::array const pieces{crossing_yield::Crossing{30.0, 32.9, coming, 1}, crossing_yield::Crossing{32.9, 39.9, coming, 1},
	                        crossing_yield::Crossing{34.9, 42.9, railsFree, 2}, crossing_yield::Crossing{42.9, 44.9, railsFree, 2}};
	auto const way{crossing_yield::WayOver(pieces, carLength, crossing_yield::Road{}, who)};
	REQUIRE(way.stop.has_value());
	// the axis of the near rails 34.95 m ahead, whichever piece the train was told of first
	auto const nose{way.stop->front - crossing_yield::stopShort - 34.95};
	CHECK(nose >= -crossing_yield::noseShort);
	CHECK(nose <= crossing_yield::nosePast);
	std::array const turned{pieces[1], pieces[0], pieces[3], pieces[2]};
	CHECK(crossing_yield::WayOver(turned, carLength, crossing_yield::Road{}, who).stop->front == doctest::Approx(way.stop->front));
	// on the far track: 39.9 m ahead
	std::array const farPieces{crossing_yield::Crossing{30.0, 32.9, railsFree, 1}, crossing_yield::Crossing{32.9, 39.9, railsFree, 1},
	                           crossing_yield::Crossing{34.9, 42.9, coming, 2}, crossing_yield::Crossing{42.9, 44.9, coming, 2}};
	auto const farWay{crossing_yield::WayOver(farPieces, carLength, crossing_yield::Road{}, who)};
	REQUIRE(farWay.stop.has_value());
	CHECK(farWay.stop->front - crossing_yield::stopShort - 39.9 == doctest::Approx(nose));
	// a careful driver waits before the first of the pieces, as before
	auto const careful{crossing_yield::StopBefore(farPieces, carLength)};
	REQUIRE(careful.has_value());
	CHECK(careful->front == doctest::Approx(30.0));
}

namespace {

// a car driven onto the near rails before a train from its waiting place, speeding up at Acceleration [m/s²] while it may: it
// takes what WayOver() tells it once in 0.1 s as speed.cpp does. how far past the axis of the rails its middle comes to stand
// (short of it negative), and after how long [s]
struct pulledOut {
	double middle{0.0};
	double took{0.0};
};

pulledOut pull_out_of(std::uint32_t const Car, double const Acceleration) {
	constexpr double step{0.02};
	double first{waitingFront};
	double velocity{0.0};
	double braking{0.0};
	double cap{50.0};
	double sinceAdvice{0.1};
	pulledOut result;
	for (; result.took < 30.0; result.took += step) {
		sinceAdvice += step;
		if (sinceAdvice >= 0.1) {
			sinceAdvice = 0.0;
			auto const way{crossing_yield::WayOver(doubleTrack(first, comingIn(5.0), railsFree), carLength, crossing_yield::Road{},
			                                       crossing_yield::Driver{100.0, Car, velocity * 3.6, true})};
			cap = 50.0;
			braking = 0.0;
			if (way.stop.has_value()) {
				auto const advice{crossing_yield::Advise(velocity * 3.6, way.stop->front)};
				cap = std::min(cap, std::floor(advice.velocity));
				braking = advice.acceleration;
				if (velocity == 0.0 && cap == 0.0) {
					break;
				}
			}
		}
		double acceleration{0.0};
		if (braking < 0.0) {
			acceleration = braking;
		} else if (velocity * 3.6 > cap + 1.0) {
			acceleration = -car_following::comfortableBraking;
		} else if (velocity * 3.6 < cap) {
			acceleration = Acceleration;
		}
		velocity = std::max(0.0, velocity + acceleration * step);
		first -= velocity * step;
	}
	// the axis is 1.7 m past the entry of the room, the middle of the car half its length behind its front
	result.middle = -(first + 1.7) - 0.5 * carLength;
	return result;
}

} // namespace

TEST_CASE("crossing_yield: a careless driver drives onto the rails right before the train") {
	auto const car{carOf(crossing_yield::Manner::pullsOut)};
	REQUIRE(car != 0);
	crossing_yield::Driver const standing{100.0, car, 0.0, false};
	// [m] where the middle of the car is to stand from the axis of the rails Axis [m] ahead of its front
	auto const middleOf = [](crossing_yield::Way const &way, double const axis) { return way.stop->front - crossing_yield::stopShort - 0.5 * carLength - axis; };
	// [m] from the front of the car at its waiting place to where it stands when it is there, at the most
	auto const furthest{toNearAxis + crossing_yield::pullOutFar};
	// the time a car sets off before the train: its driver takes pullOutReaction, then it speeds up at pullOutAcceleration and
	// brakes at pullOutBraking to stand there
	auto const moving{crossing_yield::PullOutTime(toNearAxis) - crossing_yield::pullOutReaction};
	CHECK(moving * moving / (2.0 * (1.0 / crossing_yield::pullOutAcceleration + 1.0 / crossing_yield::pullOutBraking)) == doctest::Approx(toNearAxis));
	// the train still further off than for any place it could be going to: the car waits as the others do, at the signals of the
	// road as they do
	auto const early{crossing_yield::WayOver(doubleTrack(waitingFront, comingIn(crossing_yield::PullOutTime(furthest) + 0.5), railsFree), carLength, crossing_yield::Road{}, standing)};
	REQUIRE(early.stop.has_value());
	CHECK(early.stop->front == doctest::Approx(waitingFront));
	CHECK_FALSE(early.stop->occupied);
	CHECK_FALSE(early.heedless);
	CHECK_FALSE(early.pullsOut);
	// in time: off it goes, whatever the signals tell, with nothing to stop for yet
	auto const go{crossing_yield::WayOver(doubleTrack(waitingFront, comingIn(crossing_yield::PullOutTime(toNearAxis - crossing_yield::pullOutFar) - 0.01), railsFree), carLength,
	                                      crossing_yield::Road{crossing_yield::freeWay, 2.0}, standing)};
	CHECK_FALSE(go.stop.has_value());
	CHECK(go.heedless);
	CHECK(go.pullsOut);
	CHECK(go.signalsFrom == doctest::Approx(waitingFront - crossing_yield::signalReach));
	CHECK(go.signalsTo == doctest::Approx(waitingFront + 8.0 + crossing_yield::signalReach));
	// where it is going to stand: told once it is too fast to go on, its middle near the axis of the rails
	crossing_yield::Driver const fast{100.0, car, 60.0, true};
	auto const braking{crossing_yield::WayOver(doubleTrack(waitingFront, comingIn(2.0), railsFree), carLength, crossing_yield::Road{}, fast)};
	REQUIRE(braking.stop.has_value());
	CHECK(braking.pullsOut);
	CHECK(braking.stop->occupied);
	CHECK(std::abs(middleOf(braking, waitingFront + 1.7)) >= crossing_yield::pullOutNear);
	CHECK(std::abs(middleOf(braking, waitingFront + 1.7)) <= crossing_yield::pullOutFar);
	// the cars stand to both sides of the axis, about as many to each
	auto shortOf{0};
	auto pullers{0};
	for (std::uint32_t other{1}; other <= 2000; ++other) {
		if (crossing_yield::MannerOf(100.0, other, 7) != crossing_yield::Manner::pullsOut) {
			continue;
		}
		auto const way{crossing_yield::WayOver(doubleTrack(waitingFront, comingIn(2.0), railsFree), carLength, crossing_yield::Road{}, crossing_yield::Driver{100.0, other, 60.0, true})};
		REQUIRE(way.stop.has_value());
		auto const middle{middleOf(way, waitingFront + 1.7)};
		CHECK(std::abs(middle) >= crossing_yield::pullOutNear);
		CHECK(std::abs(middle) <= crossing_yield::pullOutFar);
		++pullers;
		shortOf += middle < 0.0 ? 1 : 0;
	}
	CHECK(pullers > 800);
	CHECK(shortOf > 0.4 * pullers);
	CHECK(shortOf < 0.6 * pullers);
	// and so when it sets off follows from the car and the train
	auto const place{braking.stop->front - crossing_yield::stopShort};
	auto const setOff{crossing_yield::PullOutTime(place)};
	CHECK_FALSE(crossing_yield::WayOver(doubleTrack(waitingFront, comingIn(setOff + 0.05), railsFree), carLength, crossing_yield::Road{}, standing).pullsOut);
	CHECK(crossing_yield::WayOver(doubleTrack(waitingFront, comingIn(setOff - 0.05), railsFree), carLength, crossing_yield::Road{}, standing).pullsOut);
	CHECK(crossing_yield::WayOver(doubleTrack(waitingFront, comingIn(setOff - crossing_yield::pullOutWindow + 0.05), railsFree), carLength, crossing_yield::Road{}, standing).pullsOut);
	// too late for that: it stays
	auto const late{crossing_yield::WayOver(doubleTrack(waitingFront, comingIn(setOff - crossing_yield::pullOutWindow - 0.05), railsFree), carLength, crossing_yield::Road{}, standing)};
	REQUIRE(late.stop.has_value());
	CHECK(late.stop->front == doctest::Approx(waitingFront));
	CHECK_FALSE(late.pullsOut);
	// for a train on the far track it sets off earlier: it has further to go
	auto const farSetOff{crossing_yield::PullOutTime(place + 4.6)};
	CHECK(farSetOff > setOff);
	CHECK(crossing_yield::WayOver(doubleTrack(waitingFront, railsFree, comingIn(farSetOff - 0.05)), carLength, crossing_yield::Road{}, standing).pullsOut);
	auto const farWay{crossing_yield::WayOver(doubleTrack(waitingFront, railsFree, comingIn(2.0)), carLength, crossing_yield::Road{}, fast)};
	REQUIRE(farWay.stop.has_value());
	CHECK(middleOf(farWay, waitingFront + 4.6 + 1.7) == doctest::Approx(middleOf(braking, waitingFront + 1.7)));
	// not while the car rolls up to its place, nor from far back along the road
	crossing_yield::Driver const rolling{100.0, car, 12.0, false};
	CHECK_FALSE(crossing_yield::WayOver(doubleTrack(waitingFront, comingIn(setOff - 0.05), railsFree), carLength, crossing_yield::Road{}, rolling).pullsOut);
	auto const back{crossing_yield::waitingReach + 1.0};
	CHECK_FALSE(crossing_yield::WayOver(doubleTrack(back, comingIn(crossing_yield::PullOutTime(place + back - waitingFront) - 0.05), railsFree), carLength, crossing_yield::Road{}, standing).pullsOut);
	// nor behind a vehicle standing just past the crossing
	CHECK_FALSE(crossing_yield::WayOver(doubleTrack(waitingFront, comingIn(setOff - 0.05), railsFree), carLength, crossing_yield::Road{waitingFront + 8.0 + 3.0, crossing_yield::freeWay}, standing).pullsOut);
	// nor with a train on the other rails
	CHECK_FALSE(crossing_yield::WayOver(doubleTrack(waitingFront, comingIn(setOff - 0.05), trainOnIt), carLength, crossing_yield::Road{}, standing).pullsOut);

	// on its way there it goes on, the train nearer than it would set off for
	crossing_yield::Driver const gone{100.0, car, 8.0, true};
	auto const leaving{crossing_yield::WayOver(doubleTrack(1.5, comingIn(1.0), railsFree), carLength, crossing_yield::Road{}, gone)};
	CHECK(leaving.heedless);
	CHECK(leaving.pullsOut);
	// and stands there, the train about to come
	auto const there{crossing_yield::WayOver(doubleTrack(waitingFront - place, comingIn(0.4), railsFree), carLength, crossing_yield::Road{}, crossing_yield::Driver{100.0, car, 0.0, true})};
	REQUIRE(there.stop.has_value());
	CHECK(there.pullsOut);
	CHECK(there.stop->front == doctest::Approx(crossing_yield::stopShort));
	CHECK(crossing_yield::Advise(0.0, there.stop->front).velocity == doctest::Approx(0.0));
	// a train which got to the rails ahead of it meanwhile: it stops short of them, careless no more
	auto const blocked{crossing_yield::WayOver(doubleTrack(1.5, trainOnIt, railsFree), carLength, crossing_yield::Road{}, gone)};
	REQUIRE(blocked.stop.has_value());
	CHECK(blocked.stop->front == doctest::Approx(1.5));
	CHECK(blocked.stop->occupied);
	CHECK_FALSE(blocked.pullsOut);
	CHECK_FALSE(blocked.heedless);
	// well past its place it is no longer stopped for it
	auto const overshot{crossing_yield::WayOver(doubleTrack(waitingFront - place - crossing_yield::creep - 0.5, comingIn(3.0), railsFree), carLength, crossing_yield::Road{}, gone)};
	CHECK_FALSE(overshot.stop.has_value());
	CHECK_FALSE(overshot.pullsOut);
	// the train didn't come after all (it stopped before the crossing): a car on the road again
	auto const called{crossing_yield::WayOver(doubleTrack(-4.0, railsFree, railsFree), carLength, crossing_yield::Road{}, gone)};
	CHECK_FALSE(called.stop.has_value());
	CHECK_FALSE(called.pullsOut);
	CHECK_FALSE(called.heedless);
	// a crossing further on which another train closes isn't gone onto for having set off at this one
	std::array const next{crossing_yield::Crossing{60.0, 63.4, comingIn(15.0)}};
	auto const further{crossing_yield::WayOver(next, carLength, crossing_yield::Road{}, gone)};
	REQUIRE(further.stop.has_value());
	CHECK(further.stop->front == doctest::Approx(60.0));
	CHECK_FALSE(further.pullsOut);
}

TEST_CASE("crossing_yield: a car driven onto the rails comes to stand on them, a quick one and a slow one") {
	auto const car{carOf(crossing_yield::Manner::pullsOut)};
	REQUIRE(car != 0);
	// where its middle is to stand, from the axis
	crossing_yield::Driver const fast{100.0, car, 60.0, true};
	auto const braking{crossing_yield::WayOver(doubleTrack(waitingFront, comingIn(2.0), railsFree), carLength, crossing_yield::Road{}, fast)};
	REQUIRE(braking.stop.has_value());
	auto const place{braking.stop->front - crossing_yield::stopShort};
	auto const aim{place - toNearAxis};
	for (auto const acceleration : {1.2, crossing_yield::pullOutAcceleration, 3.0, 5.0}) {
		CAPTURE(acceleration);
		auto const end{pull_out_of(car, acceleration)};
		// on the rails: no further from where it is to stand than it stops short of a place, and not past it
		CHECK(end.middle <= aim + 0.05);
		CHECK(end.middle >= aim - crossing_yield::creep - 0.05);
		// a rail vehicle 1.4 m wide to each side of the axis runs into it there
		CHECK(std::abs(end.middle) < 0.5 * carLength + 1.4);
		// a car as quick as it is taken to be is there within a second of the time it set off before the train
		if (acceleration >= crossing_yield::pullOutAcceleration) {
			CHECK(end.took <= crossing_yield::PullOutTime(place) + 1.0);
		}
	}
}

TEST_CASE("what was found at a level crossing holds for a second, also put back from a simulation snapshot")
{
	// the train closes the crossing at 316 s; a driver looks every half a second
	auto const look{[](CrossingLook const &Look, double const Now) {
		if (auto const recent{Look.Recent(Now, CrossingLook::recheck, CrossingLook::recheckClosed)}; recent.has_value())
			return recent->closed;
		auto const closed{Now >= 316.0};
		Look.Store(Now, crossing_yield::State{closed, false});
		return closed;
	}};
	CrossingLook ongoing;
	for (auto step{0}; step <= 30; ++step)
		look(ongoing, 299.75 + 0.5 * step);
	REQUIRE(ongoing.CheckedAt() == doctest::Approx(314.75));
	CrossingLook loaded;
	loaded.Store(ongoing.CheckedAt(), crossing_yield::State{false, false});
	CrossingLook anew;
	auto apart{0};
	for (auto step{0}; step < 10; ++step) {
		auto const now{315.25 + 0.5 * step};
		CAPTURE(now);
		auto const found{look(ongoing, now)};
		CHECK(look(loaded, now) == found);
		if (look(anew, now) != found)
			++apart;
	}
	// without it the closing is seen at another moment
	CHECK(apart == 1);
}
