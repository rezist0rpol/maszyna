/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <optional>
#include <span>

#include <glm/glm.hpp>

#include "vehicle/carfollowing.h"

// the AI driver of a road vehicle at a level crossing of a scenery whose roads tell it nothing of the trains (the roads of
// `track road` of the older sceneries, with no road_order of the road points): it waits short of the crossing while a rail
// vehicle is on it or would come to it soon, as the lights and the barriers of a crossing would tell it. with the road
// collisions (physics.collisions.road) a car that drove on under a train was a wreck.
//
// the warning time is an estimate of what the signals of an automatic crossing give before a train comes, not taken from
// the rules of the crossings (the regulation on the technical conditions of the crossings of rails and roads) or checked
// against them
namespace crossing_yield {

// [s] a rail vehicle that comes to the crossing sooner than this closes it
inline constexpr double warningTime{30.0};
// [m] how far along the rails from the crossing the rail vehicles are looked for: a train at 160 km/h covers it in 34 s
inline constexpr double lookRange{1500.0};
// [m] short of the room of the rails the front of a waiting car stops
inline constexpr double stopShort{2.5};
// [m] a car whose front is nearer than this to the room of the rails goes on over the crossing rather than stop on it
inline constexpr double committed{0.5};
// [m/s] a rail vehicle closing in slower than this stands
inline constexpr double standing{0.1};
// [m] a car standing nearer than this to where it is to stop stays: creeping up to it, a car of the AI, which looks around once
// in two seconds while it stands, sped up to 13 km/h and went into the side of a train going over the crossing
inline constexpr double creep{1.0};

// [s] the time a rail vehicle which doesn't come takes to get to the crossing
inline constexpr double never{1.0e9};

// a rail vehicle near the crossing
struct Train {
	double distance{0.0}; // [m] from its nearer end to the room of the road over the rails, 0 or less on it
	double closing{0.0}; // [m/s] towards the crossing, negative going away
	std::uint32_t id{0}; // a number of its own, any: which one comes is told by it (State::train)
};

// [s] how long the rail vehicle takes to get to the crossing as it goes now: 0 on it, never standing or going away
double Arrives(Train const &Vehicle);

// whether the rail vehicles keep the crossing closed to the road traffic
bool Closed(std::span<Train const> Trains);

// whether a rail vehicle is on the crossing now: a car stops short of it however near it is
bool Occupied(std::span<Train const> Trains);

// what the rail vehicles make of a crossing
struct State {
	bool closed{false}; // one is on it or comes (Closed())
	bool occupied{false}; // one is on it now (Occupied())
	double arrives{never}; // [s] till the first of them gets to it (Arrives()), never with none coming
	std::uint32_t train{0}; // the number of that one (Train::id), 0 with none coming
};
State StateOf(std::span<Train const> Trains);

// whether a car going at Own [km/h] with its front Front [m] short of the room of the rails stops at a closed crossing: not
// when it is already on it, nor when it couldn't stop short of it (car_following::hardestBraking), then it clears it
bool Stops(double Own, double Front);

// the gap to give car_following::Follow() as to a vehicle standing ahead, for the car to stop stopShort of the room of the
// rails
double StoppingGap(double Front);

// what the car stopping at Own [km/h] with its front Front [m] short of the room of the rails is to do: car_following::Follow()
// with stopping_gap(), and standing still where it is within creep of the stop
car_following::Advice Advise(double Own, double Front);

// a rail vehicle Length [m] long with its middle at Position, going at Velocity [m/s], seen from a crossing whose axes meet at
// Crossing, the room of the road being HalfRoad [m] to each side of that along the rails: the distance and the closing speed are
// taken level at the rail vehicle, straight, never further than along the rails, so a train is found as near as it is or nearer
Train TrainAt(glm::dvec3 const &Crossing, double HalfRoad, glm::dvec3 const &Position, double Length, glm::dvec3 const &Velocity);

// [m] along a road track, where a vehicle going towards its point 2 (Direction > 0) or towards its point 1 comes into the room of the
// rails (entry) and where it leaves it (exit), the room being From to To [m] along the track from its point 1
struct Edges {
	double entry{0.0};
	double exit{0.0};
};
Edges EdgesOf(int Direction, double From, double To);

// a level crossing on the way of a car: where its front comes into the room of the rails and where it leaves it [m] ahead of
// it (behind it negative), and what the rail vehicles make of it
struct Crossing {
	double entry{0.0};
	double exit{0.0};
	State rails;
	// a number of the rail track, the same for the pieces of its crossing which lie on several tracks of the road one after
	// another; 0: a crossing of its own. the middle of the room of the rails from the first of the pieces to the last is where
	// the axis of the rails is
	int line{0};
};
// where the car has to stop
struct Stop {
	double front{0.0}; // [m] its front is short of the room of the rails it stops before
	bool occupied{false}; // a rail vehicle is on rails ahead now: it stops however near it is (not Stops())
};
// [m] the room a car needs between the rails of two tracks to wait there, past its own length: the stopShort before the rails
// ahead, and as much again as the car stops within of the place (creep)
inline constexpr double waitingRoom{stopShort + creep};
// [km/h] a vehicle ahead going slower than this stands in a queue: there is no telling that it leaves room behind it
inline constexpr double queueSpeed{5.0};
// [m] the way out of a crossing with nothing standing ahead
inline constexpr double freeWay{1.0e6};
// where a car Length [m] long stops before the crossings on its way, each given once, in any order.
//
// the tracks of a line lie 4 to 5 m apart: a car which stops short of the second one, as each crossing on its own has it,
// stands on the first one, and the train which comes there runs into it. so the crossings too near to each other for the car
// to wait between them (their rooms less than its length and the waitingRoom apart) are one: with any of them closed the car
// stops short of the first. once it is among them, any part of it over the rails, it clears them all, a train coming or not,
// and stops only short of rails a rail vehicle is on now.
//
// WayOut [m]: how far ahead of its front a vehicle stands on its way (queueSpeed), freeWay with none. a car doesn't drive onto
// the crossings unless it has room to leave them behind the one standing there, its length and the standstill gap of
// car_following past the last of them: it would stand on the rails behind the queue (as art. 28 ust. 3 pkt 2 of the Polish
// traffic code forbids; the article was not looked up again for this).
//
// none: nothing ahead to stop for
std::optional<Stop> StopBefore(std::span<Crossing const> Crossings, double Length, double WayOut = freeWay);

// [m] the WayOut of StopBefore() for a road vehicle Length [m] long: up to a vehicle standing ahead on its way, Queue [m] ahead
// of its front, and up to where the road tells it to stop (a signal at stop, a track closed to it), Told [m] ahead as its
// driver reckons it; freeWay for either that isn't there. the driver of a car stops it with its front up to its length past
// such a place (a car told to stop 2.1 m short of the axis of a track stood with its nose 0.9 m inside the way of the trains
// there), so the front is taken to stop a length short of it: a stop told on the rails or just past them makes the car wait
// before them, as the stop lines of a crossing do
double WayOut(double Queue, double Told, double Length);

// the careless drivers (physics.collisions.road.careless): before a train which comes, not one which is on the crossing, a share
// of the drivers of the cars does one of two things the others don't, whatever the signals of the road tell them. which driver
// does which before which train is no draw of the simulation: it follows from a number of the car and the number of the train,
// so it is the same each time the driver looks, and after a snapshot put back
enum class Manner {
	careful, // waits short of the rails
	noseIn, // stops too late: with the nose of the car in the way of the train
	pullsOut // waits, then drives onto the rails right before the train
};
// [kg] the road vehicles whose drivers may be careless: from a small car to a van. not somebody on foot, nor a bus or a lorry:
// a bus of 12 t going into the side of an empty wagon at 30 km/h put it off the rails, and the wagons behind it
inline constexpr double carelessLeastMass{400.0};
inline constexpr double carelessMostMass{3500.0};
// [m] where the front of a car comes to stand whose driver stops too late, from the axis of the rails: from this far short of
// it to this far past it, by the car and the train. a rail vehicle is some 1.5 m wide to each side of the axis, and a car
// comes to stand up to half a metre short of where it is to
inline constexpr double noseShort{0.8};
inline constexpr double nosePast{0.5};
// [m] and how far from that place the driver of a car coming up to the crossing gives up stopping before the rails: further
// off it is one more car on the road to a closed crossing, which may be open again by the time it gets there
inline constexpr double noseReach{60.0};
// [m] where the middle of a car comes to stand which is driven onto the rails before a train: from this far to this far from
// their axis, short of it or past it. not on the axis: a train carries a car it runs into in the middle along with it, one it
// runs into off the middle it throws aside
inline constexpr double pullOutNear{0.6};
inline constexpr double pullOutFar{1.6};
// [m/s²] what a car setting off for the rails is taken to speed up at, and what it brakes at to stand there; a quicker one
// stands there sooner
inline constexpr double pullOutAcceleration{2.0};
inline constexpr double pullOutBraking{2.5};
// [s] how long it takes its driver to get it going, and to get it braking
inline constexpr double pullOutReaction{0.3};
// [s] how much later than in time to be there before the train a driver still sets off: the front of the car is on the rails
// before its middle
inline constexpr double pullOutWindow{1.2};
// [km/h] a car slower than this stands
inline constexpr double standstill{2.0};
// [m] a car standing nearer than this to the room of the first rails is the one waiting there
inline constexpr double waitingReach{20.0};
// [m] the signals of the road as far as this before the crossings and past them are those of the crossings
inline constexpr double signalReach{25.0};

// the manner of the driver of the Car before the Train (numbers of theirs, any), with Share [%] of the drivers careless
Manner MannerOf(double Share, std::uint32_t Car, std::uint32_t Train);
// a number from 0 up to 1 of the Car and the Train, another one than the one MannerOf() goes by
double Fraction(std::uint32_t Car, std::uint32_t Train);
// [s] how long before a train gets to the crossing a car sets off to stand Distance [m] further on by then, from standing
double PullOutTime(double Distance);

// the road ahead of a car, as its driver reckons it
struct Road {
	double queue{freeWay}; // [m] ahead of its front a vehicle stands on its way (queueSpeed), freeWay with none
	double told{freeWay}; // [m] ahead the road tells it to stop (a signal at stop, a track closed to it), freeWay with none
};
// the driver of a car
struct Driver {
	double share{0.0}; // [%] of the drivers like this one who are careless (MannerOf()): 0 for one who never is
	std::uint32_t car{0}; // the number of the car
	double speed{0.0}; // [km/h] it goes at now
	bool pulledOut{false}; // it set off for the rails before a train (Way::pullsOut) and that train hasn't come yet
};
// what a car does at the crossings on its way
struct Way {
	std::optional<Stop> stop; // where it has to stop; none: nothing ahead to stop for
	// its driver goes onto a closed crossing (Manner): the signals of the road which tell it to stop, from signalsFrom to
	// signalsTo [m] ahead of its front (behind it negative), are clear to this driver
	bool heedless{false};
	double signalsFrom{0.0};
	double signalsTo{0.0};
	bool pullsOut{false}; // it sets off for the rails before a train now, or is on its way there, or stands there, since it did
};
// what the car Length [m] long does at the crossings on its way, each given once, in any order: StopBefore() for a careful
// driver, with the WayOut() of the Ahead; a careless one before a train which comes
//
// noseIn: the car, once within noseReach of the place, stops with its front noseShort short of the axis of the rails the train
// comes on to nosePast past it, over the rails before those if there are any.
// pullsOut: the car waits as the others do. standing there, it sets off when the train is PullOutTime() away, up to
// pullOutWindow later, goes as it likes till it has to brake at pullOutBraking, and stops with its middle pullOutNear to
// pullOutFar from the axis of those rails, short of it or past it.
// a car more than creep past its place already is no longer stopped for it: it drives on.
// the stop of either is one the car makes however near it is (Stop::occupied), Stop::front that much past where its front is
// to stand as it stops short of a place (stopShort). neither with a rail vehicle on any of the crossings, which a car doesn't
// drive into, nor behind a vehicle standing past them
Way WayOver(std::span<Crossing const> Crossings, double Length, Road const &Ahead, Driver const &Who);

// [m] how far Point is ahead of End along Heading, in the plan; Heading is of unit length and lies level at End
// (world_geometry::level_vector, no height on the plane). on a bend a point of the road is never further ahead this way than along
// the road, so a car brakes for a crossing early rather than late
double Ahead(glm::dvec3 const &End, glm::dvec3 const &Heading, glm::dvec3 const &Point);

} // namespace crossing_yield
