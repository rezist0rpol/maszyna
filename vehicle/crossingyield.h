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
// of the drivers of the cars does one of three things the others don't, whatever the signals of the road tell them. which driver
// does which before which train is no draw of the simulation: it follows from a number of the car and the number of the train,
// so it is the same each time the driver looks, and after a snapshot put back.
// what they do is what goes wrong at a crossing, not a car driven at a train: none of them drives onto the rails right before
// the train to stand there (as the second manner did at first: a car which waited, set off four to five seconds before the
// train and stopped in its way was seen to do it on purpose)
enum class Manner {
	careful, // waits short of the rails
	noseIn, // stops too late: with the nose of the car in the way of the train
	stalls, // waits, then drives onto the rails long before the train gets there, and comes to stand on them
	crosses // drives over before the train without stopping: from its waiting place, or without waiting there at all
};
// of the careless, the share of each of the first two manners; the rest crosses
inline constexpr double noseInShare{0.3};
inline constexpr double stallsShare{0.3};
// [kg] the road vehicles whose drivers may be careless: from a small car to a van. not somebody on foot, nor a bus or a lorry:
// a bus of 12 t going into the side of an empty wagon at 30 km/h put it off the rails, and the wagons behind it
inline constexpr double carelessLeastMass{400.0};
inline constexpr double carelessMostMass{3500.0};
// [m] to each side of the axis of its rails a rail vehicle is taken to be this wide
inline constexpr double trainHalfWidth{1.5};
// [m] where the front of a car comes to stand whose driver stops too late, from the axis of the rails: from this far short of
// it to this far past it, by the car and the train. a car comes to stand up to half a metre short of where it is to, still
// within the width of the train
inline constexpr double noseShort{0.8};
inline constexpr double nosePast{0.5};
// [m] and how far from that place the driver of a car coming up to the crossing gives up stopping before the rails: further
// off it is one more car on the road to a closed crossing, which may be open again by the time it gets there
inline constexpr double noseReach{60.0};
// [s] a car which stands short of the rails already moves up to that place only with the train this far away or further: it
// stands there by the time the train comes. with two trains meeting at a crossing, a car which waited for the first one set
// off for the place as it had passed, half a second before the second one
inline constexpr double noseLeast{8.0};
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
// [s] how much later than at its time a driver who stood there then still sets off
inline constexpr double pullOutWindow{1.2};
// [s] how long before the train gets to the crossing a car which stalls on the rails sets off, from this to this, by the car and
// the train; one which comes to its waiting place later than that sets off from there at once
inline constexpr double stallLeast{10.0};
inline constexpr double stallMost{22.0};
// [s] and how long it stands there before the train at least: with less than that left once it would be there, it stays where
// it waits. it is to be seen standing on the rails as the train comes, not driving onto them
inline constexpr double stallAhead{5.0};
// [km/h] what a car driven over before the train from its waiting place is told to go at, as around the barriers of the
// crossing
inline constexpr double crossPace{15.0};
// how it does that, for reckoning when it is over: as a car of the AI 4.8 m long did it, which was 0.5 m further on a second
// after it was told to go, 3.0 m after two and 9.1 m after 3.4 s, at 15.8 km/h from 2.5 s on. [s] how long its driver takes
// to get it going, [m/s²] what it speeds up at, and [km/h] what it goes at then. one still rolling up to its place at 1 km/h
// as it was told to got going only 1.7 s later
inline constexpr double crossReaction{0.3};
inline constexpr double crossAcceleration{2.1};
inline constexpr double crossPaceGone{15.8};
// [s] where the car is when the train gets to the crossing: its middle over the axis of the rails from crossLate after that to
// crossAhead before it, by the car and the train. a train of trainHalfWidth runs into a car 4.5 m long going at that pace
// whose middle is over the axis up to 0.9 s before or after; the train gets to the lane of the car a little after it gets
// to the road, so of the cars of the AI before trains at 80 to 90 km/h those up to 0.5 s ahead were run into and those 0.6 s
// ahead or more got away. by the times here about three out of five are run into, at their front, their middle or their
// rear, and the others get away by up to 0.9 s. none is later than crossLate: it would go into the side of the train
inline constexpr double crossLate{0.85};
inline constexpr double crossAhead{1.5};
// of those who drive over before the train, the share who do so early, this long before the train at least and at most [s]:
// nothing comes of it, as of most of the driving over a closed crossing
inline constexpr double crossEarlyShare{0.2};
inline constexpr double crossEarlyLeast{5.0};
inline constexpr double crossEarlyMost{14.0};
// [km/h] a car coming up to the crossing faster than this, whose driver is one of those, doesn't brake for it if that takes it
// over from runLate after the train gets there to runAhead before it [s], reckoned from as far as runReach [m] before the axis
// of the rails. not later than runLate: a car going that fast is past in half a second, and one later than that would be
// driven into the side of the train
inline constexpr double runLeast{25.0};
inline constexpr double runLate{0.2};
inline constexpr double runAhead{2.5};
inline constexpr double runReach{90.0};
// [km/h] a car slower than this stands
inline constexpr double standstill{2.0};
// [m] a car standing nearer than this to the room of the first rails is the one waiting there
inline constexpr double waitingReach{20.0};
// [m] the signals of the road as far as this before the crossings and past them are those of the crossings
inline constexpr double signalReach{25.0};

// the manner of the driver of the Car before the Train (numbers of theirs, any), with Share [%] of the drivers careless
Manner MannerOf(double Share, std::uint32_t Car, std::uint32_t Train);
// a number from 0 up to 1 of the Car and the Train, another one than the one MannerOf() goes by: where the car comes to stand
double Fraction(std::uint32_t Car, std::uint32_t Train);
// and one more of them, another one again: when it sets off
double Chance(std::uint32_t Car, std::uint32_t Train);
// [s] how long a car takes to stand Distance [m] further on, from standing
double PullOutTime(double Distance);
// [s] how long a car driven over at crossPace takes to be Distance [m] further on, from standing
double CrossTime(double Distance);
// [s] and one on its way, going at Speed [km/h] now
double CrossTimeLeft(double Distance, double Speed);
// [s] how long before the train gets to the crossing the middle of a car which crosses is over the axis of the rails (after it
// negative), by the Chance of the car and the train
double CrossMargin(double Chance);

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
	// it sets off for the rails before a train now, or is on its way onto them or over them, or stands on them, since it did;
	// no longer heedless with that: it stopped short of them again on its way (crosses)
	bool pullsOut{false};
	Manner manner{Manner::careful}; // of a heedless driver, what it does
	double pace{0.0}; // [km/h] it goes no faster than this meanwhile; 0: as fast as it likes
	double arrives{never}; // [s] till the train it is heedless of gets to the crossing
	double margin{0.0}; // [s] how long before the train one which crosses is over the axis of the rails, reckoned as it set off
};
// what the car Length [m] long does at the crossings on its way, each given once, in any order: StopBefore() for a careful
// driver, with the WayOut() of the Ahead; a careless one before a train which comes
//
// noseIn: the car, once within noseReach of the place, stops with its front noseShort short of the axis of the rails the train
// comes on to nosePast past it, over the rails before those if there are any; one standing short of the rails only with the
// train noseLeast away or more.
// stalls: the car waits as the others do. standing there, it sets off once the train is stallLeast to stallMost away (by the
// car and the train), as long as it would still stand on the rails for stallAhead before the train, goes as it likes till it
// has to brake at pullOutBraking, and stops with its middle pullOutNear to pullOutFar from the axis of those rails, short of
// it or past it. there it stands while the train comes: one which stops before the crossing doesn't come any more, and the
// car drives on.
// crosses: the car waits as the others do. standing there, it sets off when the train is CrossTime() and CrossMargin() away, up
// to pullOutWindow later if it stood there only then, though never to be over later than crossLate after the train gets
// there, and drives over at crossPace without stopping; one in crossEarlyShare of them long before the train. short of the
// way of the train still, it goes on only while it would be over no later than that (CrossTimeLeft()): one which is slower
// stops however near it is (Stop::occupied, not heedless any more) till the train has passed. coming up to the crossing at more
// than runLeast, within runReach of the rails, it doesn't brake at all if it would be over runLate after the train gets there
// to runAhead before it, and goes as fast as it likes.
// a car more than creep past its place already is no longer stopped for it: it drives on.
// the stop of the first two is one the car makes however near it is (Stop::occupied), Stop::front that much past where its
// front is to stand as it stops short of a place (stopShort). none of this with a rail vehicle on any of the crossings, which a
// car doesn't drive into, nor behind a vehicle standing past them. with a rail vehicle on rails whose room the front of the
// car is in, a car of such a driver (Who.share above 0) going no faster than at a crawl stays where it is, however near,
// where the careful drive on to clear the rails: a car caught on its way to stop there, or sliding in as it braked for the
// train, drove on into the side of the train
Way WayOver(std::span<Crossing const> Crossings, double Length, Road const &Ahead, Driver const &Who);

// [m] how far Point is ahead of End along Heading, in the plan; Heading is of unit length and lies level at End
// (world_geometry::level_vector, no height on the plane). on a bend a point of the road is never further ahead this way than along
// the road, so a car brakes for a crossing early rather than late
double Ahead(glm::dvec3 const &End, glm::dvec3 const &Heading, glm::dvec3 const &Point);

} // namespace crossing_yield
