#include "stdafx.h"
#include "doctest.h"
#include "vehicle/roadcontact.h"
#include "vehicle/derailmotion.h"
#include "physics/collision.h"

#include <cmath>
#include <optional>

// the hits of road vehicles (physics.collisions.road): a train and a car at a level crossing, two cars at a junction or on one
// lane (vehicle/roadcontact.h)

namespace dm = derail_motion;
namespace rc = roadcontact;

namespace {

constexpr double kmh{1.0 / 3.6};
constexpr double g{9.81};

glm::dvec3 leftOf(glm::dvec3 const &front) {
	return glm::dvec3{front.z, 0.0, -front.x};
}

// a vehicle where it stands: Length over its buffers (a car: its own length, with the buffers the footprint takes off), Width
rc::Body body(bool const rail, double const mass, glm::dvec3 const &position, glm::dvec3 const &way, double const speed, double const length, double const width) {
	dm::pose pose;
	pose.position = position;
	pose.front = way;
	pose.left = leftOf(way);
	pose.up = glm::dvec3{0.0, 1.0, 0.0};
	rc::Body result;
	result.rail = rail;
	result.mass = mass;
	result.print = dm::footprint_of(pose, rail ? length : length + 2.0 * dm::buffer_length, width, rail ? 4.0 : 1.5);
	result.guide = way;
	result.speed = speed;
	return result;
}

// a locomotive pulling 100 t at the speed along +z, the front of its body (behind the buffers) at z = 0: the end gives at the
// peak of the crush curve of a locomotive (physics/collision.h), 4 MN
rc::Body train(double const speed, double const mass = 100e3) {
	auto result{body(true, mass, {0.0, 0.0, -8.0 + dm::buffer_length}, {0.0, 0.0, 1.0}, speed, 16.0, 3.0)};
	result.frontYield = 4.0e6;
	result.rearYield = 4.0e6;
	return result;
}

// a car crossing the rails along +x, its side against the front of the train
rc::Body car(double const mass = 1500.0, double const speed = 0.0, double const length = 4.5) {
	return body(false, mass, {0.0, 0.0, 0.9 - 0.05}, {1.0, 0.0, 0.0}, speed, length, 1.8);
}

std::optional<dm::contact> meet(rc::Body const &first, rc::Body const &second) {
	return dm::collide(first.print, second.print);
}

double momentumAlong(rc::Body const &vehicle, rc::Share const &share, glm::dvec3 const &way) {
	return vehicle.mass * glm::dot(vehicle.guide * vehicle.speed + share.velocity, way);
}

} // namespace

TEST_CASE("the crush of two faces in series: a car takes it all under the yield of the end of a train, past it the end takes the rest") {
	rc::Face side;
	side.stiffness = rc::StiffnessOf(1500.0, false);
	side.width = 3.0;
	rc::Face end;
	end.road = false;
	end.yield = 4.0e6;
	// the energy F^2 / 2wB at the force of the crush of the car
	auto const soft{rc::CrushOf(side, end, 300e3)};
	CHECK(soft.second == 0.0);
	CHECK(soft.force == doctest::Approx(std::sqrt(2.0 * 300e3 * 3.0 * side.stiffness.b)));
	CHECK(soft.first == doctest::Approx((soft.force / 3.0 - side.stiffness.a) / side.stiffness.b));
	// a lorry, stiffer: its force reaches the yield of the end, which crushes at it
	rc::Face lorry;
	lorry.stiffness = rc::StiffnessOf(15e3, false);
	lorry.width = 3.0;
	auto const large{rc::CrushOf(end, lorry, 6.0e6)};
	CHECK(large.force == doctest::Approx(4.0e6));
	auto const lorryenergy{4.0e6 * 4.0e6 / (2.0 * 3.0 * lorry.stiffness.b)};
	CHECK(large.first == doctest::Approx((6.0e6 - lorryenergy) / 4.0e6));
	CHECK(large.second == doctest::Approx((4.0e6 / 3.0 - lorry.stiffness.a) / lorry.stiffness.b));
	// two cars: the same force in both, the softer face crushes more
	rc::Face front;
	front.stiffness = rc::StiffnessOf(1500.0, true);
	front.width = 1.8;
	auto const cars{rc::CrushOf(front, side, 100e3)};
	auto const energy{cars.force * cars.force / 2.0 * (1.0 / (front.width * front.stiffness.b) + 1.0 / (side.width * side.stiffness.b))};
	CHECK(energy == doctest::Approx(100e3));
	CHECK(cars.second > cars.first);
	CHECK(rc::CrushOf(front, side, 0.0).force == 0.0);
}

TEST_CASE("a train of 100 t at 80 km/h throws a car of 1.5 t off the crossing at about its own speed and loses under 1.5 km/h") {
	auto const locomotive{train(80.0 * kmh)};
	auto const struck{car()};
	auto const contact{meet(locomotive, struck)};
	REQUIRE(contact.has_value());
	auto const hit{rc::Respond(*contact, locomotive, struck)};
	CHECK(hit.closing == doctest::Approx(80.0 * kmh).epsilon(0.01));
	CHECK(hit.second.wrecked);
	CHECK_FALSE(hit.first.wrecked);
	CHECK(hit.first.side == rc::Side::front);
	CHECK(hit.second.side == rc::Side::side);
	// the car goes on ahead of the train, a little faster than it with the restitution of the hit
	auto const carspeed{glm::dot(hit.second.velocity, glm::dvec3{0.0, 0.0, 1.0})};
	auto const trainspeed{80.0 * kmh + glm::dot(hit.first.velocity, glm::dvec3{0.0, 0.0, 1.0})};
	CHECK(carspeed >= trainspeed);
	CHECK(carspeed <= trainspeed * 1.15);
	CHECK(80.0 * kmh - trainspeed < 1.5 * kmh);
	CHECK(80.0 * kmh - trainspeed > 0.0);
	// the momentum along the rails is kept
	auto const way{glm::dvec3{0.0, 0.0, 1.0}};
	CHECK(momentumAlong(locomotive, hit.first, way) + momentumAlong(struck, hit.second, way) == doctest::Approx(locomotive.mass * 80.0 * kmh).epsilon(1e-6));
	// the side of the car crushes deep; the force stays far under what the end of the locomotive gives at
	CHECK(hit.second.crush > 0.3);
	CHECK(hit.second.crush < 1.5);
	CHECK(hit.first.crush == 0.0);
	CHECK(hit.force < 4.0e6);
	// the energy the hit took is that of the motion of the car relative to the train, but what the restitution gives back
	auto const reduced{locomotive.mass * struck.mass / (locomotive.mass + struck.mass)};
	CHECK(hit.energy == doctest::Approx(0.5 * reduced * std::pow(80.0 * kmh, 2.0) * (1.0 - rc::restitution * rc::restitution)).epsilon(0.02));
}

TEST_CASE("a lorry of 15 t at 110 km/h, the obstacle of scenario 3 of EN 15227, crushes the end of the train, at a mean deceleration under 7.5 g") {
	// EN 15227 scenario 3: a 15 t deformable obstacle at a level crossing at 110 km/h, the survival space of the train decelerated
	// by 7.5 g at most on average. the obstacle here is a lorry standing across the rails
	auto const locomotive{train(110.0 * kmh, 80e3)};
	auto const lorry{body(false, 15e3, {0.0, 0.0, 1.25 - 0.05}, {1.0, 0.0, 0.0}, 0.0, 10.0, 2.5)};
	auto const contact{meet(locomotive, lorry)};
	REQUIRE(contact.has_value());
	auto const hit{rc::Respond(*contact, locomotive, lorry)};
	CHECK(hit.second.wrecked);
	// past the yield of the end: the end crushes, the lorry by what its side takes up to that force
	CHECK(hit.force == doctest::Approx(4.0e6));
	CHECK(hit.first.crush > collision::crush_mark);
	CHECK(hit.second.crush > 0.5);
	// the train slows down by the impulse, at the force of the crush over the time of it
	auto const deceleration{hit.force / locomotive.mass};
	CHECK(deceleration < 7.5 * g);
	auto const trainspeed{110.0 * kmh + glm::dot(hit.first.velocity, glm::dvec3{0.0, 0.0, 1.0})};
	CHECK(110.0 * kmh - trainspeed == doctest::Approx(lorry.mass * 110.0 * kmh * (1.0 + rc::restitution) / (locomotive.mass + lorry.mass)).epsilon(0.02));
}

TEST_CASE("two cars at 50 km/h, one into the side of the other: both wrecks, the struck one thrown along the way of the striker") {
	// the striker along +z, its front at the middle of the side of the other one, which goes along +x at 30 km/h
	auto const striker{body(false, 1500.0, {0.0, 0.0, -2.25 + 0.05}, {0.0, 0.0, 1.0}, 50.0 * kmh, 4.5, 1.8)};
	auto const struck{body(false, 1300.0, {0.0, 0.0, 0.9}, {1.0, 0.0, 0.0}, 30.0 * kmh, 4.2, 1.8)};
	auto const contact{meet(striker, struck)};
	REQUIRE(contact.has_value());
	auto const hit{rc::Respond(*contact, striker, struck)};
	CHECK(hit.first.wrecked);
	CHECK(hit.second.wrecked);
	CHECK(hit.first.side == rc::Side::front);
	CHECK(hit.second.side == rc::Side::side);
	// the momentum of the two is kept, free of their lanes
	auto const before{striker.mass * striker.guide * striker.speed + struck.mass * struck.guide * struck.speed};
	auto const after{striker.mass * (striker.guide * striker.speed + hit.first.velocity) + struck.mass * (struck.guide * struck.speed + hit.second.velocity)};
	CHECK(glm::length(after - before) < 1e-6 * glm::length(before));
	// the struck one is pushed along +z, the striker slowed down
	CHECK(hit.second.velocity.z > 5.0);
	CHECK(hit.first.velocity.z < -5.0);
	// the side is softer than the front
	CHECK(hit.second.crush > hit.first.crush);
}

TEST_CASE("two cars bumping slower than the wreck speed stay on their lanes, and two parting don't hit") {
	// on one lane along +z, the rear one 10 km/h faster
	auto const behind{body(false, 1500.0, {0.0, 0.0, -2.25 + 0.05}, {0.0, 0.0, 1.0}, 20.0 * kmh, 4.5, 1.8)};
	auto const ahead{body(false, 1500.0, {0.0, 0.0, 2.25}, {0.0, 0.0, 1.0}, 10.0 * kmh, 4.5, 1.8)};
	auto const contact{meet(behind, ahead)};
	REQUIRE(contact.has_value());
	auto const bump{rc::Respond(*contact, behind, ahead)};
	CHECK_FALSE(bump.first.wrecked);
	CHECK_FALSE(bump.second.wrecked);
	CHECK(bump.first.side == rc::Side::front);
	CHECK(bump.second.side == rc::Side::rear);
	CHECK(bump.second.velocity.z > 0.0);
	CHECK(bump.first.velocity.z < 0.0);
	// at 30 km/h more than the one ahead: both wrecks
	auto faster{behind};
	faster.speed = 40.0 * kmh;
	CHECK(rc::Respond(*contact, faster, ahead).second.wrecked);
	// standing in a queue, touching: no hit at all
	auto standing{behind};
	standing.speed = 0.0;
	auto waiting{ahead};
	waiting.speed = 0.0;
	auto const queue{rc::Respond(*contact, standing, waiting)};
	CHECK(queue.closing == 0.0);
	CHECK(glm::length(queue.impulse) == 0.0);
	CHECK_FALSE(queue.first.wrecked);
}

TEST_CASE("a car running into the side of a moving train loads the wheels of the train across, the train keeps its speed") {
	auto const passing{body(true, 50e3, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 60.0 * kmh, 24.0, 2.9)};
	// the car along -x at 70 km/h, its front against the right side of the train
	auto const striking{body(false, 1500.0, {1.45 + 2.25 - 0.05, 0.0, 0.0}, {-1.0, 0.0, 0.0}, 70.0 * kmh, 4.5, 1.8)};
	auto const contact{meet(passing, striking)};
	REQUIRE(contact.has_value());
	auto const hit{rc::Respond(*contact, passing, striking)};
	CHECK(hit.second.wrecked);
	CHECK(hit.first.side == rc::Side::side);
	CHECK(hit.second.side == rc::Side::front);
	CHECK(hit.first.crush == 0.0);
	// the car hits its left side (+x) and pushes it to its right; along the rails only the friction of the side, little
	CHECK(hit.first.across < 0.0);
	CHECK(std::abs(glm::dot(hit.first.velocity, glm::dvec3{0.0, 0.0, 1.0})) < 1.0 * kmh);
	// the car bounces off the side with the restitution, and the friction of the side carries it along with the train
	CHECK(hit.second.velocity.x == doctest::Approx((1.0 + rc::restitution) * 70.0 * kmh).epsilon(0.01));
	CHECK(hit.second.velocity.z > 0.0);
}

TEST_CASE("a train passing a car whose nose is 5 cm inside its outline doesn't hit it, whichever way the rounding goes") {
	// the car waits across the rails, its front 5 cm inside the right side of a train going by at 60 km/h. the closing speed is
	// the rounding of the directions; here a heading off by 1e-9 rad either way gives some 2e-8 m/s
	auto const waiting{body(false, 1500.0, {1.45 + 2.25 - 0.05, 0.0, 0.0}, {-1.0, 0.0, 0.0}, 0.0, 4.5, 1.8)};
	for (auto const off : {-1e-9, 0.0, 1e-9}) {
		CAPTURE(off);
		auto const passing{body(true, 50e3, {0.0, 0.0, 0.0}, glm::normalize(glm::dvec3{off, 0.0, 1.0}), 60.0 * kmh, 24.0, 2.9)};
		auto const contact{meet(passing, waiting)};
		REQUIRE(contact.has_value());
		auto const hit{rc::Respond(*contact, passing, waiting)};
		CHECK(std::abs(hit.closing) < rc::closingFloor);
		CHECK_FALSE(hit.second.wrecked);
		CHECK(glm::length(hit.impulse) == 0.0);
		CHECK(glm::length(hit.first.velocity) == 0.0);
	}
}

TEST_CASE("a car rolling into the side of a standing train under the wreck speed bumps it and stays on its lane; a train running into a car wrecks it at any speed") {
	auto const standing{body(true, 50e3, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 0.0, 24.0, 2.9)};
	auto const rolling{body(false, 1500.0, {1.45 + 2.25 - 0.05, 0.0, 0.0}, {-1.0, 0.0, 0.0}, 3.0 * kmh, 4.5, 1.8)};
	auto const contact{meet(standing, rolling)};
	REQUIRE(contact.has_value());
	auto const bump{rc::Respond(*contact, standing, rolling)};
	CHECK(bump.closing == doctest::Approx(3.0 * kmh));
	CHECK_FALSE(bump.second.wrecked);
	// the car bounces back along its lane, the train standing takes nothing along its rails
	CHECK(bump.second.velocity.x == doctest::Approx((1.0 + rc::restitution) * 3.0 * kmh));
	CHECK(std::abs(bump.first.velocity.z) < 1e-9);
	// faster than the wreck speed: a wreck
	auto fast{rolling};
	fast.speed = 20.0 * kmh;
	CHECK(rc::Respond(*contact, standing, fast).second.wrecked);
	// a train at walking speed running into a car standing across the rails: the car on its lane can't give way along the
	// rails, the train would stop on it, so it is a wreck and pushed ahead
	auto const slow{train(3.0 * kmh)};
	auto const struck{car()};
	auto const shunt{meet(slow, struck)};
	REQUIRE(shunt.has_value());
	auto const pushed{rc::Respond(*shunt, slow, struck)};
	CHECK(pushed.second.wrecked);
	CHECK(3.0 * kmh + glm::dot(pushed.first.velocity, glm::dvec3{0.0, 0.0, 1.0}) > 2.9 * kmh);
}

TEST_CASE("a wreck sliding into a car on its lane: the car is a wreck at the wreck speed, slower it is bumped along its lane") {
	// the wreck off its lane sliding along +z into the side of a car on a road along +x
	auto sliding{body(false, 1300.0, {0.0, 0.0, -2.25 + 0.05}, {0.0, 0.0, 1.0}, 0.0, 4.5, 1.8)};
	sliding.loose = true;
	sliding.velocity = glm::dvec3{0.0, 0.0, 30.0 * kmh};
	auto const onLane{body(false, 1500.0, {0.0, 0.0, 0.9}, {1.0, 0.0, 0.0}, 0.0, 4.5, 1.8)};
	auto const contact{meet(sliding, onLane)};
	REQUIRE(contact.has_value());
	auto const hit{rc::Respond(*contact, sliding, onLane)};
	CHECK(hit.closing == doctest::Approx(30.0 * kmh));
	CHECK(hit.second.wrecked);
	CHECK_FALSE(hit.first.wrecked);
	// the wreck free: slowed down along its way, the car pushed along it
	CHECK(hit.first.velocity.z < 0.0);
	CHECK(hit.second.velocity.z > 0.0);
	// at 10 km/h a bump: the car stays on its lane and takes nothing across it
	sliding.velocity = glm::dvec3{0.0, 0.0, 10.0 * kmh};
	auto const bump{rc::Respond(*contact, sliding, onLane)};
	CHECK_FALSE(bump.second.wrecked);
	CHECK(bump.first.velocity.z < 0.0);
	CHECK(std::abs(bump.second.velocity.z) < 1e-9);
}

TEST_CASE("a train at 120 km/h goes through no nose of a car: the hit is by the side the two came into each other by") {
	// the car waits across the rails, its front 0.5 m inside the right side of the way of the train. the front of the train is
	// 0.6 m past the near side of the car, as after one step of 20 ms at 120 km/h: the two overlap least across the train
	auto const passing{body(true, 50e3, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 120.0 * kmh, 24.0, 2.9)};
	auto const face{12.0 - dm::buffer_length};
	auto const waiting{body(false, 1500.0, {1.45 + 2.25 - 0.5, 0.0, face + 0.9 - 0.6}, {-1.0, 0.0, 0.0}, 0.0, 4.5, 1.8)};
	auto const contact{meet(passing, waiting)};
	REQUIRE(contact.has_value());
	CHECK(contact->depth == doctest::Approx(0.5));
	CHECK(std::abs(contact->normal.x) == doctest::Approx(1.0));
	// nothing closes in across the train: by the least overlap alone the train went through the nose of the car
	CHECK(rc::Respond(*contact, passing, waiting).closing < rc::closingFloor);
	auto const relative{waiting.guide * waiting.speed - passing.guide * passing.speed};
	auto const approach{rc::Approach(*contact, passing.print, waiting.print, relative)};
	CHECK(approach.normal.z == doctest::Approx(1.0));
	CHECK(approach.depth == doctest::Approx(0.6));
	auto const hit{rc::Respond(approach, passing, waiting)};
	CHECK(hit.closing == doctest::Approx(120.0 * kmh));
	CHECK(hit.second.wrecked);
	CHECK(hit.first.side == rc::Side::front);
	// thrown on along the way of the train, and turned: it was struck by its nose
	CHECK(hit.second.velocity.z > 0.0);
	CHECK(std::abs(hit.second.yawRate) > 1.0);
}

TEST_CASE("a car standing askew with its nose in the way of a train at 160 km/h is hit by the front of the train, not shoved aside") {
	// the car 2 degrees off the square, its nose some 0.5 m inside the way of the train, whose front went 0.8 m past its near
	// side in the step. the least overlap is the one across the train or along the car: across those the train closes in at
	// nothing, or at what the car stands askew by, some 5 km/h, enough to make a wreck of it shoved aside while the train goes
	// on through its nose
	auto const passing{body(true, 120e3, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 160.0 * kmh, 19.24, 3.0)};
	auto const face{0.5 * 19.24 - dm::buffer_length};
	for (auto const angle : {-2.0, 2.0}) {
		CAPTURE(angle);
		auto const askew{glm::normalize(glm::dvec3{-std::cos(glm::radians(angle)), 0.0, std::sin(glm::radians(angle))})};
		auto const waiting{body(false, 1200.0, {1.5 + 2.3 - 0.5, 0.0, face + 0.85 - 0.8}, askew, 0.0, 4.6, 1.7)};
		auto const contact{meet(passing, waiting)};
		REQUIRE(contact.has_value());
		CHECK(rc::Respond(*contact, passing, waiting).closing < 10.0 * kmh);
		auto const approach{rc::Approach(*contact, passing.print, waiting.print, -passing.guide * passing.speed)};
		// along the train, or across the car, which is 2 degrees off it
		CHECK(approach.normal.z > 0.999);
		auto const hit{rc::Respond(approach, passing, waiting)};
		CHECK(hit.closing == doctest::Approx(160.0 * kmh).epsilon(0.001));
		CHECK(hit.second.wrecked);
		CHECK(hit.first.side == rc::Side::front);
		CHECK(hit.second.velocity.z > 10.0);
	}
}

TEST_CASE("a car with its nose under 0.3 m inside the way of a train is grazed, not hit; one closing in across the contact keeps its contact") {
	auto const passing{body(true, 50e3, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 120.0 * kmh, 24.0, 2.9)};
	auto const face{12.0 - dm::buffer_length};
	auto const grazed{body(false, 1500.0, {1.45 + 2.25 - 0.2, 0.0, face + 0.9 - 0.6}, {-1.0, 0.0, 0.0}, 0.0, 4.5, 1.8)};
	auto const graze{meet(passing, grazed)};
	REQUIRE(graze.has_value());
	auto const kept{rc::Approach(*graze, passing.print, grazed.print, grazed.guide * grazed.speed - passing.guide * passing.speed)};
	CHECK(kept.depth == doctest::Approx(graze->depth));
	CHECK(glm::length(kept.normal - graze->normal) < 1e-12);
	CHECK(rc::Respond(kept, passing, grazed).closing < rc::closingFloor);
	// a car at 70 km/h into the side of the train, already 0.5 m in: it closes in across that side, which is the contact
	auto const striking{body(false, 1500.0, {1.45 + 2.25 - 0.5, 0.0, 0.0}, {-1.0, 0.0, 0.0}, 70.0 * kmh, 4.5, 1.8)};
	auto const side{meet(passing, striking)};
	REQUIRE(side.has_value());
	auto const same{rc::Approach(*side, passing.print, striking.print, striking.guide * striking.speed - passing.guide * passing.speed)};
	CHECK(glm::length(same.normal - side->normal) < 1e-12);
	CHECK(same.depth == doctest::Approx(side->depth));
}

TEST_CASE("a car creeping into the side of a passing train is caught by it once it is 0.3 m in, and by nothing while the train stands") {
	// slower than the closing floor, so no hit across the side stops it: 0.4 m in, beside the front half of the vehicle
	auto const passing{body(true, 50e3, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 60.0 * kmh, 24.0, 2.9)};
	auto const creeping{body(false, 1500.0, {1.45 + 2.25 - 0.4, 0.0, 5.0}, {-1.0, 0.0, 0.0}, 0.05, 4.5, 1.8)};
	auto const contact{meet(passing, creeping)};
	REQUIRE(contact.has_value());
	auto const relative{creeping.guide * creeping.speed - passing.guide * passing.speed};
	auto const caught{rc::Approach(*contact, passing.print, creeping.print, relative)};
	CHECK(caught.normal.z == doctest::Approx(1.0));
	CHECK(rc::Respond(caught, passing, creeping).second.wrecked);
	// beside the rear half the vehicle goes away from it along the rails: left for the front of the next one
	auto const behind{body(false, 1500.0, {1.45 + 2.25 - 0.4, 0.0, -5.0}, {-1.0, 0.0, 0.0}, 0.05, 4.5, 1.8)};
	auto const trailing{meet(passing, behind)};
	REQUIRE(trailing.has_value());
	CHECK(std::abs(rc::Approach(*trailing, passing.print, behind.print, relative).normal.x) == doctest::Approx(1.0));
	// a standing train: nothing closes in at the floor or faster
	auto const standing{body(true, 50e3, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 0.0, 24.0, 2.9)};
	auto const leaning{rc::Approach(*contact, standing.print, creeping.print, creeping.guide * creeping.speed)};
	CHECK(std::abs(leaning.normal.x) == doctest::Approx(1.0));
}

TEST_CASE("a blow across the rails takes a rail vehicle off them only when it lifts its end over the flange") {
	CHECK(rc::FlangeSpeed() == doctest::Approx(2.306).epsilon(0.001));
	// the wreck of a car of 1.2 t into the side of a wagon of 22.3 t: 7.84 kN s, told as 392 kN over a step of 20 ms, a Y/Q of 7.17
	CHECK(dm::pull_ratio(392e3, 0.5 * 3.14159265358979323846, 22.3e3, 4) == doctest::Approx(7.17).epsilon(0.005));
	CHECK_FALSE(rc::BlowDerails(7.17, 7.84e3, 22.3e3));
	// the same either way across
	CHECK_FALSE(rc::BlowDerails(7.17, -7.84e3, 22.3e3));
	// a lorry of 40 t at 60 km/h into it: some 260 kN s
	CHECK(rc::BlowDerails(7.17, 260e3, 22.3e3));
	CHECK(rc::BlowDerails(7.17, -260e3, 22.3e3));
	// the blow that just gives half of the mass the flange speed
	auto const least{0.5 * 22.3e3 * rc::FlangeSpeed()};
	CHECK(rc::BlowDerails(7.17, least * 1.01, 22.3e3));
	CHECK_FALSE(rc::BlowDerails(7.17, least * 0.99, 22.3e3));
	// a long push under three times the climbing limit is no blow, however much it adds up to
	CHECK_FALSE(rc::BlowDerails(3.5, 260e3, 22.3e3));
	CHECK_FALSE(rc::BlowDerails(7.17, 260e3, 0.0));
}

TEST_CASE("the hit tells the impulse across each of the two: the mean force across times its duration") {
	auto const passing{body(true, 50e3, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 60.0 * kmh, 24.0, 2.9)};
	auto const striking{body(false, 1500.0, {1.45 + 2.25 - 0.05, 0.0, 0.0}, {-1.0, 0.0, 0.0}, 70.0 * kmh, 4.5, 1.8)};
	auto const contact{meet(passing, striking)};
	REQUIRE(contact.has_value());
	auto const hit{rc::Respond(*contact, passing, striking)};
	REQUIRE(hit.duration > 0.0);
	CHECK(hit.first.blow == doctest::Approx(hit.first.across * hit.duration));
	CHECK(hit.second.blow == doctest::Approx(hit.second.across * hit.duration));
	// the car of 1.5 t stopped from 70 km/h and thrown back with the restitution: some 32 kN s on the train, to its right
	CHECK(hit.first.blow == doctest::Approx(-(1.0 + rc::restitution) * 1500.0 * 70.0 * kmh).epsilon(0.02));
	// far short of what lifts an end of the 50 t over the flange
	CHECK_FALSE(rc::BlowDerails(99.0, hit.first.blow, 50e3));
}

TEST_CASE("what is heard of a hit: nothing of a nudge, a thud of something light, a crash of a wreck at speed, a slam otherwise") {
	using enum rc::Sound;
	CHECK(rc::CueOf(0.5, 1500.0, false).sound == none);
	CHECK(rc::CueOf(0.5, 1500.0, true).sound == none);
	// a cyclist, a pedestrian
	CHECK(rc::CueOf(60.0 * kmh, 90.0, true).sound == thud);
	CHECK(rc::CueOf(60.0 * kmh, 90.0, true).gain == doctest::Approx(1.0));
	CHECK(rc::CueOf(10.0 * kmh, 90.0, true).gain == doctest::Approx(0.4));
	// a car made a wreck at the wreck speed and faster: louder up to 60 km/h
	auto const slow{rc::CueOf(rc::wreckSpeed, 1500.0, true)};
	CHECK(slow.sound == crash);
	CHECK(slow.gain == doctest::Approx(0.5));
	CHECK(rc::CueOf(37.5 * kmh, 1500.0, true).gain == doctest::Approx(0.75));
	CHECK(rc::CueOf(60.0 * kmh, 1500.0, true).gain == doctest::Approx(1.0));
	CHECK(rc::CueOf(160.0 * kmh, 1500.0, true).gain == doctest::Approx(1.0));
	// a train pushing a car at walking speed makes a wreck of it too, without the crash; so a wreck struck again, and a bump
	CHECK(rc::CueOf(5.0 * kmh, 1500.0, true).sound == slam);
	CHECK(rc::CueOf(40.0 * kmh, 1500.0, false).sound == slam);
	CHECK(rc::CueOf(40.0 * kmh, 1500.0, false).gain == doctest::Approx(1.0));
	CHECK(rc::CueOf(2.0, 1500.0, false).gain == doctest::Approx(0.3));
	// the heavier, the lower
	CHECK(rc::CueOf(60.0 * kmh, 1000.0, true).pitch == doctest::Approx(1.0));
	CHECK(rc::CueOf(60.0 * kmh, 2500.0, true).pitch < 1.0);
	CHECK(rc::CueOf(60.0 * kmh, 12500.0, true).pitch < rc::CueOf(60.0 * kmh, 2500.0, true).pitch);
}
