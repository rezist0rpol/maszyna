/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/glm.hpp>

#include "vehicle/derailmotion.h"

// the collisions of road vehicles (physics.collisions.road, with physics.collisions new): a train and a car at a level crossing,
// two cars at a junction (found by vehicle_table::updateRoadContacts() in the zones of vehicle/dynamic/roadzones.h), and a car
// running into the one ahead of it on its lane (physics::Vehicle::CollisionDetect()). the bodies meet as the footprints of
// derail_motion::collide() do.
//
// the hit: an impulse along the normal of the contact which stops the two closing in there and parts them with a small
// restitution, and the friction of the faces sliding along each other. a train keeps to its rails: it takes the impulse along
// them only, the rails take the rest. a car the train runs into, or a car in a hit closing in at wreckSpeed or more, is a wreck:
// free of its lane it takes the impulse with its turning, and goes on sliding on its tyres off the road
// (derail_motion::cause::road). a car meeting a car, or running into a train, slower only bumps: it stays on its lane. two closing
// in slower than closingFloor don't hit at all.
//
// what the hit takes of the energy of the motion crushes the faces in it. a car crushes by the linear model of Campbell (SAE
// 740565, the force per metre of the width of the face w (A + B c) at the crush c), a rail vehicle at the force its end gives at
// (the crush curve of physics/collision.h) and not at all along its side. the two faces in series carry the same force: the car
// takes the energy alone while its force stays under the one the end of the train gives at, past it the end of the train takes the
// rest at that force. so a car rarely crushes the end of a train, a lorry does. EN 15227 (scenario 3) checks a train against a
// deformable obstacle of 15 t at a level crossing at 110 km/h: tests/unit/test_road_contact.cpp sets the outcome beside it
namespace roadcontact
{

// [m/s] two road vehicles closing in slower only bump, faster they are wrecks: 15 km/h, about twice the speed of the barrier hit
// a car takes with no crush left (the b0 of Campbell, some 8 km/h). an assumption, not from a standard
inline constexpr double wreckSpeed{15.0 / 3.6};
// [m/s] two closing in slower than this don't hit: they touch, as a car waiting with its nose a few centimetres inside the
// outline of a train passing along it, whose closing speed is the rounding of the directions, some 1e-17 m/s either way
inline constexpr double closingFloor{0.1};
// the restitution of the hit: accident reconstruction takes about 0.1 for the closing speeds of crashes. Antonetti (SAE 980552)
// fitted it falling with the closing speed in bumper impacts; the value at crash speeds is the usual one of the literature and was
// not checked against that paper
inline constexpr double restitution{0.1};

// the linear crush of a face of a road vehicle (Campbell): A [N/m] the force per metre of width it takes with no crush left, B
// [N/m2] its rise per metre of crush
struct Stiffness
{
	double a{0.0};
	double b{0.0};
};
// the face of a road vehicle of the mass [kg] by the class of it: its front or rear (End), or its side
Stiffness StiffnessOf(double mass, bool end);

// a face in a hit: a road vehicle's crushes by its Stiffness over Width [m]; a rail vehicle's gives at Yield [N], with no yield
// (its side) it doesn't crush
struct Face
{
	bool road{true};
	Stiffness stiffness;
	double width{1.8};
	double yield{0.0};
};
// how the energy [J] crushes the two faces in series: the depth [m] each crushes by, and the force [N] they carry at the end
struct Crush
{
	double first{0.0};
	double second{0.0};
	double force{0.0};
};
Crush CrushOf(Face const &first, Face const &second, double energy);

// a vehicle in a hit
struct Body
{
	bool rail{false};
	double mass{0.0}; // [kg]
	derail_motion::footprint print;
	glm::dvec3 guide{0.0, 0.0, 1.0}; // along its track, level, the way its front faces
	double speed{0.0}; // along the guide [m/s]
	// a rail vehicle: the force [N] its end the hit is at gives at, by the crush curve of the end
	double frontYield{0.0};
	double rearYield{0.0};
	// a body off its lane or its rails already (a wreck, a derailed vehicle): free, moving at Velocity [m/s], level, and turning at
	// YawRate [rad/s], to the left positive; guide and speed don't count
	bool loose{false};
	glm::dvec3 velocity{0.0};
	double yawRate{0.0};
};

enum class Side
{
	front,
	rear,
	side
};

// what the hit does to one of the two
struct Share
{
	glm::dvec3 velocity{0.0}; // the change of the velocity [m/s], level; of a rail vehicle or a car on its lane along its guide
	double yawRate{0.0}; // [rad/s] the change of how fast a wreck turns, to the left positive
	Side side{Side::side}; // its face in the hit
	double crush{0.0}; // [m] of that face
	bool wrecked{false}; // a road vehicle thrown off its lane
	double across{0.0}; // [N] the mean force across its guide through the hit, to the left positive: what loads the wheels of a rail vehicle
	double blow{0.0}; // [N s] the impulse across its guide, to the left positive: the force across times the duration of the hit
};

struct Outcome
{
	double closing{0.0}; // [m/s] the speed the two closed in at, at the point and along the normal of the contact
	double energy{0.0}; // [J] of the motion the hit took
	double force{0.0}; // [N] the faces carried at the end of their crush
	double duration{0.0}; // [s] of the hit: the two crushing to a stop from the closing speed, at an even deceleration
	glm::dvec3 impulse{0.0}; // [N s] on the second, the first takes the opposite one
	Share first;
	Share second;
};
// the hit of the contact (its normal out of the first into the second); none when the two don't close in at its point at
// closingFloor or faster
Outcome Respond(derail_motion::contact const &contact, Body const &first, Body const &second);

// ---- the side two bodies came into each other by

// [m] two bodies in each other by less than this only graze: the corners of the footprints are those of rectangles, the bodies
// have none. a car waiting with its nose a few centimetres inside the outline of a train passing along it isn't hit; one
// standing further in is. an assumption
inline constexpr double grazeDepth{0.3};

// the contact of two bodies in each other, the second going at Relative [m/s] (level) against the first. derail_motion::collide()
// takes the way out of the first into the second across the side they overlap least by, which is the side they came into each
// other by as long as they went into each other by less than that in the step: a train at 120 km/h goes 0.67 m in a step of
// the simulation, and with the nose of a car 0.5 m inside its outline the least overlap is the one across the train, along
// which nothing closes in, or only what the car stands askew by: the train went through the nose of the car untold, or shoved
// it aside at walking speed. here the normal is that of the side the two came into each other by last, at the speed they close
// in at: of the sides they close in across at closingFloor or faster, the one whose overlap the closing speed made in the least
// time. the contact as it was where the two overlap by less than grazeDepth, or close in across no other side sooner
derail_motion::contact Approach(derail_motion::contact const &contact, derail_motion::footprint const &first, derail_motion::footprint const &second, glm::dvec3 const &relative);

// ---- a rail vehicle pushed across its rails by a road vehicle

// [m] the height of the flange of a wheel, which the wheel has to rise by to leave the rail: 28 mm new (UIC 510-2)
inline constexpr double flangeHeight{0.028};
// [rad] the angle of the face of the flange to the level: 70 degrees (the S1002 profile of EN 13715)
inline constexpr double flangeAngle{70.0 * 3.14159265358979323846 / 180.0};
// [m/s] the speed across the rails at which a wheel runs up over the flange: the face of the flange turns the speed v across
// into v cos(angle) up along it, of which sin(angle) is the rise, so the wheel rises by (v sin cos)^2 / 2g: by the height of
// the flange at 2.3 m/s. no friction in it, which asks for more
double FlangeSpeed();
// whether the blow across the rails takes a rail vehicle off them at once: the mean force of it at three times the climbing
// limit (Ratio, as Y / Q of the wheel it loads most), and its impulse [N s] enough to give the end it acts on, half of the
// Mass [kg] on the wheels, the FlangeSpeed(). the force alone took a wagon of 22 t off the rails for a wrecked car of 1.2 t
// which ran into its side: 7.8 kN s, told as 392 kN over the 20 ms of a step of the simulation, and a train into it after
// that. that car gives the end of the wagon 0.7 m/s across; a lorry of 40 t at 60 km/h gives it over 20 m/s
bool BlowDerails(double ratio, double impulse, double mass);

// ---- what is heard of a hit

// the sounds of a hit (sounds/roadcrash_<kind><number>): the crash of a car a train runs into or one wrecked in a hit, with its
// glass; the slam of the hits after it (the wreck struck again, a bump); the thud of something light and soft
enum class Sound
{
	none,
	crash,
	slam,
	thud
};
struct Cue
{
	Sound sound{Sound::none};
	double gain{0.0}; // of the volume of the sample
	double pitch{1.0}; // of its pitch: lower for the heavy ones
};
// [m/s] slower than this nothing is heard: a nudge
inline constexpr double quietSpeed{1.0};
// [kg] a road vehicle lighter than this is no car: a pedestrian, a bicycle, a motorcycle
inline constexpr double lightMass{400.0};
// [s] the least between two sounds of the same two vehicles: a wreck pushed along by a train meets it in every frame
inline constexpr double cueGap{0.3};
// what is heard of a hit closing in at Closing [m/s], of a road vehicle of the Mass [kg] (the lighter one of two), which the hit
// made a wreck of (Wrecked) or which was one already or only bumped
Cue CueOf(double closing, double mass, bool wrecked);

} // namespace roadcontact
