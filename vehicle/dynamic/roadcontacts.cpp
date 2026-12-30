/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the road collisions of the vehicles of the scenery (physics.collisions.road): the road vehicles and the trains at the level
// crossings, the road vehicles at the junctions, see vehicle/roadcontact.h

#include "stdafx.h"
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"
#include "simulation/simulation.h"
#include "utilities/globalsimulation.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "vehicle/dynamic/internal.h"
#include "vehicle/dynamic/roadcrashes.h"
#include "vehicle/dynamic/roadzones.h"
#include "vehicle/crossingyield.h"
#include "vehicle/roadcontact.h"
#include "vehicle/Camera.h"
#include "vehicle/Train.h"
#include "utilities/utilities.h"
#include "world/Track.h"
#include "world/WayCrossing.h"
#include "world/worldgeometry.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace
{

// a vehicle the road contacts take: enabled, on the rails or on a road, and not derailed. a wreck sliding off its lane, as any
// vehicle off the track, meets the others in update_off_track_contacts()
bool onItsTrack(TDynamicObject const &vehicle)
{
	return vehicle.bEnabled && (vehicle.physics->CategoryFlag & 3) != 0 && false == vehicle.physics->OffTrack.active() && false == vehicle.physics->DamageFlag.HasAll(VehicleDamage::derailed);
}

// coupled to each other, or the neighbours the search along the track found: their ends meet, in the collisions of
// physics::Vehicle::CollisionDetect()
bool inLine(TDynamicObject const &first, TDynamicObject const &second)
{
	return std::ranges::any_of(VehicleEnds, [&first, &second](VehicleEnd const end) {
		auto const &coupler{first.physics->Couplers[end]};
		return (coupler.Connected == second.physics && coupler.CouplingFlag != Coupling::none) || first.physics->Neighbours[end].vehicle == &second ||
		       second.physics->Neighbours[end].vehicle == &first;
	});
}

bool roadVehicle(TDynamicObject const &vehicle)
{
	return (vehicle.physics->CategoryFlag & 1) == 0;
}

// the debug mode with physics.collisions.road.debugmode no: the hits are only told there, as before. by default they act in it
// too: nothing leaves the rails in the debug mode, and a car wrecked on a level crossing is no vehicle leaving the rails
bool leftToTheLog()
{
	return DebugModeFlag && false == Global.collisionsRoadDebugMode;
}

// the two near enough to touch: their bounding circles meet
bool withinReach(TDynamicObject const &first, TDynamicObject const &second)
{
	auto const apart{second.GetPosition() - first.GetPosition()};
	auto const reach{0.5 * (first.physics->Dim.L + second.physics->Dim.L) + std::max(first.physics->Dim.W, second.physics->Dim.W) + 1.0};
	return glm::length(glm::dvec3{apart.x, 0.0, apart.z}) <= reach;
}

// the vehicle with each of the others on the track within its reach; two road vehicles only with
// physics.collisions.road.junctions
void pairWith(TDynamicObject *vehicle, TTrack const &track, std::vector<std::pair<TDynamicObject *, TDynamicObject *>> &pairs)
{
	auto const roads{Global.collisionsRoadJunctions || false == roadVehicle(*vehicle)};
	for (auto *other : track.Dynamics)
	{
		if (other != vehicle && (roads || false == roadVehicle(*other)) && withinReach(*vehicle, *other))
		{
			pairs.emplace_back(vehicle, other);
		}
	}
}

// a road vehicle in the Pose: it has no buffers, which derail_motion::footprint_of() takes off its length, and the height of
// its definition
derail_motion::footprint roadPrintOf(TDynamicObject const &vehicle, derail_motion::pose const &pose)
{
	auto const &physics{*vehicle.physics};
	return derail_motion::footprint_of(pose, physics.Dim.L + 2.0 * derail_motion::buffer_length, physics.Dim.W > 0.5 ? physics.Dim.W : 1.8, physics.Dim.H > 0.5 ? physics.Dim.H : 1.5);
}

// the body of the vehicle on its track, for the contact: a road vehicle as roadPrintOf(), a rail vehicle with the height of its
// definition, which up to 2 m is the height of its floor
derail_motion::footprint contactPrintOf(TDynamicObject const &vehicle)
{
	auto const &physics{*vehicle.physics};
	derail_motion::pose pose;
	pose.position = vehicle.GetPosition();
	pose.front = vehicle.VectorFront();
	pose.left = vehicle.VectorLeft();
	pose.up = vehicle.VectorUp();
	if (roadVehicle(vehicle))
	{
		return roadPrintOf(vehicle, pose);
	}
	// its ends as crushed in an earlier collision
	pose.crushed_front = physics.Couplers[VehicleEnd::front].crush;
	pose.crushed_rear = physics.Couplers[VehicleEnd::rear].crush;
	return derail_motion::footprint_of(pose, physics.Dim.L, physics.Dim.W > 0.5 ? physics.Dim.W : 3.0, physics.Dim.H > 2.0 ? physics.Dim.H : 4.0);
}

// along its track, level, the way its front faces
glm::dvec3 guideOf(TDynamicObject const &vehicle)
{
	glm::dvec3 const front{vehicle.VectorFront().x, 0.0, vehicle.VectorFront().z};
	auto const length{glm::length(front)};
	return length > 1e-6 ? front / length : glm::dvec3{0.0, 0.0, 1.0};
}

// a car and a rail vehicle going along each other, their guides nearer to parallel than two ways which cross
// (waycrossing::Rules): a car following a tram on a tram street, a road beside the rails near a level crossing. they don't meet
// here, as before the road collisions
bool alongEachOther(TDynamicObject const &first, TDynamicObject const &second)
{
	return roadVehicle(first) != roadVehicle(second) && std::abs(glm::dot(guideOf(first), guideOf(second))) > std::cos(waycrossing::Rules{}.angle);
}

// the log of a new contact: the one that runs into the other, of the two the one going more towards it
void tellHit(TDynamicObject const &first, TDynamicObject const &second, glm::dvec3 const &normal, double const closing, bool const acting)
{
	auto const strikes{glm::dot(guideOf(first) * first.physics->V(), normal) >= -glm::dot(guideOf(second) * second.physics->V(), normal)};
	auto const &striker{strikes ? first : second};
	auto const &struck{strikes ? second : first};
	WriteLog(std::format("{} {} {} {} at {:.0f} km/h, closing in at {:.0f} km/h", acting ? "road collision:" : "road collision monitor:", striker.physics->Name, acting ? "hit" : "would hit",
	                     struck.physics->Name, std::abs(striker.physics->V()) * 3.6, closing * 3.6));
}

// the vehicle in the hit of vehicle/roadcontact.h
roadcontact::Body roadBodyOf(TDynamicObject const &vehicle)
{
	roadcontact::Body body;
	body.rail = false == roadVehicle(vehicle);
	body.mass = vehicle.physics->TotalMass();
	body.print = contactPrintOf(vehicle);
	body.guide = guideOf(vehicle);
	body.speed = vehicle.physics->V();
	if (body.rail)
	{
		body.frontYield = vehicle.physics->EndGivesAt(VehicleEnd::front);
		body.rearYield = vehicle.physics->EndGivesAt(VehicleEnd::rear);
	}
	return body;
}

// a rail vehicle: its end crushed, and pushed across hard enough its wheels jump the rail at once
void damageRailVehicle(physics::Vehicle &physics, roadcontact::Share const &share, std::string_view const why)
{
	if (share.crush > 0.0 && share.side != roadcontact::Side::side)
	{
		physics.CrushEnd(share.side == roadcontact::Side::front ? VehicleEnd::front : VehicleEnd::rear, share.crush, why);
	}
	auto const mass{physics.TotalMass() - physics.Mred()};
	// in the debug mode no rail vehicle leaves the rails, for a road vehicle as for another one at its flank (climb_off())
	if (mass <= 0.0 || physics.DamageFlag.HasAll(VehicleDamage::derailed) || DebugModeFlag)
	{
		return;
	}
	auto const across{std::abs(share.across)};
	// off the rails at once for a blow hard enough and long enough to lift its end over the flange
	if (auto const ratio{derail_motion::pull_ratio(across, 0.5 * std::numbers::pi, mass, physics.NAxles())}; roadcontact::BlowDerails(ratio, share.blow, mass))
	{
		physics.DerailFlank(share.across >= 0.0 ? 1 : -1, across / mass, std::format("Y/Q {:.2f} from a road vehicle, {:.0f} kN across, {}", std::min(ratio, 99.0), across / 1000.0, why));
	}
}

// the share of the hit the vehicle takes: along its track, or as a wreck off its lane. returns: whether it has to leave its lane,
// which the vehicle table begins
bool takeHit(TDynamicObject &vehicle, roadcontact::Share const &share, std::string_view const why)
{
	auto &physics{*vehicle.physics};
	auto const along{glm::dot(share.velocity, guideOf(vehicle))};
	if (false == roadVehicle(vehicle))
	{
		physics.SetV(physics.V() + along);
		damageRailVehicle(physics, share, why);
		return false;
	}
	if (share.wrecked)
	{
		physics.WreckOnRoad(why);
		if (physics.leaves_track())
		{
			return true;
		}
	}
	physics.SetV(physics.V() + along);
	return false;
}

// along the track of a vehicle on it, in the plan, as the footprints of the contacts off the track are
glm::dvec3 planGuideOf(TDynamicObject const &vehicle)
{
	auto const front{world_geometry::plan_vector(vehicle.VectorFront())};
	glm::dvec3 const level{front.x, 0.0, front.z};
	return glm::length(level) > 1e-6 ? glm::normalize(level) : glm::dvec3{0.0, 0.0, 1.0};
}

// a wreck off its lane, or a derailed vehicle, in the hit of vehicle/roadcontact.h: free, as its motion off the track has it
roadcontact::Body looseBodyOf(TDynamicObject const &vehicle, derail_motion::footprint const &print)
{
	auto const &motion{vehicle.physics->OffTrack};
	roadcontact::Body body;
	body.rail = false == roadVehicle(vehicle);
	body.mass = vehicle.physics->TotalMass();
	body.print = print;
	body.guide = print.axis;
	body.loose = true;
	body.velocity = motion.velocity();
	body.yawRate = motion.yaw_rate();
	return body;
}

// the two of a hit, the footprints they met by
struct HitPair
{
	TDynamicObject const &first;
	derail_motion::footprint const &firstPrint;
	TDynamicObject const &second;
	derail_motion::footprint const &secondPrint;
};

// what is heard of the hit of the pair (roadcontact::CueOf()): from the rail vehicle of the two where there is one, else from
// the second (in the contacts off the track the one still on its lane), from where the two met, as high as a bumper
void hearHit(RoadCrashes &crashes, HitPair const &pair, derail_motion::contact const &hit, roadcontact::Outcome const &outcome)
{
	auto const firstRoad{roadVehicle(pair.first)};
	auto const secondRoad{roadVehicle(pair.second)};
	if (false == firstRoad && false == secondRoad)
	{
		return;
	}
	// the road vehicle of the two, of two of them the lighter one
	auto const firstCar{firstRoad && (false == secondRoad || pair.first.physics->TotalMass() <= pair.second.physics->TotalMass())};
	auto const &car{firstCar ? pair.first : pair.second};
	auto const cue{roadcontact::CueOf(outcome.closing, car.physics->TotalMass(), outcome.first.wrecked || outcome.second.wrecked)};
	if (cue.sound == roadcontact::Sound::none)
	{
		return;
	}
	auto const fromFirst{false == firstRoad && secondRoad};
	auto const &print{fromFirst ? pair.firstPrint : pair.secondPrint};
	glm::dvec3 const apart{hit.point.x - print.centre.x, 0.0, hit.point.z - print.centre.z};
	glm::dvec3 const left{print.axis.z, 0.0, -print.axis.x};
	RoadCrashes::Hit heard;
	heard.cue = cue;
	heard.carrier = fromFirst ? &pair.first : &pair.second;
	heard.offset = glm::vec3{static_cast<float>(std::clamp(glm::dot(apart, left), -print.half_width, print.half_width)), 1.f,
	                         static_cast<float>(std::clamp(glm::dot(apart, print.axis), -print.half_length, print.half_length))};
	heard.car = car.m_tableindex;
	crashes.Hear(heard, Timer::GetTime());
}

// [m] a wreck lying still is taken off the road with the camera and the vehicle of the user further from it than this
constexpr double wreckClearRange{750.0};
// [s] and no sooner than it lay still for this long
constexpr double wreckRestTime{30.0};
// [s] between two looks at the wrecks
constexpr double wreckLookPeriod{2.0};

// whether the wreck of a road collision may be taken off the road: not the vehicle of the user, nor one the camera is in
bool clearableWreck(TDynamicObject const &vehicle)
{
	if (false == vehicle.bEnabled || false == roadVehicle(vehicle) || false == vehicle.physics->RoadWreck())
	{
		return false;
	}
	return (simulation::Train == nullptr || simulation::Train->Dynamic() != &vehicle) && Global.pCamera.m_owner != &vehicle;
}

// whether anyone is near enough to the place to see a wreck go from it, or come back to it
bool watched(glm::dvec3 const &position)
{
	if (glm::length(position - Global.pCamera.Pos) < wreckClearRange)
	{
		return true;
	}
	return simulation::Train != nullptr && simulation::Train->Dynamic() != nullptr && glm::length(position - simulation::Train->Dynamic()->GetPosition()) < wreckClearRange;
}

// [m] nothing stands nearer than this, past the half lengths of the two, to where a wreck comes back
constexpr double wreckReturnRoom{15.0};

// whether the road is free where the scenery put the vehicle, of the Vehicles of the table
template <typename Vehicles>
bool freeToReturn(TDynamicObject const &wreck, Vehicles const &vehicles)
{
	return std::ranges::none_of(vehicles, [&wreck](TDynamicObject const *other) {
		if (other == &wreck || false == other->bEnabled)
		{
			return false;
		}
		auto const apart{other->GetPosition() - wreck.initial_position};
		return glm::length(glm::dvec3{apart.x, 0.0, apart.z}) < 0.5 * (wreck.physics->Dim.L + other->physics->Dim.L) + wreckReturnRoom;
	});
}

} // namespace

void vehicle_table::makeRoadZones()
{
	if (roadZones == nullptr)
	{
		roadZones = std::make_shared<RoadZones>();
	}
	if (false == roadZones->BuiltFor(simulation::Paths))
	{
		auto const started{off_track_clock::now()};
		roadZones->Build(simulation::Paths, Global.collisionsRoadJunctions);
		WriteLog(std::format("road collisions: the crossing zones of {} level crossings and {} crossings of roads, over {} tracks, made in {:.0f} ms", roadZones->RailCrossings(),
		                     roadZones->RoadCrossings(), roadZones->TrackCount(), vehicle_dynamic::seconds_since(started) * 1000.0));
	}
}

void vehicle_table::updateRoadContacts(double const deltaTime)
{
	// physics.collisions new: the contacts act; monitor: the log tells of them, the vehicles go through each other as before
	auto const acting{Global.collisions == GlobalSimulation::collision_model::physical && Global.collisionsRoad};
	if (auto const watching{Global.collisions == GlobalSimulation::collision_model::monitor && Global.collisionsRoad}; (false == acting && false == watching) || deltaTime <= 0.0)
	{
		return;
	}
	if (acting)
	{
		// the sounds of the hits (once), the slams which follow a crash, and the wrecks lying about
		roadCrashState().LoadSounds();
		roadCrashState().Update(Timer::GetTime());
		clearRoadWrecks(deltaTime);
	}
	makeRoadZones();
	if (roadZones->TrackCount() == 0)
	{
		return;
	}
	// the moving vehicles with an axle in a crossing zone, with those on the other tracks of the zone: most have none
	roadZones->MakeRoom(m_items.size());
	parallel_checks::InOrder(roadPairs, m_items.size(), vehicle_dynamic::CheckThreads(m_items.size()), Workers(), [this](std::size_t const first, std::size_t const last, auto &pairs) {
		for (auto index{first}; index < last; ++index)
		{
			if (auto *vehicle{m_items[index]}; onItsTrack(*vehicle) && std::abs(vehicle->physics->V()) > 0.01)
			{
				gatherRoadPairs(vehicle, pairs);
			}
		}
	});
	if (roadPairs.empty() && roadMeetings.empty())
	{
		return;
	}
	// each pair once, the first of it the earlier in the table: in the same order in every run
	for (auto &[first, second] : roadPairs)
	{
		if (second->m_tableindex < first->m_tableindex)
		{
			std::swap(first, second);
		}
	}
	std::ranges::sort(roadPairs, {}, [](auto const &pair) { return std::pair{pair.first->m_tableindex, pair.second->m_tableindex}; });
	auto const repeated{std::ranges::unique(roadPairs)};
	roadPairs.erase(repeated.begin(), repeated.end());
	for (auto &[vehicles, meeting] : roadMeetings)
	{
		meeting.seen = false;
	}
	for (auto const &[first, second] : roadPairs)
	{
		roadContact(*first, *second, acting);
	}
	// the contacts which ended: told in the log
	std::erase_if(roadMeetings, [acting](auto const &entry) {
		if (entry.second.seen)
		{
			return false;
		}
		WriteLog(std::format("{} {} no longer in contact, overlapped by up to {:.2f} m", acting ? "road collision:" : "road collision monitor:", entry.second.names, entry.second.depth));
		return true;
	});
}

void vehicle_table::gatherRoadPairs(TDynamicObject *vehicle, std::vector<std::pair<TDynamicObject *, TDynamicObject *>> &pairs) const
{
	// the track it is listed on and those of its axles
	RoadZones::Tracks const tracks{vehicle->MyTrack, vehicle->Axle0.GetTrack(), vehicle->Axle1.GetTrack()};
	for (auto const *zones : roadZones->ZonesOfVehicle(vehicle->m_tableindex, tracks))
	{
		std::ranges::for_each(*zones, [vehicle, &pairs](TTrack const *other) { pairWith(vehicle, *other, pairs); });
	}
}

void vehicle_table::roadContact(TDynamicObject &first, TDynamicObject &second, bool const acting)
{
	// two vehicles on the rails meet by their buffers and at the switches, not here
	if (false == onItsTrack(first) || false == onItsTrack(second) || (false == roadVehicle(first) && false == roadVehicle(second)) || inLine(first, second))
	{
		return;
	}
	if (alongEachOther(first, second))
	{
		return;
	}
	auto const firstPrint{contactPrintOf(first)};
	auto const secondPrint{contactPrintOf(second)};
	auto const found{derail_motion::collide(firstPrint, secondPrint)};
	if (false == found.has_value())
	{
		return;
	}
	auto const firstVelocity{guideOf(first) * first.physics->V()};
	auto const secondVelocity{guideOf(second) * second.physics->V()};
	// by the side the two came into each other by: a train goes further in a step than the nose of a car reaches into its way
	auto const hit{roadcontact::Approach(*found, firstPrint, secondPrint, secondVelocity - firstVelocity)};
	auto const closing{-glm::dot(secondVelocity - firstVelocity, hit.normal)};
	auto const key{std::pair{first.m_tableindex, second.m_tableindex}};
	auto meetingFound{roadMeetings.find(key)};
	if (meetingFound == roadMeetings.end())
	{
		if (closing < roadcontact::closingFloor)
		{
			// in each other without closing in: placed so by the scenery, or touching. nothing to tell
			return;
		}
		tellHit(first, second, hit.normal, closing, acting);
		meetingFound = roadMeetings.try_emplace(key).first;
		meetingFound->second.names = std::format("{} and {}", first.physics->Name, second.physics->Name);
	}
	auto &meeting{meetingFound->second};
	meeting.seen = true;
	meeting.depth = std::max(meeting.depth, found->depth);
	// with no damage of the crashes (crashdamage no; the debug mode with physics.collisions.road.debugmode no) the hits are only
	// told, the vehicles go through each other
	if (false == acting || closing < roadcontact::closingFloor || false == Global.crash_damage || leftToTheLog())
	{
		return;
	}
	auto const outcome{roadcontact::Respond(hit, roadBodyOf(first), roadBodyOf(second))};
	auto const why{std::format("{} and {} closing in at {:.0f} km/h", first.physics->Name, second.physics->Name, outcome.closing * 3.6)};
	hearHit(roadCrashState(), HitPair{first, firstPrint, second, secondPrint}, hit, outcome);
	takeRoadShare(first, outcome.first, why);
	takeRoadShare(second, outcome.second, why);
	// a wreck meets the other one in the contacts off the track from now on, not here: the meeting ends, not told as a parting
	if (false == onItsTrack(first) || false == onItsTrack(second))
	{
		roadMeetings.erase(meetingFound);
	}
}

bool vehicle_dynamic::RoadWreckMeets(TDynamicObject const &other)
{
	auto const acting{Global.collisions == GlobalSimulation::collision_model::physical && Global.collisionsRoad && Global.crash_damage && false == leftToTheLog()};
	return acting && roadVehicle(other) && onItsTrack(other);
}

bool vehicle_dynamic::WreckMeetsRail(TDynamicObject const &loose, TDynamicObject const &other)
{
	auto const acting{Global.collisions == GlobalSimulation::collision_model::physical && Global.collisionsRoad && Global.crash_damage && false == leftToTheLog()};
	return acting && roadVehicle(loose) && loose.physics->RoadWreck() && false == roadVehicle(other) && onItsTrack(other);
}

derail_motion::footprint vehicle_dynamic::RoadPrintOf(TDynamicObject const &car)
{
	derail_motion::pose pose;
	pose.position = world_geometry::plan_point(car.GetPosition());
	pose.front = world_geometry::plan_vector(car.VectorFront());
	pose.left = world_geometry::plan_vector(car.VectorLeft());
	pose.up = world_geometry::plan_vector(car.VectorUp());
	return roadPrintOf(car, pose);
}

void vehicle_table::takeRoadShare(TDynamicObject &vehicle, roadcontact::Share const &share, std::string_view const why)
{
	if (takeHit(vehicle, share, why))
	{
		vehicle.begin_off_track();
		vehicle.physics->OffTrack.kick(share.velocity, share.yawRate);
		vehicle.physics->SetV(vehicle.physics->OffTrack.speed());
	}
}

void vehicle_table::roadWreckContact(TDynamicObject &loose, derail_motion::footprint const &loosePrint, TDynamicObject &car, derail_motion::footprint const &carPrint, derail_motion::contact const &hit)
{
	auto &motion{loose.physics->OffTrack};
	auto const looseBody{looseBodyOf(loose, loosePrint)};
	// the car along its lane, in the plan as the motion off the track is
	roadcontact::Body carBody;
	carBody.mass = car.physics->TotalMass();
	carBody.print = carPrint;
	carBody.guide = planGuideOf(car);
	carBody.speed = car.physics->V();
	if (auto const outcome{roadcontact::Respond(hit, looseBody, carBody)}; outcome.closing >= roadcontact::closingFloor)
	{
		hearHit(roadCrashState(), HitPair{loose, loosePrint, car, carPrint}, hit, outcome);
		motion.kick(outcome.first.velocity, outcome.first.yawRate);
		loose.physics->SetV(motion.speed());
		takeRoadShare(car, outcome.second, std::format("{} and {} closing in at {:.0f} km/h", loose.physics->Name, car.physics->Name, outcome.closing * 3.6));
	}
	// moved out of the car, as out of a vehicle on the rails
	if (auto const correction{derail_motion::contact_correction * std::max(0.0, hit.depth - derail_motion::contact_slop)}; correction > 0.0)
	{
		motion.nudge(-hit.normal * correction);
		loose.place_off_track();
	}
}

void vehicle_table::wreckRailContact(TDynamicObject &wreck, derail_motion::footprint const &wreckPrint, TDynamicObject &rail, derail_motion::footprint const &railPrint, derail_motion::contact const &found)
{
	auto &motion{wreck.physics->OffTrack};
	auto const wreckBody{looseBodyOf(wreck, wreckPrint)};
	// the rail vehicle along its rails, in the plan as the motion off the track is
	roadcontact::Body railBody;
	railBody.rail = true;
	railBody.mass = rail.physics->TotalMass();
	railBody.print = railPrint;
	railBody.guide = planGuideOf(rail);
	railBody.speed = rail.physics->V();
	railBody.frontYield = rail.physics->EndGivesAt(VehicleEnd::front);
	railBody.rearYield = rail.physics->EndGivesAt(VehicleEnd::rear);
	// by the side the two came into each other by, as on the crossing: the train goes further in a step than the wreck lies in its way
	auto const hit{roadcontact::Approach(found, wreckPrint, railPrint, railBody.guide * railBody.speed - wreckBody.velocity)};
	if (auto const outcome{roadcontact::Respond(hit, wreckBody, railBody)}; outcome.closing >= roadcontact::closingFloor)
	{
		hearHit(roadCrashState(), HitPair{wreck, wreckPrint, rail, railPrint}, hit, outcome);
		motion.kick(outcome.first.velocity, outcome.first.yawRate);
		wreck.physics->SetV(motion.speed());
		takeRoadShare(rail, outcome.second, std::format("{} and the wreck of {} closing in at {:.0f} km/h", rail.physics->Name, wreck.physics->Name, outcome.closing * 3.6));
	}
	// moved out of the rail vehicle, the shortest way
	if (auto const correction{derail_motion::contact_correction * std::max(0.0, found.depth - derail_motion::contact_slop)}; correction > 0.0)
	{
		motion.nudge(-found.normal * correction);
		wreck.place_off_track();
	}
}

RoadCrashes &vehicle_table::roadCrashState()
{
	if (roadCrashes == nullptr)
	{
		roadCrashes = std::make_shared<RoadCrashes>();
	}
	return *roadCrashes;
}

void vehicle_table::clearRoadWrecks(double const deltaTime)
{
	if (false == Global.collisionsRoadClearWrecks || false == Global.crash_damage || leftToTheLog())
	{
		return;
	}
	auto &crashes{roadCrashState()};
	crashes.sinceLooked += deltaTime;
	if (crashes.sinceLooked < wreckLookPeriod)
	{
		return;
	}
	auto const elapsed{std::exchange(crashes.sinceLooked, 0.0)};
	for (auto *vehicle : m_items)
	{
		if (false == clearableWreck(*vehicle))
		{
			continue;
		}
		auto const &motion{vehicle->physics->OffTrack};
		auto const resting{motion.active() ? motion.at_rest() : std::abs(vehicle->physics->V()) < 0.1};
		if (crashes.Rested(vehicle->m_tableindex, resting, elapsed) < wreckRestTime || watched(vehicle->GetPosition()))
		{
			continue;
		}
		// the way the vehicles reaching the end of the scenery go: marked here, taken off its track once all vehicles made their move
		WriteLog(std::format("road collisions: the wreck of {} taken off the road, {:.0f} m from the camera", vehicle->name(), glm::length(vehicle->GetPosition() - Global.pCamera.Pos)));
		crashes.Forget(vehicle->m_tableindex);
		crashes.away.push_back(RoadCrashes::Away{vehicle, Timer::GetTime()});
		vehicle->bEnabled = false;
		TDynamicObject::bDynamicRemove = true;
	}
	returnRoadWrecks();
}

void vehicle_table::returnRoadWrecks()
{
	auto &away{roadCrashState().away};
	if (Global.collisionsRoadReturnWrecks <= 0.0 || away.empty())
	{
		return;
	}
	auto const now{Timer::GetTime()};
	for (auto entry{away.begin()}; entry != away.end();)
	{
		auto *vehicle{entry->wreck};
		if (vehicle->bEnabled)
		{
			// back on the road by other means meanwhile (a snapshot put back)
			entry = away.erase(entry);
			continue;
		}
		// the track by its name: it may be gone with its region of the logic (world.regions), and back
		auto *track{vehicle->MyTrack == nullptr && now - entry->since >= Global.collisionsRoadReturnWrecks ? simulation::Paths.find(vehicle->initial_track_name) : nullptr};
		if (track == nullptr || watched(vehicle->initial_position) || false == freeToReturn(*vehicle, m_items))
		{
			++entry;
			continue;
		}
		// the way a car of a road spawn point comes back: whole, at speed, with the driver told to drive on, which has it forget
		// the road it knew
		vehicle->bEnabled = true;
		vehicle->physics->repair_damage();
		vehicle->physics->SetV(vehicle->initial_velocity);
		vehicle->place_on_track(track, vehicle->initial_offset, vehicle->iDirection == 0);
		if (vehicle->Mechanik != nullptr)
		{
			vehicle->Mechanik->PutCommand("Timetable:", vehicle->initial_velocity * 3.6, 0, nullptr);
		}
		WriteLog(std::format("road collisions: {} back on the road at {}, whole, {:.0f} s after its wreck was taken off", vehicle->name(), track->name(), now - entry->since));
		entry = away.erase(entry);
	}
}

RoadZones const *vehicle_table::CrossingZones() const
{
	return roadZones != nullptr && roadZones->TrackCount() > 0 ? roadZones.get() : nullptr;
}

crossing_yield::State vehicle_table::CrossingState(LevelCrossing const &crossing) const
{
	// no more tracks along the rails to each side than this, for the tracks of a few metres of some sceneries
	constexpr int mostTracks{200};
	auto const now{Timer::GetTime()};
	if (auto const recent{crossing.look.Recent(now, CrossingLook::recheck, CrossingLook::recheckClosed)}; recent.has_value())
	{
		return *recent;
	}
	// the half width of the room of the road along the rails
	auto const halfRoad{0.5 * std::abs(crossing.railTo - crossing.railFrom)};
	std::vector<crossing_yield::Train> trains;
	auto const gather = [&crossing, halfRoad, &trains](TTrack const &rail) {
		for (auto const *vehicle : rail.Dynamics)
		{
			auto train{crossing_yield::TrainAt(crossing.point, halfRoad, vehicle->GetPosition(), vehicle->GetLength(), guideOf(*vehicle) * vehicle->physics->V())};
			// which one comes: a number of the vehicle its own, the same all through the run and after a snapshot put back
			train.id = vehicle->variant_seed();
			trains.emplace_back(train);
		}
	};
	gather(*crossing.rail);
	for (auto const side : {1, -1})
	{
		auto direction{side};
		auto const *rail{crossing.rail};
		auto covered{side > 0 ? rail->Length() - crossing.railTo : crossing.railFrom};
		auto count{0};
		while (covered < crossing_yield::lookRange && count < mostTracks)
		{
			rail = vehicle_dynamic::NextTrack(rail, direction);
			if (rail == nullptr || rail == crossing.rail)
			{
				break;
			}
			gather(*rail);
			covered += rail->Length();
			++count;
		}
	}
	auto const state{crossing_yield::StateOf(trains)};
	crossing.look.Store(now, state);
	return state;
}

std::vector<vehicle_table::CrossingFinding> vehicle_table::CrossingFindings() const
{
	std::vector<CrossingFinding> findings;
	if (roadZones == nullptr)
	{
		return findings;
	}
	auto const now{Timer::GetTime()};
	for (auto const &crossing : roadZones->LevelCrossings())
	{
		if (crossing.look.Recent(now, CrossingLook::recheck, CrossingLook::recheckClosed).has_value())
		{
			auto const state{crossing.look.Stored()};
			findings.emplace_back(crossing.point, crossing.look.CheckedAt(), state.closed, state.occupied, state.arrives, state.train);
		}
	}
	return findings;
}

bool vehicle_table::RestoreCrossingFinding(CrossingFinding const &finding)
{
	if (Global.collisions != GlobalSimulation::collision_model::physical || false == Global.collisionsRoad)
	{
		return true; // no driver looks at a crossing
	}
	// made at the first update otherwise, after the snapshot is put back
	makeRoadZones();
	auto found{false};
	for (auto const &crossing : roadZones->LevelCrossings())
	{
		// where two roads cross the rails at one point, both have the same trains
		if (glm::distance(crossing.point, finding.point) < 0.01)
		{
			crossing.look.Store(finding.checkedAt, crossing_yield::State{finding.closed, finding.occupied, finding.arrives, finding.train});
			found = true;
		}
	}
	return found;
}
