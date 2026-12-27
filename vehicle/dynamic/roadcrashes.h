/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <random>
#include <unordered_map>
#include <vector>

#include <glm/glm.hpp>

#include "audio/sound.h"
#include "vehicle/roadcontact.h"

class TDynamicObject;

// what is heard of the hits of the road collisions (vehicle/roadcontact.h, roadcontact::CueOf()), how long the wrecks they
// left have lain still, for vehicle_table::clearRoadWrecks(), and which were taken off the road, for returnRoadWrecks().
//
// the sounds are those of the sound folder, optional: roadcrash_hit1, roadcrash_hit2... (a car a train runs into, or two wrecked:
// the bang, the metal, the glass), roadcrash_slam1... (the hits after it) and roadcrash_thud1... (something light struck), each
// kind numbered from 1 with no gap. one of a kind is drawn for a hit, not the one heard last. without the files no hit is heard,
// as before, and nothing is told of it.
//
// a sound comes from the vehicle which carries it, where the hit was on it. the one sitting in that vehicle hears it as loud in
// any cab as outside, as a blow on the body is heard; in another vehicle as any sound from outside.
//
// the wreck of a crash slides on its tyres, it doesn't tumble: so a crash at speed is followed by up to three slams within a
// second and a half, weaker each time, which no contact of the bodies stands behind. the contacts the wreck does have later (a
// train running into it again, a car on the road) are heard as they come
class RoadCrashes
{
public:
	// a hit to be heard
	struct Hit
	{
		roadcontact::Cue cue;
		TDynamicObject const *carrier{nullptr}; // the vehicle the sound comes from
		glm::vec3 offset{0.f}; // [m] where on it: to its left, up, to its front
		std::uint32_t car{0}; // the place of the road vehicle of the hit in the vehicle table
	};
	// looks for the sounds, at the first call only
	void LoadSounds();
	// the hit, heard unless one of the same road vehicle was less than roadcontact::cueGap before Now [s]
	void Hear(Hit const &hit, double now);
	// the slams due after a crash
	void Update(double now);
	// how long [s] the wreck at the place of the vehicle table has lain still, with Elapsed more of it Resting or from none again
	double Rested(std::uint32_t place, bool resting, double elapsed);
	// the wreck is gone
	void Forget(std::uint32_t place);
	// [s] since the wrecks were looked at last
	double sinceLooked{0.0};
	// a wreck taken off the road, and when [s]: it may come back (vehicle_table::returnRoadWrecks())
	struct Away
	{
		TDynamicObject *wreck{nullptr};
		double since{0.0};
	};
	std::vector<Away> away;

private:
	// the sound of the hit from its vehicle now
	void start(Hit const &hit);
	// the slams which follow a crash, put off
	void follow(Hit const &hit, double now);
	// a number from Low up to High, of draws which are no part of the simulation: the sounds change nothing in it
	double draw(double low, double high);

	// the sounds by kind: crash, slam, thud
	std::array<std::vector<audio::buffer_handle>, 3> banks;
	std::array<std::size_t, 3> heardLast{0, 0, 0};
	bool loaded{false};
	// the emitters: one for each sound going on, the oldest taken over when all are busy
	std::array<std::unique_ptr<sound_source>, 8> voices;
	std::size_t nextVoice{0};
	// when the last sound of each road vehicle began [s]
	std::unordered_map<std::uint32_t, double> heardAt;
	struct Pending
	{
		double due{0.0};
		Hit hit;
	};
	std::vector<Pending> pending;
	std::unordered_map<std::uint32_t, double> rested;
	std::minstd_rand draws{20261227};
};
