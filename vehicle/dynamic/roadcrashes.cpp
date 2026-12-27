/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/dynamic/roadcrashes.h"

#include "audio/audiorenderer.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "vehicle/DynObj.h"

#include <algorithm>
#include <format>
#include <string>
#include <string_view>

namespace
{

// [m] the hearing range of a hit: a quarter of its volume at 60 m, gone past 310 m (audio::openal_source::sync_with())
constexpr float hearingRange{250.f};
// the kinds of the sounds, as the files are named: roadcrash_<kind><number>
constexpr std::array<std::string_view, 3> kinds{"hit", "slam", "thud"};
// no more files of a kind than this are looked for
constexpr int mostOfKind{9};
// [km/h] a crash closing in slower than this is followed by no slams, one at 60 km/h and more by three
constexpr double tumbleFrom{20.0};
constexpr double tumbleFull{60.0};

std::size_t bankOf(roadcontact::Sound const sound)
{
	using enum roadcontact::Sound;
	switch (sound)
	{
	case slam:
		return 1;
	case thud:
		return 2;
	default:
		return 0;
	}
}

// [km/h] the closing speed roadcontact::CueOf() made the volume of a crash of
double crashSpeedOf(double const gain)
{
	return 3.6 * (roadcontact::wreckSpeed + (std::clamp(gain, 0.5, 1.0) - 0.5) / 0.5 * (60.0 / 3.6 - roadcontact::wreckSpeed));
}

} // namespace

void RoadCrashes::LoadSounds()
{
	if (loaded)
	{
		return;
	}
	loaded = true;
	std::size_t found{0};
	for (std::size_t kind{0}; kind < kinds.size(); ++kind)
	{
		for (auto number{1}; number <= mostOfKind; ++number)
		{
			auto const name{std::format("roadcrash_{}{}", kinds[kind], number)};
			// asked for only where it is: a file which isn't there would go to the log as a bad one
			if (FileExists({std::string{paths::sounds} + name}, {".ogg", ".flac", ".wav", ".opus", ".mp3"}).first.empty())
			{
				break;
			}
			if (auto const buffer{audio::renderer.fetch_buffer(name)}; buffer != null_handle)
			{
				banks[kind].push_back(buffer);
				++found;
			}
		}
	}
	if (found > 0)
	{
		WriteLog(std::format("road collisions: {} sounds of the hits ({} hit, {} slam, {} thud)", found, banks[0].size(), banks[1].size(), banks[2].size()), logtype::sound);
	}
}

void RoadCrashes::Hear(Hit const &hit, double const now)
{
	if (hit.cue.sound == roadcontact::Sound::none || hit.carrier == nullptr)
	{
		return;
	}
	if (auto const last{heardAt.find(hit.car)}; last != heardAt.end() && std::abs(now - last->second) < roadcontact::cueGap)
	{
		return;
	}
	heardAt[hit.car] = now;
	start(hit);
	if (hit.cue.sound == roadcontact::Sound::crash)
	{
		follow(hit, now);
	}
}

void RoadCrashes::Update(double const now)
{
	if (pending.empty())
	{
		return;
	}
	// those due, in the order they were put off; a run set back in time (a snapshot loaded) drops them
	std::vector<Pending> waiting;
	for (auto const &entry : pending)
	{
		if (entry.due > now + 10.0)
		{
			continue;
		}
		if (entry.due > now)
		{
			waiting.push_back(entry);
			continue;
		}
		heardAt[entry.hit.car] = now;
		start(entry.hit);
	}
	pending = std::move(waiting);
}

double RoadCrashes::Rested(std::uint32_t const place, bool const resting, double const elapsed)
{
	if (false == resting)
	{
		rested.erase(place);
		return 0.0;
	}
	auto &time{rested[place]};
	time += elapsed;
	return time;
}

void RoadCrashes::Forget(std::uint32_t const place)
{
	rested.erase(place);
	heardAt.erase(place);
}

void RoadCrashes::start(Hit const &hit)
{
	auto const kind{bankOf(hit.cue.sound)};
	auto const &bank{banks[kind]};
	WriteLog(std::format("road collision: a {} heard from {}, volume {:.2f}{}", kinds[kind], hit.carrier->name(), hit.cue.gain, bank.empty() ? " (no sound of it in the sound folder)" : ""),
	         logtype::sound);
	if (bank.empty())
	{
		return;
	}
	// one of the kind, not the one heard last
	auto pick{std::min(static_cast<std::size_t>(draw(0.0, static_cast<double>(bank.size()))), bank.size() - 1)};
	if (bank.size() > 1 && pick == heardLast[kind])
	{
		pick = (pick + 1) % bank.size();
	}
	heardLast[kind] = pick;
	// a free emitter, else the next in turn, whose sound is cut
	auto const idle{std::ranges::find_if(voices, [](auto const &emitter) { return emitter == nullptr || false == emitter->is_playing(); })};
	auto &voice{idle != voices.end() ? *idle : voices[nextVoice]};
	nextVoice = (nextVoice + 1) % voices.size();
	// made anew: the soundproofing an emitter worked out for a listener stays with it, whoever carries it after
	voice = std::make_unique<sound_source>(sound_placement::custom, hearingRange);
	voice->main_buffer(bank[pick]);
	voice->soundproofing() = std::array<float, 6>{1.f, 1.f, 1.f, 1.f, 1.f, 1.f};
	voice->owner(hit.carrier);
	voice->offset(hit.offset);
	voice->gain(static_cast<float>(hit.cue.gain));
	voice->pitch(static_cast<float>(hit.cue.pitch * draw(0.96, 1.04)));
	voice->play();
}

void RoadCrashes::follow(Hit const &hit, double const now)
{
	auto const speed{crashSpeedOf(hit.cue.gain)};
	if (speed < tumbleFrom)
	{
		return;
	}
	// one to three with the speed, one fewer now and then
	auto count{1 + static_cast<int>(2.0 * std::clamp((speed - tumbleFrom) / (tumbleFull - tumbleFrom), 0.0, 1.0) + 0.5)};
	if (count > 1 && draw(0.0, 1.0) < 0.3)
	{
		--count;
	}
	auto due{now};
	auto gain{hit.cue.gain};
	for (auto index{0}; index < count; ++index)
	{
		due += draw(index == 0 ? 0.28 : 0.22, index == 0 ? 0.5 : 0.55);
		gain *= draw(0.6, 0.8);
		Pending entry;
		entry.due = due;
		entry.hit = hit;
		entry.hit.cue.sound = roadcontact::Sound::slam;
		entry.hit.cue.gain = std::max(gain, 0.25);
		pending.push_back(entry);
	}
}

double RoadCrashes::draw(double const low, double const high)
{
	return std::uniform_real_distribution<double>{low, high}(draws);
}
