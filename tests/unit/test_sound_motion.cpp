#include "stdafx.h"
#include "doctest.h"

#include "audio/soundmotion.h"

#include <algorithm>
#include <cmath>
#include <vector>

// the velocities of the sounds and of the listener, for the Doppler effect: told by the time of the simulation, as the
// vehicles move with its frames and not with the drawn ones (audio::motion_tracker)

namespace {

double const sim_frame { 0.02 }; // a frame of the simulation with physics.fixedstep

// a vehicle at a steady Speed along x, as the drawn frames of Drawn seconds see it: it moves with the frames of the
// simulation only. returns the velocities told along x, one for each drawn frame after the first two frames of the simulation
std::vector<float> steady_run( audio::motion_tracker &Tracker, double const Speed, double const Drawn, int const Frames, bool const Bysimulation ) {
	std::vector<float> velocities;
	auto accumulator { 0.0 };
	auto place { 0.0 };
	auto simulated { 0 };
	for( int frame = 0; frame < Frames; ++frame ) {
		accumulator += Drawn;
		auto ran { 0 };
		while( accumulator >= sim_frame ) {
			accumulator -= sim_frame;
			place += Speed * sim_frame;
			++ran;
		}
		simulated += ran;
		auto const velocity { Tracker.update( glm::dvec3 { place, 0.0, 0.0 }, Bysimulation ? ran * sim_frame : -1.0, Drawn ) };
		if( simulated >= 2 ) {
			velocities.emplace_back( velocity.x );
		}
	}
	return velocities;
}

// the pitch OpenAL gives a sound coming straight at a listener standing still, as a factor
double doppler( double const Sourcevelocity, double const Factor = 0.25, double const Soundspeed = 343.3 ) {
	return Soundspeed / ( Soundspeed - Factor * Sourcevelocity );
}

} // namespace

TEST_CASE("sound motion: a vehicle at a steady speed has one velocity, whatever the drawn frames") {
	auto const speed { 30.0 }; // 108 km/h
	for( auto const drawn : { 1.0 / 60.0, 1.0 / 144.0, 1.0 / 30.0, 1.0 / 50.0, 0.0137 } ) {
		audio::motion_tracker tracker;
		auto const velocities { steady_run( tracker, speed, drawn, 600, true ) };
		REQUIRE( velocities.size() > 100 );
		auto const [lowest, highest] { std::minmax_element( velocities.begin(), velocities.end() ) };
		CHECK( *lowest == doctest::Approx( speed ).epsilon( 1e-4 ) );
		CHECK( *highest == doctest::Approx( speed ).epsilon( 1e-4 ) );
	}
}

TEST_CASE("sound motion: told by the drawn frames, the same vehicle stands and leaps") {
	// what the Doppler effect was given before: no velocity in the drawn frames without a frame of the simulation, too
	// much in the others, and the pitch of a horn heard from the trackside jumped between the two
	auto const speed { 30.0 };
	audio::motion_tracker tracker;
	auto const velocities { steady_run( tracker, speed, 1.0 / 60.0, 600, false ) };
	auto const [lowest, highest] { std::minmax_element( velocities.begin(), velocities.end() ) };
	CHECK( *lowest == doctest::Approx( 0.0 ) );
	CHECK( *highest == doctest::Approx( speed * sim_frame * 60.0 ).epsilon( 1e-4 ) ); // 36 m/s
	// nearly half a semitone between the two, ten times a second
	auto const cents { 1200.0 * std::log2( doppler( *highest ) / doppler( *lowest ) ) };
	CHECK( cents > 40.0 );
}

TEST_CASE("sound motion: the listener riding a vehicle and the sounds of the vehicle go alike") {
	// in a cab, or with a camera riding outside: no Doppler effect between the two at any frame rate
	auto const speed { 33.0 };
	audio::motion_tracker horn;
	audio::motion_tracker listener;
	auto accumulator { 0.0 };
	auto place { 0.0 };
	for( int frame = 0; frame < 500; ++frame ) {
		auto const drawn { frame % 7 == 3 ? 0.031 : 0.0069 }; // with a hitch now and then
		accumulator += drawn;
		auto ran { 0 };
		while( accumulator >= sim_frame ) {
			accumulator -= sim_frame;
			place += speed * sim_frame;
			++ran;
		}
		// the horn 10 m ahead of the middle of the vehicle, the listener carried by the vehicle itself
		auto const hornvelocity { horn.update( glm::dvec3 { place + 10.0, 3.0, 1.0 }, ran * sim_frame, drawn ) };
		auto const listenervelocity { listener.update( glm::dvec3 { place, 0.0, 0.0 }, ran * sim_frame, drawn ) };
		CHECK( glm::length( hornvelocity - listenervelocity ) == doctest::Approx( 0.0 ) );
	}
	CHECK( horn.velocity().x == doctest::Approx( speed ).epsilon( 1e-4 ) );
}

TEST_CASE("sound motion: several frames of the simulation in a drawn frame") {
	// a long drawn frame, or the time of the simulation sped up
	audio::motion_tracker tracker;
	tracker.update( glm::dvec3 { 0.0 }, 0.0, 0.1 );
	auto const velocity { tracker.update( glm::dvec3 { 0.0, 0.0, 25.0 * 5 * sim_frame }, 5 * sim_frame, 0.1 ) };
	CHECK( velocity.z == doctest::Approx( 25.0 ) );
}

TEST_CASE("sound motion: what stands still has no velocity") {
	audio::motion_tracker tracker;
	for( int frame = 0; frame < 10; ++frame ) {
		auto const velocity { tracker.update( glm::dvec3 { 100.0, 5.0, -40.0 }, frame % 2 ? sim_frame : 0.0, 0.01 ) };
		CHECK( glm::length( velocity ) == doctest::Approx( 0.0 ) );
	}
}

TEST_CASE("sound motion: a camera flown by hand goes by the drawn frames") {
	// its movement doesn't wait for the frames of the simulation
	audio::motion_tracker tracker;
	auto place { 0.0 };
	glm::vec3 velocity { 0.f };
	for( int frame = 0; frame < 20; ++frame ) {
		place += 12.0 * 0.01;
		velocity = tracker.update( glm::dvec3 { 0.0, place, 0.0 }, -1.0, 0.01 );
	}
	CHECK( velocity.y == doctest::Approx( 12.0 ).epsilon( 1e-4 ) );
	// and something that moved though no frame of the simulation ran went by the drawn frame as well
	audio::motion_tracker other;
	other.update( glm::dvec3 { 0.0 }, 0.0, 0.01 );
	CHECK( other.update( glm::dvec3 { 0.05, 0.0, 0.0 }, 0.0, 0.01 ).x == doctest::Approx( 5.0 ) );
}

TEST_CASE("sound motion: put elsewhere is no movement") {
	audio::motion_tracker tracker;
	tracker.update( glm::dvec3 { 0.0 }, sim_frame, 0.016 );
	tracker.update( glm::dvec3 { 0.5, 0.0, 0.0 }, sim_frame, 0.016 );
	CHECK( tracker.velocity().x == doctest::Approx( 25.0 ) );
	// a vehicle taken to another place, a camera put by another train
	CHECK( glm::length( tracker.update( glm::dvec3 { 500.0, 0.0, 0.0 }, sim_frame, 0.016 ) ) == doctest::Approx( 0.0 ) );
	// and it goes on from there
	CHECK( tracker.update( glm::dvec3 { 500.5, 0.0, 0.0 }, sim_frame, 0.016 ).x == doctest::Approx( 25.0 ) );
	// a shorter way in no time at all isn't one either: the eye of the trackside view going to its next spot
	audio::motion_tracker eye;
	eye.update( glm::dvec3 { 0.0 }, -1.0, 0.016 );
	CHECK( glm::length( eye.update( glm::dvec3 { 0.0, 0.0, 40.0 }, -1.0, 0.016 ) ) == doctest::Approx( 0.0 ) );
	CHECK( glm::length( eye.update( glm::dvec3 { 0.0, 0.0, 40.0 }, -1.0, 0.016 ) ) == doctest::Approx( 0.0 ) );
}

TEST_CASE("sound motion: a sound just started goes as it is told to until its movement is known") {
	// the velocity of the listener: a horn of the own train starts without a jump of its pitch
	audio::motion_tracker tracker;
	CHECK( false == tracker.placed() );
	tracker.reset( glm::vec3 { 0.f, 0.f, 30.f } );
	CHECK( tracker.update( glm::dvec3 { 1.0, 2.0, 3.0 }, 0.0, 0.007 ).z == doctest::Approx( 30.0 ) );
	CHECK( tracker.placed() );
	// no frame of the simulation yet: still so
	CHECK( tracker.update( glm::dvec3 { 1.0, 2.0, 3.0 }, 0.0, 0.007 ).z == doctest::Approx( 30.0 ) );
	// its own movement from the first frame of the simulation on
	CHECK( tracker.update( glm::dvec3 { 1.0, 2.0, 3.4 }, sim_frame, 0.007 ).z == doctest::Approx( 20.0 ) );
	tracker.reset();
	CHECK( false == tracker.placed() );
	CHECK( glm::length( tracker.velocity() ) == doctest::Approx( 0.0 ) );
}

TEST_CASE("sound motion: the velocities are cut to the limit") {
	CHECK( glm::length( audio::limit_velocity( glm::vec3 { 300.f, 0.f, 0.f } ) ) == doctest::Approx( audio::velocity_limit ) );
	CHECK( audio::limit_velocity( glm::vec3 { 0.f, -20.f, 0.f } ).y == doctest::Approx( -20.f ) );
	audio::motion_tracker tracker;
	tracker.update( glm::dvec3 { 0.0 }, sim_frame, 0.016 );
	// 100 m/s, above the limit and yet a movement
	CHECK( glm::length( tracker.update( glm::dvec3 { 0.0, 0.0, 2.0 }, sim_frame, 0.016 ) ) == doctest::Approx( audio::velocity_limit ) );
}
