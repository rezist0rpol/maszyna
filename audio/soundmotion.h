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

namespace audio {

// the most a sound or the listener goes for the Doppler effect, metres a second: 250 km/h, well under the speed of sound
inline constexpr float velocity_limit { 250.f / 3.6f };
// the velocity, cut to velocity_limit if it is longer
glm::vec3 limit_velocity( glm::vec3 const &Velocity );
// a move in one go farther than this, metres, is no movement: a camera put elsewhere, a vehicle taken to another place
inline constexpr double jump_distance { 100.0 };
// nor is a shorter one that would have been this fast, metres a second (1000 km/h): the eye of the trackside view going
// to its next spot, a camera switched to the other end of a train
inline constexpr double jump_speed { 4.0 * 250.0 / 3.6 };

// The velocity of a sound, or of the listener, for the Doppler effect, told from the places it is at.
//
// The vehicles, and all that goes with one (its sounds, a camera riding on it), change their places when a frame of the
// simulation runs: with physics.fixedstep every 20 ms of the simulation, whatever the frames drawn. Told from the place of the
// drawn frame before and the time that drawn frame took, the velocity of a vehicle at a steady speed came out as none in the
// drawn frames without a frame of the simulation and as too much in the others. Heard from a camera standing still, the pitch
// of its sounds jumped with each of them: at 108 km/h and 60 frames a second a horn dropped by half a semitone ten times a
// second, at 144 frames a second by nearly a semitone fifty times a second.
//
// So the movement is told by the time of the simulation: a drawn frame without a frame of the simulation leaves what goes
// with the simulation where it was, at the velocity it had. What moves by the drawn frames (a camera flown by hand) is told
// by them, as before.
class motion_tracker {

public:
    // the velocity, metres a second, of something now at Place.
    // Simulated: the seconds of the simulation gone since the update before: 0 when no frame of it ran, negative when the
    //   movement doesn't go with the simulation and is told by the drawn frames alone
    // Drawn: the seconds of the real time gone since the update before
    glm::vec3 update( glm::dvec3 const &Place, double Simulated, double Drawn );
    // the velocity told last
    glm::vec3 velocity() const { return m_velocity; }
    // whether a place was given since the last reset
    bool placed() const { return m_placed; }
    // nothing is known of the place any more: the next update starts anew. until its movement is known it has the
    // Velocity given: that of the listener for a sound just started, so that it begins without a jump of its pitch
    void reset( glm::vec3 const &Velocity = glm::vec3 { 0.f } );

private:
    glm::dvec3 m_place { 0.0 };
    glm::vec3 m_velocity { 0.f };
    bool m_placed { false };
};

} // audio
