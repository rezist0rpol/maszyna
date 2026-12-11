/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "audio/soundmotion.h"

namespace audio {

glm::vec3 limit_velocity( glm::vec3 const &Velocity ) {

    auto const ratio { glm::length( Velocity ) / velocity_limit };

    return ratio > 1.f ? Velocity / ratio : Velocity;
}

glm::vec3 motion_tracker::update( glm::dvec3 const &Place, double const Simulated, double const Drawn ) {

    if( false == m_placed ) {
        // the first place: the movement is known from the next one on
        m_place = Place;
        m_placed = true;
        return m_velocity;
    }

    auto const move { Place - m_place };
    auto const distance2 { glm::dot( move, move ) };

    if( distance2 > jump_distance * jump_distance ) {
        // put elsewhere
        m_place = Place;
        m_velocity = glm::vec3 { 0.f };
        return m_velocity;
    }

    // the time the move took: that of the simulation for what goes with it. without a frame of the simulation such a
    // thing hasn't moved and keeps its velocity; if it has moved all the same, it went by the drawn frame
    auto const seconds { (
        Simulated > 0.0 ? Simulated :
        Simulated < 0.0 || distance2 > 0.0 ? Drawn :
        0.0 ) };

    if( seconds > 0.0 ) {
        // faster than anything goes it was put elsewhere too
        m_velocity = (
            distance2 > jump_speed * jump_speed * seconds * seconds ?
                glm::vec3 { 0.f } :
                limit_velocity( glm::vec3 { move / seconds } ) );
        m_place = Place;
    }

    return m_velocity;
}

void motion_tracker::reset( glm::vec3 const &Velocity ) {

    m_placed = false;
    m_place = glm::dvec3 { 0.0 };
    m_velocity = Velocity;
}

} // audio
