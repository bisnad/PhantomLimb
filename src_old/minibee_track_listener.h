/** \file minibee_track_listener.h
//  
//  Plant
//
//  Created by Daniel Bisig on 6/1/14.
//
*/

#ifndef _minibee_track_listener_h_
#define _minibee_track_listener_h_

#include <iostream>
#include <iso_com/iso_com_includes.h>
#include <iso_visual2/iso_vis_math_vector.h>
#include <iso_visual2/iso_vis_array.h>
#include <QVector>

namespace iso
{
    
#pragma mark MiniBeeTrackData Definition
    
    class MiniBeeTrackData
    {
    public:
        MiniBeeTrackData();
        MiniBeeTrackData( const MiniBeeTrackData& pMiniBeeTrackData );
        ~MiniBeeTrackData();
        
        const MiniBeeTrackData& operator= ( const MiniBeeTrackData& pMiniBeeTrackData );
        
        int mId;
        vis2::Vector3f mAcceleration;
        vis2::Vector3f mOrientation;
    };
    
#pragma mark MiniBeeTrackProperties Definition
    
class MiniBeeTrackerProperties
{
public:
    MiniBeeTrackerProperties();
    MiniBeeTrackerProperties( const MiniBeeTrackerProperties& pProperties );
    ~MiniBeeTrackerProperties();
    
    const MiniBeeTrackerProperties& operator=( const MiniBeeTrackerProperties& pProperties );
    
    int mId;
    vis2::Arrayf mValueScale;
    vis2::Arrayf mValueOffset;
    vis2::Arrayf mValueInverted;
};
    
#pragma mark MiniBeeTrackListener Definition
    
    class MiniBeeTrackListener : public com::MessageListener
    {
    public:
        MiniBeeTrackListener();
        ~MiniBeeTrackListener();

        void notify(const com::Message& pMessage);
        
    protected:
        void updateTrackNeuron();
        
        MiniBeeTrackData mMiniBeeTrackData;

    };
    
};

#endif 
