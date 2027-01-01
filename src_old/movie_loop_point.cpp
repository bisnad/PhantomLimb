/** \file movie_loop_points.cpp
*/

#include "movie_loop_point.h"

using namespace iso;

#pragma mark MovieLoopPoint implementation

MovieLoopPoint::MovieLoopPoint()
: mLoopStart( 0 )
, mLoopEnd( 0 )
{}

MovieLoopPoint::MovieLoopPoint( unsigned long pLoopStart, unsigned long pLoopEnd )
: mLoopStart( pLoopStart )
, mLoopEnd( pLoopEnd )
{}

MovieLoopPoint::MovieLoopPoint( const MovieLoopPoint& pLoopPoint )
: mLoopStart( pLoopPoint.mLoopStart )
, mLoopEnd( pLoopPoint.mLoopEnd )
{}

MovieLoopPoint::~MovieLoopPoint()
{}

const MovieLoopPoint&
MovieLoopPoint::operator=(const MovieLoopPoint& pLoopPoint )
{
	mLoopStart = pLoopPoint.mLoopStart;
	mLoopEnd = pLoopPoint.mLoopEnd;
	
	return *this;
}

unsigned long
MovieLoopPoint::loopStart() const
{
	return mLoopStart;
}

unsigned long
MovieLoopPoint::loopEnd() const
{
	return mLoopEnd;
}

#pragma mark MovieLoopPoints Implementation

MovieLoopPoints::MovieLoopPoints()
{}

MovieLoopPoints::MovieLoopPoints( const MovieLoopPoints& pMovieLoopPoints )
{
    int loopPointCount = pMovieLoopPoints.mLoopPoints.size();
    for(int i=0; i<loopPointCount; ++i) mLoopPoints.append( pMovieLoopPoints.mLoopPoints[i] );
}

MovieLoopPoints::~MovieLoopPoints()
{}

const MovieLoopPoints&
MovieLoopPoints::operator=( const MovieLoopPoints& pMovieLoopPoints )
{
    mLoopPoints.clear();
    
    int loopPointCount = pMovieLoopPoints.mLoopPoints.size();
    for(int i=0; i<loopPointCount; ++i) mLoopPoints.append( pMovieLoopPoints.mLoopPoints[i] );
    
    return *this;
}

unsigned int
MovieLoopPoints::size() const
{
	return mLoopPoints.size();
}

MovieLoopPoint&
MovieLoopPoints::loopPoint( unsigned int pLoopPoint )
{
	if( pLoopPoint >= mLoopPoints.size() ) return mLoopPoints[ mLoopPoints.size() - 1 ];
	return mLoopPoints[ pLoopPoint ];
}

void
MovieLoopPoints::addLoopPoint( unsigned long pLoopStart, unsigned long pLoopEnd )
{
	mLoopPoints.append( MovieLoopPoint( pLoopStart, pLoopEnd ) );
}
