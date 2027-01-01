/** \file movie_loop_point.h
*/

#ifndef _movie_loop_point_h_
#define _movie_loop_point_h_

#include <iostream>
#include <QVector>

namespace iso
{

#pragma mark MovieLoopPoint Definition
    
class MovieLoopPoint
{
public:
    MovieLoopPoint();
    MovieLoopPoint( unsigned long pLoopStart, unsigned long pLoopEnd );
    MovieLoopPoint( const MovieLoopPoint& pLoopPoint );
    ~MovieLoopPoint();
    
    const MovieLoopPoint& operator=(const MovieLoopPoint& pLoopPoint );
    
    unsigned long loopStart() const;
    unsigned long loopEnd() const;
    
protected:
    unsigned long mLoopStart;
    unsigned long mLoopEnd;
};

#pragma mark MovieLoopPoints Definition
    
class MovieLoopPoints
{
public:
    MovieLoopPoints();
    MovieLoopPoints( const MovieLoopPoints& pMovieLoopPoints );
    ~MovieLoopPoints();
    
    const MovieLoopPoints& operator=( const MovieLoopPoints& pMovieLoopPoints );
    
    unsigned int size() const;
    MovieLoopPoint& loopPoint( unsigned int pLoopPoint );
    
    void addLoopPoint( unsigned long pLoopStart, unsigned long pLoopEnd );
    void selectLoopPoint( unsigned int pLoopPoint );
    
protected:
    QVector< MovieLoopPoint > mLoopPoints;
};

    
};

#endif
