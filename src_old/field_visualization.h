/** \file field_visualization.h
 */

#ifndef _field_visualization_h_
#define _field_visualization_h_

#include <iso_data/iso_data_singleton.h>
#include <iso_visual2/iso_vis_includes.h>

#include <QVector>

namespace iso
{
	
    template< unsigned int FieldDim, unsigned int VectorDim > class VectorField;
    class FieldVisualization;
	
#pragma mark VisualFieldVector Definition
    
    class VisualFieldVector
    {
    public:
        friend class FieldVisualization;
        
        VisualFieldVector( const base::String& pMeshFile );
        ~VisualFieldVector();
        
        void initialize();
        void update( const vis2::Vector3f& pPosition, const vis2::Vector3f& pDirection );
        void render();
        
    protected:
        base::String mMeshFile;
        vis2::SceneObject* mFieldVectorObject;
        vis2::Vector3f mPosition;
        vis2::Vector3f mDirection;
    };

#pragma mark FieldVisualization Definition
	
    class FieldVisualization : public data::Singleton< FieldVisualization >
    {
    public:
        friend class VisualFieldVector;
        
        FieldVisualization();
        ~FieldVisualization();
        
        void initialize( const base::String& pMeshFile );
        void update();
        void render();
        
    protected:
         VisualFieldVector* mVisualFieldVector;
    };
	
};

#endif