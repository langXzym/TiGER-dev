#pragma once
#ifndef _ALIAS_DEFINE_H_
#define _ALIAS_DEFINE_H_

#define discreteCurvesAutomatic PCurve_LGrid_Automatic
#define discreteCurveDimension  PCurve_LGrid_Dimension
#define discreteCurvesGeometric PCurve_LGrid_Geometric
#define discreteCurve           PCurve_LGrid_Normal
#define discreteCurvesShape     PCurve_LGrid_Shape
#define discreteCurvesTanh      PCurve_LGrid_Tanh

#define VGrid_createPrismaticMesh PGrid_ALM
#define CADSurf_QGrid_AFLR        PSurf_QGrid_AFLR
#define CADSurf_QGrid_Paving      PSurf_QGrid_Paving
#define discretizeSurfacesQuad    PSurf_QGrid_Paving
#define CADSurf_QGrid_Submap      PSurf_QGrid_Submap
#define CADSurf_TGrid_AFLR        PSurf_TGrid_AFLR
#define CADSurf_TGrid_AFT         PSurf_TGrid_AFT
#define CADSurfs_TGrid_AFT        PSurf_TGrid_AFT
#define CADSurf_exportToSTL       PSurf_TGrid_Quadtree

#define VGrid_createHybridMesh PTGrid_ALM
#define VGrid_optimize         PTGrid_Opt

#define CAD_Tessellation  tessellateGeometry
#define VCAD_Tessellation tessellateGeometry

#define TetGrid_Adaptation          TetGrid_Adaptation
#define TetGrid_Opt                 TetGrid_Opt
#define TMeshSurf_Opt               TGrid_Opt
#define constrainDelaunay           TetGrid_DT
#define TetGrid_Constrained         TetGrid_DT
#define TetGrid_Delaunay_QuadInputs TQGrid_TetGrid_DT

#define trimmedCurve        trimCurves
#define VSurf_QMesh_Paving  VSurf_QGrid_Paving
#define VSurf_QGrid_Submap  VSurf_QGrid_Submap
#define triangleLoop        TMeshSurf_TriangulateLoop
#define repairDiscreteModel TGrid_Repair
#define TMeshSurf_Repair    TGrid_Repair

#define generateHexMesh                   HexGrid_ALM
#define triangleRemesh                    TGrid_Opt
#define discretizeSurfaceTri              PSurf_TGrid_AFT
#define discretizeSurfaceTriAFLR          PSurf_TGrid_AFLR
#define discretizeSurfaceQuadAFLR         PSurf_QGrid_AFLR
#define discretizeSurfacesTri             VSurf_TGrid_AFT
#define discretizeVirtualSurfaceTri       VSurf_TGrid_Triangulate
#define discretizeSurfaceQuad             PSurf_QGrid_Paving
#define discretizeVirtualSurfaceQuad      VSurf_QGrid_Paving
#define discretizeSurfaceStrucQuad        PSurf_QGrid_Submap
#define discretizeVirtualSurfaceStrucQuad VSurf_QGrid_Submap

#define generateCartesianMesh   HexGrid_Cartesian
#define distributeParalleRefine HexGrid_ParallelRefine
#define generatePolygonalMesh   PolyGrid_Dual
#define generateSweepHexMesh    HexGrid_Sweep
#define generateMappingHexMesh  HexGrid_Map
#define extrude2d               HexGrid_Extrude2D
#define extrude3d               HexGrid_Extrude3D

#define generateStl_Binary PSurf_Tessellate_DT

#define boxConformingDelaunay TetGrid_BoxConforming
#define conformingDelaunay    TetGrid_Conforming
#define tetOptimization       TetGrid_Opt

#define Tool_writeMeshToCGNS writeCGNS

#define creatLine                 createGeometryCurve
#define creatPlane                createGeometrySurface
#define discreteSingleSurface_STL PSurf_TGrid_STL

#define Read_Model readGeometry

#define mapReal2Normal_Curve mapReal2Normal
#define mapNormal2Real_Curve mapNormal2Real

#define dealOverlapCurve mergeOverlapCurves

#define createBoundingBox                  createBox
#define discreteSurface_Binary_preprocess PSurf_Preprocess_Binary
#define discreteSurface_Binary_sample     PSurf_Sample_Binary

#define ConvertIGESToSTEP    exportSTEP
#define ConvertToSTEP        exportSTEP

#define addSurfaceMeshId     markSurfaceMesh
#define addSurfaceIdPriority markSurfaceMesh
#define addSurfaceIdFast     markSurfaceMesh
#define boundingBox          getAABB
#define resetOrientation     resetOrientations



#define TMeshSurf_processTriangleLoop TMeshSurf_TriangulateLoop
#define discretizeSurfaceTri_STL  PSurf_TGrid_Quadtree

#define Grid1D_Legacy PCurve_LGrid_Legacy
#define Grid1D_Dimension PCurve_LGrid_Dimension
#define Grid1D_Tanh PCurve_LGrid_Tanh
#define Grid1D_Geometric PCurve_LGrid_Geometric
#define Grid1D_Shape PCurve_LGrid_Shape
#define Grid1D_Automate PCurve_LGrid_Automatic

#define CADSurf_TGrid_AFT PSurf_TGrid_AFT
#define CADSurf_TGrid_AFLR PSurf_TGrid_AFLR
#define CADSurf_QGrid_AFLR PSurf_QGrid_AFLR
#define VCADSurf_TGrid_AFT VSurf_TGrid_AFT
#define VSurf_TMesh_meshTriangulately VSurf_TGrid_Triangulate
#define CADSurf_QGrid_Paving PSurf_QGrid_Paving
#define VSurf_QMesh_Paving VSurf_QGrid_Paving
#define CADSurf_QGrid_Submap PSurf_QGrid_Submap
#define VSurf_QGrid_Submap VSurf_QGrid_Submap
#define generateStl_Binary tessellateGeometry

#endif //!_ALIAS_DEFINE_H_
