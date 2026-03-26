#pragma once
#ifndef _TIGER_EXCEPTION_H_
#define _TIGER_EXCEPTION_H_

#include <exception>
#include <string>

namespace TiGER {
namespace exception {

enum ExceptionType {
    // File-related exceptions
    FileNotFound = 0,
    FileFormatError,
    FileReadError,
    FileWriteError,
    FileError,

    // Argument and state-related exceptions
    InvalidArgument,
    InvalidOperation,
    InvalidState,
    OutOfRange,
    NotImplemented,
    UnknownError,
    MaxExceptionType,

    // Mesh-related exceptions
    NonConvexMesh,
    NonPlanarMesh,
    NonManifoldEdge,
    NonManifoldVertex,
    NonManifoldFace,
    NonManifoldLoop,
    NonManifoldEdgeLoop,
    NonManifoldVertexLoop,
    NonManifoldFaceLoop,
    NonManifoldEdgeLoopVertex,
    NonManifoldEdgeLoopFace,
    NonManifoldVertexLoopEdge,
    OutOfMemory,
    OutOfDiskSpace,
    OutOfTime,
    SelfIntersectingMesh,

    // New exceptions from previous macros (simplified without module names)
    MeshOpenEdge,
    MeshNonTwoManifold,
    MeshSelfIntersecting,
    InsufficientMemory,
    InvalidParameters,

    // DelaunayTriangulation-related exceptions
    CollinearBoundaryEdge,
    InternalError,
    MeshSelfIntersection,

    // TMeshSurf-related exceptions
    PoorQualityMesh,
    InvalidSizeField,
    GeometryOpenLoops,

    // CADSurf-related exceptions
    SizeFieldZeroValues,

    // LiWGeom-related exceptions
    EmptyFile
};

class CustomException : public std::exception {
    std::string message;
    ExceptionType et;

public:
    CustomException(ExceptionType type, const std::string &msg)
        : et(type)
        , message(msg)
    {}

    ExceptionType getExceptionType() const noexcept { return et; }

    virtual const char *what() const noexcept override { return message.c_str(); }
};

// Macro to simplify the definition of specific exceptions with automatic `ExceptionType` and
// detailed message
#define DEFINE_SPECIFIC_EXCEPTION(NAME, TYPE, MESSAGE_PREFIX, MESSAGE_HINT, MESSAGE_EXTRA) \
    class NAME : public CustomException {                                                  \
    public:                                                                                \
        NAME(const std::string &message = "")                                              \
            : CustomException(TYPE,                                                        \
                              MESSAGE_PREFIX " (" MESSAGE_HINT ") " MESSAGE_EXTRA +        \
                                  (message.empty() ? "" : ": " + message))                 \
        {}                                                                                 \
    };

// File-related exceptions
DEFINE_SPECIFIC_EXCEPTION(FileNotFoundException,
                          FileNotFound,
                          "File not found",
                          "The specified file could not be located",
                          "")
DEFINE_SPECIFIC_EXCEPTION(FileFormatErrorException,
                          FileFormatError,
                          "File format error",
                          "The file format is not recognized or is corrupted",
                          "")
DEFINE_SPECIFIC_EXCEPTION(FileReadErrorException,
                          FileReadError,
                          "File read error",
                          "An error occurred while reading the file",
                          "")
DEFINE_SPECIFIC_EXCEPTION(FileWriteErrorException,
                          FileWriteError,
                          "File write error",
                          "An error occurred while writing to the file",
                          "")
DEFINE_SPECIFIC_EXCEPTION(FileErrorException,
                          FileError,
                          "File error",
                          "A generic file-related error occurred",
                          "")

// Argument and state-related exceptions
DEFINE_SPECIFIC_EXCEPTION(InvalidArgumentException,
                          InvalidArgument,
                          "Invalid argument",
                          "An argument passed to the function is invalid",
                          "")
DEFINE_SPECIFIC_EXCEPTION(InvalidOperationException,
                          InvalidOperation,
                          "Invalid operation",
                          "The operation is not permitted in the current context",
                          "")
DEFINE_SPECIFIC_EXCEPTION(InvalidStateException,
                          InvalidState,
                          "Invalid state",
                          "The object is in an invalid state",
                          "")
DEFINE_SPECIFIC_EXCEPTION(OutOfRangeException,
                          OutOfRange,
                          "Out of range",
                          "An index or value is out of range",
                          "")
DEFINE_SPECIFIC_EXCEPTION(NotImplementedException,
                          NotImplemented,
                          "Not implemented",
                          "The requested feature is not implemented",
                          "")
DEFINE_SPECIFIC_EXCEPTION(UnknownErrorException,
                          UnknownError,
                          "Unknown error",
                          "An unknown error occurred",
                          "")

// Mesh-related exceptions
DEFINE_SPECIFIC_EXCEPTION(NonConvexMeshException,
                          NonConvexMesh,
                          "Non-convex mesh",
                          "The mesh is non-convex and cannot be processed",
                          "")
DEFINE_SPECIFIC_EXCEPTION(NonPlanarMeshException,
                          NonPlanarMesh,
                          "Non-planar mesh",
                          "The mesh contains non-planar elements",
                          "")
DEFINE_SPECIFIC_EXCEPTION(NonManifoldEdgeException,
                          NonManifoldEdge,
                          "Non-manifold edge",
                          "The mesh has edges shared by more than two faces",
                          "")
DEFINE_SPECIFIC_EXCEPTION(NonManifoldVertexException,
                          NonManifoldVertex,
                          "Non-manifold vertex",
                          "The mesh has vertices shared by non-manifold edges",
                          "")
DEFINE_SPECIFIC_EXCEPTION(NonManifoldFaceException,
                          NonManifoldFace,
                          "Non-manifold face",
                          "The mesh has faces shared by non-manifold edges",
                          "")
DEFINE_SPECIFIC_EXCEPTION(NonManifoldLoopException,
                          NonManifoldLoop,
                          "Non-manifold loop",
                          "The mesh contains a non-manifold loop",
                          "")
DEFINE_SPECIFIC_EXCEPTION(NonManifoldEdgeLoopException,
                          NonManifoldEdgeLoop,
                          "Non-manifold edge loop",
                          "The mesh contains an edge loop that is non-manifold",
                          "")
DEFINE_SPECIFIC_EXCEPTION(NonManifoldVertexLoopException,
                          NonManifoldVertexLoop,
                          "Non-manifold vertex loop",
                          "The mesh contains a vertex loop that is non-manifold",
                          "")
DEFINE_SPECIFIC_EXCEPTION(NonManifoldFaceLoopException,
                          NonManifoldFaceLoop,
                          "Non-manifold face loop",
                          "The mesh contains a face loop that is non-manifold",
                          "")
DEFINE_SPECIFIC_EXCEPTION(NonManifoldEdgeLoopVertexException,
                          NonManifoldEdgeLoopVertex,
                          "Non-manifold edge loop vertex",
                          "The mesh has a non-manifold edge loop at a vertex",
                          "")
DEFINE_SPECIFIC_EXCEPTION(NonManifoldEdgeLoopFaceException,
                          NonManifoldEdgeLoopFace,
                          "Non-manifold edge loop face",
                          "The mesh has a non-manifold edge loop at a face",
                          "")
DEFINE_SPECIFIC_EXCEPTION(NonManifoldVertexLoopEdgeException,
                          NonManifoldVertexLoopEdge,
                          "Non-manifold vertex loop edge",
                          "The mesh has a non-manifold vertex loop at an edge",
                          "")
DEFINE_SPECIFIC_EXCEPTION(OutOfMemoryException,
                          OutOfMemory,
                          "Out of memory",
                          "Insufficient memory for operation",
                          "")
DEFINE_SPECIFIC_EXCEPTION(OutOfDiskSpaceException,
                          OutOfDiskSpace,
                          "Out of disk space",
                          "Insufficient disk space for operation",
                          "")
DEFINE_SPECIFIC_EXCEPTION(OutOfTimeException, OutOfTime, "Out of time", "Operation timed out", "")
DEFINE_SPECIFIC_EXCEPTION(SelfIntersectingMeshException,
                          SelfIntersectingMesh,
                          "Self-intersecting mesh",
                          "The mesh has self-intersections",
                          "")

// New exceptions
DEFINE_SPECIFIC_EXCEPTION(MeshOpenEdgeException,
                          MeshOpenEdge,
                          "Mesh open edge",
                          "The input mesh has open edges",
                          "IDs of the first open edge points")
DEFINE_SPECIFIC_EXCEPTION(MeshNonTwoManifoldException,
                          MeshNonTwoManifold,
                          "Mesh non-two-manifold",
                          "The input mesh has non-manifold edges",
                          "IDs of the first non-manifold edge points")
DEFINE_SPECIFIC_EXCEPTION(MeshSelfIntersectingException,
                          MeshSelfIntersecting,
                          "Mesh self-intersecting",
                          "The input mesh has self-intersections",
                          "ID of the first intersecting triangle")
DEFINE_SPECIFIC_EXCEPTION(InsufficientMemoryException,
                          InsufficientMemory,
                          "Insufficient memory",
                          "Not enough memory to complete mesh generation",
                          "")
DEFINE_SPECIFIC_EXCEPTION(InvalidParametersException,
                          InvalidParameters,
                          "Invalid parameters",
                          "Parameters provided are invalid",
                          "")

// DelaunayTriangulation exceptions
DEFINE_SPECIFIC_EXCEPTION(CollinearBoundaryEdgeException,
                          CollinearBoundaryEdge,
                          "Collinear boundary edge",
                          "Input mesh has points collinear with boundary edges",
                          "")
DEFINE_SPECIFIC_EXCEPTION(InternalErrorException,
                          InternalError,
                          "Internal error",
                          "A topological transformation error occurred",
                          "")
DEFINE_SPECIFIC_EXCEPTION(MeshSelfIntersectionException,
                          MeshSelfIntersection,
                          "Mesh self-intersection",
                          "Input mesh has self-intersections",
                          "ID of the first intersecting triangle")

// TMeshSurf exceptions
DEFINE_SPECIFIC_EXCEPTION(PoorQualityMeshException,
                          PoorQualityMesh,
                          "Poor quality mesh",
                          "The mesh quality is too low for operation",
                          "Energy value of the worst triangle")
DEFINE_SPECIFIC_EXCEPTION(InvalidSizeFieldException,
                          InvalidSizeField,
                          "Invalid size field",
                          "Size field values must be non-zero and positive",
                          "")
DEFINE_SPECIFIC_EXCEPTION(GeometryOpenLoopsException,
                          GeometryOpenLoops,
                          "liwgeom open loops",
                          "The input liwgeom contains open loops",
                          "")

// CADSurf exceptions
DEFINE_SPECIFIC_EXCEPTION(SizeFieldZeroValuesException,
                          SizeFieldZeroValues,
                          "Size field zero values",
                          "Size field contains zero or negative values",
                          "")

// LiWGeom exceptions
DEFINE_SPECIFIC_EXCEPTION(EmptyFileException,
                          EmptyFile,
                          "Empty file",
                          "File is empty or unreadable",
                          "")

} // namespace exception
} // namespace TiGER

#endif // !_TIGER_EXCEPTION_H_
