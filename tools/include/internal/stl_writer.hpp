#pragma once
#include "mesh_writer.h"

#include "common/exception.hpp"
#include "tools_utils.hpp"

#include <sys/stat.h>

#define STL_CHECK_OPERATION(OP, TYPE, MSG)                  \
    if (OP) {                                               \
        throw TiGER::exception::File##TYPE##Exception(MSG); \
    }

namespace TiGER {

// 依据 https://en.wikipedia.org/wiki/STL_(file_format)
class STLWriter : public MeshWriter {
public:
    bool write(const std::string &path, const TiGER::Mesh &mesh, const TiGER::IOParameters &args)
    {
        TiGER_TIMER_START(STLWriter);
        parseParameters(args);
        int triPos = -1;
        for (size_t i = 0; i < mesh.cells.size(); ++i) {
            if (mesh.cells[i].type == "triangle") {
                triPos = i;
                break;
            }
        }
        if (!triPos == -1) {
            TiGER_WARNING("STL can only write triangle cells. No triangle cells found.");
            return false;
        }

        if (mesh.cells.size() != 1) {
            TiGER_WARNING("STL can only write triangle cells. Discarding other cells.");
        }

        size_t cur = 0;
        Eigen::MatrixX3d vertices(mesh.cells[triPos].size() * 3, 3);
        for (const auto &cell : mesh.cells[triPos].data) {
            for (size_t i = 0; i < 3; ++i) {
                vertices.row(cur++) = mesh.points.row(cell[i]);
            }
        }

        Eigen::MatrixXd normals;
        if (mesh.cellMd.count("attribute_cell_normal")) {
            normals = mesh.cellMd.at("attribute_cell_normal");
        } else {
            int numTris = vertices.rows() / 3;
            normals.resize(numTris, 3);
            for (size_t i = 0; i < numTris; ++i) {
                Eigen::Vector3d v0 = vertices.row(3 * i);
                Eigen::Vector3d v1 = vertices.row(3 * i + 1);
                Eigen::Vector3d v2 = vertices.row(3 * i + 2);
                normals.row(i) = (v1 - v0).cross(v2 - v0).normalized();
            }
        }

        if (args_.binary) {
            writeBinary(path, vertices, normals);
        } else {
            writeAscii(path, vertices, normals);
        }

        lastWriteTime_ = TiGER_TIMER_END_SEC(STLWriter);
        return true;
    }

    bool write(const std::string &path,
               const std::vector<TiGER::Mesh> &meshs,
               const TiGER::IOParameters &args)
    {
        TiGER_TIMER_START(STLWriter);
        TiGER_ERROR() << "Multi-mesh reading for .stl is not currently supported" << std::endl;
        lastWriteTime_ = TiGER_TIMER_END_SEC(STLWriter);
        return false;
    }

    std::string about() { return "STLWriter"; }

private:
    void parseParameters(const TiGER::IOParameters &args)
    {
        if (args.format() == TiGER::IOFormat::BINARY) {
            args_.binary = true;
        } else {
            args_.binary = false;
        }
    }

    void writeBinary(const std::string &path,
                     const Eigen::MatrixXd &vertices,
                     const Eigen::MatrixXd &normals)
    {
        std::ofstream f(path, std::ios::binary);
        STL_CHECK_OPERATION(!f.is_open(), Error, path);
        f << std::fixed << std::setprecision(20);

        std::string header = "written by TiGER";
        header.resize(80, ' ');
        f.write(header.data(), 80);

        uint32_t numTris = static_cast<uint32_t>(normals.rows());
        f.write(reinterpret_cast<const char *>(&numTris), sizeof(numTris));
        for (uint32_t i = 0; i < numTris; ++i) {
            std::vector<float> d(12);
            for (int j = 0; j < 3; ++j) {
                d[j] = static_cast<float>(normals(i, j));
                d[3 + j * 3 + 0] = static_cast<float>(vertices(i * 3 + j, 0));
                d[3 + j * 3 + 1] = static_cast<float>(vertices(i * 3 + j, 1));
                d[3 + j * 3 + 2] = static_cast<float>(vertices(i * 3 + j, 2));
            }
            f.write(reinterpret_cast<char *>(d.data()), d.size() * sizeof(float));

            uint16_t attrCount = 0;
            f.write(reinterpret_cast<char *>(&attrCount), sizeof(uint16_t));
        }
    }

    void writeAscii(const std::string &path,
                    const Eigen::MatrixXd &vertices,
                    const Eigen::MatrixXd &normals)
    {
        std::ofstream f(path);
        STL_CHECK_OPERATION(!f.is_open(), Error, path);
        f << std::fixed << std::setprecision(20);

        f << "solid \n";
        for (int i = 0; i < normals.rows(); ++i) {
            f << "facet normal " << normals.row(i) << "\n";
            f << " outer loop\n";
            for (size_t j = 0; j < 3; ++j) {
                f << "  vertex " << vertices.row(i * 3 + j) << "\n";
            }
            f << " endloop\n";
            f << "endfacet\n";
        }
        f << "endsolid\n";
    }

    struct {
        bool binary = false;
    } args_;
};
} // namespace TiGER
