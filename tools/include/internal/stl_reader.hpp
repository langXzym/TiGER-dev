#pragma once
#include "mesh_reader.h"

#include "common/exception.hpp"
#include "tools_utils.hpp"

#include <sys/stat.h>

#define STL_CHECK_OPERATION(OP, TYPE, MSG)                  \
    if (OP) {                                               \
        throw TiGER::exception::File##TYPE##Exception(MSG); \
    }

namespace TiGER {

// 依据 https://en.wikipedia.org/wiki/STL_(file_format)
class STLReader : public MeshReader {
public:
    void read(const std::string &path, TiGER::Mesh &mesh, const TiGER::IOParameters &args)
    {
        TiGER_TIMER_START(STLReader);
        std::ifstream f(path, std::ios::binary);
        STL_CHECK_OPERATION(!f.is_open(), Error, path);

        struct stat statBuf; // 对于C++17请使用std::filesystem替代
        STL_CHECK_OPERATION(stat(path.c_str(), &statBuf) != 0, Error, "Could not get file size");

        size_t filesizeBytes = statBuf.st_size;
        if (filesizeBytes < 80) {
            f.close();
            mesh = readAscii(path);
            return;
        }

        char header[80];
        STL_CHECK_OPERATION(!f.read(header, 80), ReadError, "Failed to read 80-byte STL header");

        uint32_t numTris;
        STL_CHECK_OPERATION(!f.read(reinterpret_cast<char *>(&numTris), sizeof(uint32_t)),
                            FormatError,
                            "Failed to read triangle count from STL header");

        // 检查二进制格式是否符合预期大小
        // Each triangle: 3 floats (normal) + 9 floats (vertices) + 2 bytes (attribute) = 50 bytes
        // Total: 80 (header) + 4 (numTris) + numTris * 50
        if (84 + numTris * 50 == filesizeBytes) {
            mesh = readBinary(f, numTris);
            return;
        }

        // 回放并以ASCII格式读取
        f.close();
        mesh = readAscii(path);

        lastReadTime_ = TiGER_TIMER_END_SEC(STLReader);
    }

    void read(const std::string &path, std::vector<TiGER::Mesh> &mesh)
    {
        TiGER_TIMER_START(STLReader);
        TiGER_ERROR() << "Multi-mesh reading for .stl is not currently supported" << std::endl;
        lastReadTime_ = TiGER_TIMER_END_SEC(STLReader);
    }

    std::string about() { return "read STL"; }

private:
    TiGER::Mesh readAscii(const std::string &path)
    {
        std::ifstream f(path);
        STL_CHECK_OPERATION(!f.is_open(), Error, path);

        std::vector<Eigen::Vector3d> vertices;
        std::vector<Eigen::Vector3d> normals;
        std::string line;
        std::getline(f, line);
        while (std::getline(f, line)) {
            line = TiGER::trim(line);
            auto tokens = TiGER::splitString(line);
            if (tokens[0] == "facet") {
                // normal
                Eigen::Vector3d normal;
                normal(0) = std::stod(tokens[2]);
                normal(1) = std::stod(tokens[3]);
                normal(2) = std::stod(tokens[4]);
                normals.emplace_back(normal);

                // 跳过 "outer loop"
                std::getline(f, line);

                // 3 vertices
                for (int i = 0; i < 3; ++i) {
                    std::getline(f, line);
                    line = TiGER::trim(line);
                    tokens = TiGER::splitString(line);

                    Eigen::Vector3d vertex;
                    vertex(0) = std::stod(tokens[1]);
                    vertex(1) = std::stod(tokens[2]);
                    vertex(2) = std::stod(tokens[3]);
                    vertices.emplace_back(vertex);
                }

                // 跳过 "endloop" and "endfacet"
                std::getline(f, line); // endloop
                std::getline(f, line); // endfacet
            }
        }
        return convertToMesh(vertices, normals);
    }

    TiGER::Mesh readBinary(std::ifstream &f, uint32_t numTris)
    {
        std::vector<Eigen::Vector3d> vertices;
        std::vector<Eigen::Vector3d> normals;
        for (uint32_t i = 0; i < numTris; ++i) {
            std::vector<float> d(12);
            f.read(reinterpret_cast<char *>(d.data()), d.size() * sizeof(float));

            normals.emplace_back(d[0], d[1], d[2]);
            vertices.emplace_back(d[3], d[4], d[5]);
            vertices.emplace_back(d[6], d[7], d[8]);
            vertices.emplace_back(d[9], d[10], d[11]);

            uint16_t attrCount;
            f.read(reinterpret_cast<char *>(&attrCount), sizeof(uint16_t));
        }
        return convertToMesh(vertices, normals);
    }

    TiGER::Mesh convertToMesh(const std::vector<Eigen::Vector3d> &vertices,
                              const std::vector<Eigen::Vector3d> &normals)
    {
        Eigen::MatrixXd points =
            Eigen::Map<const Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>>(
                vertices[0].data(),
                vertices.size(),
                3);

        std::unordered_map<std::string, std::vector<std::vector<int>>> cells;
        std::vector<std::vector<int>> tris(vertices.size() / 3);
        for (int i = 0; i < static_cast<int>(vertices.size()); i += 3) {
            tris[i / 3].emplace_back(i);
            tris[i / 3].emplace_back(i + 1);
            tris[i / 3].emplace_back(i + 2);
        }
        cells["triangle"] = tris;

        std::unordered_map<std::string, Eigen::MatrixXd> pointData;
        std::unordered_map<std::string, Eigen::MatrixXd> cellData;
        cellData["facet_normals"] =
            Eigen::Map<const Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>>(
                normals[0].data(),
                normals.size(),
                3);

        TiGER::Mesh mesh;
        mesh.points = points;
        for (auto it = cells.begin(); it != cells.end(); ++it) {
            auto &name = it->first;
            auto &data = it->second;
            mesh.cells.emplace_back(name, data);
        }
        mesh.cellMd = cellData;
        return mesh;
    }
};
} // namespace TiGER
