#pragma once
#include "common/mesh_data_struct.h"
#include "internal/mesh_io_factory.hpp"
#include "internal/tools_utils.hpp"
#include "list_to_matrix.hpp"
#include "matrix_to_list.hpp"
#include "path_info.h"

#include <chrono>
#include <iomanip>
#include <sstream>

namespace TiGER {
class MSHReader : public MeshReader {
public:
    void read(const std::string &path, TiGER::Mesh &mesh, const TiGER::IOParameters &args)
    {
        TiGER_TIMER_START(MshReader);
        readMsh(path, mesh);
        lastReadTime_ = TiGER_TIMER_END_SEC(MshReader);
    }
    void read(const std::string &path, std::vector<TiGER::Mesh> &mesh)
    {
        TiGER_TIMER_START(MshReader);
        TiGER_ERROR() << "Multi-mesh reading for .Msh is not currently supported" << std::endl;
        lastReadTime_ = TiGER_TIMER_END_SEC(MshReader);
    }

    std::string about() { return "MshReader"; }

private:
    bool readMsh(const std::string &fileName, TiGER::Mesh &mesh)
    {

        // 1. ���ļ�
        std::ifstream fin(fileName);
        if (!fin) {
            std::cerr << "Failed to open file: " << fileName << "\n";
            return false;
        }

        int dimension = 3; // Ĭ��3D����
        int nPoints = 0;   // ������
        int nFacets = 0;   // ��Ƭ��
        std::string line;

        // 2. ���н����ļ�
        while (std::getline(fin, line)) {
            // �������к�ע��
            if (line.empty() || line[0] == '#') {
                continue;
            }

            auto words = TiGER::splitString(line);
            if (words.empty()) {
                continue;
            }

            // 2.1 ����ά������
            if (words[0] == "Dimension") {
                dimension = std::stoi(words[1]);
                std::cout << "Reading mesh dimension: " << dimension << "\n";
            }

            // 2.2 ������������
            if (words[0] == "Vertices") {
                // ��ȡ��������
                while (std::getline(fin, line) && line.empty());
                words = TiGER::splitString(line);
                nPoints = std::stoi(words[0]);
                std::cout << "Number of points: " << nPoints << "\n";

                // ���䶥��洢�ռ�
                mesh.points.resize(nPoints, dimension);
                // mesh.V.resize(nPoints, dimension);

                // �𶥵��ȡ����
                for (int i = 0; i < nPoints; ++i) {
                    while (std::getline(fin, line) && line.empty());
                    words = TiGER::splitString(line);

                    // ����ʽ��x y z [���]
                    if (words.size() < dimension) {
                        std::cerr << "Invalid vertex format at line " << i + 1 << "\n";
                        continue;
                    }

                    // �洢�������꣨���Ա�ǣ�
                    for (int j = 0; j < dimension; ++j) {
                        mesh.points(i, j) = std::stod(words[j]);
                    }
                }
            }

            // 2.3 ������Ƭ����
            if (words[0] == "Triangles") {
                // ��ȡ��Ƭ����
                while (std::getline(fin, line) && line.empty());
                words = TiGER::splitString(line);
                nFacets = std::stoi(words[0]);
                std::cout << "Number of facets: " << nFacets << "\n";

                CellBlock cb;

                // ������Ƭ�洢�ռ�
                Eigen::MatrixXi facetMark(nFacets, 1);
                std::vector<std::vector<int>> cellData;
                cellData.resize(nFacets);
                // mesh.T.resize(nFacets, 3);
                // mesh.M.resize(nFacets, 1);

                // ����Ƭ��ȡ����
                for (int i = 0; i < nFacets; ++i) {
                    while (std::getline(fin, line) && line.empty());
                    words = TiGER::splitString(line);

                    // ����ʽ��v1 v2 v3 [���]
                    if (words.size() < 4) {
                        std::cerr << "Invalid triangle format at line " << i + 1 << "\n";
                        continue;
                    }

                    // �洢��Ƭ���ˣ�ת��Ϊ0-based��
                    for (int j = 0; j < 3; ++j) {
                        cellData[i].resize(3);
                        cellData[i][j] = std::stoi(words[j]) - 1;
                        // mesh.T(i, j) = std::stoi(words[j]) - 1;
                    }

                    // �洢��Ƭ��ǣ�ת��Ϊ0-based��
                    facetMark(i, 0) = std::stoi(words[3]) - 1;
                    // mesh.M(i, 0) = std::stoi(words[3]) - 1;
                }
                cb.type = "triangle";
                cb.data = cellData;
                cb.dim = topologicalDimension.find("triangle")->second;
                mesh.cells.push_back(cb);
                mesh.cellMi["facet_mark"] = facetMark;
            }
        }

        return true;
    }
};

} // namespace TiGER
