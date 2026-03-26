#pragma once

#include "mesh_writer.h"

#include "common/exception.hpp"
#include "tools_utils.hpp"

#define PLY_CHECK_OPERATION(OP, TYPE, MSG)                  \
    if (OP) {                                               \
        throw TiGER::exception::File##TYPE##Exception(MSG); \
    }

namespace TiGER {

// 依据 https://zh.wikipedia.org/wiki/PLY
// https://web.archive.org/web/20161221115231/http://www.cs.virginia.edu/~gfx/Courses/2001/Advanced.spring.01/plylib/Ply.txt
class PLYWriter : public MeshWriter {
public:
    bool write(const std::string &path, const TiGER::Mesh &mesh, const TiGER::IOParameters &args)
    {
        TiGER_TIMER_START(PLYWriter);

        parseParameters(args);
        if (args_.ascii) {
            writeAscii(path, mesh);
        } else {
            writeBinary(path, mesh);
        }

        lastWriteTime_ = TiGER_TIMER_END_SEC(PLYWriter);
        return true;
    }

    bool write(const std::string &path,
               const std::vector<TiGER::Mesh> &meshs,
               const TiGER::IOParameters &param)
    {
        TiGER_TIMER_START(PLYWriter);
        TiGER_ERROR() << "Multi-mesh reading for .ply is not currently supported" << std::endl;
        lastWriteTime_ = TiGER_TIMER_END_SEC(PLYWriter);
        return false;
    }

    std::string about() { return "PLYWriter"; }

private:
    void parseParameters(const TiGER::IOParameters &args)
    {
        if (args.format() == TiGER::IOFormat::ASCII) {
            args_.ascii = true;
        } else {
            args_.ascii = false;
        }
        args_.realDouble = args.enableRealDouble();
    }

    void writeAscii(const std::string &path, const TiGER::Mesh &mesh)
    {
        std::ofstream f(path);
        PLY_CHECK_OPERATION(!f.is_open(), Error, path);
        f << "ply" << "\n";
        f << "format ascii 1.0" << "\n";

        auto now = std::time(nullptr);
        auto tm = *std::localtime(&now);
        std::ostringstream oss;
        oss << std::put_time(&tm, "%Y-%m-%dT%H:%M:%S");
        f << "comment written by TiGER, " << oss.str() << "\n";

        f << "element vertex " << mesh.points.rows() << "\n";
        f << "property " << (args_.realDouble ? "double" : "float") << " x" << "\n";
        f << "property " << (args_.realDouble ? "double" : "float") << " y" << "\n";
        f << "property " << (args_.realDouble ? "double" : "float") << " z" << "\n";
        if (!mesh.pntMi.empty()) {
            for (auto it = mesh.pntMi.begin(); it != mesh.pntMi.end(); ++it) {
                const auto &name = it->first;
                const auto &list = it->second;
                if (list.cols() == 1) {
                    f << "property int " << name << "\n";
                } else if (list.cols() == 3) {
                    f << "property int x_" << name << "\n";
                    f << "property int y_" << name << "\n";
                    f << "property int z_" << name << "\n";
                }
            }
        }
        if (!mesh.pntMd.empty()) {
            for (auto it = mesh.pntMd.begin(); it != mesh.pntMd.end(); ++it) {
                const auto &name = it->first;
                const auto &list = it->second;
                if (list.cols() == 1) {
                    f << "property " << (args_.realDouble ? "double" : "float") << " " << name
                      << "\n";
                } else if (list.cols() == 3) {
                    f << "property " << (args_.realDouble ? "double" : "float") << " x_" << name
                      << "\n";
                    f << "property " << (args_.realDouble ? "double" : "float") << " y_" << name
                      << "\n";
                    f << "property " << (args_.realDouble ? "double" : "float") << " z_" << name
                      << "\n";
                }
            }
        }

        size_t numCells = 0;
        const std::vector<std::string> legalCellTypes = {"vertex",
                                                         "line",
                                                         "triangle",
                                                         "quad",
                                                         "polygon"};
        for (const auto &cell : mesh.cells) {
            if (std::find(legalCellTypes.begin(), legalCellTypes.end(), cell.type) !=
                legalCellTypes.end()) {
                numCells += cell.data.size();
            }
        }
        if (numCells > 0) {
            f << "element face " << numCells << "\n";
            f << "property list uint8 int vertex_indices" << "\n";

            if (!mesh.cellMi.empty()) {
                for (auto it = mesh.cellMi.begin(); it != mesh.cellMi.end(); ++it) {
                    const auto &name = it->first;
                    const auto &list = it->second;
                    if (list.cols() == 1) {
                        f << "property int " << name << "\n";
                    } else if (list.cols() == 3) {
                        f << "property int x_" << name << "\n";
                        f << "property int y_" << name << "\n";
                        f << "property int z_" << name << "\n";
                    }
                }
            }
            if (!mesh.cellMd.empty()) {
                for (auto it = mesh.cellMd.begin(); it != mesh.cellMd.end(); ++it) {
                    const auto &name = it->first;
                    const auto &list = it->second;
                    if (list.cols() == 1) {
                        f << "property " << (args_.realDouble ? "double" : "float") << " " << name
                          << "\n";
                    } else if (list.cols() == 3) {
                        f << "property " << (args_.realDouble ? "double" : "float") << " x_" << name
                          << "\n";
                        f << "property " << (args_.realDouble ? "double" : "float") << " y_" << name
                          << "\n";
                        f << "property " << (args_.realDouble ? "double" : "float") << " z_" << name
                          << "\n";
                    }
                }
            }
        }
        f << "end_header" << "\n";

        for (size_t i = 0; i < mesh.points.rows(); ++i) {
            for (int j = 0; j < 3; ++j) {
                f << mesh.points(i, j) << " ";
            }
            for (auto it = mesh.pntMi.begin(); it != mesh.pntMi.end(); ++it) {
                const auto &name = it->first;
                const auto &list = it->second;
                if (list.cols() == 1) {
                    f << list(i, 0) << " ";
                } else if (list.cols() == 3) {
                    f << list(i, 0) << " " << list(i, 1) << " " << list(i, 2) << " ";
                }
            }
            for (auto it = mesh.pntMd.begin(); it != mesh.pntMd.end(); ++it) {
                const auto &name = it->first;
                const auto &list = it->second;
                if (list.cols() == 1) {
                    f << list(i, 0) << " ";
                } else if (list.cols() == 3) {
                    f << list(i, 0) << " " << list(i, 1) << " " << list(i, 2) << " ";
                }
            }
            f << "\n";
        }
        for (const auto &cell : mesh.cells) {
            if (std::find(legalCellTypes.begin(), legalCellTypes.end(), cell.type) ==
                legalCellTypes.end()) {
                continue;
            }

            size_t num = cell.data[0].size();
            for (size_t i = 0; i < cell.size(); ++i) {
                for (size_t j = 0; j < num; ++j) {
                    f << cell.data[i][j] << " ";
                }
                for (auto it = mesh.cellMi.begin(); it != mesh.cellMi.end(); ++it) {
                    const auto &name = it->first;
                    const auto &list = it->second;
                    if (list.cols() == 1) {
                        f << list(i, 0) << " ";
                    } else if (list.cols() == 3) {
                        f << list(i, 0) << " " << list(i, 1) << " " << list(i, 2) << " ";
                    }
                }
                for (auto it = mesh.cellMd.begin(); it != mesh.cellMd.end(); ++it) {
                    const auto &name = it->first;
                    const auto &list = it->second;
                    if (list.cols() == 1) {
                        f << list(i, 0) << " ";
                    } else if (list.cols() == 3) {
                        f << list(i, 0) << " " << list(i, 1) << " " << list(i, 2) << " ";
                    }
                }
                f << "\n";
            }
        }
    }

    void writeBinary(const std::string &path, const TiGER::Mesh &mesh)
    {
        std::ofstream f(path, std::ios::binary);
        PLY_CHECK_OPERATION(!f.is_open(), Error, path);

        // Write header
        f << "ply" << "\n";

        // Determine system endianness
        uint16_t test = 0x1234;
        bool is_little_endian = (*reinterpret_cast<uint8_t *>(&test) == 0x34);
        f << "format binary_" << (is_little_endian ? "little" : "big") << "_endian 1.0" << "\n";

        // Write timestamp
        auto now = std::time(nullptr);
        auto tm = *std::localtime(&now);
        std::ostringstream oss;
        oss << std::put_time(&tm, "%Y-%m-%dT%H:%M:%S");
        f << "comment written by TiGER, " << oss.str() << "\n";

        // Write vertex information
        f << "element vertex " << mesh.points.rows() << "\n";
        f << "property " << (args_.realDouble ? "double" : "float") << " x" << "\n";
        f << "property " << (args_.realDouble ? "double" : "float") << " y" << "\n";
        f << "property " << (args_.realDouble ? "double" : "float") << " z" << "\n";

        // Write point data properties
        if (!mesh.pntMi.empty()) {
            for (auto it = mesh.pntMi.begin(); it != mesh.pntMi.end(); ++it) {
                const auto &name = it->first;
                const auto &list = it->second;
                if (list.cols() == 1) {
                    f << "property int " << name << "\n";
                } else if (list.cols() == 3) {
                    f << "property int x_" << name << "\n";
                    f << "property int y_" << name << "\n";
                    f << "property int z_" << name << "\n";
                }
            }
        }
        if (!mesh.pntMd.empty()) {
            for (auto it = mesh.pntMd.begin(); it != mesh.pntMd.end(); ++it) {
                const auto &name = it->first;
                const auto &list = it->second;
                if (list.cols() == 1) {
                    f << "property " << (args_.realDouble ? "double" : "float") << " " << name
                      << "\n";
                } else if (list.cols() == 3) {
                    f << "property " << (args_.realDouble ? "double" : "float") << " x_" << name
                      << "\n";
                    f << "property " << (args_.realDouble ? "double" : "float") << " y_" << name
                      << "\n";
                    f << "property " << (args_.realDouble ? "double" : "float") << " z_" << name
                      << "\n";
                }
            }
        }

        // Count cells and write face information
        size_t numCells = 0;
        const std::vector<std::string> legalCellTypes = {"vertex",
                                                         "line",
                                                         "triangle",
                                                         "quad",
                                                         "polygon"};
        for (const auto &cell : mesh.cells) {
            if (std::find(legalCellTypes.begin(), legalCellTypes.end(), cell.type) !=
                legalCellTypes.end()) {
                numCells += cell.data.size();
            }
        }

        if (numCells > 0) {
            f << "element face " << numCells << "\n";
            f << "property list uint8 int vertex_indices" << "\n";

            // Write cell data properties
            if (!mesh.cellMi.empty()) {
                for (auto it = mesh.cellMi.begin(); it != mesh.cellMi.end(); ++it) {
                    const auto &name = it->first;
                    const auto &list = it->second;
                    if (list.cols() == 1) {
                        f << "property int " << name << "\n";
                    } else if (list.cols() == 3) {
                        f << "property int x_" << name << "\n";
                        f << "property int y_" << name << "\n";
                        f << "property int z_" << name << "\n";
                    }
                }
            }
            if (!mesh.cellMd.empty()) {
                for (auto it = mesh.cellMd.begin(); it != mesh.cellMd.end(); ++it) {
                    const auto &name = it->first;
                    const auto &list = it->second;
                    if (list.cols() == 1) {
                        f << "property " << (args_.realDouble ? "double" : "float") << " " << name
                          << "\n";
                    } else if (list.cols() == 3) {
                        f << "property " << (args_.realDouble ? "double" : "float") << " x_" << name
                          << "\n";
                        f << "property " << (args_.realDouble ? "double" : "float") << " y_" << name
                          << "\n";
                        f << "property " << (args_.realDouble ? "double" : "float") << " z_" << name
                          << "\n";
                    }
                }
            }
        }

        f << "end_header" << "\n";
        f.flush(); // Ensure header is written before binary data

        // Write vertex data
        for (int i = 0; i < mesh.points.rows(); ++i) {
            if (args_.realDouble) {
                f.write(reinterpret_cast<const char *>(&mesh.points(i, 0)), sizeof(double));
                f.write(reinterpret_cast<const char *>(&mesh.points(i, 1)), sizeof(double));
                f.write(reinterpret_cast<const char *>(&mesh.points(i, 2)), sizeof(double));
            } else {
                float x = static_cast<float>(mesh.points(i, 0));
                float y = static_cast<float>(mesh.points(i, 1));
                float z = static_cast<float>(mesh.points(i, 2));
                f.write(reinterpret_cast<const char *>(&x), sizeof(float));
                f.write(reinterpret_cast<const char *>(&y), sizeof(float));
                f.write(reinterpret_cast<const char *>(&z), sizeof(float));
            }

            // Write point integer attributes
            for (auto it = mesh.pntMi.begin(); it != mesh.pntMi.end(); ++it) {
                const auto &name = it->first;
                const auto &list = it->second;
                if (list.cols() == 1) {
                    if (args_.realDouble) {
                        double val = list(i, 0);
                        f.write(reinterpret_cast<const char *>(&val), sizeof(double));
                    } else {
                        float val = static_cast<float>(list(i, 0));
                        f.write(reinterpret_cast<const char *>(&val), sizeof(float));
                    }
                } else if (list.cols() == 3) {
                    if (args_.realDouble) {
                        double xVal = list(i, 0);
                        double yVal = list(i, 1);
                        double zVal = list(i, 2);
                        f.write(reinterpret_cast<const char *>(&xVal), sizeof(double));
                        f.write(reinterpret_cast<const char *>(&yVal), sizeof(double));
                        f.write(reinterpret_cast<const char *>(&zVal), sizeof(double));
                    } else {
                        float xVal = static_cast<float>(list(i, 0));
                        float yVal = static_cast<float>(list(i, 1));
                        float zVal = static_cast<float>(list(i, 2));
                        f.write(reinterpret_cast<const char *>(&xVal), sizeof(float));
                        f.write(reinterpret_cast<const char *>(&yVal), sizeof(float));
                        f.write(reinterpret_cast<const char *>(&zVal), sizeof(float));
                    }
                }
            }

            // Write point double/float attributes
            for (auto it = mesh.pntMd.begin(); it != mesh.pntMd.end(); ++it) {
                const auto &name = it->first;
                const auto &list = it->second;
                if (list.cols() == 1) {
                    if (args_.realDouble) {
                        double val = list(i, 0);
                        f.write(reinterpret_cast<const char *>(&val), sizeof(double));
                    } else {
                        float val = static_cast<float>(list(i, 0));
                        f.write(reinterpret_cast<const char *>(&val), sizeof(float));
                    }
                } else if (list.cols() == 3) {
                    if (args_.realDouble) {
                        double xVal = list(i, 0);
                        double yVal = list(i, 1);
                        double zVal = list(i, 2);
                        f.write(reinterpret_cast<const char *>(&xVal), sizeof(double));
                        f.write(reinterpret_cast<const char *>(&yVal), sizeof(double));
                        f.write(reinterpret_cast<const char *>(&zVal), sizeof(double));
                    } else {
                        float xVal = static_cast<float>(list(i, 0));
                        float yVal = static_cast<float>(list(i, 1));
                        float zVal = static_cast<float>(list(i, 2));
                        f.write(reinterpret_cast<const char *>(&xVal), sizeof(float));
                        f.write(reinterpret_cast<const char *>(&yVal), sizeof(float));
                        f.write(reinterpret_cast<const char *>(&zVal), sizeof(float));
                    }
                }
            }
        }

        // Write face data
        for (const auto &cell : mesh.cells) {
            if (std::find(legalCellTypes.begin(), legalCellTypes.end(), cell.type) ==
                legalCellTypes.end()) {
                continue;
            }

            for (const auto &face : cell.data) {
                uint8_t count = static_cast<uint8_t>(face.size());
                f.write(reinterpret_cast<const char *>(&count), sizeof(uint8_t));

                for (int idx : face) {
                    f.write(reinterpret_cast<const char *>(&idx), sizeof(int));
                }

                // Write cell integer attributes if any
                for (auto it = mesh.cellMi.begin(); it != mesh.cellMi.end(); ++it) {
                    const auto &name = it->first;
                    const auto &list = it->second;
                    if (list.cols() == 1) {
                        int val = list(&cell - &mesh.cells[0], 0);
                        f.write(reinterpret_cast<const char *>(&val), sizeof(int));
                    } else if (list.cols() == 3) {
                        int xVal = list(&cell - &mesh.cells[0], 0);
                        int yVal = list(&cell - &mesh.cells[0], 1);
                        int zVal = list(&cell - &mesh.cells[0], 2);
                        f.write(reinterpret_cast<const char *>(&xVal), sizeof(int));
                        f.write(reinterpret_cast<const char *>(&yVal), sizeof(int));
                        f.write(reinterpret_cast<const char *>(&zVal), sizeof(int));
                    }
                }

                // Write cell double/float attributes if any
                for (auto it = mesh.cellMd.begin(); it != mesh.cellMd.end(); ++it) {
                    const auto &name = it->first;
                    const auto &list = it->second;
                    if (list.cols() == 1) {
                        if (args_.realDouble) {
                            double val = list(&cell - &mesh.cells[0], 0);
                            f.write(reinterpret_cast<const char *>(&val), sizeof(double));
                        } else {
                            float val = static_cast<float>(list(&cell - &mesh.cells[0], 0));
                            f.write(reinterpret_cast<const char *>(&val), sizeof(float));
                        }
                    } else if (list.cols() == 3) {
                        if (args_.realDouble) {
                            double xVal = list(&cell - &mesh.cells[0], 0);
                            double yVal = list(&cell - &mesh.cells[0], 1);
                            double zVal = list(&cell - &mesh.cells[0], 2);
                            f.write(reinterpret_cast<const char *>(&xVal), sizeof(double));
                            f.write(reinterpret_cast<const char *>(&yVal), sizeof(double));
                            f.write(reinterpret_cast<const char *>(&zVal), sizeof(double));
                        } else {
                            float xVal = static_cast<float>(list(&cell - &mesh.cells[0], 0));
                            float yVal = static_cast<float>(list(&cell - &mesh.cells[0], 1));
                            float zVal = static_cast<float>(list(&cell - &mesh.cells[0], 2));
                            f.write(reinterpret_cast<const char *>(&xVal), sizeof(float));
                            f.write(reinterpret_cast<const char *>(&yVal), sizeof(float));
                            f.write(reinterpret_cast<const char *>(&zVal), sizeof(float));
                        }
                    }
                }
            }
        }
    }

    struct {
        bool ascii = false;
        bool realDouble = false;
    } args_;
};
} // namespace TiGER
