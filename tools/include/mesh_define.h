#pragma once
#ifndef _MESH_DEFINE_H_
#define _MESH_DEFINE_H_
#include <string>

struct GridPnt {
    int npoints;
    double *pcoord[3];
};

struct GridCon {
    int nelements;     // ntetra + prism + nhexa + npyra
    int ntetra, nprism, nhex, npyra;
    int nsurfelements; // nstri + nsquad
    int nstri, nsquad;

    int (*tetrapnt)[4];
    int (*prismpnt)[6];
    int (*hexpnt)[8];
    int (*pyrapnt)[5];

    int (*stripnt)[3];
    int (*squadpnt)[4];

    double volumer_min;
    double volumer_max;
    double volumer_average;
    int volumer_min_idx1;
    int volumer_min_idx2;
    int volumer_max_idx1;
    int volumer_max_idx2;

    std::string volumer_min_kind1;
    std::string volumer_min_kind2;
    std::string volumer_max_kind1;
    std::string volumer_max_kind2;

    double arear_min;
    double arear_max;
    double arear_average;
    int arear_min_idx1;
    int arear_min_idx2;
    int arear_max_idx1;
    int arear_max_idx2;

    std::string arear_min_kind1;
    std::string arear_min_kind2;
    std::string arear_max_kind1;
    std::string arear_max_kind2;
};
#endif