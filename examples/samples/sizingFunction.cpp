TestStatus UnitSizingFunc::SetSizingFunc(const TiGER::SurfaceMesh &backgroundMesh,
                                         TiGER::Geometry geometry,
                                         TiGER::SizingManager &sizingManager,
                                         TiGER::SizingFunction &sizeField,
                                         bool iteration)
{

    TiGER::SurfaceMesh stl;
    TiGER::generateStlParameters tessArgs;
    TiGER::tessellateGeometry(*const_cast<TiGER::Geometry *>(&geometry), stl, tessArgs);

    double xmin, xmax, ymin, ymax, zmin, zmax;
    xmin = ymin = zmin = std::numeric_limits<double>::max();
    xmax = ymax = zmax = std::numeric_limits<double>::min();

    for (const auto &point : stl.coords)
    {
        xmin = xmin > point[0] ? point[0] : xmin;
        ymin = ymin > point[1] ? point[1] : ymin;
        zmin = zmin > point[2] ? point[2] : zmin;

        xmax = xmax > point[0] ? xmax : point[0];
        ymax = ymax > point[1] ? ymax : point[1];
        zmax = zmax > point[2] ? zmax : point[2];
    }

    double maxCurveLen = std::max({xmax - xmin, ymax - ymin, zmax - zmin});

    TiGER::BackGroundSourceParameters source;
    source.setsizef_backgrondmesh(backgroundMesh);
    source.setsizef_curvature_type(TiGER::Bkgcurvature::DISCRETE_VORONOI);
    source.setsizef_feature_edge_type(TiGER::BkgFeatureEdge::DISCRETE_REGIONS);
    source.setsizef_backgroundmesh_regions(backgroundMesh.regions);
    source.setsizef_hmax(maxCurveLen / 20.0);
    source.setsizef_hmin(maxCurveLen / 1000.0);
    auto handler = TiGER::SizingFunc::initSource(source);
    TiGER::SizingFunc::addSizingHandler(handler, sizingManager);

    sizeField = [&](double x, double y, double z)
    {
        return TiGER::SizingFunc::getSizingValue(x, y, z, sizingManager);
    };

    if (!iteration)
    {
        TiGER_INFO("Using stl surface as backgroundmesh set sizingmanager.");
        return TestStatus::TiGER_OK;
    }

    omp_set_num_threads(omp_get_max_threads());
    bool flag = true;
    std::vector<TiGER::LineMesh> linemeshs(geometry.curves_.size());
#pragma omp parallel for
    for (int curveid = 0; curveid < geometry.curves_.size(); ++curveid)
    {
        try
        {
            TiGER::CurveParameters param;
            TiGER::discretize_curve::PCurve_LGrid_Legacy(geometry.curves_[curveid],
                                                         sizeField,
                                                         param,
                                                         linemeshs[curveid]);
        }
        catch (const std::exception &e)
        {
            TiGER_ERROR("Error occur: [%s]", e.what());
        }
    }

    std::vector<TiGER::SurfaceMesh> surfaces(geometry.surfaces_.size());
#pragma omp parallel for
    for (int surfaceid = 0; surfaceid < geometry.surfaces_.size(); ++surfaceid)
    {
        try
        {
            std::vector<TiGER::LineMesh> segments;
            for (int rank = 0; rank < geometry.topo_surf_to_curves_[surfaceid].size(); ++rank)
            {
                segments.push_back(linemeshs[geometry.topo_surf_to_curves_[surfaceid][rank]]);
            }

            TiGER::IsotropicSurfaceParametersTri param;
            TiGER::discretize_surface::PSurf_TGrid_AFT(geometry.surfaces_[surfaceid],
                                                       segments,
                                                       param,
                                                       sizeField,
                                                       surfaces[surfaceid]);
            if (!surfaces[surfaceid].tris.size())
            {
                flag = false;
            }
        }
        catch (const std::exception &e)
        {
            TiGER_ERROR("Error occur: [%s]", e.what());
        }
    }

    TiGER::SurfaceMesh surface;
    TiGER::mergeMesh(surfaces, surface);

    TiGER::BackGroundSourceParameters bgsource;
    bgsource.setsizef_backgrondmesh(surface);
    bgsource.setsizef_curvature_type(TiGER::Bkgcurvature::DISCRETE_VORONOI);
    bgsource.setsizef_feature_edge_type(TiGER::BkgFeatureEdge::DISCRETE_REGIONS);
    bgsource.setsizef_backgroundmesh_regions(surface.regions);
    bgsource.setsizef_hmax(maxCurveLen / 20.0);
    bgsource.setsizef_hmin(maxCurveLen / 1000.0);
    auto bghandler = TiGER::SizingFunc::initSource(bgsource);
    TiGER::SizingFunc::addSizingHandler(bghandler, sizingManager);
    sizeField = [&](double x, double y, double z)
    {
        return TiGER::SizingFunc::getSizingValue(x, y, z, sizingManager);
    };

    if (!flag)
    {
        return TestStatus::TiGER_WARN;
    }

    return TestStatus::TiGER_OK;
}