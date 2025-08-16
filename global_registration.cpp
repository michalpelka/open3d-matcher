// ----------------------------------------------------------------------------
// -                        Open3D: www.open3d.org                            -
// ----------------------------------------------------------------------------
// SPDX-License-Identifier: MIT
// ----------------------------------------------------------------------------

#include <open3d/Open3D.h>
#include <Eigen/Dense>
#include <iostream>
#include <memory>
#include <tuple>

using namespace open3d;
using namespace open3d::pipelines::registration;

static void VisualizeRegistration(const geometry::PointCloud& src,
                                  const geometry::PointCloud& dst,
                                  const Eigen::Matrix4d& T = Eigen::Matrix4d::Identity()) {
    auto src_t = std::make_shared<geometry::PointCloud>(src);
    src_t->Transform(T);
    src_t->PaintUniformColor({1.0, 0.0, 0.0});

    auto dst_c = std::make_shared<geometry::PointCloud>(dst);
    dst_c->PaintUniformColor({0.0, 1.0, 0.0});

    visualization::DrawGeometries({src_t, dst_c}, "Registration");
}

static std::tuple<std::shared_ptr<geometry::PointCloud>, std::shared_ptr<Feature>>
PreprocessPointCloud(const geometry::PointCloud& pcd, double voxel_size) {
    auto pcd_down = pcd.VoxelDownSample(voxel_size);

    pcd_down->EstimateNormals(
        geometry::KDTreeSearchParamHybrid(voxel_size * 2.0, 30));

    auto fpfh = ComputeFPFHFeature(
        *pcd_down,
        geometry::KDTreeSearchParamHybrid(voxel_size * 5.0, 100));

    return {pcd_down, fpfh};
}

struct Args {
    std::string src_path;
    std::string dst_path;
    double voxel_size = 0.05;
    double distance_multiplier = 1.5;
    int max_iterations = 100000;
    double confidence = 0.999;
    bool mutual_filter = false;
    std::string method = "from_correspondences"; // or "from_features"
};

static Args ParseArgs(int argc, char** argv) {
    Args a;

    // Defaults from built-in dataset
    data::DemoICPPointClouds demo;
    a.src_path = demo.GetPaths().at(0);
    a.dst_path = demo.GetPaths().at(1);

    for (int i = 1; i < argc; ++i) {
        std::string s(argv[i]);
        auto next = [&](double& ref) {
            if (i + 1 < argc) ref = std::stod(argv[++i]);
        };
        auto nexti = [&](int& ref) {
            if (i + 1 < argc) ref = std::stoi(argv[++i]);
        };
        auto nexts = [&](std::string& ref) {
            if (i + 1 < argc) ref = std::string(argv[++i]);
        };

        if (s == "--voxel_size") next(a.voxel_size);
        else if (s == "--distance_multiplier") next(a.distance_multiplier);
        else if (s == "--max_iterations") nexti(a.max_iterations);
        else if (s == "--confidence") next(a.confidence);
        else if (s == "--mutual_filter") a.mutual_filter = true;
        else if (s == "--method") nexts(a.method);
        else if (!s.empty() && s[0] != '-') {
            // positional src dst
            if (a.src_path == demo.GetPaths().at(0)) a.src_path = s;
            else a.dst_path = s;
        } else if (s == "-h" || s == "--help") {
            utility::LogInfo(
                "Usage: {} [src.pcd] [dst.pcd] "
                "[--voxel_size 0.05] [--distance_multiplier 1.5] "
                "[--max_iterations 100000] [--confidence 0.999] "
                "[--mutual_filter] [--method from_features|from_correspondences]\n",
                argv[0]);
            std::exit(0);
        }
    }
    return a;
}

int main(int argc, char** argv) {
    utility::SetVerbosityLevel(utility::VerbosityLevel::Debug);

    Args args = ParseArgs(argc, argv);
    const double distance_threshold = args.distance_multiplier * args.voxel_size;

    utility::LogInfo("Reading inputs");
    auto src = std::make_shared<geometry::PointCloud>();
    auto dst = std::make_shared<geometry::PointCloud>();
    if (!io::ReadPointCloud(args.src_path, *src)) {
        utility::LogError("Failed to read {}", args.src_path);
        return 1;
    }
    if (!io::ReadPointCloud(args.dst_path, *dst)) {
        utility::LogError("Failed to read {}", args.dst_path);
        return 1;
    }

    utility::LogInfo("Downsampling & computing FPFH");
    auto [src_down, src_fpfh] = PreprocessPointCloud(*src, args.voxel_size);
    auto [dst_down, dst_fpfh] = PreprocessPointCloud(*dst, args.voxel_size);

    // Show inputs before alignment
    VisualizeRegistration(*src, *dst, Eigen::Matrix4d::Identity());

    RegistrationResult result;
    if (args.method == "from_features") {
        utility::LogInfo("Running RANSAC from features (mutual_filter: {})",
                         args.mutual_filter ? "true" : "false");

        using CheckerRef = std::reference_wrapper<const CorrespondenceChecker>;


        auto t1 = CorrespondenceCheckerBasedOnEdgeLength(0.9);
        auto t2 = CorrespondenceCheckerBasedOnDistance(distance_threshold);
        std::vector<CheckerRef> checkers = {
            std::ref(t1),
            std::ref(t2)
        };


        result = RegistrationRANSACBasedOnFeatureMatching(
            *src_down, *dst_down, *src_fpfh, *dst_fpfh, args.mutual_filter,
            distance_threshold,
            TransformationEstimationPointToPoint(false),
            3, checkers,
            RANSACConvergenceCriteria(args.max_iterations, args.confidence));

    } else { // from_correspondences
        utility::LogInfo("Running RANSAC from correspondences (mutual_filter: {})",
                         args.mutual_filter ? "true" : "false");

        // Example of "imported" features: here we just reuse FPFH as-is.
        // If you had external features (e.g., FCGF), you would fill Feature::data_.
        auto corres = CorrespondencesFromFeatures(*src_fpfh, *dst_fpfh, args.mutual_filter);

        using CheckerRef = std::reference_wrapper<const CorrespondenceChecker>;
        auto t1 = CorrespondenceCheckerBasedOnEdgeLength(0.9);
        auto t2 = CorrespondenceCheckerBasedOnDistance(distance_threshold);
        std::vector<CheckerRef> checkers = {
            std::ref(t1),
            std::ref(t2)
        };

        result = RegistrationRANSACBasedOnCorrespondence(
            *src_down, *dst_down, corres, distance_threshold,
            TransformationEstimationPointToPoint(false),
            3, checkers,
            RANSACConvergenceCriteria(args.max_iterations, args.confidence));
    }

    utility::LogInfo("Result:\nInliers: {}  Fitness: {:.6f}  RMSE: {:.6f}",
                     result.correspondence_set_.size(),
                     result.fitness_, result.inlier_rmse_);

    VisualizeRegistration(*src, *dst, result.transformation_);
    return 0;
}
