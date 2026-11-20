// Synthetic check of the pose conventions used in pose_estimation.cpp (not part of the lab package).
#include <iostream>
#include <random>
#include <memory>
#include <Eigen/Eigen>
#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>
#include <opengv/relative_pose/CentralRelativeAdapter.hpp>
#include <opengv/relative_pose/methods.hpp>
#include <opengv/point_cloud/PointCloudAdapter.hpp>
#include <opengv/point_cloud/methods.hpp>
#include <opengv/sac/Ransac.hpp>
#include <opengv/sac_problems/relative_pose/CentralRelativePoseSacProblem.hpp>
#include <opengv/sac_problems/relative_pose/TranslationOnlySacProblem.hpp>
#include <opengv/sac_problems/point_cloud/PointCloudSacProblem.hpp>
#include <tf_conversions/tf_eigen.h>
#include "lab6_utils.h"

using namespace opengv;

int main() {
  std::mt19937 gen(1);
  std::uniform_real_distribution<double> u(-1, 1);
  Eigen::Matrix3d R12 = Eigen::AngleAxisd(0.2, Eigen::Vector3d(0.3, 1, 0.1).normalized()).toRotationMatrix();
  Eigen::Vector3d t12(0.4, -0.1, 0.3);
  double f = 415.69, cx = 360, cy = 240;
  CameraParams cam;
  cam.K = (cv::Mat_<double>(3, 3) << f, 0, cx, 0, f, cy, 0, 0, 1);
  cam.D = cv::Mat::zeros(1, 5, CV_64F);

  bearingVectors_t f1, f2;
  points_t c1, c2;
  std::vector<cv::Point2f> pts1, pts2;
  for (int i = 0; i < 60; i++) {
    Eigen::Vector3d p1(3 * u(gen), 2 * u(gen), 6 + 3 * u(gen));
    Eigen::Vector3d p2 = R12.transpose() * (p1 - t12);  // p1 = R12 p2 + t12
    f1.push_back(p1.normalized()); f2.push_back(p2.normalized());
    c1.push_back(p1); c2.push_back(p2);
    pts1.emplace_back(f * p1.x() / p1.z() + cx, f * p1.y() / p1.z() + cy);
    pts2.emplace_back(f * p2.x() / p2.z() + cx, f * p2.y() / p2.z() + cy);
  }
  relative_pose::CentralRelativeAdapter ad(f1, f2);
  Eigen::Vector3d tu = t12.normalized();
  auto report = [&](const char* name, const Eigen::Matrix3d& R, const Eigen::Vector3d& t) {
    std::cout << name << ": |R-R12| = " << (R - R12).norm() << "  |t/|t| - t12/|t12|| = "
              << (t.normalized() - tu).norm() << std::endl;
  };

  // Essential matrix convention of fivept_nister / eightpt
  essentials_t E5 = relative_pose::fivept_nister(ad);
  essential_t E8 = relative_pose::eightpt(ad);
  auto resid = [&](const Eigen::Matrix3d& E) {
    double a = 0, b = 0;
    for (size_t i = 0; i < f1.size(); i++) { a = std::max(a, std::abs(f1[i].dot(E * f2[i]))); b = std::max(b, std::abs(f2[i].dot(E * f1[i]))); }
    std::cout << "   max|f1^T E f2| = " << a << "   max|f2^T E f1| = " << b << std::endl;
  };
  std::cout << "fivept_nister: " << E5.size() << " solutions" << std::endl;
  for (auto& E : E5) resid(E);
  std::cout << "eightpt:" << std::endl; resid(E8);

  // extractPose (OpenCV recoverPose) + inversion as in cvPose12
  for (int transpose = 0; transpose < 2; transpose++) {
    essentials_t Es;
    for (auto& E : E5) Es.push_back(transpose ? Eigen::Matrix3d(E.transpose()) : E);
    cv::Mat R, t;
    int inl = extractPose(Es, pts1, pts2, cam, R, t);
    Eigen::Matrix3d R21; Eigen::Vector3d t21;
    cv::cv2eigen(R, R21); cv::cv2eigen(t, t21);
    std::cout << (transpose ? "extractPose(E^T)" : "extractPose(E)") << " inliers " << inl << std::endl;
    report("   inverted (R^T, -R^T t)", R21.transpose(), -R21.transpose() * t21);
    report("   as is", R21, t21);
  }

  // RANSAC problems
  auto run = [&](auto problem, double thr, const char* name) {
    using P = typename decltype(problem)::element_type;
    sac::Ransac<P> r; r.sac_model_ = problem; r.threshold_ = thr; r.max_iterations_ = 200;
    r.computeModel();
    std::cout << " (" << r.inliers_.size() << " inliers) ";
    report(name, r.model_coefficients_.template block<3, 3>(0, 0), r.model_coefficients_.col(3));
    return r.model_coefficients_;
  };
  using RP = sac_problems::relative_pose::CentralRelativePoseSacProblem;
  double thr = 1.0 - cos(atan(1.0 / f));
  run(std::make_shared<RP>(ad, RP::NISTER), thr, "RANSAC 5pt");
  run(std::make_shared<RP>(ad, RP::EIGHTPT), thr, "RANSAC 8pt");
  ad.setR12(R12);
  run(std::make_shared<sac_problems::relative_pose::TranslationOnlySacProblem>(ad), thr, "RANSAC 2pt");
  point_cloud::PointCloudAdapter ad3(c1, c2);
  transformation_t T3 = run(std::make_shared<sac_problems::point_cloud::PointCloudSacProblem>(ad3), 0.05, "RANSAC Arun");
  std::cout << "   Arun |t - t12| = " << (T3.col(3) - t12).norm() << std::endl;
  transformation_t T3n = point_cloud::threept_arun(ad3);
  report("Arun no RANSAC", T3n.block<3, 3>(0, 0), T3n.col(3));
  return 0;
}
