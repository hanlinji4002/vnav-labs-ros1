/*
 * @file pose_estimation.cpp
 * @brief Estimates the pose from frame to frame.
 */


#include <stdio.h>
#include <iostream>
#include <fstream>
#include <memory>
#include <deque>
#include <set>
#include <array>
#include <iomanip>
#include <algorithm>
#include <numeric>
#include <cmath>

#include <gflags/gflags.h>
#include <glog/logging.h>

#include <ros/ros.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <image_transport/image_transport.h>
#include <image_transport/subscriber_filter.h>
#include <sensor_msgs/image_encodings.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <geometry_msgs/PoseStamped.h>
#include <tf/tf.h>
#include <tf/transform_datatypes.h>
#include <tf_conversions/tf_eigen.h>
#include <tf/transform_broadcaster.h>
#include <nav_msgs/Odometry.h>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui/highgui.hpp>

#include "feature_tracker.h"
#include "sift_feature_tracker.h"
#include "orb_feature_tracker.h"
#include "surf_feature_tracker.h"
#include "fast_feature_tracker.h"

#include <Eigen/Eigen>

#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>

// OpenGV
#include <opengv/sac/Ransac.hpp>
#include <opengv/sac_problems/relative_pose/TranslationOnlySacProblem.hpp>
#include <opengv/sac_problems/relative_pose/CentralRelativePoseSacProblem.hpp>
#include <opengv/sac_problems/point_cloud/PointCloudSacProblem.hpp>
#include <opengv/relative_pose/CentralRelativeAdapter.hpp>
#include <opengv/relative_pose/methods.hpp>
#include <opengv/point_cloud/PointCloudAdapter.hpp>
#include <opengv/point_cloud/methods.hpp>

#include "lab6_utils.h"
#include "pose_estimation.h"

// ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
//  16.485 - Fall 2021  - Lab 6 coding assignment
// ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~  ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~
//
//  In this code, we ask you to use the following methods for motion estimation:
//  - Nister's 5 point algorithm (2D-2D correspondences)
//  - Longuet-Higgins 8 point algorithm (2D-2D correspondences)
//  - OpenGV's 2 point algorithm (2D-2D correspondences, known rotation)
//  - Arun's 3 point algorithm (3D-3D correspondences)
// ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~

// These are Google Flags (also known as gflags).
// Have a look at the provided roslaunch to see how to modify them on the fly.
// Feel free to use ROS parameters, or command-line flags if you prefer.
DEFINE_bool(use_ransac, true, "Use Random Sample Consensus.");
DEFINE_bool(scale_translation, true, "Whether to scale estimated translation to match ground truth scale");
DEFINE_int32(pose_estimator, 0,
             "Pose estimation algorithm, valid values are:"
             "0 for OpengGV's 5-point algorithm."
             "1 for OpengGV's 8-point algorithm."
             "2 for OpengGV's 2-point algorithm."
             "3 for Arun's 3-point method.");
DEFINE_string(log_file, "", "CSV file for the per-frame errors (empty: no file).");
DEFINE_double(ransac_px, 1.0, "RANSAC inlier threshold in pixels (2D-2D methods).");
DEFINE_double(ransac_m, 0.05, "RANSAC inlier threshold in meters (Arun 3D-3D).");
DEFINE_int32(ransac_iters, 1000, "Maximum RANSAC iterations.");
DEFINE_bool(sync_gt, true, "Interpolate the ground truth at the image time stamp.");
DEFINE_bool(show_matches, true, "Show the matches used by the estimator (green) and rejected (red).");
DEFINE_string(save_view, "", "Save the matches image of one frame to this file (empty: no file).");
DEFINE_double(save_view_stamp, 0.0, "Save the matches image of the first frame at or after this time stamp [s].");
DEFINE_int32(view_x, -1, "Screen position of the matches window (-1: let the window manager place it).");
DEFINE_int32(view_y, -1, "Screen position of the matches window.");
DEFINE_bool(refine, true, "Re-estimate the RANSAC model on all inliers (5pt/8pt: nonlinear, 2pt: least squares, Arun: Arun on all inliers).");

using namespace std;
using namespace cv::xfeatures2d;
namespace enc = sensor_msgs::image_encodings;

// Global definitions.
// Mono OpenGV RANSAC problems and adapters.
// See OpenGV examples on how to use:
// https://laurentkneip.github.io/opengv/page_how_to_use.html
using RansacProblem = opengv::sac_problems::relative_pose::CentralRelativePoseSacProblem;
using Adapter = opengv::relative_pose::CentralRelativeAdapter;
using RansacProblemGivenRot = opengv::sac_problems::relative_pose::TranslationOnlySacProblem;
using AdapterGivenRot = opengv::relative_pose::CentralRelativeAdapter;
using Adapter3D = opengv::point_cloud::PointCloudAdapter;
using RansacProblem3D = opengv::sac_problems::point_cloud::PointCloudSacProblem;

// Global variables. As a general coding style, global variables are followed
// by a trailing underscore (Google coding style).
std::unique_ptr<FeatureTracker> feature_tracker_;
ros::Publisher pub_pose_estimation_, pub_pose_gt_;
ros::Subscriber sub_cinfo_;
geometry_msgs::PoseStamped curr_pose_;
geometry_msgs::PoseStamped prev_pose_;

// See definition of CameraParams in lab6_utils.h
// We declare these global variables, and we assign values to them later in the main function
CameraParams camera_params_;
cv::Mat R_camera_body, t_camera_body;
cv::Mat T_camera_body;
geometry_msgs::Pose pose_camera_body;
tf::Transform transform_camera_body;

// Recent ground-truth camera poses, used to look up the pose at an image stamp
std::deque<std::pair<ros::Time, tf::Transform>> gt_buffer_;
// Per-frame values written to the log
std::ofstream log_;
ros::Time stamp_;
size_t num_matches_ = 0, num_inliers_ = 0;
std::vector<int> inliers_;  // inlier indices of the last RANSAC
double est_ms_ = 0.0;

/** @brief Ground-truth camera pose at time t (linear + slerp interpolation). */
bool gtPoseAt(const ros::Time& t, geometry_msgs::Pose* pose) {
  if (gt_buffer_.empty()) return false;
  auto it = std::lower_bound(gt_buffer_.begin(), gt_buffer_.end(), t,
      [](const std::pair<ros::Time, tf::Transform>& s, const ros::Time& x) { return s.first < x; });
  tf::Transform T;
  if (it == gt_buffer_.begin()) {
    T = it->second;
  } else if (it == gt_buffer_.end()) {
    T = gt_buffer_.back().second;  // newest odometry is older than the image
  } else {
    auto prev = std::prev(it);
    double a = (t - prev->first).toSec() / (it->first - prev->first).toSec();
    T.setOrigin(prev->second.getOrigin().lerp(it->second.getOrigin(), a));
    T.setRotation(prev->second.getRotation().slerp(it->second.getRotation(), a));
  }
  tf::poseTFToMsg(T, *pose);
  return true;
}

/** @brief RANSAC threshold on bearing vectors, 1 - cos(angle of ransac_px pixels). */
double bearingThreshold() {
  return 1.0 - std::cos(std::atan(FLAGS_ransac_px / camera_params_.K.at<double>(0, 0)));
}

/** @brief Runs OpenGV RANSAC on a problem, returns the model of the best sample
 *  (refined on all inliers if --refine and refine_ok). */
template <typename Problem>
bool runRansac(const std::shared_ptr<Problem>& problem, double threshold,
               opengv::transformation_t* T, bool refine_ok = true) {
  opengv::sac::Ransac<Problem> ransac;
  ransac.sac_model_ = problem;
  ransac.threshold_ = threshold;
  ransac.max_iterations_ = FLAGS_ransac_iters;
  if (!ransac.computeModel()) return false;
  *T = ransac.model_coefficients_;
  if (FLAGS_refine && refine_ok) problem->optimizeModelCoefficients(ransac.inliers_, ransac.model_coefficients_, *T);
  inliers_ = ransac.inliers_;
  num_inliers_ = inliers_.size();
  return true;
}

/** @brief Translation (unit) with known R from many matches: least squares on
 *  t . (f1 x R f2) = 0, sign so that most points are in front of camera 1. */
Eigen::Vector3d translationGivenRotation(const opengv::bearingVectors_t& f1,
                                         const opengv::bearingVectors_t& f2,
                                         const Eigen::Matrix3d& R, const std::vector<int>& idx) {
  Eigen::MatrixXd A(idx.size(), 3);
  for (size_t k = 0; k < idx.size(); k++) A.row(k) = f1[idx[k]].cross(R * f2[idx[k]]).transpose();
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeFullV);
  Eigen::Vector3d t = svd.matrixV().col(2);
  // depth in camera 1: d1 (f1 x Rf2) = t x Rf2
  int votes = 0;
  for (int i : idx) {
    Eigen::Vector3d Rf2 = R * f2[i];
    votes += (t.cross(Rf2).dot(f1[i].cross(Rf2)) > 0) ? 1 : -1;
  }
  return votes < 0 ? Eigen::Vector3d(-t) : t;
}

/** @brief recoverPose gives the pose of camera 1 in camera 2, invert it to camera 2 in camera 1. */
geometry_msgs::Pose cvPose12(const cv::Mat& R21, const cv::Mat& t21) {
  cv::Mat R12 = R21.t();
  cv::Mat t12 = -R12 * t21;
  return cv2Pose(R12, t12);
}


void poseCallbackTesse(const nav_msgs::Odometry::ConstPtr& msg){
  // This function takes a message from the simulator of type nav_msgs::Odometry,
  // and use it to update the ground-truth pose of the drone's camera frame.
  // 
  // Note that the simulator provides the pose of the drone's body frame,
  // Therefore, we need to use the fixed transformation from the drone's camera
  // to the drone's camera to obtain the pose of the drone's camera frame.
  // 
  // In math, we want to get T_{camera}^W, but the msg provides T_{body}^W,
  // so we should do T_{camera}^W = T_{body}^W * T_{camera}^{body} to get the 
  // drone's camera pose.

  // This is T_{body}^W
  curr_pose_.pose = msg->pose.pose;

  // Convert pose message to tf::Transform
  tf::Transform current_pose;
  tf::poseMsgToTF(curr_pose_.pose, current_pose);

  // Perform the coordinate transform T_{camera}^W = T_{body}^W * T_{camera}^{body}
  // and convert to pose message
  tf::poseTFToMsg(current_pose * transform_camera_body, curr_pose_.pose);

  // Keep the last 5 s of camera poses for gtPoseAt
  gt_buffer_.emplace_back(msg->header.stamp, current_pose * transform_camera_body);
  while (gt_buffer_.front().first < msg->header.stamp - ros::Duration(5.0)) gt_buffer_.pop_front();

  // publish the converted pose message so we can visualize in rViz
  curr_pose_.header.frame_id = "world";
  pub_pose_gt_.publish(curr_pose_);
}

/**
 * @brief      Compute 3D bearing vectors from pixel points
 *
 * @param[in]  pts1              Feature correspondences from camera 1
 * @param[in]  pts2              Feature correspondences from camera 2
 * @param      bearing_vector_1  Bearing vector to pts1 in camera 1
 * @param      bearing_vector_2  Bearing vector to pts2 in camera 2
 */
void calibrateKeypoints(const std::vector<cv::Point2f>& pts1,
                        const std::vector<cv::Point2f>& pts2,
                        opengv::bearingVectors_t& bearing_vector_1,
                        opengv::bearingVectors_t& bearing_vector_2) {
    //
    // For this part, we perform:
    //   1. Use the function cv::undistortPoints to rectify the keypoints.
    //   2. Return the bearing vectors for each keypoint.
    //

    std::vector<cv::Point2f> points1_rect, points2_rect;
    cv::undistortPoints(pts1, points1_rect, camera_params_.K, camera_params_.D);
    cv::undistortPoints(pts2, points2_rect, camera_params_.K, camera_params_.D);

    for (auto const& pt: points1_rect){
      opengv::bearingVector_t bearing_vector(pt.x, pt.y, 1); // focal length is 1 after undistortion
      bearing_vector_1.push_back(bearing_vector.normalized());
    }

    for (auto const& pt: points2_rect){
      opengv::bearingVector_t bearing_vector(pt.x, pt.y, 1); // focal length is 1 after undistortion
      bearing_vector_2.push_back(bearing_vector.normalized());
    }
}

/**
 * @brief      Update pose estimate using previous absolue pose and estimated relative pose
 *
 * @param[in]  prev_pose         ground-truth absolute pose of previous frame
 * @param[in]  relative_pose     estimated relative pose between current frame and previous frame
 * @param      output            estimated absolute pose of current frame
 */
void updatePoseEstimate(geometry_msgs::Pose const& prev_pose, geometry_msgs::Pose const& relative_pose, geometry_msgs::Pose& output) {
  tf::Transform prev, relative;
  tf::poseMsgToTF(prev_pose, prev);
  tf::poseMsgToTF(relative_pose, relative);
  tf::poseTFToMsg(prev*relative, output);
}

/**
 * @brief      Given an estimated translation up to scale, return an absolute translation with correct scale using ground truth
 *
 * @param[in]  prev_pose         ground-truth absolute pose of previous frame
 * @param[in]  curr_pose         ground-truth absolute pose of current frame
 * @param      translation       estimated translation between current frame and previous frame
 */
void scaleTranslation(geometry_msgs::Point& translation, geometry_msgs::PoseStamped const& prev_pose, geometry_msgs::PoseStamped const& curr_pose) {
  if (!FLAGS_scale_translation) return;
  tf::Transform prev, curr;
  tf::poseMsgToTF(prev_pose.pose, prev);
  tf::poseMsgToTF(curr_pose.pose, curr);
  tf::Transform const relative_pose = prev.inverseTimes(curr);
  double const translation_scale = relative_pose.getOrigin().length();
  if (isnan(translation_scale) || isinf(translation_scale)) {
    ROS_WARN("Failed to scale translation");
    return;
  }
  double const old_scale = sqrt(pow(translation.x, 2) + pow(translation.y, 2) + pow(translation.z, 2));
  translation.x *= translation_scale / old_scale;
  translation.y *= translation_scale / old_scale;
  translation.z *= translation_scale / old_scale;
}


/** @brief     (TODO) Compute Relative Pose Error (RPE) in translation and rotation.
    @param[in] gt_t_prev_frame ground-truth transform for previous frame.
    @param[in] gt_t_curr_frame ground-truth transform for current frame.
    @param[in] est_t_prev_frame estimated transform for previous frame.
    @param[in] est_t_curr_frame estimated transform for current frame.
*/
void evaluateRPE(const tf::Transform& gt_t_prev_frame,
                 const tf::Transform& gt_t_curr_frame,
                 const tf::Transform& est_t_prev_frame,
                 const tf::Transform& est_t_curr_frame) {

  // ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
  //  DELIVERABLE 4 (Part 2) | Evaluate Relative Pose Error (RPE)
  // ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~  ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~
  //
  // For this part, you will need to:
  //   1. Follow the equations given in the README to compute the relative pose
  //     error at each time frame
  //   2. Print the error in translation and rotation.
  //   3. For plotting the statics, you might want to log the errors in a .txt or .csv file
  //
  // Hint: You might find tf::vectorTFToEigen and tf::matrixTFToEigen helpful

  tf::Transform const est_relative_pose = est_t_prev_frame.inverseTimes(est_t_curr_frame);
  tf::Transform const gt_relative_pose = gt_t_prev_frame.inverseTimes(gt_t_curr_frame);

  // ***************************** begin solution *****************************
  Eigen::Matrix3d R_gt, R_est;
  Eigen::Vector3d t_gt, t_est;
  tf::matrixTFToEigen(gt_relative_pose.getBasis(), R_gt);
  tf::matrixTFToEigen(est_relative_pose.getBasis(), R_est);
  tf::vectorTFToEigen(gt_relative_pose.getOrigin(), t_gt);
  tf::vectorTFToEigen(est_relative_pose.getOrigin(), t_est);

  // Rotation: chordal distance, and the same error as an angle (||.||_F = 2 sqrt(2) sin(theta/2))
  double const rot_err = (R_gt - R_est).norm();
  double const rot_deg = 2.0 * std::asin(std::min(1.0, rot_err / (2.0 * std::sqrt(2.0)))) * 180.0 / M_PI;

  // Translation: unit vectors (scale-free), and in meters
  double const gt_norm = t_gt.norm(), est_norm = t_est.norm();
  double const tran_unit = (gt_norm > 1e-9 && est_norm > 1e-9)
      ? (t_gt / gt_norm - t_est / est_norm).norm() : std::nan("");
  double const tran_m = (t_gt - t_est).norm();

  printf("RPE  rot %.5f (%.3f deg)  tran %.4f (unit)  %.4f m  inliers %zu/%zu\n",
         rot_err, rot_deg, tran_unit, tran_m, num_inliers_, num_matches_);
  if (log_.is_open()) {
    log_ << std::fixed << std::setprecision(6) << stamp_.toSec() << "," << num_matches_ << ","
         << num_inliers_ << "," << rot_err << "," << rot_deg << "," << tran_unit << ","
         << tran_m << "," << gt_norm << "," << est_ms_ << std::endl;
  }
  // ***************************** end solution *****************************

}

/** @brief (TODO) This function is called when a new image is published. This is
 *   where all the magic happens for this lab
 *  @param[in]  rgb_msg    RGB Camera message
 *  @param[in]  depth_msg  Depth Camera message
 */
void cameraCallback(const sensor_msgs::ImageConstPtr &rgb_msg, const sensor_msgs::ImageConstPtr &depth_msg) {
  // ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
  //  DELIVERABLE 4-5 | A Suite of Methods for Motion Estimation
  // ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~  ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~ ~
  //
  // For this part, you will need to:
  //   1. (Deliverable 4) 2D-2D Correspondences
  //     - 5 point Nister (with RANSAC)
  //     - 8 point Longuet-Higgins (with RANSAC)
  //     - 2 point OpenGV (with RANSAC)
  //   2. (Deliverable 5) 3D-3D Correspondences
  //     - 3 point Arun (with and without RANSAC)
  // ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
  cv::Mat bgr, depth;

  try {
    // Convert ROS msg type to OpenCV image type.
    bgr = cv_bridge::toCvShare(rgb_msg, "bgr8")->image;
    depth = cv_bridge::toCvShare(depth_msg, depth_msg->encoding)->image;
  } catch (cv_bridge::Exception &e) {
    ROS_ERROR("Could not convert rgb or depth images.");
    return;
  }
  // Depth in millimeters (16UC1) -> meters as float, the code below reads floats
  if (depth.type() == CV_16UC1) depth.convertTo(depth, CV_32FC1, 1e-3);

  // Ground truth at the image time, not the latest odometry message
  stamp_ = rgb_msg->header.stamp;
  if (FLAGS_sync_gt && !gtPoseAt(stamp_, &curr_pose_.pose)) {
    ROS_WARN_THROTTLE(1.0, "No ground-truth pose yet, skipping image.");
    return;
  }

  // for drawing
  cv::Mat view = bgr.clone();

  // cv::imshow("view", view);

  // The static keyword makes this variable to be created only once.
  // Therefore, this line of code will only be evaluated the first time
  // cameraCallback is called, but never again.
  // Nevertheless, the variable `prev_image` will continue to be available.
  // store images from previous time step
  static cv::Mat prev_bgr = bgr.clone();
  static cv::Mat prev_depth = depth.clone();

  // First frame: nothing to compare with yet
  static bool first_frame = true;
  if (first_frame) {
    first_frame = false;
    prev_pose_ = curr_pose_;
    return;
  }

  // Track features returns the 2D-2D matches between images
  // in pixels (pixel coords in image 1 -> pixel coords in image 2).
  std::pair<std::vector<cv::KeyPoint>, std::vector<cv::KeyPoint>> matched_kp_1_kp_2;
  feature_tracker_->trackFeatures(prev_bgr, bgr, &matched_kp_1_kp_2);

  int N = matched_kp_1_kp_2.first.size();
  std::vector<cv::Point2f> pts1, pts2;

  cv::KeyPoint::convert(matched_kp_1_kp_2.first, pts1);
  cv::KeyPoint::convert(matched_kp_1_kp_2.second, pts2);

  // Drop repeated pairs (SIFT puts several keypoints at one spot): a sample with two equal
  // pairs is degenerate and could make OpenGV's 5-point root finder loop forever
  std::set<std::array<float, 4>> seen;
  std::vector<cv::Point2f> u1, u2;
  for (int i = 0; i < N; i++) {
    if (seen.insert({pts1[i].x, pts1[i].y, pts2[i].x, pts2[i].y}).second) {
      u1.push_back(pts1[i]);
      u2.push_back(pts2[i]);
    }
  }
  std::cout << "Matched " << N << " keypoints, " << N - u1.size() << " repeated pairs dropped" << std::endl;
  pts1.swap(u1);
  pts2.swap(u2);
  N = pts1.size();

  // (TODO) undistort the image keypoints and convert them to bearing vectors 
  // using camera intrinsics
  // Use the calibrateKeypoints function defined
  // Store the results in bearing_vector_1 and bearing_vector_2 defined here.
  opengv::bearingVectors_t bearing_vector_1, bearing_vector_2;
  // ***************************** begin solution *****************************
  calibrateKeypoints(pts1, pts2, bearing_vector_1, bearing_vector_2);
  num_matches_ = N;
  inliers_.clear();
  num_inliers_ = N;  // methods without RANSAC use every match
  cv::TickMeter timer;
  timer.start();
  // ***************************** end solution *****************************

  // We create the central relative adapter, have a look at OpenGV's
  // documentation to understand how this class works.
  Adapter adapter_mono (bearing_vector_1, bearing_vector_2);

  // (TODO) Compute the pose estimate using the different techniques
  // here. You should fill the variable `pose_estimate` with your pose
  // estimation.
  geometry_msgs::PoseStamped pose_estimation;
  tf::poseTFToMsg(tf::Pose::getIdentity(), pose_estimation.pose);

  // initialize a relative pose estimate, you will update relative_pose_estimate using the following algorithms
  geometry_msgs::Pose relative_pose_estimate = pose_estimation.pose;

  std::vector<int> cloud_idx;  // Arun: match index of each 3D point pair
  switch(FLAGS_pose_estimator) {
  case 0: {
    // *********************************************************************************
    // ******************************** 5-point Method *********************************
    // *********************************************************************************

    // First, ensure we have the minimal number of correspondences to compute the relative pose.
    static constexpr size_t min_nr_of_correspondences = 5;
    if (adapter_mono.getNumberCorrespondences() >= min_nr_of_correspondences) {
      if (!FLAGS_use_ransac) {
        // Without RANSAC [OPTIONAL]
        // Consider using the "extractPose" function provided to obtain inliers, rotation, and translation

        // ***************************** begin solution *****************************
        // Nister on all matches (least squares null space), then pick the E with most points in front
        opengv::essentials_t Es = opengv::relative_pose::fivept_nister(adapter_mono);
        for (auto& E : Es) E.transposeInPlace();  // OpenGV: f1^T E f2 = 0, OpenCV: p2^T E p1 = 0
        cv::Mat R, t;
        num_inliers_ = extractPose(Es, pts1, pts2, camera_params_, R, t);
        if (!R.empty()) relative_pose_estimate = cvPose12(R, t);
        // ***************************** end solution *****************************
      } else {
        // (TODO) With RANSAC
        // Consider using ``eigen2Pose`` to convert the solution of ransac to ``relative_pose_estimate``

        // ***************************** begin solution *****************************
        auto problem = std::make_shared<RansacProblem>(adapter_mono, RansacProblem::NISTER);
        opengv::transformation_t T;
        if (runRansac(problem, bearingThreshold(), &T)) relative_pose_estimate = eigen2Pose(T);
        // ***************************** end solution *****************************
      }
    } else {
      ROS_WARN("Not enough correspondences to compute pose estimation using"
               " Nister's algorithm.");
    }
    break;
  }
  case 1: {
    // *********************************************************************************
    // ******************************** 8-point Method *********************************
    // *********************************************************************************

    static constexpr size_t min_nr_of_correspondences = 8;

    if (adapter_mono.getNumberCorrespondences() >= min_nr_of_correspondences) {
      if (!FLAGS_use_ransac) {
        // Without RANSAC [OPTIONAL]
        // Consider using the "extractPose" function provided to obtain inliers, rotation, and translation
        // Consider using "cv2Pose(Rmat, tmat)" to recover the rotation Rmat and translation tmat

        // ***************************** begin solution *****************************
        opengv::essentials_t Es{opengv::relative_pose::eightpt(adapter_mono).transpose()};  // to OpenCV convention
        cv::Mat R, t;
        num_inliers_ = extractPose(Es, pts1, pts2, camera_params_, R, t);
        if (!R.empty()) relative_pose_estimate = cvPose12(R, t);
       // ***************************** end solution *****************************
      } else {
        // (TODO) With RANSAC
        // Consider using ``eigen2Pose`` to convert the solution of ransac to ``relative_pose_estimate``


        // ***************************** begin solution *****************************
        auto problem = std::make_shared<RansacProblem>(adapter_mono, RansacProblem::EIGHTPT);
        opengv::transformation_t T;
        if (runRansac(problem, bearingThreshold(), &T)) relative_pose_estimate = eigen2Pose(T);
        // ***************************** end solution *****************************
      }
    } else {
      ROS_WARN("Not enough correspondences to compute pose estimation using"
               " Longuet-Higgins' algorithm.");
    }
    break;
  }
  case 2: {
    // *********************************************************************************
    // ******************************** 2-point Method *********************************
    // *********************************************************************************

    static constexpr size_t min_nr_of_correspondences = 2;
    if (adapter_mono.getNumberCorrespondences() >= min_nr_of_correspondences) {
      
      // Obtain the rotation part from ground-truth
      tf::Transform curr_frame, prev_frame;
      tf::poseMsgToTF(curr_pose_.pose, curr_frame);
      tf::poseMsgToTF(prev_pose_.pose, prev_frame);
      Eigen::Matrix3d rotation;
      tf::matrixTFToEigen(prev_frame.inverseTimes(curr_frame).getBasis(), rotation);
      adapter_mono.setR12(rotation);

      // We only estimate the translation part
      if (!FLAGS_use_ransac) {
        // Without RANSAC (OPTIONAL)
        // ***************************** begin solution *****************************
        std::vector<int> all(N);
        std::iota(all.begin(), all.end(), 0);
        opengv::transformation_t T;
        T << rotation, translationGivenRotation(bearing_vector_1, bearing_vector_2, rotation, all);
        relative_pose_estimate = eigen2Pose(T);
        // ***************************** end solution *****************************
      } else {
        // (TODO) With RANSAC
        // ***************************** begin solution *****************************
        auto problem = std::make_shared<RansacProblemGivenRot>(adapter_mono);
        opengv::transformation_t T;
        // OpenGV's nonlinear refinement would also change the known R: least squares on t instead
        if (runRansac(problem, bearingThreshold(), &T, false)) {
          if (FLAGS_refine) T.col(3) = translationGivenRotation(bearing_vector_1, bearing_vector_2, rotation, inliers_);
          relative_pose_estimate = eigen2Pose(T);
        }
        // ***************************** end solution *****************************
      }
    } else {
      ROS_WARN("Not enough correspondences to estimate relative translation using 2pt algorithm.");
    }
    break;
  }
  case 3: {
    // *********************************************************************************
    // ******************************** 3-point Method *********************************
    // *********************************************************************************

    // Scale the bearing vectors to point clouds, by querying the depth values of each keypoint
    for (int i=0; i<N; i++) {

      // Use the pixel locations of the keypoints to query depth in the depth image  
      double d1 = double( prev_depth.at<float>(std::floor(pts1[i].y), std::floor(pts1[i].x)) ) ;
      double d2 = double( depth.at<float>(std::floor(pts2[i].y), std::floor(pts2[i].x)) ) ;

      // Normalize the bearing vectors such that the last entry is 1
      bearing_vector_1[i] /= bearing_vector_1[i](2,0);
      bearing_vector_2[i] /= bearing_vector_2[i](2,0);

      // Scale the bearing vectors so that the last entry is equal to depth
      bearing_vector_1[i] *= d1;
      bearing_vector_2[i] *= d2;
    }

    // OpenGV PointCloud 3D-3D Adapter (only points with a valid depth in both frames)
    opengv::points_t cloud_1, cloud_2;
    for (auto i = 0ul; i < bearing_vector_1.size(); i++) {
      double const d1 = bearing_vector_1[i](2), d2 = bearing_vector_2[i](2);
      if (!(std::isfinite(d1) && std::isfinite(d2) && d1 > 0 && d2 > 0)) continue;
      cloud_1.push_back(bearing_vector_1[i]);
      cloud_2.push_back(bearing_vector_2[i]);
      cloud_idx.push_back(i);
    }
    num_matches_ = num_inliers_ = cloud_1.size();

    Adapter3D adapter_3d(cloud_1, cloud_2);

    static constexpr int min_nr_of_correspondences = 3; 
    if (adapter_3d.getNumberCorrespondences() >= min_nr_of_correspondences) {
      if (!FLAGS_use_ransac){
        // Without RANSAC (Optional)
        // ***************************** begin solution *****************************
        relative_pose_estimate = eigen2Pose(opengv::point_cloud::threept_arun(adapter_3d));
        // ***************************** end solution *****************************
      } else{
        // (TODO) With RANSAC
        // ***************************** begin solution *****************************
        auto problem = std::make_shared<RansacProblem3D>(adapter_3d);
        opengv::transformation_t T;
        if (runRansac(problem, FLAGS_ransac_m, &T)) relative_pose_estimate = eigen2Pose(T);
        // ***************************** end solution *****************************
      }
    } else {
      ROS_WARN("Not enough correspondences to estimate absolute transform using Arun's 3pt algorithm.");
    }
    break;
  }
  default: {
    ROS_ERROR("Wrong pose_estimator flag!");
  }
  }
  timer.stop();
  est_ms_ = timer.getTimeMilli();

  // Matches on the current image, previous -> current position: green = used (RANSAC inliers), red = rejected
  if (FLAGS_show_matches || !FLAGS_save_view.empty()) {
    std::vector<bool> used(N, false);
    auto mark = [&](int k) { int i = FLAGS_pose_estimator == 3 ? cloud_idx[k] : k; if (i < N) used[i] = true; };
    if (FLAGS_use_ransac) {
      for (int k : inliers_) mark(k);
    } else {
      int n = FLAGS_pose_estimator == 3 ? cloud_idx.size() : N;
      for (int k = 0; k < n; k++) mark(k);
    }
    for (int i = 0; i < N; i++) {
      cv::Scalar color = used[i] ? cv::Scalar(0, 210, 0) : cv::Scalar(0, 0, 255);
      cv::line(view, pts1[i], pts2[i], color, 1, cv::LINE_AA);
      cv::circle(view, pts2[i], 2, color, -1, cv::LINE_AA);
    }
    static const char* names[] = {"5-point", "8-point", "2-point", "Arun 3-point"};
    char text[128];
    snprintf(text, sizeof(text), "%s %s: %d of %d matches used", names[FLAGS_pose_estimator % 4],
             FLAGS_use_ransac ? "+ RANSAC" : "(no RANSAC)", int(std::count(used.begin(), used.end(), true)), N);
    cv::rectangle(view, cv::Point(0, 0), cv::Point(view.cols, 28), cv::Scalar(40, 40, 40), -1);
    cv::putText(view, text, cv::Point(8, 20), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
    if (FLAGS_show_matches) {
      cv::imshow("pose_estimation: matches", view);
      static bool placed = false;
      if (!placed && FLAGS_view_x >= 0) cv::moveWindow("pose_estimation: matches", FLAGS_view_x, FLAGS_view_y);
      placed = true;
    }
    static bool view_saved = false;
    if (!view_saved && !FLAGS_save_view.empty() && stamp_.toSec() >= FLAGS_save_view_stamp) {
      cv::imwrite(FLAGS_save_view, view);
      view_saved = true;
    }
  }

  // scale the relative pose estimate (for 5-pt, 2-pt and 8-pt, the translation is up to scale)
  if (FLAGS_pose_estimator < 3) {
    scaleTranslation(relative_pose_estimate.position, prev_pose_, curr_pose_);
  }

  // pose estimate w.r.t. ground truth
  updatePoseEstimate(prev_pose_.pose, relative_pose_estimate, pose_estimation.pose);

  // Compute tf::Transform in order to do actual pose operations.
  tf::Transform gt_t_prev_frame, gt_t_curr_frame;
  tf::Transform est_t_prev_frame, est_t_curr_frame;
  tf::poseMsgToTF(pose_estimation.pose, est_t_curr_frame);
  tf::poseMsgToTF(curr_pose_.pose, gt_t_curr_frame);
  tf::poseMsgToTF(prev_pose_.pose, est_t_prev_frame);
  tf::poseMsgToTF(prev_pose_.pose, gt_t_prev_frame);

  // Evaluate pose errors
  evaluateRPE(gt_t_prev_frame, gt_t_curr_frame,est_t_prev_frame,est_t_curr_frame);

  // (TODO) Now, publish your estimated pose here. Since your pose estimate is
  // relative to the previous frame, use the ground-truth pose of the previous
  // frame to publish your pose_estimate in world frame. This will allow you to
  // see how far away is your estimate from the ground-truth one in Rviz.
  // Remember to subscirbe to the right topic in Rviz. Make this abosolute pose
  pose_estimation.header.frame_id = "world";
  pose_estimation.header.stamp = stamp_;
  pub_pose_estimation_.publish(pose_estimation);

  // Save for next iteration
  prev_bgr = bgr.clone();
  prev_depth = depth.clone();
  prev_pose_ = curr_pose_;
}

/**
 * @function main
 * @brief Main function
 */
int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);
  google::ParseCommandLineFlags(&argc, &argv, true);
  google::InstallFailureSignalHandler();

  ros::init(argc, argv, "keypoint_trackers");
  ros::NodeHandle local_nh("~");

  // populate camera intrinsics and distortion
  camera_params_.K = cv::Mat::zeros(3, 3, CV_64F);
  camera_params_.K.at<double>(0,0) = 415.69219381653056;
  camera_params_.K.at<double>(1,1) = 415.69219381653056;
  camera_params_.K.at<double>(0,2) = 360.0;
  camera_params_.K.at<double>(1,2) = 240.0;
  camera_params_.D = cv::Mat::zeros(cv::Size(5,1),CV_64F);

  // Constant extrinsics of the camera wrt the body, T_{camera}^{body}
  T_camera_body = cv::Mat::zeros(cv::Size(4,4),CV_64F);
  T_camera_body.at<double>(0,2) = 1.0;
  T_camera_body.at<double>(1,0) = -1.0;
  T_camera_body.at<double>(1,3) = 0.05;
  T_camera_body.at<double>(2,1) = -1.0;
  T_camera_body.at<double>(3,3) = 1.0;
  // convert to geometry_msgs::Pose
  R_camera_body = T_camera_body(cv::Range(0,3),cv::Range(0,3));
  t_camera_body = T_camera_body(cv::Range(0,3),cv::Range(3,4));
  pose_camera_body = cv2Pose(R_camera_body,t_camera_body);
  // convert to tf transform
  tf::poseMsgToTF(pose_camera_body, transform_camera_body);

  feature_tracker_.reset(new SiftFeatureTracker());
  // Video mode (no key wait per frame), only the inlier window of Lab 5 or none
  // Video mode (no key wait per frame); the Lab 5 windows stay closed, this node shows its own matches
  feature_tracker_->setVisualization(false, "", "<none>");

  if (!FLAGS_log_file.empty()) {
    log_.open(FLAGS_log_file);
    log_ << "stamp,matches,inliers,rot_err,rot_deg,tran_unit,tran_m,gt_step_m,est_ms" << std::endl;
  }

  // Subscribe to drone pose estimation (large queue: gtPoseAt needs every message).
  auto pose_sub = local_nh.subscribe("/ground_truth_pose", 1000, poseCallbackTesse);

  // Subscribe to rgb and depth images.
  image_transport::ImageTransport it(local_nh);
  image_transport::SubscriberFilter sf_rgb(it, "/rgb_images_topic", 1);
  image_transport::SubscriberFilter sf_depth(it, "/depth_images_topic", 1);

  typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, sensor_msgs::Image> MySyncPolicy;
  message_filters::Synchronizer<MySyncPolicy> sync(MySyncPolicy(10), sf_rgb, sf_depth);
  sync.registerCallback(cameraCallback);

  // Advertise drone pose.
  pub_pose_gt_ = local_nh.advertise<geometry_msgs::PoseStamped>("/gt_camera_pose", 1);
  pub_pose_estimation_ = local_nh.advertise<geometry_msgs::PoseStamped>("/camera_pose", 1);

  while (ros::ok()) {
    ros::spinOnce();
    cv::waitKey(1);
  }
  cv::destroyAllWindows();

  return EXIT_SUCCESS;
}
