// Local regression checks. MIT, matching the detector package.
#include <array>
#include <vector>
#include <limits>
#include <stdexcept>
#include "armor_detector_opencv/detector.hpp"
#include "armor_detector_opencv/pnp_solver.hpp"
#include "gtest/gtest.h"
#include "opencv2/calib3d.hpp"

using rm_auto_aim::Armor;
using rm_auto_aim::ArmorType;
using rm_auto_aim::Detector;
using rm_auto_aim::Light;

TEST(RealPnP, DistortedSmallArmorReturnsOpticalMeters)
{
  const std::array<double, 9> k = {1800, 0, 1544, 0, 1805, 1032, 0, 0, 1};
  const std::vector<double> d = {-0.08, 0.15, 0.0002, -0.0002, -0.05};
  const cv::Mat rotation = (cv::Mat_<double>(3, 3) << 0, -1, 0, 0, 0, -1, 1, 0, 0);
  cv::Mat rvec;
  cv::Rodrigues(rotation, rvec);
  const std::vector<cv::Point3f> points = {
    {0, .0675f, -.0275f}, {0, .0675f, .0275f},
    {0, -.0675f, .0275f}, {0, -.0675f, -.0275f}};
  rm_auto_aim::PnPSolver solver(k, d);
  for (double z : {1.0, 2.0, 3.0}) {
    const cv::Mat expected = (cv::Mat_<double>(3, 1) << .15, -.08, z);
    std::vector<cv::Point2f> image;
    cv::projectPoints(points, rvec, expected, cv::Mat(3, 3, CV_64F, const_cast<double *>(k.data())), d, image);
    Armor armor;
    armor.type = ArmorType::SMALL;
    armor.left_light.bottom = image[0]; armor.left_light.top = image[1];
    armor.right_light.top = image[2]; armor.right_light.bottom = image[3];
    cv::Mat solved_r, solved_t;
    ASSERT_TRUE(solver.solvePnP(armor, solved_r, solved_t));
    EXPECT_NEAR(cv::norm(solved_t - expected), 0, 0.002);
  }
}

TEST(RealColors, BothAllowsEachColorButNeverMixedPairs)
{
  Detector detector(160, 2, {0.1, 0.4, 40}, {0.7, 0.8, 3.2, 3.2, 5.5, 35});
  Light left(cv::RotatedRect({100, 100}, {10, 55}, 0));
  Light right(cv::RotatedRect({235, 100}, {10, 55}, 0));
  left.color = rm_auto_aim::RED; right.color = rm_auto_aim::BLUE;
  EXPECT_TRUE(detector.matchLights({left, right}).empty());
  right.color = rm_auto_aim::RED;
  EXPECT_EQ(detector.matchLights({left, right}).size(), 1u);
  left.color = right.color = rm_auto_aim::BLUE;
  EXPECT_EQ(detector.matchLights({left, right}).size(), 1u);
  detector.detect_color = rm_auto_aim::RED;
  EXPECT_TRUE(detector.matchLights({left, right}).empty());
}

TEST(PhonePnP, UserScreenGeometry110By60ReturnsOpticalMeters)
{
  const std::array<double, 9> k = {1800, 0, 1544, 0, 1805, 1032, 0, 0, 1};
  const std::vector<double> d = {-0.08, 0.15, 0.0002, -0.0002, -0.05};
  const cv::Mat rotation = (cv::Mat_<double>(3, 3) << 0, -1, 0, 0, 0, -1, 1, 0, 0);
  cv::Mat rvec;
  cv::Rodrigues(rotation, rvec);
  const std::vector<cv::Point3f> points = {
    {0, .055f, -.030f}, {0, .055f, .030f},
    {0, -.055f, .030f}, {0, -.055f, -.030f}};
  rm_auto_aim::PnPSolver solver(k, d, 110.0, 60.0);
  for (double z : {0.5, 1.0, 2.0}) {
    const cv::Mat expected = (cv::Mat_<double>(3, 1) << .08, -.04, z);
    std::vector<cv::Point2f> image;
    cv::projectPoints(points, rvec, expected, cv::Mat(3, 3, CV_64F, const_cast<double *>(k.data())), d, image);
    Armor armor;
    armor.type = ArmorType::SMALL;
    armor.left_light.bottom = image[0]; armor.left_light.top = image[1];
    armor.right_light.top = image[2]; armor.right_light.bottom = image[3];
    cv::Mat solved_r, solved_t;
    ASSERT_TRUE(solver.solvePnP(armor, solved_r, solved_t));
    EXPECT_NEAR(cv::norm(solved_t - expected), 0, 0.002);
  }
}

TEST(PhonePnP, RejectsInvalidScreenGeometry)
{
  const std::array<double, 9> k = {1000, 0, 640, 0, 1000, 360, 0, 0, 1};
  const std::vector<double> d(5, 0.0);
  EXPECT_THROW(rm_auto_aim::PnPSolver(k, d, 0, 60), std::invalid_argument);
  EXPECT_THROW(rm_auto_aim::PnPSolver(k, d, 110, std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
}
