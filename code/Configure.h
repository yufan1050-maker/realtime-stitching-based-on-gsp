
#define DP_NO_LOG
#define ASSESSMENT

#ifndef __UglyMan_Stitching__Configure__
#define __UglyMan_Stitching__Configure__

#include "./Debugger/ErrorController.h"

#include <fstream>
#include <iostream>
#include <set>
#include <string>
#include <vector>

#ifdef _WIN32
#include "Util/dirent_win.h"
#endif
#include <algorithm>
#include <direct.h>
using namespace std;

#include "opencv2/core/core.hpp"
#include "opencv2/highgui/highgui.hpp"
#include "opencv2/imgproc/imgproc.hpp"
using namespace cv;
#include "opencv2/ximgproc.hpp"

#include <Eigen/IterativeLinearSolvers>
#include <Eigen/SVD>
#include <Eigen/Sparse>
#include <opencv2/dnn.hpp>
#include <opencv2/dnn/layer.details.hpp>
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <unsupported/Eigen/SparseExtra>

using namespace Eigen;

using namespace cv::dnn;

/******************************/
/******* you may adjust *******/
/******************************/
enum TYPE {
  GSP = 0,
  GES_GSP,
};
const int RUN_WAY = 1;              // 0:getparameter  1:runblending
extern int have_read_mesh;          // 0:no  1:yes
constexpr int RUN_TYPE = TYPE::GSP; // 0:GSP 1:GES-GSP

constexpr int RECORD_Q_MAX = 100; // 比如保存画面 100帧缓冲

const string TXT_NAME = "-STITCH-GRAPH.txt";

/*** data setting ***/
const int GRID_SIZE =
    40; // 网格大小，大小的改变会影响整体的曲线的保真度和变形程度
const int DOWN_SAMPLE_IMAGE_SIZE = 1920 * 1080;
// Contour length/image shortest edge ratio
constexpr double CONTENT_LENGTH_THRESHOLD = 0.15;

// HED threshold
constexpr double HED_THRESHOLD = 0.5;
constexpr int threshold_value = 120;

// HED path
const string MODEL_CONFIG = R"(.\Code\model\deploy.prototxt)";
const string MODEL_BIN = R"(.\Code\model\hed_pretrained_bsds.caffemodel)";

/*** APAP ***/
constexpr double APAP_GAMMA = 0.0015;
constexpr double APAP_SIGMA = 8.5;

/*** matching method ***/
const string FEATURE_RATIO_TEST_THRESHOLD_STRING = "15e-1"; // 15*10^-1=1.5
const double FEATURE_RATIO_TEST_THRESHOLD =
    atof(FEATURE_RATIO_TEST_THRESHOLD_STRING.c_str());

/*** homography based ***/
constexpr double GLOBAL_HOMOGRAPHY_MAX_INLIERS_DIST = 5.;
constexpr double LOCAL_HOMOGRAPHY_MAX_INLIERS_DIST = 3.;
constexpr int LOCAL_HOMOGRAPHY_MIN_FEATURES_COUNT = 40;

/*** Deprecated vlfeat sift ***/
// INFO: use opencv implement SIFT and remove the vlfeat
constexpr int SIFT_FEATURE_COUNT = 1500; // the maximum of the number of feature
constexpr int SIFT_LEVEL_COUNT = 3;
// const int SIFT_MINIMUM_OCTAVE_INDEX = 0; // don't need this parament
constexpr double SIFT_PEAK_THRESH = 0.;
constexpr double SIFT_EDGE_THRESH = 20.;

/*** init feature ***/
constexpr double INLIER_TOLERANT_STD_DISTANCE = 4.25; /* mean + 4.25 * std */

/*** sRANSAC ***/
constexpr double GLOBAL_TRUE_PROBABILITY = 0.225;
constexpr double LOCAL_TRUE_PROBABILITY = 0.2;
constexpr double OPENCV_DEFAULT_CONFIDENCE = 0.995;

/*** sparse linear system ***/
constexpr double STRONG_CONSTRAINT = 1e4;

/*** bundle adjustment ***/
constexpr int CRITERIA_MAX_COUNT = 1000;
constexpr double CRITERIA_EPSILON = DBL_EPSILON;

/*** 2D Method ***/
constexpr double TOLERANT_ANGLE = 1.5;

/*** 3D Method ***/
constexpr double LAMBDA_GAMMA = 10;

/******************************/
/******************************/
/******************************/

/*** rotation method setting ***/
enum GLOBAL_ROTATION_METHODS // 枚举自动定义了 后面两个是1和2
{
  GLOBAL_ROTATION_2D_METHOD = 0,
  GLOBAL_ROTATION_3D_METHOD,
  GLOBAL_ROTATION_METHODS_SIZE
};
const string GLOBAL_ROTATION_METHODS_NAME[GLOBAL_ROTATION_METHODS_SIZE] = {
    "[2D]", "[3D]"};

/* blending method setting */
enum BLENDING_METHODS // 枚举自动定义了 后面两个是1和2
{
  BLEND_AVERAGE = 0,
  BLEND_LINEAR,
  BLEND_METHODS_SIZE
};
const string BLENDING_METHODS_NAME[BLEND_METHODS_SIZE] = {"[BLEND_AVERAGE]",
                                                          "[BLEND_LINEAR]"};

/* type */
typedef float FLOAT_TYPE;
typedef Size_<FLOAT_TYPE> Size2; // opencv的模板类
typedef Point_<FLOAT_TYPE> Point2;
typedef Rect_<FLOAT_TYPE> Rect2;

const int DIMENSION_2D = 2;
const int HOMOGRAPHY_VARIABLES_COUNT = 9;

/* AutoStitch */
enum AUTO_STITCH_WAVE_CORRECTS { WAVE_X = 0, WAVE_H, WAVE_V };
const AUTO_STITCH_WAVE_CORRECTS WAVE_CORRECT = WAVE_H;
const string AUTO_STITCH_WAVE_CORRECTS_NAME[] = {"", "[WAVE_H]", "[WAVE_V]"};
/*img capture*/
struct CameraFrame {
  vector<cv::Mat> img;
  int num = 0;
  int center_image_index = 1;
  float center_image_rotation_angle = 0;
  vector<vector<int>> image_link={{1}};

  CameraFrame() {}

  // 【新增】从文件读取配置的函数
  // 返回 true 表示成功，false 表示失败
  
  void deepCopyFrom(const CameraFrame &other) {
    this->num = other.num;
    this->center_image_index = other.center_image_index;
    this->center_image_rotation_angle = other.center_image_rotation_angle;
    this->image_link = other.image_link;

    // 关键点：处理图片的深拷贝
    this->img.clear();
    for (const auto &m : other.img) {
      this->img.push_back(m.clone());
    }
  }
};
#endif /* defined(__UglyMan_Stitching__Configure__) */
