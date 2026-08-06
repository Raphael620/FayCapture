#pragma once

/* Dummy UI for BASALT_BUILD_SHARED_LIBRARY_ONLY mode (no Pangolin) */

#include <cstddef>
#include <memory>
#include <atomic>

#include <tbb/concurrent_queue.h>
#include <Eigen/Geometry>
#include <sophus/se3.hpp>

#include <basalt/optical_flow/optical_flow.h>
#include <basalt/utils/vio_config.h>
#include <basalt/utils/vis_matrices.h>
#include <basalt/vi_estimator/vio_estimator.h>

namespace xrt::auxiliary::tracking::slam {

using namespace basalt;
using namespace Eigen;

class slam_tracker_ui {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

 public:
  tbb::concurrent_bounded_queue<VioVisualizationData::Ptr> out_vis_queue{};
  tbb::concurrent_queue<double> *opt_flow_depth_queue = nullptr;

  VioVisualizationData::Ptr get_curr_vis_data() { return nullptr; }

  void initialize(int) {}

  void start(const Sophus::SE3d &, const Calibration<double> &, const VioConfig &,
             OpticalFlowBase::Ptr, VioEstimatorBase::Ptr) {}

  void stop() {}

  vis::UIMAT get_mat_to_show() { return vis::UIMAT::NONE; }

  void log_vio_data(const PoseVelBiasState<double>::Ptr &) {}

  void update_last_image(OpticalFlowInput::Ptr &) {}
};
}  // namespace xrt::auxiliary::tracking::slam
