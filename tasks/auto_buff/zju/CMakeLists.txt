add_library(zju_buff_algorithm STATIC
  src/detector/detector_common.cpp
  src/detector/buff_detector.cpp
  src/selector/buff_selector.cpp
  src/locate/buff_pnp_solver.cpp
  src/tracker/buff_tracker.cpp
  src/tracker/kalman_filter.cpp
  src/tracker/ransac_filter.cpp
  src/tracker/tracker_status.cpp
  src/predictor/buff_predictor.cpp
)
target_compile_features(zju_buff_algorithm PRIVATE cxx_std_20)
target_include_directories(zju_buff_algorithm PUBLIC include)
target_link_libraries(zju_buff_algorithm PUBLIC ${OpenCV_LIBS} Eigen3::Eigen openvino::runtime)
