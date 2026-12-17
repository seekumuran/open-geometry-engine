# bb-analysis: the Intelligence engine. A pure fold over robotics::Message (statistics, explainable anomaly detection, engineering
# metrics). Reads recordings through bb-recording's reader and live data through bb-robotics' TopicBus, as the calling principal;
# it owns no storage, transport or recording format.

add_library(blackbox_analysis STATIC
  analyzer.cpp
  sources.cpp
  stats.cpp)
add_library(blackbox::analysis ALIAS blackbox_analysis)

set_target_properties(blackbox_analysis PROPERTIES OUTPUT_NAME bb-analysis)

target_include_directories(blackbox_analysis
  PUBLIC
    "$<BUILD_INTERFACE:${CEA_ROOT}/include>")

target_compile_features(blackbox_analysis PUBLIC cxx_std_20)
target_link_libraries(blackbox_analysis
  PUBLIC  blackbox::robotics blackbox::recording blackbox::policy
  PRIVATE blackbox::warnings)
