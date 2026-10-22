#pragma once

#define EPSILON 1e-6

#define AGV_LOCAL_PLANNING_LIB_NAMESPACE_BEGIN \
  namespace agv {                          \
  namespace local_planning {

#define AGV_LOCAL_PLANNING_LIB_NAMESPACE_END \
  }                                         \
  }

#define AGV_LOCAL_PLANNING_LIB_NAMESPACE agv::local_planning

#define AGV_LOCAL_PLANNING_LIB_APP_NAMESPACE_BEGIN \
  namespace agv {                              \
  namespace local_planning {                          \
  namespace app {

#define AGV_LOCAL_PLANNING_LIB_APP_NAMESPACE_END \
  }                                             \
  }                                             \
  }

#define AGV_LOCAL_PLANNING_LIB_APP_NAMESPACE agv::local_planning::app

#define AGV_LOCAL_PLANNING_LIB_COMMON_NAMESPACE_BEGIN \
  namespace agv {                                 \
  namespace local_planning {                             \
  namespace common {

#define AGV_LOCAL_PLANNING_LIB_COMMON_NAMESPACE_END \
  }                                                \
  }                                                \
  }

#define AGV_LOCAL_PLANNING_LIB_COMMON_NAMESPACE agv::local_planning::common
