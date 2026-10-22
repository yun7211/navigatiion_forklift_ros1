# add_subdirectory(QuinticPolynomialPlanner)
# add_subdirectory(hybrid_astar)


#自动查找指定目录中的所有源文件，并将这些文件的路径添加到指定的变量中
aux_source_directory(QuinticPolynomialPlanner/QuinticPolynomial SRCS)
aux_source_directory(CubicPolynomialPlanner/CubicPolynomial SRCS)

add_library(agv_algo_local_planner SHARED
  ${SRCS})

target_link_libraries(agv_algo_local_planner
  agv_local_planning_log
  yaml-cpp
)

########################
# install
########################
# 这里只需要该项目名称即可 其他不用改
install(TARGETS agv_algo_local_planner
  EXPORT ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
