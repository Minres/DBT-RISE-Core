add_library(dbt-rise-plugin-interface INTERFACE)
target_include_directories(dbt-rise-plugin-interface INTERFACE "${CMAKE_CURRENT_LIST_DIR}/../src")
target_compile_features(dbt-rise-plugin-interface INTERFACE cxx_std_17)
