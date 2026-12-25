cmake_minimum_required(VERSION 3.24)
project(dbt-rise-plugin-interface-tests LANGUAGES CXX)

enable_testing()
add_subdirectory(../../plugin-interface plugin-interface)
add_executable(arch-interface-test arch_interface.cpp)
target_link_libraries(arch-interface-test PRIVATE dbt-rise-plugin-interface)

foreach(header IN ITEMS dbt_rise_common.h iss/arch_if.h iss/checkpoint_if.h
                        iss/instrumentation_if.h iss/vm_if.h iss/vm_plugin.h iss/vm_types.h plugin_util.h)
    string(REPLACE "/" "_" source "${header}")
    set(source "${CMAKE_CURRENT_BINARY_DIR}/${source}.cpp")
    file(GENERATE OUTPUT "${source}" CONTENT "#include <${header}>\n")
    target_sources(arch-interface-test PRIVATE "${source}")
endforeach()

add_test(NAME arch-interface COMMAND arch-interface-test)

add_library(arch-interface-probe MODULE probe_plugin.cpp)
target_link_libraries(arch-interface-probe PRIVATE dbt-rise-plugin-interface)
