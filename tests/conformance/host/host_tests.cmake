# Host tests of the chip's real headers: the drivers of this repository on Kvasir_SDK's register mock
# (tests/kvasir_test.hpp, KVASIR_REGISTER_MOCK), with the register headers this tree converts from the chip's SVD and
# the chip package's own headers, so nothing of the chip is written down a second time. They are here and not in
# tests/CMakeLists.txt because only this tree has the generated headers. `all` compiles them with the host's compiler,
# ctest runs them.
#
# The core package's headers go in through a directory of links in which four have a stand-in (host/core): barriers, the
# interrupt mask, the cycle delay and the check of the target's flags are Arm instructions or about them.
#
# rp_host_test(<name> [DEFINITIONS <define>...]): host/<name>.cpp
find_program(
    KVASIR_HOST_CXX
    NAMES clang++ g++
    DOC "the host's C++ compiler for the host tests of the conformance tree" REQUIRED)

set(_host_core ${CMAKE_CURRENT_BINARY_DIR}/host/core)
file(REMOVE_RECURSE ${_host_core})
foreach(_dir core cortex_common)
    file(MAKE_DIRECTORY ${_host_core}/${_dir})
    file(GLOB _core_headers CONFIGURE_DEPENDS ${CHIP_ROOT}/core/src/${_dir}/*.hpp)
    foreach(_header IN LISTS _core_headers)
        cmake_path(GET _header FILENAME _name)
        set(_stand_in ${CMAKE_CURRENT_LIST_DIR}/core/${_dir}/${_name})
        if(EXISTS ${_stand_in})
            set(_header ${_stand_in})
        endif()
        file(CREATE_LINK ${_header} ${_host_core}/${_dir}/${_name} SYMBOLIC)
    endforeach()
endforeach()

FetchContent_GetProperties(mp-units SOURCE_DIR _mp_units)
set(_host_flags
    -std=c++26
    -O1
    -g
    -Wall
    -Wextra
    -Werror
    -Wno-attributes # the RAM functions' long_call: gcc knows it on Arm only
    -DKVASIR_REGISTER_MOCK
    -DKVASIR_CHECK_LEVEL=2
    -DKVASIR_DCHECK_LEVEL=2
    -DKVASIR_CHIP_FAMILY_RP=1
    "-DKVASIR_CHIP_REGISTER_SEAM=\"chip/rp_common/RegisterAlias.hpp\""
    -DMP_UNITS_API_CONTRACTS=0
    -DMP_UNITS_API_NATURAL_UNITS=0
    -DMP_UNITS_API_NO_CRTP=1
    -DMP_UNITS_API_STD_FORMAT=1
    -DMP_UNITS_API_THROWING_CONSTRAINTS=0
    -I${KVASIR_ROOT}/tests/support/uc_log_stub
    -I${KVASIR_ROOT}/tests
    -I${KVASIR_ROOT}/src
    -I${KVASIR_DEVICES_ROOT}/src
    -I${CHIP_ROOT}/src
    -I${_host_core}
    -I${CMAKE_CURRENT_BINARY_DIR}/svd_converter_generated
    -isystem
    ${_mp_units}/src/core/include
    -isystem
    ${_mp_units}/src/systems/include)
if(CONFORMANCE_CHIP STREQUAL "rp2350")
    list(APPEND _host_flags -DKVASIR_CHIP_RP2350=1 -DKVASIR_CHIP_${CONFORMANCE_VARIANT}=1)
else()
    # the compiler states the architecture on the target (kvasir/Port/Capabilities.hpp)
    list(APPEND _host_flags -DKVASIR_CHIP_RP2040=1 -DKVASIR_CORE_ARMV6M=1)
endif()

function(rp_host_test name)
    cmake_parse_arguments(PARSE_ARGV 1 ARG "" "" "DEFINITIONS")
    list(TRANSFORM ARG_DEFINITIONS PREPEND -D)
    set(_exe ${CMAKE_CURRENT_BINARY_DIR}/host/${name})
    set(_source ${CMAKE_CURRENT_FUNCTION_LIST_DIR}/${name}.cpp)
    set(_generated ${CMAKE_CURRENT_BINARY_DIR}/svd_converter_generated)
    add_custom_command(
        OUTPUT ${_exe}
        COMMAND ${KVASIR_HOST_CXX} ${_host_flags} ${ARG_DEFINITIONS} -MD -MF ${_exe}.d -MT ${_exe} -o ${_exe} ${_source}
        DEPENDS ${_source} ${_generated}/peripherals/peripherals_dependency_dummy
                ${_generated}/core_peripherals/core_peripherals_dependency_dummy
        DEPFILE ${_exe}.d
        COMMENT "host test ${name}"
        VERBATIM)
    add_custom_target(${name} ALL DEPENDS ${_exe})
    add_test(NAME ${name} COMMAND ${_exe})
    set_tests_properties(${name} PROPERTIES LABELS host)
endfunction()

rp_host_test(dma_bus_error_test)
rp_host_test(dma_flash_pause_test)
rp_host_test(multicore_test DEFINITIONS KVASIR_MULTICORE=1)
# a RAM image: XIP comes back through the boot ROM's function, which is the test's, and not through code in BOOTRAM
rp_host_test(flash_ops_test DEFINITIONS KVASIR_MULTICORE=1 KVASIR_RAM_ONLY=1)
if(CONFORMANCE_CHIP STREQUAL "rp2350")
    rp_host_test(trng_test DEFINITIONS KVASIR_MULTICORE=1)
endif()
