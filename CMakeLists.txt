cmake_minimum_required(VERSION 3.20)
project(d_usdbrep VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(USDBREP_SOURCE "${CMAKE_CURRENT_SOURCE_DIR}/extern/usd-brep" CACHE PATH "Pinned usd-brep checkout")
if(NOT EXISTS "${USDBREP_SOURCE}/source/SM_API/inc/SmApiBrep.h")
    message(FATAL_ERROR "Missing upstream. Run: python3 tools/bootstrap.py")
endif()
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/UPSTREAM_COMMIT" UPSTREAM_PIN)
string(STRIP "${UPSTREAM_PIN}" UPSTREAM_PIN)
find_package(Git REQUIRED)
execute_process(COMMAND "${GIT_EXECUTABLE}" -C "${USDBREP_SOURCE}" rev-parse HEAD
    RESULT_VARIABLE PIN_RESULT OUTPUT_VARIABLE CHECKOUT_PIN OUTPUT_STRIP_TRAILING_WHITESPACE)
if(NOT PIN_RESULT EQUAL 0 OR NOT CHECKOUT_PIN STREQUAL UPSTREAM_PIN)
    message(FATAL_ERROR "Upstream revision mismatch; expected ${UPSTREAM_PIN}, got ${CHECKOUT_PIN}")
endif()
execute_process(COMMAND "${GIT_EXECUTABLE}" -C "${USDBREP_SOURCE}" status --porcelain --untracked-files=all
    RESULT_VARIABLE CLEAN_RESULT OUTPUT_VARIABLE CHECKOUT_DIRTY)
if(NOT CLEAN_RESULT EQUAL 0 OR NOT CHECKOUT_DIRTY STREQUAL "")
    message(FATAL_ERROR "Upstream checkout must be clean, including untracked source files")
endif()

# Match upstream's SMLib/SM_API source closure; omit USD, Python, render and UI.
file(GLOB SMLIB_SOURCES CONFIGURE_DEPENDS "${USDBREP_SOURCE}/source/SMLib/src/*.cpp")
file(GLOB SMAPI_SOURCES CONFIGURE_DEPENDS "${USDBREP_SOURCE}/source/SM_API/src/*.cpp")
list(FILTER SMLIB_SOURCES EXCLUDE REGEX "/StdAfx\\.cpp$")
list(FILTER SMAPI_SOURCES EXCLUDE REGEX "/StdAfx\\.cpp$")
# On tiny knot spans an accepted bisection step can round back to the
# current parameter. Compile the pinned source with a forward-progress guard.
set(CURVE_SOURCE "${USDBREP_SOURCE}/source/SMLib/src/SmCurve.cpp")
file(READ "${CURVE_SOURCE}" CURVE_CODE)
set(STEP "      dCurT += dParamStepSize;
      sm_Output(sNextPV,dCurT,")
string(FIND "${CURVE_CODE}" "${STEP}" STEP_POSITION)
if(STEP_POSITION EQUAL -1)
    message(FATAL_ERROR "Pinned curve bisection implementation changed")
endif()
set(PROGRESS [=[      if (dCurT + dParamStepSize == dCurT && dCurT < crInterval.GetMax())
        {
          dParamStepSize = std::nextafter(dCurT, crInterval.GetMax()) - dCurT;
          SER(Evaluate(dCurT+dParamStepSize,1,TRUE,sNextPV,TRUE));
        }
]=])
string(REPLACE "${STEP}" "${PROGRESS}${STEP}" CURVE_CODE "${CURVE_CODE}")
file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/SmCurve.cpp" CONTENT "${CURVE_CODE}")
list(REMOVE_ITEM SMLIB_SOURCES "${CURVE_SOURCE}")
list(APPEND SMLIB_SOURCES "${CMAKE_CURRENT_BINARY_DIR}/SmCurve.cpp")
# Bound adaptive fillet refinement at the resolution of its law parameter.
function(patch_kernel_source name patch)
    set(source "${USDBREP_SOURCE}/source/SMLib/src/${name}")
    set(copy "${CMAKE_CURRENT_BINARY_DIR}/${name}")
    set(diff "${CMAKE_CURRENT_SOURCE_DIR}/native/${patch}")
    add_custom_command(OUTPUT "${copy}"
        COMMAND "${CMAKE_COMMAND}" -E copy "${source}" "${copy}"
        COMMAND "${GIT_EXECUTABLE}" apply --no-index "${diff}"
        WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
        DEPENDS "${source}" "${diff}"
        VERBATIM)
    list(REMOVE_ITEM SMLIB_SOURCES "${source}")
    list(APPEND SMLIB_SOURCES "${copy}")
    set(SMLIB_SOURCES "${SMLIB_SOURCES}" PARENT_SCOPE)
endfunction()
patch_kernel_source(SmSurfaceIntersector.cpp fillet-law-subdivision.patch)
patch_kernel_source(SmFilletCorner.cpp control-corner.patch)
add_library(usdbrep_kernel OBJECT ${SMLIB_SOURCES} ${SMAPI_SOURCES})
target_include_directories(usdbrep_kernel PUBLIC
    "${USDBREP_SOURCE}/source/SMLib/inc" "${USDBREP_SOURCE}/source/SM_API/inc")
target_compile_definitions(usdbrep_kernel PUBLIC NOMINMAX SM_NO_DEBUG_CODE SM_NO_GFX_OUTPUT_CODE SM_API_EXPORTS)
# The pinned import/export translation unit omits the context declaration.
# Supply it at compile time without changing the upstream checkout.
if(MSVC)
    set_source_files_properties("${USDBREP_SOURCE}/source/SM_API/src/SmApiImportExport.cpp"
        PROPERTIES COMPILE_OPTIONS "/FISmApiGeneral.h")
else()
    set_source_files_properties("${USDBREP_SOURCE}/source/SM_API/src/SmApiImportExport.cpp"
        PROPERTIES COMPILE_OPTIONS "-include;SmApiGeneral.h")
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(usdbrep_kernel PRIVATE -ffp-contract=off -Wno-write-strings)
endif()
add_library(dusdbrep STATIC native/usdbrep.cpp $<TARGET_OBJECTS:usdbrep_kernel>)
target_include_directories(dusdbrep PUBLIC native)
target_include_directories(dusdbrep SYSTEM PRIVATE
    "${USDBREP_SOURCE}/source/SMLib/inc" "${USDBREP_SOURCE}/source/SM_API/inc")
target_compile_definitions(dusdbrep PRIVATE NOMINMAX SM_NO_DEBUG_CODE SM_NO_GFX_OUTPUT_CODE SM_API_EXPORTS
    DB_UPSTREAM_COMMIT="${UPSTREAM_PIN}")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(dusdbrep PRIVATE -Wall -Wextra -Wpedantic -Werror -ffp-contract=off)
endif()
find_package(Threads REQUIRED)
target_link_libraries(dusdbrep PUBLIC Threads::Threads)
include(CTest)
if(BUILD_TESTING)
    add_library(c_header_contract OBJECT tests/header.c)
    target_include_directories(c_header_contract PRIVATE native)
    add_executable(native_contracts tests/native_contracts.cpp)
    target_link_libraries(native_contracts PRIVATE dusdbrep)
    add_test(NAME native_contracts COMMAND native_contracts)
endif()
