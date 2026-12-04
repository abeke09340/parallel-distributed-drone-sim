cmake_minimum_required(VERSION 3.20)
project(DistributedDroneSim
    VERSION 1.0.0
    DESCRIPTION "Distributed Multi-Agent Simulation with Sensor Fusion, Agent Migration, and Fault Tolerance"
    LANGUAGES C CXX
)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# -----------------------------------------------------------------------------
# Compiler Flags & Warnings
# -----------------------------------------------------------------------------
if(CMAKE_CXX_COMPILER_ID MATCHES "Clang|AppleClang|GNU")
    add_compile_options(-Wall -Wextra -Wpedantic -O3)
elseif(MSVC)
    add_compile_options(/W4 /EHsc)
endif()

# -----------------------------------------------------------------------------
# OpenMP Support (Handles macOS Homebrew libomp automatically)
# -----------------------------------------------------------------------------
if(APPLE)
    # Check Homebrew libomp location on Apple Silicon / Intel
    if(EXISTS "/opt/homebrew/opt/libomp")
        set(OpenMP_ROOT "/opt/homebrew/opt/libomp")
    elseif(EXISTS "/usr/local/opt/libomp")
        set(OpenMP_ROOT "/usr/local/opt/libomp")
    endif()
endif()

find_package(OpenMP REQUIRED)

# -----------------------------------------------------------------------------
# MPI Support (Optional for Phase 1 standalone local benchmark)
# -----------------------------------------------------------------------------
find_package(MPI)

# -----------------------------------------------------------------------------
# Threads Support
# -----------------------------------------------------------------------------
find_package(Threads REQUIRED)

# -----------------------------------------------------------------------------
# Core Local Simulation Sources (Phase 1: Single-Node & OpenMP)
# -----------------------------------------------------------------------------
set(CORE_SIMULATION_SOURCES
    src/core/config.cpp
    src/simulation/drone.cpp
    src/simulation/engine.cpp
)

# -----------------------------------------------------------------------------
# Target 1: Standalone Local OpenMP Benchmark (Phase 1)
# -----------------------------------------------------------------------------
add_executable(local_benchmark
    ${CORE_SIMULATION_SOURCES}
    src/benchmark/local_benchmark.cpp
)

target_link_libraries(local_benchmark PRIVATE
    OpenMP::OpenMP_CXX
    Threads::Threads
)

target_include_directories(local_benchmark PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

# -----------------------------------------------------------------------------
# Target 2: Distributed Simulation Node (MPI when available, always supports --tcp)
# -----------------------------------------------------------------------------
set(SIMULATION_SOURCES
    ${CORE_SIMULATION_SOURCES}
    src/comm/mpi_manager.cpp
    src/migration/migration_manager.cpp
    src/fusion/sensor_fusion.cpp
    src/task_allocation/task_coordinator.cpp
    src/fault_tolerance/fault_manager.cpp
    src/visualization/bridge.cpp
    src/main.cpp
)

add_executable(simulation_node ${SIMULATION_SOURCES})

target_link_libraries(simulation_node PRIVATE
    OpenMP::OpenMP_CXX
    Threads::Threads
    $<$<BOOL:${WIN32}>:ws2_32>
)

target_include_directories(simulation_node PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

if(MPI_CXX_FOUND)
    target_compile_definitions(simulation_node PRIVATE SIM_HAS_MPI=1)
    target_link_libraries(simulation_node PRIVATE MPI::MPI_CXX)
    target_include_directories(simulation_node PUBLIC ${MPI_CXX_INCLUDE_PATH})

    add_executable(migration_test
        ${CORE_SIMULATION_SOURCES}
        src/comm/mpi_manager.cpp
        src/migration/migration_manager.cpp
        tests/migration_test.cpp
    )

    target_compile_definitions(migration_test PRIVATE SIM_HAS_MPI=1)
    target_link_libraries(migration_test PRIVATE
        MPI::MPI_CXX
        OpenMP::OpenMP_CXX
        Threads::Threads
        $<$<BOOL:${WIN32}>:ws2_32>
    )

    target_include_directories(migration_test PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
        ${MPI_CXX_INCLUDE_PATH}
    )

    add_test(NAME MigrationZeroDuplicateTest COMMAND ${MPIEXEC_EXECUTABLE} -np 2 $<TARGET_FILE:migration_test>)

    add_executable(phase3_test
        ${CORE_SIMULATION_SOURCES}
        src/comm/mpi_manager.cpp
        src/migration/migration_manager.cpp
        src/fusion/sensor_fusion.cpp
        src/task_allocation/task_coordinator.cpp
        tests/phase3_test.cpp
    )

    target_compile_definitions(phase3_test PRIVATE SIM_HAS_MPI=1)
    target_link_libraries(phase3_test PRIVATE
        MPI::MPI_CXX
        OpenMP::OpenMP_CXX
        Threads::Threads
        $<$<BOOL:${WIN32}>:ws2_32>
    )

    target_include_directories(phase3_test PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
        ${MPI_CXX_INCLUDE_PATH}
    )

    add_test(NAME Phase3FusionAuctionTest COMMAND ${MPIEXEC_EXECUTABLE} -np 2 $<TARGET_FILE:phase3_test>)

    add_executable(fault_tolerance_test
        ${CORE_SIMULATION_SOURCES}
        src/comm/mpi_manager.cpp
        src/migration/migration_manager.cpp
        src/fusion/sensor_fusion.cpp
        src/fault_tolerance/fault_manager.cpp
        tests/fault_tolerance_test.cpp
    )

    target_compile_definitions(fault_tolerance_test PRIVATE SIM_HAS_MPI=1)
    target_link_libraries(fault_tolerance_test PRIVATE
        MPI::MPI_CXX
        OpenMP::OpenMP_CXX
        Threads::Threads
        $<$<BOOL:${WIN32}>:ws2_32>
    )

    target_include_directories(fault_tolerance_test PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
        ${MPI_CXX_INCLUDE_PATH}
    )

    add_test(NAME Phase4FaultToleranceTest COMMAND ${MPIEXEC_EXECUTABLE} -np 2 $<TARGET_FILE:fault_tolerance_test>)

    message(STATUS "MPI found: building 'local_benchmark', 'simulation_node' (MPI + TCP), and MPI tests")
    message(STATUS "MPI CXX Compiler: ${MPI_CXX_COMPILER}")
else()
    message(STATUS "MPI not found: building 'local_benchmark' and 'simulation_node' (TCP-only mode)")
endif()

# Optional: Add testing if enabled
enable_testing()
message(STATUS "Configured Distributed Drone Simulation successfully!")
message(STATUS "Compiler: ${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}")
message(STATUS "OpenMP CXX flags: ${OpenMP_CXX_FLAGS}")
