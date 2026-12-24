cmake_minimum_required(VERSION 3.20.0)

# Zephyr auto-loads boards/<board>.overlay; always layer app.overlay on top (works in sysbuild).
set(EXTRA_DTC_OVERLAY_FILE "${CMAKE_CURRENT_LIST_DIR}/app.overlay")
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(deos_firmware)


target_sources(app PRIVATE
    src/main.cpp
    src/MainApp.cpp
    src/io/LightingController.cpp
    src/io/EstopSwitch.cpp
    src/io/Gy85Driver.cpp
    src/io/ImuSensor.cpp
    src/system/EstopCoordinator.cpp
    src/system/HardwareWatchdog.cpp
    src/system/ModeManager.cpp
    src/network/AccessPolicy.cpp
    src/network/AutonomyLinkMonitor.cpp
    src/network/EcuSession.cpp
    src/network/NodeSupervisor.cpp
    src/calibration/CalibrationManager.cpp
    src/transport/TransportManager.cpp
    src/transport/EthUdpTransport.cpp
    src/transport/UsbCdcTransport.cpp
    src/transport/uart_lora.cpp
    ../../lib/deos_core/src/deos_core.c
    ../../lib/deos_core/src/deos_send.c
    ../../lib/deos_core/src/deos_dispatch.c
    ../../lib/deos_core/src/deos_network.c
    ../../lib/deos_core/src/deos_router.c
    ../../lib/deos_core/src/deos_dtc.c
    ../../lib/deos_core/src/deos_subscription.c
    ../../lib/deos_core/src/deos_cal.c
    ../../lib/deos_core/src/deos_storage.c
    ../../lib/deos_core/src/deos_state.c
    ../../lib/deos_core/src/deos_ota.c
    ../../lib/deos_protocol/src/deos_codec.c
    ../../lib/deos_protocol/src/deos_frame.c
    ../../lib/deos_protocol/src/deos_registry.c
    ../../lib/deos_transport_can/src/deos_can_transport.c
    ../../lib/deos_transport_can/src/deos_can_codec.c
)

zephyr_include_directories(../common/include)
zephyr_include_directories(../../lib/deos_core/include)
zephyr_include_directories(../../lib/deos_protocol/include)
zephyr_include_directories(../../lib/deos_transport_can/include)

# Disable thread-safe statics for C++ to prevent __cxa_guard_* linker errors
target_compile_options(app PRIVATE $<$<COMPILE_LANGUAGE:CXX>:-fno-threadsafe-statics>)
