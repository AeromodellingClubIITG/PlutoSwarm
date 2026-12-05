cmake_minimum_required(VERSION 3.16)
project(magis_v2_sitl C CXX)

find_package(ament_cmake REQUIRED)

# ---------------------------------------------------------------------------
# Magis V2 firmware, pinned commit (see firmware/ and docs/magis_v2_sitl.md).
# The standard SITL target compiles the pinned firmware sources unchanged and
# uses platform/src for simulated hardware. The ToF target applies its firmware
# changes in a separate build directory.
# ---------------------------------------------------------------------------
set(MAGIS_FW_COMMIT "5982032ca1496779fed16fad537efe0bb7ebfd8d")
set(FW ${CMAKE_CURRENT_SOURCE_DIR}/firmware)
set(FWM ${FW}/src/main)

# Mirrors the Makefile groups MAIN_COMMON/FLIGHT/CONFIG/DRIVERS/IO/RX/SENSOR/BLACKBOX,
# DRONA_FLIGHT/COMMAND/API, PRIMUSX2_SENSORS, plus PlutoPilot.cpp and version.cpp (BUILD_TYPE=BIN).
set(FW_SOURCES
  build_config.cpp debug.cpp main.cpp mw.cpp version.cpp
  config/config.cpp config/runtime_config.cpp
  common/maths.cpp common/printf.cpp common/typeconversion.cpp common/encoding.cpp
  flight/altitudehold.cpp flight/failsafe.cpp flight/pid.cpp flight/imu.cpp flight/mixer.cpp
  flight/lowpass.cpp flight/filter.cpp flight/navigation.cpp flight/gps_conversion.c flight/motor.cpp
  flight/acrobats.cpp flight/posControl.cpp flight/posEstimate.cpp flight/opticflow.cpp
  drivers/serial.cpp drivers/sound_beeper.c
  io/beeper.cpp io/oled_display.c io/rc_controls.cpp io/rc_curves.cpp io/serial.cpp
  io/serial_1wire.cpp io/serial_cli.cpp io/serial_msp.cpp io/statusindicator.cpp
  io/flashfs.cpp io/gps.cpp
  rx/rx.cpp rx/pwm.c rx/msp.c rx/sbus.c rx/sumd.c rx/sumh.c rx/spektrum.c rx/xbus.cpp rx/crsf.c
  sensors/acceleration.cpp sensors/battery.cpp sensors/boardalignment.cpp sensors/compass.cpp
  sensors/gyro.cpp sensors/initialisation.cpp sensors/barometer.cpp
  blackbox/blackbox.cpp blackbox/blackbox_io.cpp
  command/command.cpp command/localisationCommand.cpp
  API-Src/Status-LED.cpp
  API-Src/Peripheral-GPIO.cpp API-Src/Serial-IO-Uart.cpp API-Src/Serial-IO-I2C.cpp
  API-Src/BMS.cpp API-Src/FC-Config-PID.cpp
  API-Src/FC-Config-Setpoints.cpp API-Src/FC-Control-Status.cpp API-Src/FC-Control-Command.cpp
  API-Src/FC-Data-Sensors.cpp API-Src/FC-Data-Estimate.cpp API-Src/RC-Interface.cpp
  API-Src/Scheduler-Timer.cpp API-Src/Debugging.cpp API-Src/XRanging.cpp API-Src/Motor.cpp
  API-Src/API-Utils.cpp API-Src/RxConfig.cpp API-Src/Oled.cpp API-Src/Localisation.cpp
  # Real Primus V5 sensor / board drivers, compiled unmodified. They reach the
  # simulated chips through the SITL I2C bus (platform/src/sitl_i2c.cpp).
  drivers/accgyro_mpu.cpp drivers/accgyro_icm20948.cpp drivers/compass_ak09916.cpp
  drivers/barometer_icp10111.cpp drivers/ina219.c
  drivers/gpio_stm32f30x.c drivers/light_led_stm32f30x.c
)
list(TRANSFORM FW_SOURCES PREPEND ${FWM}/)
list(APPEND FW_SOURCES ${FW}/PlutoPilot.cpp)

file(GLOB SITL_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/platform/src/*.c ${CMAKE_CURRENT_SOURCE_DIR}/platform/src/*.cpp)

add_executable(magis_sitl ${FW_SOURCES} ${SITL_SOURCES})

# The firmware's own main() is renamed so the SITL main can call init()/loop().
set_source_files_properties(${FWM}/main.cpp PROPERTIES COMPILE_DEFINITIONS "main=magis_firmware_main")

# The firmware is written for a 32-bit Cortex-M4 (ILP32, single-precision FPU).
# Build as a 32-bit host binary with SSE single precision to match that model.
set(ARCH_FLAGS -m32 -msse2 -mfpmath=sse -fsingle-precision-constant)

string(TIMESTAMP BUILD_DATE "%d-%m-%Y")
string(TIMESTAMP BUILD_TIME "%H:%M:%S")
function(configure_magis target)
  target_include_directories(${target} BEFORE PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/platform/include      # host shims: target.h, fake CMSIS/StdPeriph headers
    ${FWM}
    ${FW}
    ${FW}/lib/main/VL53L0X_API/core/inc ${FW}/lib/main/VL53L0X_API/platform/inc
    ${FW}/lib/main/VL53L1X_API/core/inc ${FW}/lib/main/VL53L1X_API/platform/inc
  )

  target_compile_definitions(${target} PRIVATE
    SITL STM32F303xC STM32F303 PRIMUS_V5 FLASH_SIZE=256
    __FORKNAME__="MAGISV2" __TARGET__="PRIMUS_V5_SITL" __FW_VER__="3.2.2" __API_VER__="1.2.2"
    __PROJECT__="DEFAULT" __BUILD_DATE__="${BUILD_DATE}" __BUILD_TIME__="${BUILD_TIME}"
    MAGIS_FW_COMMIT="${MAGIS_FW_COMMIT}"
  )
  target_compile_options(${target} PRIVATE ${ARCH_FLAGS} -O2 -g -fno-strict-aliasing -fpermissive -w
    $<$<COMPILE_LANGUAGE:C>:-std=gnu17>
    $<$<COMPILE_LANGUAGE:CXX>:-std=gnu++17>)
  target_link_options(${target} PRIVATE ${ARCH_FLAGS} -no-pie -Wl,-Ttext-segment=0x10000000)
  target_link_libraries(${target} PRIVATE m)

endfunction()

configure_magis(magis_sitl)

# Apply the same altitude-hold and MSP changes used by the hardware build to a local overlay.
set(TOF_PATCH ${CMAKE_CURRENT_SOURCE_DIR}/patches/primus_v5_tof.patch)
set(TOF_OVERLAY ${CMAKE_CURRENT_BINARY_DIR}/tof_firmware)
set(TOF_CHANGED drivers/ranging_vl53l0x.h drivers/ranging_vl53l0x.cpp
                flight/altitudehold.cpp io/serial_msp.cpp target/PRIMUS_V5/target.h)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${TOF_PATCH})
foreach(path IN LISTS TOF_CHANGED)
  configure_file(${FWM}/${path} ${TOF_OVERLAY}/src/main/${path} COPYONLY)
endforeach()
execute_process(COMMAND patch --batch -p1 -i ${TOF_PATCH} WORKING_DIRECTORY ${TOF_OVERLAY}
                RESULT_VARIABLE TOF_PATCH_RESULT)
if(NOT TOF_PATCH_RESULT STREQUAL "0")
  message(FATAL_ERROR "Cannot apply the Primus V5 ToF firmware patch: ${TOF_PATCH_RESULT}")
endif()
set(TOF_FW_SOURCES ${FW_SOURCES})
foreach(path IN ITEMS flight/altitudehold.cpp io/serial_msp.cpp)
  list(REMOVE_ITEM TOF_FW_SOURCES ${FWM}/${path})
  list(APPEND TOF_FW_SOURCES ${TOF_OVERLAY}/src/main/${path})
endforeach()
add_executable(magis_sitl_tof ${TOF_FW_SOURCES} ${SITL_SOURCES})
configure_magis(magis_sitl_tof)
target_include_directories(magis_sitl_tof PRIVATE ${FWM}/flight ${FWM}/io)
target_compile_options(magis_sitl_tof PRIVATE -include ${CMAKE_CURRENT_SOURCE_DIR}/platform/include/sitl_tof.h)
target_compile_definitions(magis_sitl_tof PRIVATE LASER_TOF LASER_ALT)

install(TARGETS magis_sitl magis_sitl_tof DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/factory_calibrate.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
# Lockstep protocol header, shared with the Gazebo bridge plugin (pluto_gz_sim).
install(FILES platform/include/pluto_sitl_protocol.h DESTINATION include/${PROJECT_NAME})
ament_export_include_directories(include/${PROJECT_NAME})

# Factory-calibrated EEPROM image, produced by running the firmware's OWN compass and
# accelerometer calibration routines in standalone SITL (scripts/factory_calibrate.py).
add_custom_command(
  OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/factory_calibrated.eeprom
  COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/scripts/factory_calibrate.py
          --sitl $<TARGET_FILE:magis_sitl> --out ${CMAKE_CURRENT_BINARY_DIR}/factory_calibrated.eeprom --port 5798
  DEPENDS magis_sitl ${CMAKE_CURRENT_SOURCE_DIR}/scripts/factory_calibrate.py
  COMMENT "Running Magis V2 compass/accel calibration in SITL to create the factory EEPROM image")
add_custom_target(factory_eeprom ALL DEPENDS ${CMAKE_CURRENT_BINARY_DIR}/factory_calibrated.eeprom)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/factory_calibrated.eeprom DESTINATION share/${PROJECT_NAME}/config)

ament_package()
