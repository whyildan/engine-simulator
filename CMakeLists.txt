cmake_minimum_required(VERSION 3.16)
project(enginesim C CXX)

# static MSVC runtime: the released exe runs without installing the Visual C++ redistributable
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

# ---------------------------------------------------------------- dependencies
include(FetchContent)
set(FETCHCONTENT_QUIET OFF)
FetchContent_Declare(imgui
  GIT_REPOSITORY https://github.com/ocornut/imgui.git
  GIT_TAG v1.90.9-docking
  GIT_SHALLOW TRUE)
FetchContent_Declare(implot
  GIT_REPOSITORY https://github.com/epezent/implot.git
  GIT_TAG v0.16
  GIT_SHALLOW TRUE)
FetchContent_Declare(miniaudio
  GIT_REPOSITORY https://github.com/mackron/miniaudio.git
  GIT_TAG 0.11.21
  GIT_SHALLOW TRUE)
FetchContent_Declare(implot3d
  GIT_REPOSITORY https://github.com/brenocq/implot3d.git
  GIT_TAG v0.2
  GIT_SHALLOW TRUE)
foreach(dep imgui implot implot3d miniaudio)
  FetchContent_GetProperties(${dep})
  if(NOT ${dep}_POPULATED)
    FetchContent_Populate(${dep})
  endif()
endforeach()

if(MSVC)
  add_compile_options(/W3 /MP /utf-8)
  add_compile_definitions(_CRT_SECURE_NO_WARNINGS NOMINMAX)
  # physics core is hot: always optimise it, even in Debug
  set(SIM_OPT_FLAGS /O2 /fp:fast)
else()
  set(SIM_OPT_FLAGS -O2 -ffast-math)
endif()

# ---------------------------------------------------------------- simulation core (no UI, no device audio)
add_library(enginesim_core STATIC
  src/sim/Presets.cpp
  src/sim/Waveguide.cpp
  src/sim/Duct.cpp
  src/sim/Fuel.cpp
  src/sim/Thermo.cpp
  src/sim/Exhaust.cpp
  src/sim/Intake.cpp
  src/sim/Carburetor.cpp
  src/sim/Breathing.cpp
  src/sim/KnockSensor.cpp
  src/sim/Auxiliary.cpp
  src/sim/MechInjection.cpp
  src/sim/Cylinder.cpp
  src/sim/Engine.cpp
  src/sim/Dyno.cpp
  src/sim/Boost.cpp
  src/sim/TurboMap.cpp
  src/sim/Valvetrain.cpp
  src/sim/Components.cpp
  src/sim/Thermal.cpp
  src/sim/Vibration.cpp
  src/ecu/Sensors.cpp
  src/ecu/Ecu.cpp
  src/ecu/Calibration.cpp
  src/ecu/BaseMap.cpp
  src/ecu/CalibrationIO.cpp
  src/sim/Vehicle.cpp
  src/sim/Simulator.cpp
  src/sim/DataLog.cpp
  src/sim/Health.cpp
  src/audio/Listener.cpp
  src/audio/Convolver.cpp
  src/audio/ImpulseResponses.cpp
)
target_include_directories(enginesim_core PUBLIC src)
target_compile_options(enginesim_core PRIVATE ${SIM_OPT_FLAGS})

# ---------------------------------------------------------------- GUI app
option(ES_BUILD_APP "Build the GUI application" ON)
if(ES_BUILD_APP)
add_library(imgui_lib STATIC
  ${imgui_SOURCE_DIR}/imgui.cpp
  ${imgui_SOURCE_DIR}/imgui_draw.cpp
  ${imgui_SOURCE_DIR}/imgui_tables.cpp
  ${imgui_SOURCE_DIR}/imgui_widgets.cpp
  ${imgui_SOURCE_DIR}/imgui_demo.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_win32.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_dx11.cpp
  ${implot_SOURCE_DIR}/implot.cpp
  ${implot_SOURCE_DIR}/implot_items.cpp
  ${implot_SOURCE_DIR}/implot_demo.cpp
  ${implot3d_SOURCE_DIR}/implot3d.cpp
  ${implot3d_SOURCE_DIR}/implot3d_items.cpp
)
target_include_directories(imgui_lib PUBLIC ${imgui_SOURCE_DIR} ${imgui_SOURCE_DIR}/backends ${implot_SOURCE_DIR} ${implot3d_SOURCE_DIR})

add_executable(enginesim WIN32
  src/main.cpp
  src/app.rc
  src/audio/AudioOutput.cpp
  src/ui/App.cpp
  src/ui/Gamepad.cpp
  src/ui/Panels.cpp
  src/ui/Layout.cpp
  src/ui/TableEditor.cpp
  src/ui/Tuning.cpp
  src/ui/CalManager.cpp
  src/ui/Control.cpp
  src/ui/Motorsport.cpp
  src/ui/AuxOutputs.cpp
  src/ui/MechInjectionUi.cpp
  src/ui/Advanced.cpp
  src/ui/EngineFiles.cpp
  src/ui/FileDialog.cpp
  src/ui/Logging.cpp
  src/ui/Dashboard.cpp
  src/ui/FlowMap.cpp
  src/ui/Widgets.cpp
  src/ui/EngineView3D.cpp
  src/ui/Gpu3D.cpp
  src/ui/Mesh3D.cpp
  src/ui/EngineModel.cpp
  src/ui/EngineModelParts.cpp
)
target_include_directories(enginesim PRIVATE src ${miniaudio_SOURCE_DIR})
target_link_libraries(enginesim PRIVATE enginesim_core imgui_lib d3d11 dxgi d3dcompiler winmm comdlg32 dinput8 dxguid)
# the 3D engine model without a GPU: bounds of every preset's model
add_executable(model_test tests/model_test.cpp src/ui/Mesh3D.cpp src/ui/EngineModel.cpp src/ui/EngineModelParts.cpp)
target_include_directories(model_test PRIVATE src)
target_link_libraries(model_test PRIVATE enginesim_core imgui_lib)
# the 3D engine model rendered offscreen to a .bmp (no window): checking the model while working on it
add_executable(model_render tools/model_render.cpp src/ui/Gpu3D.cpp src/ui/Mesh3D.cpp src/ui/EngineModel.cpp src/ui/EngineModelParts.cpp)
target_include_directories(model_render PRIVATE src)
target_link_libraries(model_render PRIVATE enginesim_core imgui_lib d3d11 d3dcompiler)
endif()

# ---------------------------------------------------------------- headless tools
add_executable(render_wav tools/render_wav.cpp)
target_link_libraries(render_wav PRIVATE enginesim_core)

add_executable(sim_tests tests/sim_tests.cpp)
target_link_libraries(sim_tests PRIVATE enginesim_core)

add_executable(silence_probe tests/silence_probe.cpp)
target_link_libraries(silence_probe PRIVATE enginesim_core)

add_executable(boost_sound_probe tests/boost_sound_probe.cpp)
target_link_libraries(boost_sound_probe PRIVATE enginesim_core)

add_executable(drive_test tests/drive_test.cpp)
target_link_libraries(drive_test PRIVATE enginesim_core)

add_executable(boost_trace tests/boost_trace.cpp)
target_link_libraries(boost_trace PRIVATE enginesim_core)

add_executable(freerev_check tests/freerev_check.cpp)
target_link_libraries(freerev_check PRIVATE enginesim_core)

add_executable(ir_test tests/ir_test.cpp)
target_link_libraries(ir_test PRIVATE enginesim_core)
add_executable(parts_test tests/parts_test.cpp)
target_link_libraries(parts_test PRIVATE enginesim_core)
add_executable(ecu_test tests/ecu_test.cpp)
target_link_libraries(ecu_test PRIVATE enginesim_core)

add_executable(ve_probe tests/ve_probe.cpp)
target_link_libraries(ve_probe PRIVATE enginesim_core)

add_executable(map_dump tests/map_dump.cpp)
target_link_libraries(map_dump PRIVATE enginesim_core)

add_executable(cal_test tests/cal_test.cpp)
target_link_libraries(cal_test PRIVATE enginesim_core)

add_executable(driveline_probe tests/driveline_probe.cpp)
target_link_libraries(driveline_probe PRIVATE enginesim_core)

add_executable(ve_settle tests/ve_settle.cpp)
target_link_libraries(ve_settle PRIVATE enginesim_core)

add_executable(control_test tests/control_test.cpp)
target_link_libraries(control_test PRIVATE enginesim_core)

add_executable(rotary_idle tests/rotary_idle.cpp)
target_link_libraries(rotary_idle PRIVATE enginesim_core)

add_executable(idle_hold tests/idle_hold.cpp)
target_link_libraries(idle_hold PRIVATE enginesim_core)

add_executable(egt_probe tests/egt_probe.cpp)
target_link_libraries(egt_probe PRIVATE enginesim_core)

add_executable(log_test tests/log_test.cpp)
target_link_libraries(log_test PRIVATE enginesim_core)

add_executable(motorsport_test tests/motorsport_test.cpp)
target_link_libraries(motorsport_test PRIVATE enginesim_core)

add_executable(basemap_warm tests/basemap_warm.cpp)
target_link_libraries(basemap_warm PRIVATE enginesim_core)

add_executable(misfire_probe tests/misfire_probe.cpp)
target_link_libraries(misfire_probe PRIVATE enginesim_core)

add_executable(dyno_sweep tests/dyno_sweep.cpp)
target_link_libraries(dyno_sweep PRIVATE enginesim_core)

add_executable(phase6_test tests/phase6_test.cpp)
target_link_libraries(phase6_test PRIVATE enginesim_core)
if(MSVC)
  target_link_options(phase6_test PRIVATE /STACK:16777216)
endif()

add_executable(valve_probe tests/valve_probe.cpp)
target_link_libraries(valve_probe PRIVATE enginesim_core)

add_executable(phase7_test tests/phase7_test.cpp)
target_link_libraries(phase7_test PRIVATE enginesim_core)
if(MSVC)
  target_link_options(phase7_test PRIVATE /STACK:16777216)
endif()

add_executable(idle_probe tests/idle_probe.cpp)
target_link_libraries(idle_probe PRIVATE enginesim_core)

add_executable(egt_trace tests/egt_trace.cpp)
target_link_libraries(egt_trace PRIVATE enginesim_core)

add_executable(engine_file_test tests/engine_file_test.cpp)
target_link_libraries(engine_file_test PRIVATE enginesim_core)
if(MSVC)
  target_link_options(engine_file_test PRIVATE /STACK:16777216)
endif()

add_executable(stop_probe tests/stop_probe.cpp)
target_link_libraries(stop_probe PRIVATE enginesim_core)

add_executable(op_trace tests/op_trace.cpp)
target_link_libraries(op_trace PRIVATE enginesim_core)

add_executable(diesel_test tests/diesel_test.cpp)
target_link_libraries(diesel_test PRIVATE enginesim_core)
add_executable(diesel_start_probe tests/diesel_start_probe.cpp)
target_link_libraries(diesel_start_probe PRIVATE enginesim_core)
add_executable(diesel_emis_probe tests/diesel_emis_probe.cpp)
target_link_libraries(diesel_emis_probe PRIVATE enginesim_core)
add_executable(sensor_probe tests/sensor_probe.cpp)
target_link_libraries(sensor_probe PRIVATE enginesim_core)
add_executable(twin_turbo_test tests/twin_turbo_test.cpp)
target_link_libraries(twin_turbo_test PRIVATE enginesim_core)
add_executable(exhaust_config_test tests/exhaust_config_test.cpp)
target_link_libraries(exhaust_config_test PRIVATE enginesim_core)
add_executable(builder_test tests/builder_test.cpp)
target_link_libraries(builder_test PRIVATE enginesim_core)
add_executable(pad_probe tools/pad_probe.cpp src/ui/Gamepad.cpp)
target_include_directories(pad_probe PRIVATE src)
target_link_libraries(pad_probe PRIVATE dinput8 dxguid)
add_executable(thermal_test tests/thermal_test.cpp)
target_link_libraries(thermal_test PRIVATE enginesim_core)
add_executable(thermal_probe tests/thermal_probe.cpp)
target_link_libraries(thermal_probe PRIVATE enginesim_core)
add_executable(coast_probe tests/coast_probe.cpp)
target_link_libraries(coast_probe PRIVATE enginesim_core)
add_executable(turbo_test tests/turbo_test.cpp)
target_link_libraries(turbo_test PRIVATE enginesim_core)
add_executable(turbo_sound_probe tests/turbo_sound_probe.cpp)
target_link_libraries(turbo_sound_probe PRIVATE enginesim_core)
add_executable(ts_probe tests/ts_probe.cpp)
target_link_libraries(ts_probe PRIVATE enginesim_core)
add_executable(diesel_probe tests/diesel_probe.cpp)
target_link_libraries(diesel_probe PRIVATE enginesim_core)
if(MSVC)
  target_link_options(diesel_test PRIVATE /STACK:16777216)
endif()

add_executable(twostroke_test tests/twostroke_test.cpp)
target_link_libraries(twostroke_test PRIVATE enginesim_core)
if(MSVC)
  target_link_options(twostroke_test PRIVATE /STACK:16777216)
endif()

add_executable(fuel_test tests/fuel_test.cpp)
target_link_libraries(fuel_test PRIVATE enginesim_core)
if(MSVC)
  target_link_options(fuel_test PRIVATE /STACK:16777216)
endif()

add_executable(exhaust_sensor_test tests/exhaust_sensor_test.cpp)
target_link_libraries(exhaust_sensor_test PRIVATE enginesim_core)
if(MSVC)
  target_link_options(exhaust_sensor_test PRIVATE /STACK:16777216)
endif()

add_executable(flow_test tests/flow_test.cpp)
target_link_libraries(flow_test PRIVATE enginesim_core)
if(MSVC)
  target_link_options(flow_test PRIVATE /STACK:16777216)
endif()

add_executable(knock_probe tests/knock_probe.cpp)
target_link_libraries(knock_probe PRIVATE enginesim_core)

add_executable(sound_test tests/sound_test.cpp)
target_link_libraries(sound_test PRIVATE enginesim_core)

add_executable(fuel_drain_test tests/fuel_drain_test.cpp)
target_link_libraries(fuel_drain_test PRIVATE enginesim_core)
add_executable(vib_probe tests/vib_probe.cpp)
target_link_libraries(vib_probe PRIVATE enginesim_core)
add_executable(vibration_test tests/vibration_test.cpp)
target_link_libraries(vibration_test PRIVATE enginesim_core)
add_executable(fuel_model_test tests/fuel_model_test.cpp)
target_link_libraries(fuel_model_test PRIVATE enginesim_core)
add_executable(carb_test tests/carb_test.cpp)
target_link_libraries(carb_test PRIVATE enginesim_core)
add_executable(evap_pcv_test tests/evap_pcv_test.cpp)
target_link_libraries(evap_pcv_test PRIVATE enginesim_core)
add_executable(knock_test tests/knock_test.cpp)
target_link_libraries(knock_test PRIVATE enginesim_core)

add_executable(aux_test tests/aux_test.cpp)
target_link_libraries(aux_test PRIVATE enginesim_core)
add_executable(mech_injection_test tests/mech_injection_test.cpp)
target_link_libraries(mech_injection_test PRIVATE enginesim_core)
