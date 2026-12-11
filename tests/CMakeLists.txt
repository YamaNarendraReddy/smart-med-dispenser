cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(smart_med_dispenser_tests)

target_include_directories(app PRIVATE ../include)

target_sources(app PRIVATE
    src/test_dispenser.c
    ../src/dispenser_fsm.c
    ../src/power_guard.c
    ../src/stepper_glide.c
    ../src/solenoid_lock.c
    ../src/auth_rfid.c
    ../src/auth_biometric.c
    ../src/mqtt_client.c
)
