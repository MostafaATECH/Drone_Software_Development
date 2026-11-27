cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

project(Drone_Tracking)

target_sources(app PRIVATE
    src/main.c

    src/Drone_Hardware/GPS.c
    src/Drone_Hardware/IMU.c
    src/Drone_Hardware/LDR.c
    src/Drone_Hardware/T_H.c
    src/Management/Drone_Status.c
    src/Management/Modes/Modes.c
    src/Management/Modes/Buttons.c
    src/Management/Modes/Sensor_Data.c
    src/Management/IMU_Processing.c
    src/Management/GPS_Processing.c
    src/Management/Mean_Data_Analysis.c
    "src/advanced mode/Flash_Log.c"

    src/Monitoring/Serial_Monitoring.c
    src/Monitoring/Data_sending.c
    src/Output/RGB_LED.c
)

# Directory containing header files
target_include_directories(app PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/Include"
)
