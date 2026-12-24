# ESP-IDF project for the reaction wheel flight controller (ESP32-S3).
# Build:  idf.py set-target esp32s3 && idf.py build
cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(rw_flight_controller)
