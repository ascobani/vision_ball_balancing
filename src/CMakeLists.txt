idf_component_register(
        SRCS "main.cpp" "camera/camera.cpp" "vision/vision.cpp" "servo/servo.cpp" "control/balance.cpp"
        INCLUDE_DIRS "camera" "common" "vision" "servo" "control"
        PRIV_REQUIRES esp_common esp_psram log freertos esp_system driver espressif__esp32-camera espressif__servo
)
