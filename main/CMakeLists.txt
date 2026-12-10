idf_component_register(
    SRCS "main.c" "lcd.c" "screen.c" "calibration.c" "imu.c" "audio.c" "shot.c" "shotlog.c" "trace.c" "ble.c" "rclock.c" "bmi270.c" "bmi2.c" "input.c" "key_logic.c" "hx711.c" "power.c"
    INCLUDE_DIRS "."
    EMBED_FILES "sfx_charge.bin" "splash.bin"
    REQUIRES esp_lcd driver nvs_flash esp_timer esp_partition esp_codec_dev bt
)
