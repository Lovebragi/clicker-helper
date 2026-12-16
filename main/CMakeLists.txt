idf_component_register(
    SRCS "main.c" "lcd.c" "screen.c" "calibration.c" "imu.c" "audio.c" "shot.c" "shotlog.c" "trace.c" "ble.c" "rclock.c" "bmi270.c" "bmi2.c" "input.c" "key_logic.c" "hx711.c" "power.c"
    INCLUDE_DIRS "."
    EMBED_FILES "splash.bin" "sfx_laser.bin" "sfx_garand.bin" "sfx_meow1.bin" "sfx_meow7.bin" "sfx_meow8.bin" "sfx_meowv.bin" "sfx_pickup.bin" "sfx_pickup2.bin" "sfx_pickup3.bin" "sfx_tm_nock1.bin" "sfx_tm_nock2.bin" "sfx_tm_pickup1.bin" "sfx_tm_pickup2.bin" "sfx_tm_ratchet1.bin" "sfx_tm_ratchet2.bin" "sfx_tm_release1.bin" "sfx_tm_release2.bin" "sfx_tm_relax.bin" "sfx_ck_welcome.bin" "sfx_ck_nock1.bin" "sfx_ck_nock2.bin" "sfx_ck_pickup.bin" "sfx_ck_ratchet1.bin" "sfx_ck_ratchet2.bin" "sfx_ck_ratchet3.bin" "sfx_ck_relax.bin"
    REQUIRES esp_lcd driver nvs_flash esp_timer esp_partition esp_codec_dev bt
)
