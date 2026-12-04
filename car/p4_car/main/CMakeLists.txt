idf_component_register(
    SRCS
        "main.c"
        "motor.c"
        "car.c"
        "car_task.c"
        "encoder.c"
        "odometry.c"
        "motion.c"
        "pid.c"
        "status_led.c"
        "selftest.c"
        "vofa.c"
        "pidtune.c"
        "mpu6050.c"
        "nav_map.c"
        "nav.c"
        "lcd.c"
        "lcd_ui.c"
        "link.c"
    INCLUDE_DIRS "."
    REQUIRES esp_lcd
    PRIV_REQUIRES esp_timer
)
