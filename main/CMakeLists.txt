idf_component_register(
    SRCS
        "mqtt_handler.c"
        "main.c"
        "system_init.c"
        "sensor_task.c"
        "stats_utils.c"
        "audio_ml.c"
        "risk_alert.c"
        "power_test.c"
        "casa.c"
    INCLUDE_DIRS "."

)
