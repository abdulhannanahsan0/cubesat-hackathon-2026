idf_component_register(SRCS "OBC_Firmware.c"
                            "obc_mode.c"
                            "drivers/i2c_sensors.c"
                            "drivers/pi_icd.c"
                            "tasks/i2c0_sensors_task.c"
                            "tasks/heltec_link_task.c"
                            "tasks/rpi5_link_task.c"
                            "tasks/packetizer_task.c"
                            "tasks/sd_card_task.c"
                            "pus.c"
                            "obc_time.c"
                            "payload_chain.c"
                            "hk/hk_sched.c"
                            "tasks/hk_task.c"
                            "tasks/adcs_logger.c"
                            "cltu_rx.c"
                            "bench_wifi.c"
                    INCLUDE_DIRS "." "drivers" "tasks" "hk"
                    PRIV_REQUIRES driver nvs_flash esp_timer
                                  esp_driver_spi esp_driver_uart
                                  esp_driver_gpio esp_driver_i2c
                                  fatfs vfs esp_wifi esp_netif esp_event lwip)
