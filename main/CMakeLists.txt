idf_component_register(SRCS "model_co2.c" "model_alkalinity.c" "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES lora driver)