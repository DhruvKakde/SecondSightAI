idf_component_register(
  SRCS "Navigation.c"
    INCLUDE_DIRS "."
    REQUIRES driver nvs_flash esp_timer
)
