idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES led button cc1101 relay ntc rf_protocol
)
