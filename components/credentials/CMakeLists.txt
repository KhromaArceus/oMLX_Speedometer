idf_component_register(
    SRCS "credentials.c"
    INCLUDE_DIRS "include"
    REQUIRES json joltwallet__littlefs
)
