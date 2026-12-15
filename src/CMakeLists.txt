# This file was automatically generated for projects
# without default 'CMakeLists.txt' file.

FILE(GLOB_RECURSE app_sources ${CMAKE_SOURCE_DIR}/src/*.*)

idf_component_register(SRCS "new.c"
                    INCLUDE_DIRS "."
                    REQUIRES driver nvs_flash esp_wifi esp_http_client)



