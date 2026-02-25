# See the build system documentation in IDF programming guide
# for more information about component CMakeLists.txt files.

#idf_component_register(
#    SRCS main.c         # list the source files of this component
 #   INCLUDE_DIRS        # optional, add here public include directories
 #   PRIV_INCLUDE_DIRS   # optional, add here private include directories
 #   REQUIRES            # optional, list the public requirements (component names)
 #   PRIV_REQUIRES       # optional, list the private requirements
#)

idf_component_register(
    SRCS
        "main.c"
        "mesh_adaptive.c"
        "task_manager.c"
        "power_manager.c"
    INCLUDE_DIRS "."
    REQUIRES
        nvs_flash
        bt
        #esp_ble_mesh
        freertos
        esp_timer
        esp_pm
        log
        soc
)

# Link math library for powf() in collision probability estimator
target_link_libraries(${COMPONENT_LIB} PUBLIC m)

