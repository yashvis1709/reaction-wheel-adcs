# The controller and app are shared with the PC build (software-in-the-loop),
# so they are compiled straight from their folders, unchanged.
idf_component_register(
    SRCS "main.c"
         "rw_hal_esp32.c"
         "../../controller/rw_controller.c"
         "../../app/rw_app.c"
    INCLUDE_DIRS "."
                 "../../controller"
                 "../../app"
                 "../../hal")
