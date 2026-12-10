SET(SOURCES screens/ui_ScrBienvenida.c
    screens/ui_ScrHorizonte.c
    ui.c
    components/ui_comp_hook.c
    ui_helpers.c
    images/ui_img_horizonte_png.c
    images/ui_img_escala_avion_png.c
    images/ui_img_indice_roll__3__png.c)

add_library(ui ${SOURCES})
