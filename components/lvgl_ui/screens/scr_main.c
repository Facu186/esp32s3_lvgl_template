#include "scr_main.h"
#include "screens.h"
#include "ui.h"
#include "esp_log.h"

/* Controlador de ScrBienvenida. El boton "Iniciar" ya cambia a ScrHorizonte
 * con el evento que se configuro en SquareLine, asi que aca no hace falta nada. */

static const char *TAG = "scr_main";

void scr_main_prepare(void) { ESP_LOGD(TAG, "prepare"); }
void scr_main_init(void)    { ESP_LOGD(TAG, "init"); }
void scr_main_uninit(void)  { ESP_LOGD(TAG, "uninit"); }
void scr_main_step(void)    { }
