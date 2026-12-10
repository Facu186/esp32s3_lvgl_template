#include "scr_horizonte.h"
#include "screens.h"
#include "ui.h"
#include "esp_log.h"

static const char *TAG = "scr_horizonte";

/* En horizonte.png las lineas de cabeceo estan cada 10 grados y separadas
 * 30 px, o sea 3 px por grado. */
#define PX_POR_GRADO   3

/* Zoom del horizonte (256 = 100 %). En SquareLine estaba en 200 (78 %), pero
 * a ese tamanio, con mas de unos 18 grados de cabeceo se ve el borde del
 * disco dentro de la ventana. Con 256 el disco tapa la ventana hasta 30 grados. */
#define ZOOM_HORIZONTE 256

#define PITCH_MAX      30
#define ROLL_MAX       60

static int clamp(int v, int lim)
{
    if (v > lim)  return lim;
    if (v < -lim) return -lim;
    return v;
}

void scr_horizonte_set(int pitch, int roll)
{
    pitch = clamp(pitch, PITCH_MAX);
    roll  = clamp(roll, ROLL_MAX);

    const lv_img_dsc_t *img = &ui_img_horizonte_png;
    lv_coord_t cx = img->header.w / 2;
    lv_coord_t cy = img->header.h / 2;

    /* Nariz arriba -> el horizonte baja (y positivo hacia abajo). */
    lv_coord_t dy = (lv_coord_t)(pitch * PX_POR_GRADO);
    lv_obj_set_y(ui_Image2, dy);

    /* El pivote es el punto de la imagen que queda en el centro de la pantalla,
     * asi el horizonte gira alrededor del avion aunque este desplazado. */
    lv_img_set_pivot(ui_Image2, cx, cy - dy);

    /* Alabeo a la derecha -> el horizonte gira en sentido antihorario.
     * LVGL usa decimas de grado y positivo = horario. */
    lv_img_set_angle(ui_Image2, (int16_t)(-roll * 10));
    lv_img_set_angle(ui_Image4, (int16_t)(-roll * 10));

    lv_label_set_text_fmt(ui_LblPitch, "Pitch %d°", pitch);
    lv_label_set_text_fmt(ui_Label6, "Roll %d°", roll);
}

static void on_slider_changed(lv_event_t *e)
{
    (void)e;
    scr_horizonte_set(lv_slider_get_value(ui_SldPitch),
                      lv_slider_get_value(ui_SldRoll));
}

void scr_horizonte_prepare(void)
{
    lv_img_set_zoom(ui_Image2, ZOOM_HORIZONTE);

    /* El indice de roll gira alrededor de su centro (= centro de la pantalla). */
    const lv_img_dsc_t *ind = &ui_img_indice_roll__3__png;
    lv_img_set_pivot(ui_Image4, ind->header.w / 2, ind->header.h / 2);

    lv_obj_add_event_cb(ui_SldPitch, on_slider_changed, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_add_event_cb(ui_SldRoll,  on_slider_changed, LV_EVENT_VALUE_CHANGED, NULL);

    scr_horizonte_set(0, 0);
    ESP_LOGD(TAG, "prepare");
}

void scr_horizonte_init(void)
{
    /* Cada vez que se entra a la pantalla arranca nivelado. */
    lv_slider_set_value(ui_SldPitch, 0, LV_ANIM_OFF);
    lv_slider_set_value(ui_SldRoll,  0, LV_ANIM_OFF);
    scr_horizonte_set(0, 0);
}

void scr_horizonte_uninit(void)
{
}

void scr_horizonte_step(void)
{
    /* Cada ~20 ms. Si se conecta un sensor, aca se leeria y se llamaria a
     * scr_horizonte_set(pitch, roll). */
}
