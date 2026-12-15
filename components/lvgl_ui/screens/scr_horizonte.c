#include "scr_horizonte.h"
#include "screens.h"
#include "ui.h"
#include "esp_log.h"
#include <math.h>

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

/* ------------------------------------------------------------------------
 * Sensibilidad de los sliders (correccion del profesor: era muy sensible).
 *
 * 1) Resolucion: el slider trabaja con +-SLD_PASOS pasos en vez de +-30/+-60,
 *    asi cada pixel de recorrido no equivale a 1 grado o mas.
 * 2) Curva "expo" (como en los radiocontroles): cerca del centro el
 *    horizonte se mueve mucho mas lento y en los extremos se sigue llegando a
 *    PITCH_MAX / ROLL_MAX.
 *       salida = MAX * (EXPO * x^3 + (1 - EXPO) * x),   x en [-1, 1]
 *    Con EXPO = 0.7 la sensibilidad en el centro es 0.3 de la original
 *    (unas 3 veces menos). 0.0 = lineal como antes, 1.0 = lo mas suave.
 * 3) Suavizado: el horizonte se acerca al valor del slider de a poco
 *    (filtro pasa bajos en step(), cada 20 ms) en vez de saltar.
 *    SUAVIZADO mas chico = mas lento y suave (0.05 .. 1.0; 1.0 = sin filtro).
 * ------------------------------------------------------------------------ */
#define SLD_PASOS      1000
#define EXPO           0.7f
#define SUAVIZADO      0.15f

static float s_pitch_obj = 0, s_roll_obj = 0;   /* a donde tiene que ir  */
static float s_pitch     = 0, s_roll     = 0;   /* donde esta ahora      */
static int   s_dy_ant = 9999, s_ang_ant = 9999, s_lbl_p = 9999, s_lbl_r = 9999;

static float clampf(float v, float lim)
{
    if (v > lim)  return lim;
    if (v < -lim) return -lim;
    return v;
}

static float curva_expo(int valor_slider, float max)
{
    float x = (float)valor_slider / SLD_PASOS;
    return max * (EXPO * x * x * x + (1.0f - EXPO) * x);
}

/* Dibuja el horizonte en la posicion indicada (grados, con decimales). */
static void dibujar(float pitch, float roll)
{
    pitch = clampf(pitch, PITCH_MAX);
    roll  = clampf(roll, ROLL_MAX);

    int dy  = (int)lroundf(pitch * PX_POR_GRADO);   /* nariz arriba -> baja */
    int ang = (int)lroundf(-roll * 10.0f);           /* decimas de grado     */

    if (dy != s_dy_ant || ang != s_ang_ant) {         /* solo si cambio algo */
        const lv_img_dsc_t *img = &ui_img_horizonte_png;
        lv_coord_t cx = img->header.w / 2;
        lv_coord_t cy = img->header.h / 2;

        lv_obj_set_y(ui_Image2, dy);
        /* El pivote es el punto de la imagen que queda en el centro de la
         * pantalla, asi gira alrededor del avion aunque este desplazado. */
        lv_img_set_pivot(ui_Image2, cx, cy - dy);
        /* Alabeo a la derecha -> horizonte antihorario (LVGL: + = horario). */
        lv_img_set_angle(ui_Image2, (int16_t)ang);
        lv_img_set_angle(ui_Image4, (int16_t)ang);
        s_dy_ant = dy;
        s_ang_ant = ang;
    }

    int lp = (int)lroundf(pitch), lr = (int)lroundf(roll);
    if (lp != s_lbl_p) { lv_label_set_text_fmt(ui_LblPitch, "Pitch %d°", lp); s_lbl_p = lp; }
    if (lr != s_lbl_r) { lv_label_set_text_fmt(ui_Label6,   "Roll %d°",  lr); s_lbl_r = lr; }
}

void scr_horizonte_set(int pitch, int roll)
{
    /* Para un sensor: fija el objetivo; step() lo lleva suave hasta ahi. */
    s_pitch_obj = clampf((float)pitch, PITCH_MAX);
    s_roll_obj  = clampf((float)roll, ROLL_MAX);
}

static void on_slider_changed(lv_event_t *e)
{
    (void)e;
    s_pitch_obj = curva_expo(lv_slider_get_value(ui_SldPitch), PITCH_MAX);
    s_roll_obj  = curva_expo(lv_slider_get_value(ui_SldRoll),  ROLL_MAX);
}

static void nivelar(void)
{
    lv_slider_set_value(ui_SldPitch, 0, LV_ANIM_OFF);
    lv_slider_set_value(ui_SldRoll,  0, LV_ANIM_OFF);
    s_pitch_obj = s_roll_obj = s_pitch = s_roll = 0;
    dibujar(0, 0);
}

void scr_horizonte_prepare(void)
{
    lv_img_set_zoom(ui_Image2, ZOOM_HORIZONTE);

    /* El indice de roll gira alrededor de su centro (= centro de la pantalla). */
    const lv_img_dsc_t *ind = &ui_img_indice_roll__3__png;
    lv_img_set_pivot(ui_Image4, ind->header.w / 2, ind->header.h / 2);

    /* Reemplaza el rango de SquareLine (-30..30 / -60..60) por mas pasos. */
    lv_slider_set_range(ui_SldPitch, -SLD_PASOS, SLD_PASOS);
    lv_slider_set_range(ui_SldRoll,  -SLD_PASOS, SLD_PASOS);

    lv_obj_add_event_cb(ui_SldPitch, on_slider_changed, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_add_event_cb(ui_SldRoll,  on_slider_changed, LV_EVENT_VALUE_CHANGED, NULL);

    nivelar();
    ESP_LOGD(TAG, "prepare");
}

void scr_horizonte_init(void)
{
    /* Cada vez que se entra a la pantalla arranca nivelado. */
    nivelar();
}

void scr_horizonte_uninit(void)
{
}

void scr_horizonte_step(void)
{
    /* Cada ~20 ms: acerca el horizonte al valor objetivo (filtro pasa bajos). */
    s_pitch += (s_pitch_obj - s_pitch) * SUAVIZADO;
    s_roll  += (s_roll_obj  - s_roll)  * SUAVIZADO;
    dibujar(s_pitch, s_roll);
}
