#include "scr_horizonte.h"
#include "screens.h"
#include "ui.h"
#include "esp_log.h"
#include "bsp_imu.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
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

/* ------------------------------------------------------------------------
 * Acelerometro QMI8658: el horizonte tambien se mueve al inclinar la placa.
 *
 * Al entrar a la pantalla se toma la posicion actual de la placa como
 * "nivelado" (sirve acostada sobre la mesa o parada en la mano). Despues,
 * pitch y roll salen de cuanto se movio la gravedad respecto de esa posicion.
 * Lo que marcan los sliders se suma encima (con los sliders en 0 manda el
 * movimiento fisico).
 *
 * IMU_DERECHA: eje del chip que apunta a la DERECHA de la pantalla
 * (x, y, z del QMI8658). Si al inclinar a la derecha el horizonte gira al
 * reves, invertir el signo; si pitch y roll estan cruzados, cambiar de eje.
 * ------------------------------------------------------------------------ */
#define IMU_DERECHA_X    0.0f
#define IMU_DERECHA_Y    1.0f
#define IMU_DERECHA_Z    0.0f
#define IMU_INVERTIR_PITCH 0          /* 1 = invierte el sentido del pitch */
#define IMU_INVERTIR_ROLL  0          /* 1 = invierte el sentido del roll  */
#define IMU_FILTRO       0.25f        /* filtro del acelerometro (0.05 .. 1)  */
#define IMU_LOG_CADA     25           /* pasos (25 x 20 ms = 0.5 s) entre logs */

#define RAD_A_GRADOS     57.29578f

static float s_sld_pitch = 0, s_sld_roll = 0;   /* aporte de los sliders     */
static float s_imu_pitch = 0, s_imu_roll = 0;   /* aporte del acelerometro   */
static float s_g[3];                            /* gravedad filtrada (g)     */
static float s_r[3], s_f[3], s_u[3];            /* ejes derecha/adelante/arriba */
static bool  s_imu_listo = false;
static int   s_log_cnt = 0;

static void normalizar(float v[3])
{
    float n = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (n > 1e-6f) { v[0] /= n; v[1] /= n; v[2] /= n; }
}

static float punto(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/* Toma la posicion actual como "nivelado" y arma los ejes de referencia. */
static void imu_calibrar(void)
{
    s_imu_listo = false;
    s_imu_pitch = s_imu_roll = 0;
    if (!bsp_imu_ok()) return;

    float suma[3] = { 0, 0, 0 };
    int n = 0;
    for (int i = 0; i < 10; i++) {
        float ax, ay, az;
        if (bsp_imu_leer_acel(&ax, &ay, &az) == ESP_OK) {
            suma[0] += ax; suma[1] += ay; suma[2] += az; n++;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if (n == 0) return;

    for (int k = 0; k < 3; k++) s_g[k] = suma[k] / n;

    /* arriba = contrario a la gravedad */
    s_u[0] = -s_g[0]; s_u[1] = -s_g[1]; s_u[2] = -s_g[2];
    normalizar(s_u);
    /* derecha = eje derecho de la pantalla, sin la parte vertical */
    float d[3] = { IMU_DERECHA_X, IMU_DERECHA_Y, IMU_DERECHA_Z };
    float p = punto(d, s_u);
    for (int k = 0; k < 3; k++) s_r[k] = d[k] - p * s_u[k];
    normalizar(s_r);
    /* adelante = arriba x derecha */
    s_f[0] = s_u[1] * s_r[2] - s_u[2] * s_r[1];
    s_f[1] = s_u[2] * s_r[0] - s_u[0] * s_r[2];
    s_f[2] = s_u[0] * s_r[1] - s_u[1] * s_r[0];

    s_imu_listo = true;
    ESP_LOGI(TAG, "IMU nivelado. g = (%.2f, %.2f, %.2f)", s_g[0], s_g[1], s_g[2]);
}

/* Lee el acelerometro y calcula pitch y roll respecto de la posicion nivelada. */
static void imu_actualizar(void)
{
    if (!s_imu_listo) return;
    float a[3];
    if (bsp_imu_leer_acel(&a[0], &a[1], &a[2]) != ESP_OK) return;
    for (int k = 0; k < 3; k++) s_g[k] += (a[k] - s_g[k]) * IMU_FILTRO;

    float gr = punto(s_g, s_r);   /* gravedad hacia la derecha   */
    float gf = punto(s_g, s_f);   /* gravedad hacia adelante     */
    float gu = punto(s_g, s_u);   /* gravedad hacia arriba (< 0) */

    /* Ala derecha abajo -> la gravedad se corre a la derecha -> roll +.
     * Nariz arriba     -> la gravedad se corre hacia atras  -> pitch +. */
    float roll  = atan2f(gr, -gu) * RAD_A_GRADOS;
    float pitch = atan2f(-gf, sqrtf(gr * gr + gu * gu)) * RAD_A_GRADOS;
    s_imu_roll  = IMU_INVERTIR_ROLL  ? -roll  : roll;
    s_imu_pitch = IMU_INVERTIR_PITCH ? -pitch : pitch;

    if (++s_log_cnt >= IMU_LOG_CADA) {
        s_log_cnt = 0;
        ESP_LOGI(TAG, "acel x=%.2f y=%.2f z=%.2f | pitch=%.1f roll=%.1f",
                 a[0], a[1], a[2], s_imu_pitch, s_imu_roll);
    }
}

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
    /* Fija a mano el aporte de los sliders; step() lo lleva suave hasta ahi. */
    s_sld_pitch = clampf((float)pitch, PITCH_MAX);
    s_sld_roll  = clampf((float)roll, ROLL_MAX);
}

static void on_slider_changed(lv_event_t *e)
{
    (void)e;
    s_sld_pitch = curva_expo(lv_slider_get_value(ui_SldPitch), PITCH_MAX);
    s_sld_roll  = curva_expo(lv_slider_get_value(ui_SldRoll),  ROLL_MAX);
}

static void nivelar(void)
{
    lv_slider_set_value(ui_SldPitch, 0, LV_ANIM_OFF);
    lv_slider_set_value(ui_SldRoll,  0, LV_ANIM_OFF);
    s_pitch_obj = s_roll_obj = s_pitch = s_roll = 0;
    s_sld_pitch = s_sld_roll = 0;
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
    /* Cada vez que se entra a la pantalla arranca nivelado y toma la
     * posicion actual de la placa como referencia del acelerometro. */
    nivelar();
    imu_calibrar();
}

void scr_horizonte_uninit(void)
{
}

void scr_horizonte_step(void)
{
    /* Cada ~20 ms: objetivo = acelerometro + sliders, y el horizonte se
     * acerca a ese valor de a poco (filtro pasa bajos). */
    imu_actualizar();
    s_pitch_obj = clampf(s_imu_pitch + s_sld_pitch, PITCH_MAX);
    s_roll_obj  = clampf(s_imu_roll  + s_sld_roll,  ROLL_MAX);

    s_pitch += (s_pitch_obj - s_pitch) * SUAVIZADO;
    s_roll  += (s_roll_obj  - s_roll)  * SUAVIZADO;
    dibujar(s_pitch, s_roll);
}
