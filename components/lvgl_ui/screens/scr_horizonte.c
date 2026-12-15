#include "scr_horizonte.h"
#include "screens.h"
#include "ui.h"
#include "esp_log.h"
#include "bsp_imu.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>
#include <stdlib.h>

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

/* Suavizado del movimiento, en SEGUNDOS (constante de tiempo del filtro).
 * Se calcula con el tiempo real entre pasos, asi la respuesta es la misma
 * aunque la pantalla tarde mas o menos en dibujar. Mas chico = mas rapido. */
#define SUAVIZADO_S      0.08f

/* No redibujar por cambios menores a esto (ruido del acelerometro).
 * Redibujar la imagen rotada es lo mas pesado para el ESP32. */
#define ANG_MIN_DECIMAS  6     /* 0.6 grados de roll */
#define DY_MIN_PX        2     /* 2 pixeles de pitch (~0.7 grados) */

static float s_pitch_obj = 0, s_roll_obj = 0;   /* a donde tiene que ir  */
static float s_pitch     = 0, s_roll     = 0;   /* donde esta ahora      */
static int   s_dy_ant = 9999, s_ang_ant = 9999, s_lbl_p = 9999, s_lbl_r = 9999;

/* ------------------------------------------------------------------------
 * Acelerometro QMI8658: el horizonte muestra la actitud REAL de la placa
 * respecto de la gravedad, sin importar como estaba al tocar "Iniciar".
 *
 * Ejes del QMI8658 en esta placa (serigrafia, mirando la placa de atras con
 * el USB abajo: X hacia arriba, Y hacia la izquierda). Vista de frente, con la
 * pantalla horizontal como se usa:
 *     derecha = -X     arriba = +Y     hacia adentro de la pantalla = +Z
 * El acelerometro quieto mide +1 g hacia ARRIBA (reaccion a la gravedad).
 *
 * IMU_REFERENCIA: posicion que cuenta como "nivelado" (pitch 0, roll 0)
 *   0 = placa PARADA, pantalla mirando al piloto (como en el panel del avion)
 *   1 = placa ACOSTADA sobre la mesa, pantalla hacia arriba
 * (los sliders SldPitch/SldRoll de SquareLine se borran en prepare())
 * ------------------------------------------------------------------------ */
#define IMU_REFERENCIA     0
#define IMU_INVERTIR_PITCH 0          /* 1 = invierte el sentido del pitch */
#define IMU_INVERTIR_ROLL  0          /* 1 = invierte el sentido del roll  */
#define IMU_FILTRO_S     0.10f        /* filtro del acelerometro, en segundos (filtra el pulso de la mano) */
#define IMU_LOG_CADA     25           /* pasos (25 x 20 ms = 0.5 s) entre logs */

#define RAD_A_GRADOS     57.29578f

static float s_man_pitch = 0, s_man_roll = 0;   /* ajuste manual (opcional) */
static float s_imu_pitch = 0, s_imu_roll = 0;   /* aporte del acelerometro   */
static float s_g[3];                            /* aceleracion filtrada (g)  */
static bool  s_imu_listo = false;
static int   s_log_cnt = 0;
static uint32_t s_t_ant = 0;                    /* lv_tick del paso anterior */
static float s_dt = 0.02f;                      /* segundos entre pasos      */

/* Coeficiente de un filtro pasa bajos de 1er orden para un paso de dt. */
static float alfa(float tau)
{
    if (tau <= 0.0f) return 1.0f;
    return 1.0f - expf(-s_dt / tau);
}

/* Arranca el filtro con una lectura (no calibra: la referencia es fija). */
static void imu_iniciar(void)
{
    s_imu_listo = false;
    if (!bsp_imu_ok()) return;
    if (bsp_imu_leer_acel(&s_g[0], &s_g[1], &s_g[2]) == ESP_OK) {
        s_imu_listo = true;
        ESP_LOGI(TAG, "IMU listo. acel = (%.2f, %.2f, %.2f)", s_g[0], s_g[1], s_g[2]);
    }
}

/* Lee el acelerometro y calcula pitch y roll respecto de la gravedad. */
static void imu_actualizar(void)
{
    if (!s_imu_listo) return;
    float a[3];
    if (bsp_imu_leer_acel(&a[0], &a[1], &a[2]) != ESP_OK) return;
    float k_imu = alfa(IMU_FILTRO_S);
    for (int k = 0; k < 3; k++) s_g[k] += (a[k] - s_g[k]) * k_imu;

    /* "Arriba" medido, expresado en los ejes del avion:
     *   ar = sobre la derecha, af = sobre adelante (nariz), au = sobre arriba */
#if IMU_REFERENCIA == 0
    float ar = -s_g[0];   /* derecha  = -X                    */
    float af =  s_g[2];   /* adelante = +Z (hacia la pantalla) */
    float au =  s_g[1];   /* arriba   = +Y                    */
#else
    float ar = -s_g[0];   /* derecha  = -X                          */
    float af =  s_g[1];   /* adelante = +Y (borde de arriba)        */
    float au = -s_g[2];   /* arriba   = -Z (pantalla hacia arriba)   */
#endif

    /* Ala derecha abajo -> la derecha baja, ar < 0 -> roll +.
     * Nariz arriba     -> adelante sube,  af > 0 -> pitch +. */
    float roll  = atan2f(-ar, au) * RAD_A_GRADOS;
    float pitch = atan2f(af, sqrtf(ar * ar + au * au)) * RAD_A_GRADOS;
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

/* Dibuja el horizonte en la posicion indicada (grados, con decimales). */
static void dibujar(float pitch, float roll)
{
    pitch = clampf(pitch, PITCH_MAX);
    roll  = clampf(roll, ROLL_MAX);

    int dy  = (int)lroundf(pitch * PX_POR_GRADO);   /* nariz arriba -> baja */
    int ang = (int)lroundf(-roll * 10.0f);           /* decimas de grado     */

    if (abs(dy - s_dy_ant) >= DY_MIN_PX || abs(ang - s_ang_ant) >= ANG_MIN_DECIMAS) {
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
    /* Ajuste manual que se suma al acelerometro (0 = solo acelerometro). */
    s_man_pitch = clampf((float)pitch, PITCH_MAX);
    s_man_roll  = clampf((float)roll, ROLL_MAX);
}

static void nivelar(void)
{
    s_pitch_obj = s_roll_obj = s_pitch = s_roll = 0;
    dibujar(0, 0);
}

void scr_horizonte_prepare(void)
{
    lv_img_set_zoom(ui_Image2, ZOOM_HORIZONTE);

    /* El indice de roll gira alrededor de su centro (= centro de la pantalla). */
    const lv_img_dsc_t *ind = &ui_img_indice_roll__3__png;
    lv_img_set_pivot(ui_Image4, ind->header.w / 2, ind->header.h / 2);

    /* Sin suavizado de bordes al rotar: mucho mas rapido de dibujar. */
    lv_img_set_antialias(ui_Image2, false);
    lv_img_set_antialias(ui_Image4, false);

    /* Los sliders ya no se usan: se borran de la pantalla. */
    if (ui_SldPitch) { lv_obj_del(ui_SldPitch); ui_SldPitch = NULL; }
    if (ui_SldRoll)  { lv_obj_del(ui_SldRoll);  ui_SldRoll  = NULL; }

    nivelar();
    ESP_LOGD(TAG, "prepare");
}

void scr_horizonte_init(void)
{
    /* Cada vez que se entra a la pantalla: arranca el acelerometro. El
     * horizonte muestra enseguida la actitud real de la placa. */
    nivelar();
    imu_iniciar();
    s_t_ant = lv_tick_get();
}

void scr_horizonte_uninit(void)
{
}

void scr_horizonte_step(void)
{
    /* Cada ~20 ms: objetivo = acelerometro (+ ajuste manual), y el horizonte se
     * acerca a ese valor de a poco (filtro pasa bajos). */
    /* Tiempo real desde el paso anterior (si la pantalla tarda en dibujar,
     * los pasos se separan y el filtro lo compensa). */
    uint32_t ahora = lv_tick_get();
    s_dt = (ahora - s_t_ant) / 1000.0f;
    if (s_dt <= 0.0f || s_dt > 0.5f) s_dt = 0.02f;
    s_t_ant = ahora;

    imu_actualizar();
    s_pitch_obj = clampf(s_imu_pitch + s_man_pitch, PITCH_MAX);
    s_roll_obj  = clampf(s_imu_roll  + s_man_roll,  ROLL_MAX);

    float k = alfa(SUAVIZADO_S);
    s_pitch += (s_pitch_obj - s_pitch) * k;
    s_roll  += (s_roll_obj  - s_roll)  * k;
    dibujar(s_pitch, s_roll);
}
