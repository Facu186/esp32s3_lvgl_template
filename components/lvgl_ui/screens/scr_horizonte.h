#ifndef __SCR_HORIZONTE_H__
#define __SCR_HORIZONTE_H__

/**
 * Controlador de la pantalla ScrHorizonte (horizonte artificial).
 *
 * El acelerometro QMI8658 mueve el horizonte (los sliders se borran al iniciar):
 *   - pitch (cabeceo): desplaza la imagen del horizonte (Image2) hacia arriba/abajo
 *   - roll  (alabeo):  gira Image2 y el indice de roll (Image4)
 * Image3 (escala_avion) es la mascara fija con el avion y la escala de roll.
 */
void scr_horizonte_prepare(void);
void scr_horizonte_init(void);
void scr_horizonte_uninit(void);
void scr_horizonte_step(void);

/** Ajuste manual en grados que se suma al acelerometro (0, 0 = solo acelerometro). */
void scr_horizonte_set(int pitch, int roll);

#endif
