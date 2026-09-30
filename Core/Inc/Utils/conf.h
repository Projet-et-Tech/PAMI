#ifndef CONF_H
#define CONF_H

#define PI 3.14159265358979323846

// ==================================================================
//      HARDWARE / TIMERS
// ==================================================================
#define FREQ_CLK 100000000.0f
#define PULSE_OFFSET 28U // OC timer pulse
#define PERIOD_UPDATE_PID 2000000 // <=> 20ms à 100MHz (freq TIM5)
#define PERIOD_UPDATE_ODO 1000000 // <=> 10ms à 100MHz (freq TIM5)
#define INIT_PWM_VAL 0

// ==================================================================
//      CODEUSES / CONSTANTES MECANIQUES
// ==================================================================
#define RAYON_ROUE_M 30e-3 // 30mm
#define PERIMETRE_ROUE_M (2.0 * PI * RAYON_ROUE_M)
#define ENTRAXE_ROUE 96e-3 // 96mm

#define MODE 4 // mode quadrature (4 counts pour 1 impulsion codeuse)
#define PULSE_CODEUSE 7.0f // float pour garantir une division flotante ci-après
#define RAPPORT_REDUCTION 150
#define COUNTS_PAR_TOUR (MODE * PULSE_CODEUSE * RAPPORT_REDUCTION)

#define DELTA_TO_RPM ((60.0f * FREQ_CLK) / (COUNTS_PAR_TOUR ))
#define DELTA_TO_MS ((PERIMETRE_ROUE_M * FREQ_CLK) / (COUNTS_PAR_TOUR )) // m/s
#define COUNTS_TO_METER (PERIMETRE_ROUE_M / COUNTS_PAR_TOUR)

#endif /* CONF_H */