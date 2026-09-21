#include "stm32f4xx_hal.h"
#include <math.h>
#include <stdbool.h>

#include "conf.h"
#include "asserv.h"

void initPID(PID_t* pid, float kp, float ki, float kd, float outMin, float outMax) {
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->outputMin = outMin;
    pid->outputMax = outMax;
}

void calculPID(PID_t* pid, float consigne, float mesureVitesse) {
    pid->erreur = consigne - mesureVitesse;

    pid->erreurDerive = pid->erreur - pid->prevErreur;

    float outputTemp = pid->erreur * pid->Kp + pid->erreurIntegrale * pid->Ki + pid->erreurDerive * pid->Kd;

    // Anti-windup (Clamping) : on intègre seulement si on n'est pas saturé
    bool overload = outputTemp >= pid->outputMax || outputTemp <= pid->outputMin;
    if (!overload) {
        pid->erreurIntegrale += pid->erreur;
    }

    pid->output = pid->erreur * pid->Kp + pid->erreurIntegrale * pid->Ki + pid->erreurDerive * pid->Kd;
    pid->output = fmaxf(pid->outputMin, fminf(pid->outputMax, pid->output));

    pid->prevErreur = pid->erreur;
}