#include <math.h>
#include <stdatomic.h>
#include "odometrie.h"
#include "conf.h"
#include "motor.h"
#include "types.h"

void initOdometrie(Odometrie_t* odo) {
    odo->x = 0.0f;
    odo->y = 0.0f;
    odo->theta = 0.0f;
    odo->distanceTotale = 0.0f;
}

void calculOdometrie(Odometrie_t *odo, i32 deltaGauche, i32 deltaDroite) {
    float dGauche = (float)deltaGauche * COUNTS_TO_METER;
    float dDroite = (float)deltaDroite * COUNTS_TO_METER;

    float dCentre = (dGauche + dDroite) / 2.0f;

    float deltaTheta = (dGauche - dDroite) / ENTRAXE_ROUE;

    odo->theta += deltaTheta;
    if (odo->theta > PI)  odo->theta -= 2.0f * PI;
    if (odo->theta < -PI) odo->theta += 2.0f * PI;

    odo->x += dCentre * cosf(odo->theta);
    odo->y += dCentre * sinf(odo->theta);

    odo->distanceTotale += fabsf(dCentre);
}

void calculDeltaOdometrie(Moteur_t* m) {
    m->countOdo = m->htimENC->Instance->CNT;

    m->deltaOdo = (i16)(m->countOdo - m->prevCountOdo);

    m->prevCountOdo = m->countOdo;
}
