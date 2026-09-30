#ifndef ODOMETRIE_H
#define ODOMETRIE_H

#include "motor.h"
#include "types.h"

typedef struct {
    float x;
    float y;
    float theta;
    float distanceTotale;
} Odometrie_t;

void initOdometrie(Odometrie_t* odo);
void calculOdometrie(Odometrie_t* odo, i32 deltaGauche, i32 deltaDroite);
void calculDeltaOdometrie(Moteur_t* m);

#endif /* ODOMETRIE_H */