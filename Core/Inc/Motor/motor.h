#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include <stm32f4xx_hal.h>

#include "conf.h"
#include "types.h"

typedef struct {
    TIM_HandleTypeDef* htimENC;
    TIM_HandleTypeDef* htimPWM;
    u32 channelPWM;

    u32 count, prevCount;
    i32 delta;
    u32 time, prevTime, deltaTime;
    float vitesse;

    i32 countOdo, prevCountOdo;
    i32 deltaOdo;

    bool isFirstTime;
} Moteur_t;

void initMoteur(Moteur_t* m, TIM_HandleTypeDef* enc, TIM_HandleTypeDef* pwm, u32 channel);
void calculVitesse(Moteur_t* m, u32 currentTime);

#endif /* MOTOR_H */