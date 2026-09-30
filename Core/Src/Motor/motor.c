#include "motor.h"
#include "conf.h"

void initMoteur(Moteur_t* m, TIM_HandleTypeDef* enc, TIM_HandleTypeDef* pwm, u32 channel) {
    m->htimENC = enc;
    m->htimPWM = pwm;
    m->channelPWM = channel;
    m->isFirstTime = true;
    m->vitesse = 0.0f; // init correct pour les mesures

    m->prevCountOdo = (i32)enc->Instance->CNT;
}

void calculVitesse(Moteur_t* m, u32 currentTime) {
    m->time = currentTime;
    m->count = m->htimENC->Instance->CNT;
        
    if(m->isFirstTime) {
        m->prevCount = m->count;   
        m->prevTime = m->time;
        m->htimENC->Instance->CCR3 = m->htimENC->Instance->CNT + PULSE_OFFSET;
        m->htimENC->Instance->CCR4 = m->htimENC->Instance->CNT - PULSE_OFFSET;
        m->isFirstTime = false;
        return;
    }             
    
    m->delta = (i16)(m->count - m->prevCount);
    m->deltaTime = (u32)(m->time - m->prevTime);

    m->vitesse = ((float)m->delta * DELTA_TO_RPM) / (float)m->deltaTime;
    m->prevCount = m->count;   
    m->prevTime = m->time;
    m->htimENC->Instance->CCR3 = m->htimENC->Instance->CNT + PULSE_OFFSET;
    m->htimENC->Instance->CCR4 = m->htimENC->Instance->CNT - PULSE_OFFSET;
}