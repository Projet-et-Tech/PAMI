#ifndef ASSERV_H
#define ASSERV_H

typedef struct {
    float Kp, Ki, Kd;
    float erreur, prevErreur;
    float erreurIntegrale, erreurDerive;
    float outputMax, outputMin;
    float output;
} PID_t;

void initPID(PID_t* pid, float kp, float ki, float kd, float outMin, float outMax);
void calculPID(PID_t* pid, float consigne, float mesureVitesse);

#endif /* ASSERV_H */