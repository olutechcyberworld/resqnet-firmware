#pragma once
void senseTaskFn(void* param);
void initSensors(); // I2C sensor init, called once from setup() before tasks start
