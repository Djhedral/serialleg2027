#ifndef SAFE_H
#define SAFE_H

#include <stdint.h>

void SoftWareError(const char *where, int16_t line);
void MotorCheck(void);
uint8_t RefereeDataIsOnline(void);
uint8_t RefereeChassisPowerOutputEnabled(void);
#define ERRORCUR()  SoftWareError(__FILE__, __LINE__)
#endif // SAFE_H
