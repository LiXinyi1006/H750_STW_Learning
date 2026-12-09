#ifndef LCD_DASHBOARD_H
#define LCD_DASHBOARD_H

void LcdDashboard_Init(void);
/* Call after the control loop. Each call sends at most one scanline. */
void LcdDashboard_Process(void);

#endif
