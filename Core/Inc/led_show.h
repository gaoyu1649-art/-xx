#ifndef CARROTCUP_LED_SHOW_H
#define CARROTCUP_LED_SHOW_H

void LedShow_Task(void *argument);
/* 右摇杆按压（RC_KEY_RGB_TOGGLE）：只切换灯带输出，不改变行驶/机械臂/使命状态。 */
void LedShow_Toggle(void);

#endif
