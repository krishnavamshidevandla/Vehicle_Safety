#ifndef MQTT_APP_H
#define MQTT_APP_H

#include <stdint.h>

typedef enum
{
    MQTT_APP_WAIT_IP = 0,
    MQTT_APP_DNS_PENDING,
    MQTT_APP_CONNECTING,
    MQTT_APP_CONNECTED,
    MQTT_APP_ERROR
} MQTT_AppStatus;

void MQTT_App_Init(void);
void MQTT_App_Process(void);

extern volatile MQTT_AppStatus mqtt_app_status;
uint8_t MQTT_App_PublishTest(void);
uint8_t MQTT_App_Publish(const char *payload);

#endif
