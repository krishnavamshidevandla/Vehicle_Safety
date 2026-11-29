#include "mqtt_app.h"

#include <string.h>
#include "lwip/apps/mqtt.h"
#include "lwip/dns.h"
#include "lwip/netif.h"
#include "lwip/ip4_addr.h"
#include "lwip/err.h"

#define MQTT_BROKER_HOST  "mqtt.eu.thingsboard.cloud"
#define MQTT_BROKER_PORT  1883U
#define MQTT_CLIENT_ID    "stm32-vehicle-demo-7f31"
#define MQTT_DEVICE_ACCESS_TOKEN  "hgfz2hb5y6z2sr1ou80f"

extern struct netif gnetif;

static mqtt_client_t *mqtt_client = NULL;
static uint8_t mqtt_started = 0U;

volatile MQTT_AppStatus mqtt_app_status = MQTT_APP_WAIT_IP;

static struct mqtt_connect_client_info_t mqtt_client_info =
{
    .client_id = MQTT_CLIENT_ID,
    .client_user = MQTT_DEVICE_ACCESS_TOKEN,
    .client_pass = NULL,
    .keep_alive = 60,
    .will_topic = NULL,
    .will_msg = NULL,
    .will_qos = 0,
    .will_retain = 0
};




/* Called when MQTT connection succeeds or fails */
static void MQTT_ConnectionCallback(
    mqtt_client_t *client,
    void *arg,
    mqtt_connection_status_t status)
{
    (void)client;
    (void)arg;

    if (status == MQTT_CONNECT_ACCEPTED)
    {
        mqtt_app_status = MQTT_APP_CONNECTED;
    }
    else
    {
        mqtt_app_status = MQTT_APP_ERROR;
    }
}


/* Start MQTT connection after DNS resolves the broker */
static void MQTT_ConnectToBroker(const ip_addr_t *broker_ip)
{
    err_t result;

    if (mqtt_client == NULL || broker_ip == NULL)
    {
        mqtt_app_status = MQTT_APP_ERROR;
        return;
    }

    mqtt_app_status = MQTT_APP_CONNECTING;

    result = mqtt_client_connect(
        mqtt_client,
        broker_ip,
        MQTT_BROKER_PORT,
        MQTT_ConnectionCallback,
        NULL,
        &mqtt_client_info
    );

    if (result != ERR_OK)
    {
        mqtt_app_status = MQTT_APP_ERROR;
    }
}


/* DNS callback */
static void MQTT_DNSCallback(
    const char *name,
    const ip_addr_t *ipaddr,
    void *callback_arg)
{
    (void)name;
    (void)callback_arg;

    if (ipaddr == NULL)
    {
        mqtt_app_status = MQTT_APP_ERROR;
        return;
    }

    MQTT_ConnectToBroker(ipaddr);
}


void MQTT_App_Init(void)
{
    mqtt_client = mqtt_client_new();

    if (mqtt_client == NULL)
    {
        mqtt_app_status = MQTT_APP_ERROR;
        return;
    }

    mqtt_app_status = MQTT_APP_WAIT_IP;
}


/* Call repeatedly from the main loop */
void MQTT_App_Process(void)
{
    err_t result;
    ip_addr_t broker_ip;

    if (mqtt_client == NULL)
    {
        return;
    }

    /* Wait until DHCP has assigned an IPv4 address */
    if (ip4_addr_isany(netif_ip4_addr(&gnetif)))
    {
        mqtt_app_status = MQTT_APP_WAIT_IP;
        return;
    }

    /* Start DNS lookup only once for this first connection test */
    if (mqtt_started == 0U)
    {
        mqtt_started = 1U;
        mqtt_app_status = MQTT_APP_DNS_PENDING;

        result = dns_gethostbyname(
            MQTT_BROKER_HOST,
            &broker_ip,
            MQTT_DNSCallback,
            NULL
        );

        if (result == ERR_OK)
        {
            /* Broker address was already cached */
            MQTT_ConnectToBroker(&broker_ip);
        }
        else if (result != ERR_INPROGRESS)
        {
            mqtt_app_status = MQTT_APP_ERROR;
        }
    }
}

uint8_t MQTT_App_PublishTest(void)
{
    if (mqtt_app_status != MQTT_APP_CONNECTED)
    {
        return 0;
    }

    const char *topic = "rainsense/vehicle-002/telemetry";

    const char *payload =
        "{\"test\":\"STM32 connected to ThingsBoard\",\"connected\":true}";

    err_t result = mqtt_publish(
        mqtt_client,
        topic,
        payload,
        strlen(payload),
        0,          // QoS 0
        0,          // Retain = false
        NULL,
        NULL
    );

    if (result == ERR_OK)
    {
        return 1;   // Publish accepted by LwIP MQTT client
    }

    return 0;
}

uint8_t MQTT_App_Publish(const char *payload)
{
    if ((mqtt_app_status != MQTT_APP_CONNECTED) ||
        (payload == NULL))
    {
        return 0;
    }

    const char *topic = "rainsense/vehicle-002/telemetry";

    err_t result = mqtt_publish(
        mqtt_client,
        topic,
        payload,
        (u16_t)strlen(payload),
        0,      // QoS 0
        0,      // Retain false
        NULL,
        NULL
    );

    return (result == ERR_OK) ? 1 : 0;
}
