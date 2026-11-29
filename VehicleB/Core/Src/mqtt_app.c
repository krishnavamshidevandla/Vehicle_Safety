#include "mqtt_app.h"

#include <string.h>
#include "lwip/apps/mqtt.h"
#include "lwip/dns.h"
#include "lwip/netif.h"
#include "lwip/ip4_addr.h"
#include "lwip/err.h"
#include "lwip/sys.h"

#define MQTT_BROKER_HOST  "mqtt.eu.thingsboard.cloud"
#define MQTT_BROKER_PORT  1883U
#define MQTT_CLIENT_ID    "stm32-vehicle-demo-7f31"
#define MQTT_DEVICE_ACCESS_TOKEN  "hgfz2hb5y6z2sr1ou80f"

/* ThingsBoard shared-attribute topics (MQTT Device API) */
#define MQTT_TOPIC_ATTR_UPDATES    "v1/devices/me/attributes"
#define MQTT_TOPIC_ATTR_RESPONSE   "v1/devices/me/attributes/response/+"
#define MQTT_TOPIC_ATTR_REQUEST    "v1/devices/me/attributes/request/1"
#define MQTT_ATTR_REQUEST_PAYLOAD  "{\"sharedKeys\":\"cloud_rain_alert\"}"
#define MQTT_RAIN_ALERT_KEY        "\"cloud_rain_alert\""

#define MQTT_RX_BUFFER_SIZE        256U
#define MQTT_RECONNECT_DELAY_MS    5000U

extern struct netif gnetif;

static mqtt_client_t *mqtt_client = NULL;
static uint8_t mqtt_started = 0U;
static u32_t mqtt_error_tick = 0U;

volatile MQTT_AppStatus mqtt_app_status = MQTT_APP_WAIT_IP;

/* Latest cloud_rain_alert shared attribute */
volatile uint8_t cloud_rain_alert = 0U;

/* Incoming attribute message assembly */
static char    mqtt_rx_buffer[MQTT_RX_BUFFER_SIZE];
static u16_t   mqtt_rx_length = 0U;
static uint8_t mqtt_rx_is_attribute = 0U;
static uint8_t mqtt_rx_overflow = 0U;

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


/* ------------------------------------------------------------------------ */
/*  cloud_rain_alert listener                                               */
/* ------------------------------------------------------------------------ */

/*
 * Looks for "cloud_rain_alert" in a ThingsBoard attribute JSON message.
 * Both message formats are handled:
 *   update   : {"cloud_rain_alert":true}
 *   response : {"shared":{"cloud_rain_alert":true}}
 */
static void MQTT_ParseRainAlert(const char *json)
{
    const char *key = strstr(json, MQTT_RAIN_ALERT_KEY);

    if (key == NULL)
    {
        return;
    }

    const char *value = key + strlen(MQTT_RAIN_ALERT_KEY);

    /* Skip spaces and the colon */
    while ((*value == ' ') || (*value == ':'))
    {
        value++;
    }

    /* Accept a quoted value too: "true" */
    if (*value == '"')
    {
        value++;
    }

    if ((strncmp(value, "true", 4) == 0) || (*value == '1'))
    {
        cloud_rain_alert = 1U;
    }
    else if ((strncmp(value, "false", 5) == 0) || (*value == '0'))
    {
        cloud_rain_alert = 0U;
    }
}

/* Called when a new PUBLISH message starts arriving */
static void MQTT_IncomingPublishCallback(
    void *arg,
    const char *topic,
    u32_t tot_len)
{
    (void)arg;

    mqtt_rx_length = 0U;
    mqtt_rx_overflow = (tot_len >= MQTT_RX_BUFFER_SIZE) ? 1U : 0U;

    /* Matches both the update topic and the .../response/<id> topic */
    mqtt_rx_is_attribute =
        (strncmp(topic,
                 MQTT_TOPIC_ATTR_UPDATES,
                 sizeof(MQTT_TOPIC_ATTR_UPDATES) - 1U) == 0) ? 1U : 0U;
}

/* Called for each chunk of the message payload */
static void MQTT_IncomingDataCallback(
    void *arg,
    const u8_t *data,
    u16_t len,
    u8_t flags)
{
    (void)arg;

    if ((mqtt_rx_is_attribute == 0U) || (mqtt_rx_overflow != 0U))
    {
        return;
    }

    if ((mqtt_rx_length + len) >= MQTT_RX_BUFFER_SIZE)
    {
        mqtt_rx_overflow = 1U;
        return;
    }

    memcpy(&mqtt_rx_buffer[mqtt_rx_length], data, len);
    mqtt_rx_length = (u16_t)(mqtt_rx_length + len);

    if ((flags & MQTT_DATA_FLAG_LAST) != 0U)
    {
        mqtt_rx_buffer[mqtt_rx_length] = '\0';
        MQTT_ParseRainAlert(mqtt_rx_buffer);
    }
}

static void MQTT_SubscribeCallback(void *arg, err_t err)
{
    (void)arg;
    (void)err;
}

/* Subscribe to shared attributes and ask for the current value */
static void MQTT_SubscribeToAttributes(mqtt_client_t *client)
{
    mqtt_set_inpub_callback(
        client,
        MQTT_IncomingPublishCallback,
        MQTT_IncomingDataCallback,
        NULL
    );

    /* Live updates when cloud_rain_alert changes on ThingsBoard */
    (void)mqtt_subscribe(client, MQTT_TOPIC_ATTR_UPDATES, 1,
                         MQTT_SubscribeCallback, NULL);

    /* Reply to the request below (value at the time we connect) */
    (void)mqtt_subscribe(client, MQTT_TOPIC_ATTR_RESPONSE, 1,
                         MQTT_SubscribeCallback, NULL);

    (void)mqtt_publish(client,
                       MQTT_TOPIC_ATTR_REQUEST,
                       MQTT_ATTR_REQUEST_PAYLOAD,
                       (u16_t)strlen(MQTT_ATTR_REQUEST_PAYLOAD),
                       0, 0, NULL, NULL);
}


/* ------------------------------------------------------------------------ */
/*  Connection handling                                                     */
/* ------------------------------------------------------------------------ */

/* Called when MQTT connection succeeds or fails */
static void MQTT_ConnectionCallback(
    mqtt_client_t *client,
    void *arg,
    mqtt_connection_status_t status)
{
    (void)arg;

    if (status == MQTT_CONNECT_ACCEPTED)
    {
        mqtt_app_status = MQTT_APP_CONNECTED;
        MQTT_SubscribeToAttributes(client);
    }
    else
    {
        mqtt_app_status = MQTT_APP_ERROR;
        mqtt_error_tick = sys_now();
    }
}


/* Start MQTT connection after DNS resolves the broker */
static void MQTT_ConnectToBroker(const ip_addr_t *broker_ip)
{
    err_t result;

    if (mqtt_client == NULL || broker_ip == NULL)
    {
        mqtt_app_status = MQTT_APP_ERROR;
        mqtt_error_tick = sys_now();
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
        mqtt_error_tick = sys_now();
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
        mqtt_error_tick = sys_now();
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

    /* After a failure or a lost connection, try again after a short delay */
    if (mqtt_app_status == MQTT_APP_ERROR)
    {
        if ((u32_t)(sys_now() - mqtt_error_tick) >= MQTT_RECONNECT_DELAY_MS)
        {
            mqtt_started = 0U;
            mqtt_app_status = MQTT_APP_WAIT_IP;
        }
        else
        {
            return;
        }
    }

    /* Wait until DHCP has assigned an IPv4 address */
    if (ip4_addr_isany(netif_ip4_addr(&gnetif)))
    {
        if (mqtt_app_status != MQTT_APP_CONNECTED)
        {
            mqtt_app_status = MQTT_APP_WAIT_IP;
        }
        return;
    }

    /* Start the DNS lookup and connection once per connection attempt */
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
            mqtt_error_tick = sys_now();
        }
    }
}

uint8_t MQTT_App_GetRainAlert(void)
{
    return cloud_rain_alert;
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
