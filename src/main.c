

/* * *********************************************************
El codigo habilita el BLE para mandar como Notifiable la lectura de la 
temperatura que ademas se muestra en la matriz de leds como texto en SCROLL
y manda como Notifiable el conteo de cuantas veces se han oprimido los botones A y B
todo en un mismo servicio pero en caracteristicas diferentes
* ********************************************************* */

#include <zephyr/kernel.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/display/mb_display.h>  
#include <zephyr/drivers/sensor.h>
#include <zephyr/devicetree.h>

LOG_MODULE_REGISTER(BLE, LOG_LEVEL_INF);

// TEMPERATURA 

const struct device *temp_dev;
struct sensor_value temperature;
int T1, T2;
static uint8_t tempC = 0;
// ---------------------- BOTONES --------------------------

// Botón A: alias sw0
#define BUTTON_A_NODE DT_ALIAS(sw0)
static const struct gpio_dt_spec bA = GPIO_DT_SPEC_GET(BUTTON_A_NODE, gpios);
static struct gpio_callback button_cb_a;

static void bA_ISR(const struct device *dev, struct gpio_callback *cb,
                   uint32_t pins);

// Botón B: alias sw1
#define BUTTON_B_NODE DT_ALIAS(sw1)
static const struct gpio_dt_spec bB = GPIO_DT_SPEC_GET(BUTTON_B_NODE, gpios);
static struct gpio_callback button_cb_b;

static void bB_ISR(const struct device *dev, struct gpio_callback *cb,
                   uint32_t pins);

// ---------------------- ADVERTISING --------------------------

// UUID base (puede ser la misma que en tu ejemplo original, solo cuida que
// coincida con la del servicio GATT de abajo)
static const struct bt_data ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA_BYTES(BT_DATA_UUID128_ALL,
        0xf0, 0xde, 0xbc, 0x9a, 0x78, 0x56, 0x34, 0x12,
        0xf0, 0xde, 0xbc, 0x9a, 0x78, 0x56, 0x34, 0x12),
};

static const struct bt_data sd[] = {
    BT_DATA(BT_DATA_NAME_COMPLETE,
            CONFIG_BT_DEVICE_NAME,
            sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

static const struct bt_le_adv_param adv_params = {
    .options = BT_LE_ADV_OPT_CONN,
    .interval_min = BT_GAP_ADV_FAST_INT_MIN_2,
    .interval_max = BT_GAP_ADV_FAST_INT_MAX_2,
};

// ---------------------- BLE / GATT --------------------------

static uint8_t valueA = 0;
static uint8_t valueB = 0;
static struct bt_conn *current_conn;

// CCC para característica A
static void button_ccc_cfg_changedA(const struct bt_gatt_attr *attr,
                                    uint16_t value)
{
    LOG_INF("Notificaciones A %s",
            value == BT_GATT_CCC_NOTIFY ? "habilitadas" : "deshabilitadas");
}

// CCC para característica B
static void button_ccc_cfg_changedB(const struct bt_gatt_attr *attr,
                                    uint16_t value)
{
    LOG_INF("Notificaciones B %s",
            value == BT_GATT_CCC_NOTIFY ? "habilitadas" : "deshabilitadas");
}

// Temperatura
static ssize_t read_temp_value(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                                 void *buf, uint16_t len, uint16_t offset)
{
    const uint8_t *value_ptr = attr->user_data; 
    
    return bt_gatt_attr_read(conn, attr, buf, len, offset, value_ptr, sizeof(*value_ptr));
}


// Servicio GATT con 2 características: A (f1) y B (f2)
BT_GATT_SERVICE_DEFINE(button_svc,
    BT_GATT_PRIMARY_SERVICE(BT_UUID_DECLARE_128(
        0xf0,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12,
        0xf0,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12)),

    // Característica para botón A (UUID termina en f1)
    BT_GATT_CHARACTERISTIC(BT_UUID_DECLARE_128(
        0xf1,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12,
        0xf0,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12),
        BT_GATT_CHRC_NOTIFY,
        BT_GATT_PERM_NONE,
        NULL, NULL, &valueA),

    BT_GATT_CCC(button_ccc_cfg_changedA,
                BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),

    // Característica para botón B (UUID termina en f2)
    BT_GATT_CHARACTERISTIC(BT_UUID_DECLARE_128(
        0xf2,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12,
        0xf0,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12),
        BT_GATT_CHRC_NOTIFY,
        BT_GATT_PERM_NONE,
        NULL, NULL, &valueB),

    BT_GATT_CCC(button_ccc_cfg_changedB,
                BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
                
    // Temperatura Read 
    BT_GATT_CHARACTERISTIC(BT_UUID_DECLARE_128(
        0xf3,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12, 
        0xf0,0xde,0xbc,0x9a,0x78,0x56,0x34,0x12),
        BT_GATT_CHRC_READ,
        BT_GATT_PERM_READ,
        read_temp_value, NULL, &tempC) //llamada al callback read_button_value
);

// ---------------------- CALLBACKS CONEXIÓN -------------------

static void connected(struct bt_conn *conn, uint8_t err)
{
    if (err) {
        LOG_ERR("Hay un fallo en la conexion :( (err %u)", err);
    } else {
        current_conn = bt_conn_ref(conn);
        LOG_INF("Conectado :) ");
    }
}

static void disconnected(struct bt_conn *conn, uint8_t reason)
{
    LOG_INF("Se desconectó por... (razon # %u)", reason);
    if (current_conn) {
        bt_conn_unref(current_conn);
        current_conn = NULL;
    }

    int ret = bt_le_adv_start(&adv_params, ad, ARRAY_SIZE(ad),
                              sd, ARRAY_SIZE(sd));
    if (ret) {
        LOG_ERR("No se pudo reiniciar el advertising (err %d)", ret);
    } else {
        LOG_INF("Se logra sin problema el advertising");
    }
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
    .connected = connected,
    .disconnected = disconnected,
};

// ---------------------- ISR BOTONES --------------------------

static void bA_ISR(const struct device *dev, struct gpio_callback *cb,
                   uint32_t pins)
{
    valueA++;
    LOG_INF("Boton A presionado %d veces.", valueA);

    if (current_conn) {
        // attrs[2] = valor característica A
        bt_gatt_notify(current_conn, &button_svc.attrs[2],
                       &valueA, sizeof(valueA));
    } else {
        LOG_INF("No hay cliente que reciba (A)");
    }
}

static void bB_ISR(const struct device *dev, struct gpio_callback *cb,
                   uint32_t pins)
{
    valueB++;
    LOG_INF("Boton B presionado %d veces.", valueB);

    if (current_conn) {
        // attrs[5] = valor característica B
        bt_gatt_notify(current_conn, &button_svc.attrs[5],
                       &valueB, sizeof(valueB));
    } else {
        LOG_INF("No hay cliente que reciba (B)");
    }
}

// ---------------------- MAIN --------------------------

int main(void)
{
    int ret;

    LOG_INF("...Inicializacion del BLE...");

    if (!device_is_ready(bA.port)) {
        LOG_ERR("El GPIO del boton A no inicio");
        return 0;
    }
    if (!device_is_ready(bB.port)) {
        LOG_ERR("El GPIO del boton B no inicio");
        return 0;
    }

    // Botón A
    ret = gpio_pin_configure_dt(&bA, GPIO_INPUT | GPIO_PULL_UP);
    if (ret < 0) return 0;

    gpio_init_callback(&button_cb_a, bA_ISR, BIT(bA.pin));
    gpio_add_callback(bA.port, &button_cb_a);
    gpio_pin_interrupt_configure_dt(&bA, GPIO_INT_EDGE_TO_ACTIVE);

    // Botón B
    ret = gpio_pin_configure_dt(&bB, GPIO_INPUT | GPIO_PULL_UP);
    if (ret < 0) return 0;

    gpio_init_callback(&button_cb_b, bB_ISR, BIT(bB.pin));
    gpio_add_callback(bB.port, &button_cb_b);
    gpio_pin_interrupt_configure_dt(&bB, GPIO_INT_EDGE_TO_ACTIVE);

    // Habilitar BLE
    ret = bt_enable(NULL);
    if (ret) {
        LOG_ERR("No funciono el BLE :( (err %d)", ret);
        return 0;
    }
    LOG_INF("Bluetooth OK");

    // Advertising
    ret = bt_le_adv_start(&adv_params, ad, ARRAY_SIZE(ad),
                          sd, ARRAY_SIZE(sd));
    if (ret) {
        LOG_ERR("El Advertising no fue posible :( (err %d)", ret);
        return 0;
    }
    LOG_INF("El Advertising funciona, busca a: %s", CONFIG_BT_DEVICE_NAME);
    
    // Temperatura
    int ret_temp;
    
    LOG_INF("Inicializar Sensor de Temperatura");

    temp_dev = DEVICE_DT_GET_ANY(nordic_nrf_temp);
    if (!device_is_ready(temp_dev)) {
        LOG_ERR("Hubo un fallo en el sensor");
        return 0;
    }

    struct mb_display *disp = mb_display_get();
    
    if (disp == NULL) {
        LOG_ERR("No se pudo obtener el display");
        return 0;
    }
    

    while (1) {
        ret_temp = sensor_sample_fetch(temp_dev);
        if (ret_temp) {
            LOG_ERR("Error (%d) al obtener muestra", ret_temp);
            k_sleep(K_SECONDS(1));
            continue;
        }

        ret_temp = sensor_channel_get(temp_dev, SENSOR_CHAN_DIE_TEMP, &temperature);
        if (ret_temp) {
            LOG_ERR("Error (%d) al obtener canal", ret_temp);
        } else {
            T1 = temperature.val1;
            tempC = T1;
            T2 = temperature.val2 / 100000; 
            LOG_INF("Temperatura: %d.%02d °C", T1, T2);

            char msg[20];
            snprintf(msg, sizeof(msg), "%d.%02dC", T1, T2);

            // Mostrar temperatura en scroll
            mb_display_print(disp, MB_DISPLAY_MODE_SCROLL, 1*MSEC_PER_SEC, "%s", msg); 
            k_sleep(K_SECONDS(6));    
        }

        k_sleep(K_SECONDS(3)); 
    }

    return 0;
}
