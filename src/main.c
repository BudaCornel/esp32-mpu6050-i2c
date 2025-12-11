#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c.h"
#include "esp_err.h"
#include "esp_log.h"

#define I2C_MASTER_SCL_IO 22
#define I2C_MASTER_SDA_IO 21
#define I2C_MASTER_NUM I2C_NUM_0
#define I2C_MASTER_FREQ_HZ 400000
#define I2C_MASTER_TX_BUF_DISABLE 0
#define I2C_MASTER_RX_BUF_DISABLE 0

#define MPU6050_ADDR 0x68
#define MPU6050_WHO_AM_I_REG 0x75
#define MP6050_PWR_MGMT_1_REG 0x6B
#define MPU6050_SMPLRT_DIV_REG 0x19
#define MPU6050_CONFIG 0x1A
#define MPU6050_GYRO_CONFIG 0x1B
#define MPU6050_ACCEL_CONFIG 0x1C
#define MPU6050_ACCEL_XOUT_H 0x3B

static const char *TAG = "MPU6050";

typedef struct{
    float ax, ay, az;
    float gx, gy, gz;
    float temp_c;
}mpu6050_data_t;


static esp_err_t i2c_master_init(){

    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
        .clk_flags = 0
    };
    esp_err_t err = i2c_param_config(I2C_MASTER_NUM, &conf);
    if (err != ESP_OK) 
        return err;
    
    err = i2c_driver_install(I2C_MASTER_NUM, conf.mode, I2C_MASTER_RX_BUF_DISABLE, I2C_MASTER_TX_BUF_DISABLE, 0);

    return err;
}

static esp_err_t i2c_write_byte(uint8_t device_addr, uint8_t reg_addr, uint8_t data) {

    uint8_t write_buf[2] = {reg_addr, data};

    return i2c_master_write_to_device(I2C_MASTER_NUM, device_addr, write_buf, sizeof(write_buf), pdMS_TO_TICKS(1000));

}

static esp_err_t i2c_read_bytes(uint8_t device_addr, uint8_t reg_addr, uint8_t *data, size_t length) {

    return i2c_master_write_read_device(I2C_MASTER_NUM, device_addr, &reg_addr, 1, data, length, pdMS_TO_TICKS(1000));
}

static esp_err_t mpu6050_init(void){
    esp_err_t err;
    uint8_t whoami = 0;

    err = i2c_read_bytes(MPU6050_ADDR, MPU6050_WHO_AM_I_REG, &whoami, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read WHO_AM_I register: %s", esp_err_to_name(err));
        return err;
    }
    
    ESP_LOGI(TAG, "MPU6050 WHO_AM_I = 0x%02X", whoami);
    if (whoami != 0x68) {
        ESP_LOGE(TAG, "MPU6050 not found! WHO_AM_I = 0x%02X", whoami);
        return ESP_FAIL;
    }

    err = i2c_write_byte(MPU6050_ADDR, MP6050_PWR_MGMT_1_REG, 0x00);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to wake up MPU6050: %s", esp_err_to_name(err));
        return err; 
    }

    vTaskDelay(pdMS_TO_TICKS(100));
    err = i2c_write_byte(MPU6050_ADDR, MPU6050_SMPLRT_DIV_REG, 0x07);
    if(err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set sample rate: %s", esp_err_to_name(err));
        return err; 
    }
    err = i2c_write_byte(MPU6050_ADDR, MPU6050_CONFIG, 0x03);
    if(err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set DLPF: %s", esp_err_to_name(err));
        return err;
    }

    err= i2c_write_byte(MPU6050_ADDR, MPU6050_GYRO_CONFIG, 0x00);
    if(err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set gyro config: %s", esp_err_to_name(err));
        return err;
    }

    err = i2c_write_byte(MPU6050_ADDR, MPU6050_ACCEL_CONFIG, 0x00);
    if(err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set accel config: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "MPU6050 initialized successfully");
    return ESP_OK;
}

static esp_err_t mpu6050_read(mpu6050_data_t *out){

    uint8_t raw[14];
    esp_err_t err = i2c_read_bytes(MPU6050_ADDR, MPU6050_ACCEL_XOUT_H, raw, sizeof(raw));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read sensor data: %s", esp_err_to_name(err));
        return err;
    }

    uint16_t acc_x = (int16_t)(raw[0] << 8) | raw[1];
    uint16_t acc_y = (int16_t)(raw[2] << 8) | raw[3];
    uint16_t acc_z = (int16_t)(raw[4] << 8) | raw[5];
    uint16_t temp_raw = (int16_t)(raw[6] << 8) | raw[7];
    uint16_t gyro_x = (int16_t)(raw[8] << 8) | raw[9];
    uint16_t gyro_y = (int16_t)(raw[10] << 8) | raw[11];
    uint16_t gyro_z = (int16_t)(raw[12] << 8) | raw[13];

    out->ax = (float)acc_x / 16384.0f;
    out->ay = (float)acc_y / 16384.0f;
    out->az = (float)acc_z / 16384.0f;

    out->gx = (float)gyro_x / 131.0f;
    out->gy = (float)gyro_y / 131.0f;
    out->gz = (float)gyro_z / 131.0f;
    
    out->temp_c = (float)temp_raw / 340.0f + 36.53f;

    return ESP_OK;
}


void app_main() {

    esp_err_t err = i2c_master_init();
    if(err != ESP_OK){
        ESP_LOGE(TAG, "I2C master initialization failed: %s", esp_err_to_name(err));
        return;
    }

    err = mpu6050_init();
    if(err != ESP_OK){
        ESP_LOGE(TAG, "MPU6050 initialization failed");
        return;
    }

    mpu6050_data_t data;

    while(1){
        err = mpu6050_read(&data);
        if(err == ESP_OK){
            ESP_LOGI(TAG, "ACC[g]:  ax=%.3f  ay=%.3f  az=%.3f  | "
                   "GYRO[dps]: gx=%.3f  gy=%.3f  gz=%.3f  | "
                   "T=%.2f C\n",
                   data.ax, data.ay, data.az,
                   data.gx, data.gy, data.gz,
                   data.temp_c);
        } else {
            ESP_LOGE(TAG, "Failed to read MPU6050 data");
        }

        vTaskDelay(pdMS_TO_TICKS(5));

    }


}