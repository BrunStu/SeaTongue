#include <stdio.h>
#include <string.h>
#include "driver/i2c.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define I2C_MASTER_SCL_IO           22      // set your SCL pin
#define I2C_MASTER_SDA_IO           21      // set your SDA pin
#define I2C_MASTER_FREQ_HZ          100000  // 100kHz standard I2C
#define I2C_MASTER_PORT             I2C_NUM_0

#define PH_ADDR   0x63
#define EC_ADDR   0x64
#define T_ADDR    0x66
#define DO_ADDR   0x02

#define BUFFER_SIZE  32

static float tempdata = 0.0;

esp_err_t i2c_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    esp_err_t err = i2c_param_config(I2C_MASTER_PORT, &conf);
    if (err != ESP_OK) {
        return err;
    }
    return i2c_driver_install(I2C_MASTER_PORT, conf.mode, 0, 0, 0);
}

void send_command(uint8_t addr)
{
    uint8_t cmd = 0x52; // 'R' command to read sensor data
    i2c_master_write_to_device(I2C_MASTER_PORT, addr, &cmd, 1, pdMS_TO_TICKS(100));
}

esp_err_t send_command_string(uint8_t addr, const char *cmd)
{
    size_t len = strlen(cmd);
    uint8_t buffer[len + 1];
    memcpy(buffer, cmd, len);
    buffer[len] = '\0';

    return i2c_master_write_to_device(I2C_MASTER_PORT, addr, buffer, len + 1, pdMS_TO_TICKS(100));
}

void read_data(uint8_t addr)
{
    uint8_t data[BUFFER_SIZE] = {0};
    i2c_master_read_from_device(I2C_MASTER_PORT, addr, data, BUFFER_SIZE - 1, pdMS_TO_TICKS(300));
    printf("%s", (char*)data);
    if (addr == T_ADDR) {
        tempdata = atof((char*)data);
    }
}

// void read_ec_data(uint8_t addr)
// {
//     uint8_t data[BUFFER_SIZE] = {0};
//     i2c_master_read_from_device(I2C_MASTER_PORT, addr, data, BUFFER_SIZE - 1, pdMS_TO_TICKS(300));

//     char *token;
//     char *rest = (char*)data;
//     const char *labels[] = {"EC", "TDS", "S", "SG"};
//     int i = 0;

//     token = strtok(rest, ",");
//     while (token != NULL && i < 4) {
//         int value = atoi(token); // convert to integer
//         value = value / 2;       // <-- divide by 2 ONLY
//         printf("%s: %d ", labels[i], value);

//         token = strtok(NULL, ",");
//         i++;
//     }
// }



void read_ec_data(uint8_t addr)
{
    uint8_t data[BUFFER_SIZE] = {0};
    i2c_master_read_from_device(I2C_MASTER_PORT, addr, data, BUFFER_SIZE - 1, pdMS_TO_TICKS(300));
    char *token;
    char *rest = (char*)data;
    const char *labels[] = {"EC", "TDS", "S", "SG"};
    int i = 0;

    token = strtok(rest, ",");
    while (token != NULL && i < 4) {
        printf("%s: %s ", labels[i], token);
        token = strtok(NULL, ",");
        i++;
    }
}

void app_main(void)
{

    i2c_init();
    vTaskDelay(pdMS_TO_TICKS(100)); // wait for sensor to initialize

    // for (size_t i = 0; i < 10; i++)
    // {
    //       send_command_string(DO_ADDR, "Cal");
    //     vTaskDelay(pdMS_TO_TICKS(1300));
    //     printf("%d", i);
    // }
    

    
    
    //     while(1)
    // {
    //   send_command_string(EC_ADDR, "Cal,?");
    //     vTaskDelay(pdMS_TO_TICKS(600));

    //    // wait for sensor to respond
    //     printf("EC: ");
    //     read_data(EC_ADDR); // read response
    //     printf("\n");

    //     vTaskDelay(pdMS_TO_TICKS(2000)); // delay between readings
    // }
   
    while (1)
    {

    send_command(T_ADDR);
    vTaskDelay(pdMS_TO_TICKS(1000));
    read_data(T_ADDR);
        
    char temp_cmd[BUFFER_SIZE];
    snprintf(temp_cmd, sizeof(temp_cmd), "RT,%.2f", tempdata);

    send_command_string(PH_ADDR,temp_cmd);
    send_command_string(EC_ADDR,temp_cmd);
    send_command_string(DO_ADDR,temp_cmd);

    vTaskDelay(pdMS_TO_TICKS(1000)); // wait for sensor to process
    
    printf(" ");
    printf("pH: ");
    read_data(PH_ADDR);
    printf(" ");
    read_ec_data(EC_ADDR);
    printf(" ");
    printf("DO: ");
    read_data(DO_ADDR);
    printf("\n");
    vTaskDelay(pdMS_TO_TICKS(500)); // wait before next reading

    }
    


}


