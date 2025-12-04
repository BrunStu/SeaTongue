#include <stdio.h>
#include <string.h>
#include "driver/i2c.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lora.h"
#include "model_alkalinity.c"
#include "model_co2.c"


//i2c definitions
#define I2C_MASTER_SCL_IO           22      // set your SCL pin
#define I2C_MASTER_SDA_IO           21      // set your SDA pin
#define I2C_MASTER_FREQ_HZ          100000  // 100kHz standard I2C
#define I2C_MASTER_PORT             I2C_NUM_0
//adresses
#define PH_ADDR   0x63
#define EC_ADDR   0x64
#define T_ADDR    0x66
#define DO_ADDR   0x02
//ADC
#define ADS1115_ADDR 0x48
#define REG_CONVERSION 0x00
#define REG_CONFIG     0x01

#define OS_SINGLE      0x8000
#define MUX_AIN0       0x4000
#define PGA_6_144V     0x0000
#define MODE_SINGLE    0x0100
#define DR_128SPS      0x0080
#define COMP_QUE_DIS   0x0003


#define BQ76905_ADDR  0x08
#define BQ769_CELL1_H 0x14
#define BQ769_CELL1_L 0x15
#define BQ769_CELL2_H 0x1C
#define BQ769_CELL2_L 0x1D

#define BQ769_CURR_REG 0x3A  
#define SHUNT_RESISTOR 0.005f  // 5 mOhm


#define BUFFER_SIZE  32
#define NUM_SAMPLES 10

double score(double *input);   // alkalinity model
double score2(double *input);  // co2 model



// esp_err_t bq76905_write8_addr(uint16_t addr16, uint8_t value)
// {
//     uint8_t data[3];
//     data[0] = (addr16 >> 8) & 0xFF; // address MSB
//     data[1] = addr16 & 0xFF;        // address LSB
//     data[2] = value;
//     return i2c_master_write_to_device(I2C_MASTER_PORT, BQ76905_ADDR, data, 3, pdMS_TO_TICKS(100));
// }

esp_err_t bq76905_write16_addr(uint8_t addr8, uint16_t value)
{
    uint8_t data[3];
    data[0] = addr8;                    // address LSB first
    data[1] = value & 0xFF;             // value LSB first
    data[2] = (value >> 8) & 0xFF;      // value MSB
    return i2c_master_write_to_device(I2C_MASTER_PORT, BQ76905_ADDR, data, 3, pdMS_TO_TICKS(100));
}

void bq_force_fets_on(void) {
    uint16_t cmd = 0x0022;  // CHG + DSG + PCHG + PDSG
    bq76905_write16_addr(0x3E, cmd);
}
// Helper: read 8-bit from 16-bit register address
esp_err_t bq76905_read8_addr(uint16_t addr16, uint8_t *out)
{
    uint8_t addr[2];
    addr[0] = (addr16 >> 8) & 0xFF;
    addr[1] = addr16 & 0xFF;
    esp_err_t err = i2c_master_write_to_device(I2C_MASTER_PORT, BQ76905_ADDR, addr, 2, pdMS_TO_TICKS(100));
    if (err != ESP_OK) return err;
    return i2c_master_read_from_device(I2C_MASTER_PORT, BQ76905_ADDR, out, 1, pdMS_TO_TICKS(100));
}




int16_t bq76905_read_current(void) {
    uint8_t raw[2] = {0};
    uint8_t reg = BQ769_CURR_REG;

    if (i2c_master_write_to_device(I2C_MASTER_PORT, BQ76905_ADDR, &reg, 1, pdMS_TO_TICKS(100)) != ESP_OK)
        return 0;
    if (i2c_master_read_from_device(I2C_MASTER_PORT, BQ76905_ADDR, raw, 2, pdMS_TO_TICKS(100)) != ESP_OK)
        return 0;

    return (raw[0] << 8) | raw[1];  // raw counts
}

float get_current_mA(void) {
    uint16_t raw = bq76905_read_current(); // read 0x3A CC1 Current register
    // The datasheet default CC1 gain is 524, offset = 0
    float current_mA = ((float)raw * 524.0f / 32.0f) / SHUNT_RESISTOR; 
    return current_mA; // already in mA
}


uint16_t bq76905_read_cell(uint8_t reg_high, uint8_t reg_low) {
    uint8_t raw[2] = {0};
    if (i2c_master_write_to_device(I2C_MASTER_PORT, BQ76905_ADDR, &reg_high, 1, pdMS_TO_TICKS(100)) != ESP_OK)
        return 0;
    if (i2c_master_read_from_device(I2C_MASTER_PORT, BQ76905_ADDR, raw, 2, pdMS_TO_TICKS(100)) != ESP_OK)
        return 0;
    return (raw[0] << 8) | raw[1]; // 16-bit ADC reading
}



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

void ads1115_write16(uint8_t reg, uint16_t value)
{
    uint8_t data[3];
    data[0] = reg;
    data[1] = value >> 8;
    data[2] = value & 0xFF;

    i2c_master_write_to_device(I2C_MASTER_PORT, ADS1115_ADDR,
                               data, 3, pdMS_TO_TICKS(100));
}

uint16_t ads1115_read16(uint8_t reg)
{
    uint8_t data[2];
    i2c_master_write_to_device(I2C_MASTER_PORT, ADS1115_ADDR,
                               &reg, 1, pdMS_TO_TICKS(100));
    i2c_master_read_from_device(I2C_MASTER_PORT, ADS1115_ADDR,
                                data, 2, pdMS_TO_TICKS(100));

    return (data[0] << 8) | data[1];
}

int16_t ads1115_read_ain0()
{
    uint16_t config =
        OS_SINGLE | MUX_AIN0 | PGA_6_144V | MODE_SINGLE |
        DR_128SPS | COMP_QUE_DIS;

    ads1115_write16(REG_CONFIG, config);

    vTaskDelay(pdMS_TO_TICKS(10)); // wait for conversion

    return (int16_t)ads1115_read16(REG_CONVERSION);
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
}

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

void read_data_to_buffer(uint8_t addr, char *buf)
{
    uint8_t data[BUFFER_SIZE] = {0};
    i2c_master_read_from_device(I2C_MASTER_PORT, addr, data, BUFFER_SIZE - 1, pdMS_TO_TICKS(300));
    // strcpy(buf, (char*)data);  // store data in buf
    strcpy(buf, (char*)&data[1]);
}

void read_ec_to_buffer(uint8_t addr, char *buf)
{
    uint8_t data[BUFFER_SIZE] = {0};
    i2c_master_read_from_device(I2C_MASTER_PORT, addr, data, BUFFER_SIZE - 1, pdMS_TO_TICKS(300));
    // strcpy(buf, (char*)data); 
    strcpy(buf, (char*)&data[1]); // store data without first byte
}

static int parse_csv_doubles(const char *buf, double out[], int max_out)
{
    if (!buf || max_out <= 0) return 0;

    char tmp[BUFFER_SIZE];
    strncpy(tmp, buf, sizeof(tmp) - 1);
    tmp[sizeof(tmp) - 1] = '\0';

    char *tok = strtok(tmp, ",");
    int i = 0;
    while (tok && i < max_out) {
        out[i] = strtod(tok, NULL);
        ++i;
        tok = strtok(NULL, ",");
    }
    return i;
}

uint16_t bq76905_read16(uint8_t reg)
{
    uint8_t data[2] = {0};

    // Write the register address we want to read
    esp_err_t err = i2c_master_write_to_device(
        I2C_MASTER_PORT, BQ76905_ADDR,
        &reg, 1,
        pdMS_TO_TICKS(100)
    );
    if (err != ESP_OK) {
        printf("I2C write failed\n");
        return 0;
    }

    // Read two bytes
    err = i2c_master_read_from_device(
        I2C_MASTER_PORT, BQ76905_ADDR,
        data, 2,
        pdMS_TO_TICKS(100)
    );
    if (err != ESP_OK) {
        printf("I2C read failed\n");
        return 0;
    }

    // Combine MSB + LSB
    return (data[1] << 8) | data[0];
}
void app_main(void)
{

    i2c_init();

   
 
    
    

    if (!lora_init()) {
        printf("LoRa init failed!\n");
        while(1);
    }
    lora_set_frequency(868e6);
    lora_enable_crc();
    lora_set_tx_power(14);
    vTaskDelay(pdMS_TO_TICKS(500)); // wait for sensor to initialize
    
    char ph[BUFFER_SIZE];
    char ec[BUFFER_SIZE];
    char t[BUFFER_SIZE];
    char do_val[BUFFER_SIZE];
    char message[256];
    double do_val_double;
    double do_val_double_mole;
    // double ec_double;
    while (1)
    {
        send_command(T_ADDR);
        bq_force_fets_on();
        uint16_t cell1 = bq76905_read16(0x40);
        vTaskDelay(pdMS_TO_TICKS(1000)); 
        char temp_cmd[BUFFER_SIZE];
        // send_command_string(PH_ADDR,temp_cmd);
        // send_command_string(EC_ADDR,temp_cmd);
        // send_command_string(DO_ADDR,temp_cmd);
        // send_command(PH_ADDR);
        // send_command(EC_ADDR);
        // send_command(DO_ADDR);

        vTaskDelay(pdMS_TO_TICKS(1000)); // wait for sensor to process
        
        // read_data_to_buffer(PH_ADDR, ph);
        // read_ec_to_buffer(EC_ADDR, ec);
        // read_data_to_buffer(T_ADDR, t);
        // read_data_to_buffer(DO_ADDR, do_val);
        
        do_val_double = strtod(do_val, NULL);
        do_val_double_mole = do_val_double * 30.42;
        double ec_vals[4];
        // int n = parse_csv_doubles(ec, ec_vals, 4);
        // if (n >= 1) {
        //     ec_double = ec_vals[0];  // first value
        // }
        parse_csv_doubles(ec, ec_vals, 4);
        // double inputs[4];
        // inputs[0] = strtod("18.003", NULL);
        // inputs[1] = strtod("214.3", NULL);
        // inputs[2] = strtod("8.107", NULL);
        // inputs[3] = strtod("36.534", NULL);


    //  int16_t raw = ads1115_read_ain0();
    //  float voltage = raw * 6.144f / 32767.0f;
    // float turbidity = 81.42f * voltage * voltage - 1892.66f * voltage + 5221.70f;
      
     
    printf("Cell1 raw = %x\n", cell1);
    float voltage_sum = 0.0f;

    for (int i = 0; i < NUM_SAMPLES; i++) {
        int16_t raw = ads1115_read_ain0();
        float voltage = raw * 6.144f / 32767.0f;
        voltage_sum += voltage;
        // Optional: small delay between samples, e.g., delay(10);
    }

    float voltage_avg = voltage_sum / NUM_SAMPLES;

    // Now compute turbidity using averaged voltage
    float turbidity = 110.5f * voltage_avg * voltage_avg - 2021.0f * voltage_avg + 5362.0f;
    if (turbidity < 0.0f) turbidity = 0.0f;

    // float turbidity = 110.5f * voltage * voltage- 2021.0f * voltage+ 5362.0f;
    // if (turbidity < 0.0f) turbidity = 0.0f;
    // printf("turbidity voltage: %.3f V\n", voltage);

  
    double inputs[4];
    inputs[0] = strtod(t, NULL);        
    inputs[1] = do_val_double_mole;    
    inputs[2] = strtod(ph, NULL);       
    inputs[3] = ec_vals[1]; 

    
    // call models
    double alkalinity = score(inputs);
    double co2       = score2(inputs);
    // printf("Alkalinity: %.3f mg/L as CaCO3\n", alkalinity);
    // printf("CO2: %.3f mg/L\n", co2);
    uint16_t cell1_raw = bq76905_read_cell(BQ769_CELL1_H, BQ769_CELL1_L);
    uint16_t cell2_raw = bq76905_read_cell(BQ769_CELL2_H, BQ769_CELL2_L);

float cell1_volts = ((float)cell1_raw / 65535.0f * 5.5f);
float cell2_volts = ((float)cell2_raw / 65535.0f * 5.5f);

    float current_mA = get_current_mA();
    printf("Current = %.2f mA\n", current_mA);

    printf("Cell1 = %.3f V, Cell2 = %.3f V\n", cell1_volts, cell2_volts);


        // snprintf(message, sizeof(message), "%s,%s,%s,%.3f,%.3f,%.3f,%.3f", ph, ec, t, do_val_double_mole, turbidity, alkalinity, co2);
       snprintf(message, sizeof(message),
         "%s,%s,%s,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%x",
         ph, ec, t, do_val_double_mole, turbidity, alkalinity, co2,
         cell1_volts, cell2_volts, current_mA,cell1);


        // Send via LoRa
        lora_send_packet((uint8_t*)message, strlen(message));
        printf("LoRa Sent -> %s\n", message);
        vTaskDelay(pdMS_TO_TICKS(2000));
       
        // printf("pH: ");
        // read_data(PH_ADDR);
        // printf(" ");
        // read_ec_data(EC_ADDR);
        // printf(" ");
        // printf("T: ");
        // read_data(T_ADDR);
        // printf(" ");
        // printf("DO: ");
        // read_data(DO_ADDR);
        // printf("\n");
        // vTaskDelay(pdMS_TO_TICKS(500)); // wait before next reading
    }
}
