#include "platform.h"
#include "driver/i2c.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

enum { CHUNK = 256 };

static uint8_t transfer_status(esp_err_t err, uint16_t reg)
{
    if (err != ESP_OK) {
        ESP_LOGE("tof_i2c", "Register 0x%04x: %s", reg, esp_err_to_name(err));
        return 1;
    }
    return 0;
}

uint8_t VL53L7CX_WrMulti(VL53L7CX_Platform *p, uint16_t reg, uint8_t *data, uint32_t size)
{
    uint8_t packet[CHUNK + 2];
    while (size > 0) {
        uint32_t n = size > CHUNK ? CHUNK : size;
        packet[0] = reg >> 8;
        packet[1] = (uint8_t)reg;
        memcpy(packet + 2, data, n);
        esp_err_t err = i2c_master_write_to_device(I2C_NUM_0, p->address >> 1,
                          packet, n + 2, pdMS_TO_TICKS(200));
        if (err != ESP_OK) return transfer_status(err, reg);
        data += n;
        reg += n;
        size -= n;
    }
    return 0;
}

uint8_t VL53L7CX_RdMulti(VL53L7CX_Platform *p, uint16_t reg, uint8_t *data, uint32_t size)
{
    while (size > 0) {
        uint32_t n = size > CHUNK ? CHUNK : size;
        uint8_t addr[] = {reg >> 8, (uint8_t)reg};
        esp_err_t err = i2c_master_write_read_device(I2C_NUM_0, p->address >> 1,
                         addr, sizeof(addr), data, n, pdMS_TO_TICKS(200));
        if (err != ESP_OK) return transfer_status(err, reg);
        data += n;
        reg += n;
        size -= n;
    }
    return 0;
}

uint8_t VL53L7CX_WrByte(VL53L7CX_Platform *p, uint16_t reg, uint8_t value)
{
    return VL53L7CX_WrMulti(p, reg, &value, 1);
}

uint8_t VL53L7CX_RdByte(VL53L7CX_Platform *p, uint16_t reg, uint8_t *value)
{
    return VL53L7CX_RdMulti(p, reg, value, 1);
}

void VL53L7CX_SwapBuffer(uint8_t *buffer, uint16_t size)
{
    for (unsigned i = 0; i < size; i += 4) {
        uint8_t *b = buffer + i;
        uint8_t first = b[0], second = b[1];
        b[0] = b[3];
        b[1] = b[2];
        b[2] = second;
        b[3] = first;
    }
}

uint8_t VL53L7CX_WaitMs(VL53L7CX_Platform *p, uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms) + 1);
    return 0;
}
